#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Compare lume3dof against a Mahony (P-only) baseline on pinned BROAD optical recordings."""
import argparse
import ctypes as C
import hashlib
import json
import math
from pathlib import Path

import h5py
import numpy as np
from scipy.spatial.transform import Rotation


class Sample(C.Structure):
    _fields_ = [('time_ns', C.c_uint64), ('gyro', C.c_double * 3), ('accel', C.c_double * 3)]


class Pose(C.Structure):
    _fields_ = [('time_ns', C.c_uint64), ('wxyz', C.c_double * 4), ('flags', C.c_uint32)]


def run_native(lib: Path, times, gyro, accel, prefix: str = 'lume3dof'):
    sdk = C.CDLL(str(lib.resolve()))
    abi_fn = getattr(sdk, f'{prefix}_abi_version')
    abi_fn.restype = C.c_uint32
    if abi_fn() != 1:
        raise ValueError(f'expected ABI 1 from {lib}')
    create_fn = getattr(sdk, f'{prefix}_create')
    create_fn.restype = C.c_void_p
    destroy_fn = getattr(sdk, f'{prefix}_destroy')
    destroy_fn.argtypes = [C.c_void_p]
    destroy_fn.restype = None
    update_fn = getattr(sdk, f'{prefix}_update')
    update_fn.argtypes = [C.c_void_p, C.POINTER(Sample), C.POINTER(Pose)]
    update_fn.restype = C.c_int

    state = create_fn()
    if not state:
        raise MemoryError(f'{prefix}_create')
    out = np.empty((len(gyro), 4))
    flags = np.empty(len(gyro), dtype=np.uint32)
    sample, pose = Sample(), Pose()
    try:
        for i, (t, w, a) in enumerate(zip(times, gyro, accel, strict=True)):
            sample.time_ns, sample.gyro[:], sample.accel[:] = int(t), w, a
            rc = update_fn(state, C.byref(sample), C.byref(pose))
            if rc:
                raise ValueError(f'SDK rejected sample {i}: {rc}')
            out[i], flags[i] = pose.wxyz, pose.flags
    finally:
        destroy_fn(state)
    return out, flags


def run_mahony(times, gyro, accel):
    """Independent proportional-only Mahony reference (no bias estimator)."""
    output = np.empty((len(gyro), 4))
    ax, ay, az = accel[0] / np.linalg.norm(accel[0])
    q0, q1, q2, q3 = (1.0 + az, ay, -ax, 0.0)
    n = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    if n < 1e-8:
        q0, q1, q2, q3, n = 0.0, 1.0, 0.0, 0.0, 1.0
    q0, q1, q2 = q0 / n, q1 / n, q2 / n
    prev = int(times[0])
    for i, (t, w, a) in enumerate(zip(times, gyro.tolist(), accel.tolist(), strict=True)):
        dt = (int(t) - prev) * 1e-9
        prev = int(t)
        gx, gy, gz = w
        ax, ay, az = a
        an = math.sqrt(ax * ax + ay * ay + az * az)
        if an > 1e-12:
            ax, ay, az = ax / an, ay / an, az / an
            vx = 2.0 * (q1 * q3 - q0 * q2)
            vy = 2.0 * (q0 * q1 + q2 * q3)
            vz = 1.0 - 2.0 * (q1 * q1 + q2 * q2)
            gx += 0.5 * (ay * vz - az * vy)
            gy += 0.5 * (az * vx - ax * vz)
            gz += 0.5 * (ax * vy - ay * vx)
        dx, dy, dz = gx * dt * 0.5, gy * dt * 0.5, gz * dt * 0.5
        r0 = q0 - q1 * dx - q2 * dy - q3 * dz
        r1 = q1 + q0 * dx + q2 * dz - q3 * dy
        r2 = q2 + q0 * dy - q1 * dz + q3 * dx
        r3 = q3 + q0 * dz + q1 * dy - q2 * dx
        n = math.sqrt(r0 * r0 + r1 * r1 + r2 * r2 + r3 * r3)
        q0, q1, q2, q3 = r0 / n, r1 / n, r2 / n, r3 / n
        output[i] = q0, q1, q2, q3
    return output


def to_rot(wxyz):
    return Rotation.from_quat(wxyz[:, [1, 2, 3, 0]])


def compute_stats(q, truth, moving, flags):
    finite = np.isfinite(truth).all(1) & (np.linalg.norm(truth, axis=1) > 0.5)
    valid = finite & ((flags & 1) != 0)
    active = valid & moving
    if active.sum() < 2:
        raise ValueError('not enough optical ground truth during motion')
    estimate = to_rot(q[valid])
    reference = to_rot(truth[valid])
    choose = moving[valid]
    wrap = lambda phi: (phi + 180.0) % 360.0 - 180.0
    error = (estimate * reference.inv()).as_quat()
    heading = wrap(np.degrees(2.0 * np.arctan2(error[:, 2], error[:, 3])))
    # Align the one arbitrary initial heading at t=0. No re-alignment during or after motion.
    align = wrap(heading - heading[0])
    vertical = np.array([0.0, 0.0, 1.0])
    z1, z2 = estimate.inv().apply(vertical), reference.inv().apply(vertical)
    tilt = np.degrees(np.arccos(np.clip(np.sum(z1 * z2, axis=1), -1.0, 1.0)))
    return dict(
        coverage=float(valid.sum() / finite.sum()),
        tilt_p95=float(np.percentile(tilt[choose], 95)),
        yaw_p95=float(np.percentile(np.abs(align[choose]), 95)),
        final_yaw_error=float(abs(align[-1])),
        bias_pct=float(100.0 * np.mean((flags & 4) != 0)),
        rest_pct=float(100.0 * np.mean((flags & 16) != 0)),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('library', type=Path)
    p.add_argument('dataset', type=Path)
    p.add_argument('--prefix', default='lume3dof', help='C symbol prefix (default: lume3dof)')
    p.add_argument('--bias-dps', default='0,0,0', metavar='BX,BY,BZ',
                   help='inject constant factory gyro bias in deg/s, comma-separated (default: 0,0,0)')
    p.add_argument('--json', type=Path)
    p.add_argument('--board-reference', type=Path, help='export trial 39 fixture for cross-target replay')
    args = p.parse_args()

    bias_dps = [float(x) for x in args.bias_dps.split(',')]
    if len(bias_dps) != 3:
        raise ValueError(f'--bias-dps requires 3 comma-separated floats, got {args.bias_dps!r}')
    manifest = json.loads((args.dataset / 'BROAD-manifest.json').read_text())
    bias_rad = np.radians(np.array(bias_dps, dtype=np.float64))
    trials = []
    for entry in manifest['trials']:
        name = entry['name']
        if Path(name).name != name or not name.endswith('.hdf5'):
            raise ValueError(f'invalid data filename: {name!r}')
        path = args.dataset / name
        with path.open('rb') as f:
            if hashlib.file_digest(f, 'sha256').hexdigest() != entry['sha256']:
                raise ValueError(f'dataset checksum mismatch: {name}')
        with h5py.File(path, 'r') as f:
            gyro, accel, truth, moving = (f[k][:] for k in ('imu_gyr', 'imu_acc', 'opt_quat', 'movement'))
            fs = float(f.attrs['sampling_rate'])
        if gyro.shape != accel.shape or gyro.shape != (len(moving), 3) or truth.shape != (len(moving), 4):
            raise ValueError(f'unexpected signal shape: {name}')
        gyro_in = gyro + bias_rad
        t = np.rint(np.arange(len(gyro_in)) * (1e9 / fs)).astype(np.uint64)
        q, flags = run_native(args.library, t, gyro_in, accel, prefix=args.prefix)
        if args.board_reference is not None and name.startswith('39_'):
            dtype = [('t', '<u8'), ('gyro', '<f8', (3,)), ('accel', '<f8', (3,)), ('q', '<f8', (4,))]
            fixture = np.zeros(len(t), dtype=dtype)
            fixture['t'], fixture['gyro'], fixture['accel'], fixture['q'] = t, gyro_in, accel, q
            with args.board_reference.open('wb') as out:
                out.write(b'LUME3D01')
                fixture.tofile(out)
        ours = compute_stats(q, truth, moving, flags)
        base = compute_stats(run_mahony(t, gyro_in, accel), truth, moving, np.ones(len(t), dtype=np.uint32))
        trials.append(dict(name=name, rate_hz=fs, samples=len(t), sdk=ours, mahony=base))
        print(
            f'{name[:2]} {len(t):6d}  '
            f'tilt p95 {ours["tilt_p95"]:5.2f}/{base["tilt_p95"]:5.2f} deg  '
            f'yaw p95 {ours["yaw_p95"]:5.2f}/{base["yaw_p95"]:5.2f} deg  '
            f'bias {ours["bias_pct"]:5.1f}%',
            flush=True,
        )
    med_tilt_sdk = float(np.median([x['sdk']['tilt_p95'] for x in trials]))
    med_tilt_mah = float(np.median([x['mahony']['tilt_p95'] for x in trials]))
    med_yaw_sdk = float(np.median([x['sdk']['yaw_p95'] for x in trials]))
    med_yaw_mah = float(np.median([x['mahony']['yaw_p95'] for x in trials]))
    print(
        f'MEDIAN ({len(trials)} trials, injected bias={bias_dps} dps): '
        f'tilt p95 {med_tilt_sdk:.2f}/{med_tilt_mah:.2f} deg, '
        f'yaw p95 {med_yaw_sdk:.2f}/{med_yaw_mah:.2f} deg'
    )
    if args.json:
        args.json.write_text(
            json.dumps(
                dict(
                    revision=manifest['revision'],
                    injected_bias_dps=bias_dps,
                    median=dict(
                        sdk_tilt_p95=med_tilt_sdk,
                        mahony_tilt_p95=med_tilt_mah,
                        sdk_yaw_p95=med_yaw_sdk,
                        mahony_yaw_p95=med_yaw_mah,
                    ),
                    trials=trials,
                ),
                indent=2,
            )
            + '\n'
        )


if __name__ == '__main__':
    main()
