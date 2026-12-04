/* SPDX-License-Identifier: MIT */
#include "lume3dof.h"
#include "lume3dof_wear.h"

#include <stdio.h>

int main(void) {
    lume3dof *filter = lume3dof_create();
    if (!filter) return 1;

    lume3dof_wear wear;
    lume3dof_wear_init(&wear, NULL);
    lume3dof_wear_arm_startup(&wear);

    /* Example: 500 Hz samples from a 45 deg brow-bar mounted IMU with 1.2 deg/s yaw bias. */
    const double g = 9.80665;
    const double s45 = 0.7071067811865476;
    lume3dof_pose pose;
    for (uint64_t i = 0; i < 1500; ++i) {
        lume3dof_sample s = {
            .time_ns = i * 2000000ull,
            .gyro = {0.0, 0.0, 1.2 * 0.017453292519943295},
            .accel = {0.0, g * s45, g * s45}
        };
        if (lume3dof_update(filter, &s, &pose) != LUME3DOF_OK) {
            lume3dof_destroy(filter);
            return 2;
        }
        double bias[3] = {0, 0, 0};
        const double *bias_ptr = (lume3dof_bias(filter, bias) == LUME3DOF_OK) ? bias : NULL;
        const uint32_t ev = lume3dof_wear_update(&wear, &s, bias_ptr);
        if (ev & LUME3DOF_WEAR_EVENT_STARTUP_RECENTER) {
            (void)lume3dof_recenter_full(filter);
        }
    }

    double rub[4];
    lume3dof_quat_enu_to_rub(pose.wxyz, rub);
    printf("pose(RUB) w=%.5f x=%.5f y=%.5f z=%.5f flags=0x%x\n",
           rub[0], rub[1], rub[2], rub[3], pose.flags);

    lume3dof_destroy(filter);
    return 0;
}
