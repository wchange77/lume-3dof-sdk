/* SPDX-License-Identifier: MIT */
#ifndef LUME3DOF_CAPTURE_H
#define LUME3DOF_CAPTURE_H
#include <stdio.h>
#include <stdint.h>
#include <string.h>

/* 1: complete record, 0: EOF, -1: rejected record, -2: I/O error.
 * Consume the entire line, even after a binary NUL or an oversized payload. */
static int capture_read(FILE *fp, uint64_t *prev, uint8_t out[50], size_t *size) {
    char line[256];
    size_t count = 0;
    int c, bad = 0;
    while ((c = fgetc(fp)) != EOF && c != '\n') {
        if (!c || count == sizeof(line) - 1) bad = 1;
        else line[count++] = (char)c;
    }
    if (ferror(fp)) return -2;
    if (bad) return -1;
    if (!count && c == EOF) return 0;
    if (count && line[count - 1] == '\r') --count;
    line[count] = 0;
    uint64_t stamp = 0;
    const char *s = line;
    while (*s >= '0' && *s <= '9') {
        const unsigned digit = (unsigned)(*s++ - '0');
        if (stamp > (UINT64_MAX - digit) / 10) return -1;
        stamp = stamp * 10 + digit;
    }
    if (stamp <= *prev || (*s != ' ' && *s != '\t')) return -1;
    while (*s == ' ' || *s == '\t') s++;
    const size_t n = strlen(s);
    if (n != 92 && n != 100) return -1;
    for (size_t i = 0; i < n; i++) {
        const char h = s[i];
        unsigned v;
        if (h >= '0' && h <= '9') v = (unsigned)(h - '0');
        else if (h >= 'a' && h <= 'f') v = (unsigned)(h - 'a') + 10;
        else if (h >= 'A' && h <= 'F') v = (unsigned)(h - 'A') + 10;
        else return -1;
        if (i % 2 == 0) out[i / 2] = (uint8_t)(v << 4);
        else out[i / 2] |= (uint8_t)v;
    }
    *prev = stamp;
    *size = n / 2;
    return 1;
}
#endif
