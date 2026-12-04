/* SPDX-License-Identifier: MIT */
#include "selftest.h"
#include <stdio.h>

int main(void) {
    char result[4096];
    const int failed = lume3dof_selftest(result, sizeof(result));
    fputs(result, stdout);
    return failed != 0;
}
