#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize test harness / RX message verifier and launch link tasks */
void app_tests_start(void);

#ifdef __cplusplus
}
#endif
