/* Declarations that µcore's USB glue needs from TinyUSB, for compile checks
 * without a TinyUSB checkout (tests/run_chip_drivers.py). */
#ifndef MUCORE_TESTS_TUSB_H
#define MUCORE_TESTS_TUSB_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void tusb_int_handler(uint8_t rhport, bool in_isr);
bool tud_task_event_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* MUCORE_TESTS_TUSB_H */
