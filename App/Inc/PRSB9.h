#ifndef INC_PRSB9_H_
#define INC_PRSB9_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Arm the test (call once). The PRBS switches between duty_low and duty_high [%]. */
void    prbs9_start(int duty_low, int duty_high);
void    prbs9_poll(void);   /* run it (call from app_loop) */
uint8_t prbs9_busy(void);

#ifdef __cplusplus
}
#endif

#endif /* INC_PRSB9_H_ */
