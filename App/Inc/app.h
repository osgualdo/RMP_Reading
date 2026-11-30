/**
 * @file    app.h
 * @brief   Application entry points, called from main.c.
 *
 * To add a capability: create App/Src/<module>.c + App/Inc/<module>.h,
 * init it in app_init(), run it in app_loop() if needed, and optionally
 * register CLI commands for it. CMake picks up new files automatically.
 */
#ifndef APP_H
#define APP_H

void app_init(void);   /* once, after the MX_*_Init() calls */
void app_loop(void);   /* repeatedly, from the while(1) loop  */

#endif /* APP_H */
