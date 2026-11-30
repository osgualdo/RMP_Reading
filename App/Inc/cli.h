/**
 * @file    cli.h
 * @brief   Minimal serial command line over a UART (polled, no interrupts).
 *
 * Any module can add commands with cli_register(). Lines are split on
 * spaces and passed to the handler as argc/argv (argv[0] = command name).
 * Also redirects printf() to the same UART.
 */
#ifndef CLI_H
#define CLI_H

#include "main.h"
#include <stdbool.h>
#include <stddef.h>

typedef struct
{
  const char *name;
  const char *help;
  void (*handler)(int argc, char **argv);
} cli_command_t;

void cli_init(UART_HandleTypeDef *huart);

/* Register a command. `cmd` must stay valid (use a static const). */
bool cli_register(const cli_command_t *cmd);

/* Call often from the main loop: reads received bytes, runs full lines. */
void cli_poll(void);

/* Helper: parse a base-10 integer. Returns false if not a valid number. */
bool cli_parse_long(const char *s, long *out);

/* Helper: format a float with one decimal (newlib-nano printf has no %f). */
const char *cli_fmt1(char *buf, size_t len, float v);

#endif /* CLI_H */
