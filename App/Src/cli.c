/**
 * @file    cli.c
 * @brief   Minimal serial command line over a UART (polled, no interrupts).
 */
#include "cli.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CLI_LINE_MAX  64
#define CLI_ARGS_MAX  8
#define CLI_CMDS_MAX  24

static UART_HandleTypeDef  *s_uart;
static char                 s_line[CLI_LINE_MAX];
static uint8_t              s_len;
static const cli_command_t *s_cmds[CLI_CMDS_MAX];
static uint8_t              s_ncmds;

/* printf() -> UART (called by syscalls.c _write). */
int __io_putchar(int ch)
{
  if (s_uart != NULL)
    HAL_UART_Transmit(s_uart, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

static void cmd_help(int argc, char **argv)
{
  (void)argc;
  (void)argv;
  printf("Commands:\r\n");
  for (uint8_t i = 0; i < s_ncmds; i++)
    printf("  %-22s %s\r\n", s_cmds[i]->name, s_cmds[i]->help);
}

static const cli_command_t s_help_cmd = { "help", "list commands", cmd_help };

void cli_init(UART_HandleTypeDef *huart)
{
  s_uart = huart;
  s_len  = 0;
  cli_register(&s_help_cmd);
}

bool cli_register(const cli_command_t *cmd)
{
  if (cmd == NULL || s_ncmds >= CLI_CMDS_MAX)
    return false;
  s_cmds[s_ncmds++] = cmd;
  return true;
}

static void execute(char *line)
{
  char *argv[CLI_ARGS_MAX];
  int   argc = 0;

  for (char *tok = strtok(line, " \t"); tok != NULL && argc < CLI_ARGS_MAX;
       tok = strtok(NULL, " \t"))
    argv[argc++] = tok;

  if (argc == 0)
    return;

  for (uint8_t i = 0; i < s_ncmds; i++)
  {
    if (strcmp(argv[0], s_cmds[i]->name) == 0)
    {
      s_cmds[i]->handler(argc, argv);
      return;
    }
  }
  printf("Unknown command '%s'. Type 'help'.\r\n", argv[0]);
}

void cli_poll(void)
{
  if (s_uart == NULL)
    return;

  /* Reading SR (flag check) then DR also clears an overrun error. */
  while (__HAL_UART_GET_FLAG(s_uart, UART_FLAG_RXNE))
  {
    char c = (char)(s_uart->Instance->DR & 0xFFu);

    if (c == '\r' || c == '\n')
    {
      if (s_len == 0)
        continue;
      printf("\r\n");
      s_line[s_len] = '\0';
      s_len = 0;
      execute(s_line);
    }
    else if (c == '\b' || c == 0x7F)
    {
      if (s_len > 0)
      {
        s_len--;
        printf("\b \b");
      }
    }
    else if (c >= ' ' && s_len < CLI_LINE_MAX - 1)
    {
      s_line[s_len++] = c;
      putchar(c);  /* echo for terminals like PuTTY */
    }
  }
}

bool cli_parse_long(const char *s, long *out)
{
  char *end;
  if (s == NULL || *s == '\0')
    return false;
  long v = strtol(s, &end, 10);
  if (*end != '\0')
    return false;
  *out = v;
  return true;
}

const char *cli_fmt1(char *buf, size_t len, float v)
{
  long x10 = (long)(v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f));
  long a   = x10 < 0 ? -x10 : x10;
  snprintf(buf, len, "%s%ld.%ld", x10 < 0 ? "-" : "", a / 10, a % 10);
  return buf;
}
