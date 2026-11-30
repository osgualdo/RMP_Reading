
#include <stdio.h>
#include "main.h"
#include "uart_transmit.h"
extern UART_HandleTypeDef huart2;

void uart_transmit(unsigned long current_time, int duty_cycle, long counts)
{
	char buf[40];
	int n = snprintf(buf, sizeof(buf), "%lu,%d,%ld\r\n",
	                 (unsigned long)current_time, duty_cycle, counts);
	HAL_UART_Transmit(&huart2, (uint8_t*)buf, n, 10);
}

void uart_end()
{
	HAL_UART_Transmit(&huart2, (uint8_t*)"END\r\n", 5, 10);
}