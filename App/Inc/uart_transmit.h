

#ifndef INC_UART_TRANSMIT_H_
#define INC_UART_TRANSMIT_H_

#ifdef __cplusplus
extern "C" {
#endif



void uart_transmit(unsigned long current_time, int duty_cycle, long counts);
void uart_end(void);


#ifdef __cplusplus
}
#endif

#endif /* INC_UART_TRANSMIT_H_ */