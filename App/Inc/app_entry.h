/**
 * @file    app_entry.h
 * @brief   C-compatible entry points called from STM32CubeMX main.c and IT.
 */

#ifndef APP_ENTRY_H
#define APP_ENTRY_H

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize all C++ robot subsystems (call once inside USER CODE BEGIN 2). */
void App_Init(void);

/** Run one iteration of the robot scheduler (call inside USER CODE BEGIN 3). */
void App_Loop(void);

/** Forward USART1 interrupt to ESP8266 UART driver (call from USART1_IRQHandler). */
void App_Usart1IrqHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_ENTRY_H */
