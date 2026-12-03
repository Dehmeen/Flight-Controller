/*
 * flysky_ibus.h
 *
 *  Created on: Feb 4, 2021
 *      Author: mokhwasomssi
 */


#ifndef __IBUS_H__
#define __IBUS_H__


#include "stm32f4xx_hal.h"             // header from stm32cubemx code generate


// User configuration
#define IBUS_USER_CHANNELS		10		// Use 6 channels
#define IBUS_FAILSAFE_MAX 		10000


// Defines
#define IBUS_LENGTH				0x20	// 32 bytes
#define IBUS_CMD				0x40	// Command to set servo or motor speed is always 0x40
#define IBUS_MAX_CHANNLES		14

// Variable
extern UART_HandleTypeDef *IBUS_USART;
extern uint8_t Failsafe_flag;


// Functions
void IBus_Set_USART(UART_HandleTypeDef *huart);
void IBus_Init();
int16_t IBus_Read(uint16_t* Data);

int16_t IBus_Is_Valid();
uint8_t IBus_Checksum();
void IBus_Update(uint16_t* Data);
void IBus_Update_Failsafe();
void IBus_Failsafe();
void IBus_Reset_Failsafe();

#endif /* __IBUS_H__ */
