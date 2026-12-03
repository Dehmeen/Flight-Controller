/*
 * flysky_ibus.h
 *
 *  Created on: Feb 4, 2021
 *      Author: mokhwasomssi
 */


#include "ibus.h"


// Variables
UART_HandleTypeDef *IBUS_USART;
uint8_t Failsafe_flag;
static uint8_t USART_Rx_Buffer[IBUS_LENGTH] = {0};
static uint16_t Failsafe_Count = 0;



// Functions


/* This Function Sets the used USART
 * huart used UART Peripheral
 */
void IBus_Set_USART(UART_HandleTypeDef *huart)
{
	IBUS_USART = huart;
	return;
}

/* This Function initialize the transfer between USART and DMA
 * IBUS_USART specifies the UART peripheral
 * USART_Rx_Buffer specifies the Destination Buffer
 * IBUS_LENGTH specifies the length of iBus data packet
 */
void IBus_Init()
{
	HAL_UART_Receive_DMA(IBUS_USART, USART_Rx_Buffer, IBUS_LENGTH);
	Failsafe_flag = 0x00;
	return;
}


/* This Function reads the Destination Buffer check if its valid and transfer the data is a new Buffer
 * Data: Buffer to store End Values
 * Result Table:
 * 0: SUCCESS
 * -1: ERROR not iBus Protocol
 * -2: ERROR Checksum fail
 * else: Command
 */
int16_t IBus_Read(uint16_t* Data)
{
	int16_t Code = IBus_Is_Valid();

	if (Code == -1) return Code; // Check if iBus Protocol

	else if (Code == IBUS_CMD){ // Check if Command Code

		// Command Code (Main Part)

		if(IBus_Checksum() == 0X01) return -2; // Checksum

		IBus_Update(Data); // Transfer Data to new Buffer

		return 0X00;
	}
	else return Code; // I did this in purpose to add scability in case there's other Commands I want to handle

}


/* Check the Packet and Determine if it is a valid iBus Packet Tram
 * Return: Command Code
 */
int16_t IBus_Is_Valid()
{
	// First Byte Protocol Check
	if (USART_Rx_Buffer[0] != IBUS_LENGTH) return -1;

	// Returns The Command Code
	return (int16_t)USART_Rx_Buffer[1];
}


/* Achieve Checksum of the Packet
 * Return: 0 (SUCCESS), 1 (FAILURE)
 */
uint8_t IBus_Checksum()
{
 	uint16_t Checksum_Count = 0xFFFF;
 	uint16_t Checksum = USART_Rx_Buffer[IBUS_LENGTH - 1] << 8 | USART_Rx_Buffer[IBUS_LENGTH - 2]; // checksum value from ibus

	for(uint8_t i = 0; i < IBUS_LENGTH - 2; i++) Checksum_Count -= USART_Rx_Buffer[i];

	if (Checksum == Checksum_Count) return 0x00;
	return 0x01;
}


/* Transfer and Compose Raw Datas from USART_Rx_Buffer to a new Buffer
 * Data: End Data Buffer
 */
void IBus_Update(uint16_t* Data)
{
	for(uint8_t Channel = 0, Buffer_Index = 2; Channel < IBUS_USER_CHANNELS; Channel++, Buffer_Index += 2)
	{
		Data[Channel] = USART_Rx_Buffer[Buffer_Index + 1] << 8 | USART_Rx_Buffer[Buffer_Index];
	}
	return;
}

// @note FS-A8S don't have fail safe feature, So make software fail-safe.

/* Update FailSafe_Count and Trigger FailSafe
 */
void IBus_Update_Failsafe()
{
	Failsafe_Count++;

	if (Failsafe_Count >= IBUS_FAILSAFE_MAX)
		IBus_Failsafe();
		return;

	return;
}

/* Failsafe Procedure
 */
void IBus_Failsafe(){
	Failsafe_flag = 0x01;
	return;
}

/* Reset the Failsafe_Count
 */
void IBus_Reset_Failsafe()
{
		Failsafe_Count = 0x00;
		Failsafe_flag = 0x00;
		return;
}
