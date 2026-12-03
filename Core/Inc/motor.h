/*
 * motor.h
 *
 *  Created on: Sep 14, 2026
 *      Author: dehmen
 */

#ifndef INC_MOTOR_H_
#define INC_MOTOR_H_

// Includes
#include "stm32f4xx_hal.h"

// Define
#define MAX_CCR 65535

// Structures
typedef struct
{
	uint32_t Channel;
	TIM_HandleTypeDef *htim;
	float F_PSC; // in MHz

} Motor_HandleTypeDef;

void Motor_Set_CCR(Motor_HandleTypeDef *Motor, float TimePulse_Width);
void Motor_Init( Motor_HandleTypeDef *Motor, TIM_HandleTypeDef *htim, uint32_t Channel);

#endif /* INC_MOTOR_H_ */
