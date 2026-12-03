/*
 * control.h
 *
 *  Created on: Sep 14, 2026
 *      Author: dehmen
 */

#ifndef INC_CONTROL_H_
#define INC_CONTROL_H_

//Includes
#include "motor.h"

// Defines
#define MAX_CMD			2000.0f
#define MIN_CMD			1000.0f

#define KP_ROLL			4.0
#define KP_PITCH		4.0

// Structures
typedef struct
{
	Motor_HandleTypeDef *hmotor1;
	Motor_HandleTypeDef *hmotor2;
	Motor_HandleTypeDef *hmotor3;
	Motor_HandleTypeDef *hmotor4;

} ControlLoop_HandleTypeDef;

void Control_Init(ControlLoop_HandleTypeDef *hctrl, Motor_HandleTypeDef *hmotor1, Motor_HandleTypeDef *hmotor2, Motor_HandleTypeDef *hmotor3, Motor_HandleTypeDef *hmotor4);
void Control_Set_Output(ControlLoop_HandleTypeDef *hctrl, float cmd1, float cmd2, float cmd3, float cmd4);
void Control_Motor_Mixer(float cmd_roll, float cmd_pitch, float cmd_yaw, float cmd_thrust, float cmd[4]);
void Control_Attitude(float Roll_Ref, float Pitch_Ref, float Roll, float Pitch, float cmd[4]);
#endif /* INC_CONTROL_H_ */
