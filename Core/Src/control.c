/*
 * control.c
 *
 *  Created on: Sep 14, 2026
 *      Author: dehmen
 */

/* Initialisation of Control Loop Instance
 *
 */

#include "control.h"

#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))

void Control_Init(ControlLoop_HandleTypeDef *hctrl, Motor_HandleTypeDef *hmotor1, Motor_HandleTypeDef *hmotor2, Motor_HandleTypeDef *hmotor3, Motor_HandleTypeDef *hmotor4)
{
	hctrl->hmotor1 = hmotor1;
	hctrl->hmotor2 = hmotor2;
	hctrl->hmotor3 = hmotor3;
	hctrl->hmotor4 = hmotor4;

	return;
}

void Control_Set_Output(ControlLoop_HandleTypeDef *hctrl, float cmd1, float cmd2, float cmd3, float cmd4)
{
	Motor_Set_CCR(hctrl->hmotor1, cmd1);
	Motor_Set_CCR(hctrl->hmotor2, cmd2);
	Motor_Set_CCR(hctrl->hmotor3, cmd3);
	Motor_Set_CCR(hctrl->hmotor4, cmd4);

	return;
}

void Control_Motor_Mixer(float cmd_roll, float cmd_pitch, float cmd_yaw, float cmd_thrust, float cmd[4])
{
	cmd[0] = MAX(MIN(1000.0f + cmd_thrust - cmd_roll- cmd_pitch - cmd_yaw, MAX_CMD), MIN_CMD);
	cmd[1] = MAX(MIN(1000.0f + cmd_thrust - cmd_roll+ cmd_pitch + cmd_yaw, MAX_CMD), MIN_CMD);
	cmd[2] = MAX(MIN(1000.0f + cmd_thrust + cmd_roll+ cmd_pitch - cmd_yaw, MAX_CMD), MIN_CMD);
	cmd[3] = MAX(MIN(1000.0f + cmd_thrust + cmd_roll- cmd_pitch + cmd_yaw, MAX_CMD), MIN_CMD);

	return;
}

void Control_Attitude(float Roll_Ref, float Pitch_Ref, float Roll, float Pitch, float cmd[4]){
	float Roll_Err = Roll_Ref - Roll;
	float Pitch_Err = Pitch_Ref - Pitch;
	cmd[0] = Roll_Err*KP_ROLL;
	cmd[1] = Pitch_Err*KP_PITCH;
	return;
}
