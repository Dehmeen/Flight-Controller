/*
 * IMU.h
 *
 *  Created on: Sep 15, 2026
 *      Author: dehmen
 */

#ifndef INC_IMU_H_
#define INC_IMU_H_

// Includes
#include "MPU6050.h"
//#include "Quaternion.h"
#include <math.h>
#include "arm_math.h"

// Define
#define G				9806.65
#define ACC_SCALE 		0.600073403
#define GYR_SCALE 		0.000133231

#define K_ROLL 			0.95
#define K_PITCH 		0.95
#define T 				0.001

//#define WX_VARIANCE 	1.0
//#define WY_VARIANCE 	1.0
//#define WZ_VARIANCE 	1.0

#define BX_VARIANCE 	0.0001
#define BY_VARIANCE 	0.0001
#define BZ_VARIANCE 	0.0001

//#define AX_VARIANCE 	1.0
//#define AY_VARIANCE     1.0
//#define AZ_VARIANCE 	1.0


#define PBX_VARIANCE 	0.0001
#define PBY_VARIANCE 	0.0001
#define PBZ_VARIANCE 	0.0001

#define PWX_VARIANCE 	0.0001
#define PWY_VARIANCE    0.0001
#define PWZ_VARIANCE 	0.0001



extern float32_t Qw_Data[9];
extern arm_matrix_instance_f32 Qw;
extern const float32_t Qb_Data[9];
extern arm_matrix_instance_f32 Qb;
extern float32_t Qa_Data[9];
extern arm_matrix_instance_f32 Qa;

typedef struct{
	volatile int16_t Ax;
	volatile int16_t Ay;
	volatile int16_t Az;
	volatile int16_t Gx;
	volatile int16_t Gy;
	volatile int16_t Gz;

	volatile float Acc_x;
	volatile float Acc_y;
	volatile float Acc_z;
	volatile float Gyr_x;
	volatile float Gyr_y;
	volatile float Gyr_z;
	volatile float Pre_Gyr_x;
	volatile float Pre_Gyr_y;
	volatile float Pre_Gyr_z;

	float Ax_bias;
	float Ay_bias;
	float Az_bias;

	float Gx_bias;
	float Gy_bias;
	float Gz_bias;

	uint8_t Calibrated;

	float32_t Quat[4];

	float32_t R_Data[9];
	arm_matrix_instance_f32 R;

	float32_t Pw_Data[9];
	arm_matrix_instance_f32 Pw;

	float32_t Pb_Data[9];
	arm_matrix_instance_f32 Pb;

	float32_t Pc_Data[9];
	arm_matrix_instance_f32 Pc;

	float32_t r_Data[3];
	arm_matrix_instance_f32 r;

	float32_t D_Data[9];
	arm_matrix_instance_f32 D;
	float sigma;

	float32_t K1_Data[9];
	arm_matrix_instance_f32 K1;

	float32_t K2_Data[9];
	arm_matrix_instance_f32 K2;

	float32_t DeltaTheta_Data[3];
	arm_matrix_instance_f32 DeltaTheta;

	float32_t DeltaBias_Data[3];
	arm_matrix_instance_f32 DeltaBias;

	float32_t OQ_Data[9];
	arm_matrix_instance_f32 OQ; // Oriented Covariance

	float Roll;
	float Pitch;
	float Yaw;

} IMU_HandleTypeDef;

uint8_t IMU_Init(IMU_HandleTypeDef *himu, I2C_HandleTypeDef  *hi2c, uint32_t n, uint32_t Timeout);
void IMU_Read(IMU_HandleTypeDef *himu);
void IMU_RawDataProcess(IMU_HandleTypeDef *himu);
void IMU_Calibrate(IMU_HandleTypeDef *himu, uint32_t n);
void IMU_AttitudeEstimation(IMU_HandleTypeDef *himu);

void IMU_Quat_Reset(IMU_HandleTypeDef *himu);
void IMU_PB_Reset(IMU_HandleTypeDef *himu);
void IMU_PC_Reset(IMU_HandleTypeDef *himu);
void IMU_PW_Reset(IMU_HandleTypeDef *himu);

void Predict_Quat(IMU_HandleTypeDef *himu);
void Predict_Cov(IMU_HandleTypeDef *himu);
void Calc_Err(IMU_HandleTypeDef *himu);
void Calc_Gate(IMU_HandleTypeDef *himu);
void Calc_Gain(IMU_HandleTypeDef *himu);
void Correct_Err(IMU_HandleTypeDef *himu);
void Correct_Cov(IMU_HandleTypeDef *himu);
void Exp_q(const float *Phi, float32_t *qr);
void Quaternion_To_Euler(IMU_HandleTypeDef *himu);

#endif /* INC_IMU_H_ */
