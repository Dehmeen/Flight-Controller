/*
 * IMU.c
 *
 *  Created on: Sep 15, 2026
 *      Author: dehmen
 */

#include "IMU.h"

float32_t Qw_Data[9] = {0};
float32_t Qa_Data[9] = {0};

const float32_t Qb_Data[9] = {
    BX_VARIANCE, 0.0f, 0.0f,
    0.0f, BY_VARIANCE, 0.0f,
    0.0f, 0.0f, BZ_VARIANCE
};


arm_matrix_instance_f32 Qw;
arm_matrix_instance_f32 Qb;
arm_matrix_instance_f32 Qa;


uint8_t IMU_Init(IMU_HandleTypeDef *himu, I2C_HandleTypeDef  *hi2c, uint32_t n, uint32_t Timeout){

	I2Cdev_init(hi2c);
	MPU6050_setAddress(MPU6050_ADDRESS_AD0_LOW);

	HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(hi2c, MPU6050_ADDRESS_AD0_LOW << 1, n, Timeout);
	if (status != HAL_OK) return (uint8_t)status;

	uint32_t i = 0;

	while(!MPU6050_testConnection()){
		  if (i >= n) return 0x04;
		  i++;
		  HAL_Delay(1000);
	}

	// Device Initialisation
	MPU6050_initialize();

	IMU_Quat_Reset(himu);
	IMU_PB_Reset(himu);
	IMU_PC_Reset(himu);
	IMU_PW_Reset(himu);

	arm_mat_init_f32(&Qw, 3, 3, (float32_t *)Qw_Data);
	arm_mat_init_f32(&Qb, 3, 3, (float32_t *)Qb_Data);
	arm_mat_init_f32(&Qa, 3, 3, (float32_t *)Qa_Data);

	arm_mat_init_f32(&(himu->Pb), 3, 3, himu->Pb_Data);
	arm_mat_init_f32(&(himu->Pc), 3, 3, himu->Pc_Data);
	arm_mat_init_f32(&(himu->Pw), 3, 3, himu->Pw_Data);
	arm_mat_init_f32(&(himu->D), 3, 3, himu->D_Data);

	arm_mat_init_f32(&(himu->K1), 3, 3, himu->K1_Data);
	arm_mat_init_f32(&(himu->K2), 3, 3, himu->K2_Data);

	arm_mat_init_f32(&(himu->OQ), 3, 3, himu->OQ_Data);

	arm_mat_init_f32(&(himu->DeltaBias), 3, 1, himu->DeltaBias_Data);
	arm_mat_init_f32(&(himu->DeltaTheta), 3, 1, himu->DeltaTheta_Data);
	arm_mat_init_f32(&(himu->r), 3, 1, himu->r_Data);
	return 0x00;
}

void IMU_Quat_Reset(IMU_HandleTypeDef *himu){
	himu->Quat[0] = 1.0f;
	himu->Quat[1] = 0.0f;
	himu->Quat[2] = 0.0f;
	himu->Quat[3] = 0.0f;
	return;
}

void IMU_PB_Reset(IMU_HandleTypeDef *himu){
	himu->Pb_Data[0] = PBX_VARIANCE;
	himu->Pb_Data[1] = 0.0f;
	himu->Pb_Data[2] = 0.0f;

	himu->Pb_Data[3] = 0.0f;
	himu->Pb_Data[4] = PBY_VARIANCE;
	himu->Pb_Data[5] = 0.0f;

	himu->Pb_Data[6] = 0.0f;
	himu->Pb_Data[7] = 0.0f;
	himu->Pb_Data[8] = PBZ_VARIANCE;
	return;
}

void IMU_PC_Reset(IMU_HandleTypeDef *himu){
	for (uint8_t i = 0; i < 9; i++) himu->Pc_Data[i] = 0.0f;
	return;
}

void IMU_PW_Reset(IMU_HandleTypeDef *himu){
	himu->Pw_Data[0] = PWX_VARIANCE;
	himu->Pw_Data[1] = 0.0f;
	himu->Pw_Data[2] = 0.0f;

	himu->Pw_Data[3] = 0.0f;
	himu->Pw_Data[4] = PWY_VARIANCE;
	himu->Pw_Data[5] = 0.0f;

	himu->Pb_Data[6] = 0.0f;
	himu->Pb_Data[7] = 0.0f;
	himu->Pb_Data[8] = PWZ_VARIANCE;
	return;
}

void IMU_Read(IMU_HandleTypeDef *himu){
	MPU6050_getAcceleration(&(himu->Ax), &(himu->Ay), &(himu->Az));
	MPU6050_getRotation(&(himu->Gx), &(himu->Gy), &(himu->Gz));

	himu->Acc_x = ((float)himu->Ax)*ACC_SCALE;
	himu->Acc_y = ((float)himu->Ay)*ACC_SCALE;
	himu->Acc_z = ((float)himu->Az)*ACC_SCALE;
	himu->Pre_Gyr_x = himu->Gyr_x;
	himu->Pre_Gyr_y = himu->Gyr_y;
	himu->Pre_Gyr_z = himu->Gyr_z;
	himu->Gyr_x = ((float)himu->Gx)*GYR_SCALE;
	himu->Gyr_y = ((float)himu->Gy)*GYR_SCALE;
	himu->Gyr_z = ((float)himu->Gz)*GYR_SCALE;

	return;
}

void IMU_RawDataProcess(IMU_HandleTypeDef *himu){
	/*
	himu->Ax_Cal = himu->Acc_x - himu->Ax_bias;
	himu->Ay_Cal = himu->Acc_y - himu->Ay_bias;
	himu->Az_Cal = himu->Acc_z - himu->Az_bias;
	himu->Gx_Cal = himu->Gyr_x - himu->Gx_bias;
	himu->Gy_Cal = himu->Gyr_y - himu->Gy_bias;
	himu->Gz_Cal = himu->Gyr_z - himu->Gz_bias;
	*/
	return;
}

void IMU_AttitudeEstimation(IMU_HandleTypeDef *himu){
	// Correction

	// Prediction
	Predict_Quat(himu);
	Predict_Cov(himu);
	Calc_Err(himu);
	Calc_Gate(himu);
	// Here I can Add Gating
	Calc_Gain(himu);
	Correct_Err(himu);
	//Correct_Cov(himu);
	Quaternion_To_Euler(himu);

	return;
}

void Predict_Quat(IMU_HandleTypeDef *himu){
	float32_t Pre_Gyr_Est[3];
	float32_t temp2[4];
	float32_t temp3[4] = {himu->Quat[0], himu->Quat[1], himu->Quat[2], himu->Quat[3]};

	Pre_Gyr_Est[0] = (himu->Pre_Gyr_x - himu->Gx_bias)*T;
	Pre_Gyr_Est[1] = (himu->Pre_Gyr_y - himu->Gy_bias)*T;
	Pre_Gyr_Est[2] = (himu->Pre_Gyr_z - himu->Gz_bias)*T;

	/* For Debugging
	himu->Q.w = Gyr_Mag;
	himu->Q.x = Pre_Gyr_x_Est;
	himu->Q.y = Pre_Gyr_y_Est;
	himu->Q.z = Pre_Gyr_z_Est;
	*/


	Exp_q(Pre_Gyr_Est, temp2);

	arm_quaternion_product_single_f32(temp3, temp2, himu->Quat);
	arm_quaternion_normalize_f32(himu->Quat, himu->Quat, 1);

	arm_quaternion2rotation_f32(himu->Quat, himu->R_Data, 1);
	arm_mat_init_f32(&(himu->R), 3, 3, himu->R_Data);

	return;

}

void Predict_Cov(IMU_HandleTypeDef *himu){
	float32_t A1_Data[9] = {
			-T*himu->R_Data[0], -T*himu->R_Data[1], -T*himu->R_Data[2],
			-T*himu->R_Data[3], -T*himu->R_Data[4], -T*himu->R_Data[5],
			-T*himu->R_Data[6], -T*himu->R_Data[7], -T*himu->R_Data[8]
	};
	float32_t A2_Data[9];
	float32_t A3_Data[9] = {
			himu->Pc_Data[0], himu->Pc_Data[3], himu->Pc_Data[6],
			himu->Pc_Data[1], himu->Pc_Data[4], himu->Pc_Data[7],
			himu->Pc_Data[2], himu->Pc_Data[5], himu->Pc_Data[8],
	};

	arm_matrix_instance_f32 A1;
	arm_mat_init_f32(&A1, 3, 3, A1_Data);
	arm_matrix_instance_f32 A2;
	arm_mat_init_f32(&A2, 3, 3, A2_Data);
	arm_matrix_instance_f32 A3;
	arm_mat_init_f32(&A3, 3, 3, A3_Data);


	arm_mat_mult_f32(&A1, &A3, &A2);

	for (uint8_t i = 0; i < 9; i++)himu->Pw_Data[i] += A2_Data[i];

	arm_mat_mult_f32(&A1, &(himu->Pb), &A2);

	for (uint8_t i = 0; i < 9; i++){
		A3_Data[i] = -T*(himu->Pc_Data[i] + A2_Data[i]);
		himu->Pc_Data[i] += A2_Data[i];
	}

	arm_mat_mult_f32(&(himu->R), &Qw, &A1);
	arm_mat_scale_f32(&A1, T*T, &A1);

	arm_mat_add_f32(&A1, &A3, &A2);
	for (uint8_t i = 0; i < 9; i++)A2_Data[i] = A1_Data[i] + A3_Data[i];

	arm_mat_trans_f32(&(himu->R), &A1);

	arm_mat_mult_f32(&A2,  &A1, &A3);

	for (uint8_t i = 0; i < 9; i++){
			himu->Pw_Data[i] += A3_Data[i];
			himu->Pb_Data[i] += T*T*Qb_Data[i];
	}

	return;
}

void Calc_Err(IMU_HandleTypeDef *himu){
	float32_t Acc_Est[3];
	Acc_Est[0] = himu->Acc_x - himu->Ax_bias;
	Acc_Est[1] = himu->Acc_y - himu->Ay_bias;
	Acc_Est[2] = himu->Acc_z - himu->Az_bias;

	himu->r_Data[0] = -himu->R_Data[0]*Acc_Est[0] - himu->R_Data[1]*Acc_Est[1] - himu->R_Data[2]*Acc_Est[2];
	himu->r_Data[1] = -himu->R_Data[3]*Acc_Est[0] - himu->R_Data[4]*Acc_Est[1] - himu->R_Data[5]*Acc_Est[2];
	himu->r_Data[2] = G -himu->R_Data[6]*Acc_Est[0] - himu->R_Data[7]*Acc_Est[1] - himu->R_Data[8]*Acc_Est[2];

	return;
}

void Calc_Gate(IMU_HandleTypeDef *himu){
	float32_t A1_Data[9] = {
		himu->R_Data[0], himu->R_Data[3], himu->R_Data[6],
		himu->R_Data[1], himu->R_Data[4], himu->R_Data[7],
		himu->R_Data[2], himu->R_Data[5], himu->R_Data[8]
	};
	float32_t A2_Data[9];

	arm_matrix_instance_f32 A1;
	arm_mat_init_f32(&A1, 3, 3, A1_Data);

	arm_matrix_instance_f32 A2;
	arm_mat_init_f32(&A2, 3, 3, A2_Data);

	arm_mat_mult_f32(&A1, &Qa, &A2);
	arm_mat_mult_f32(&A2, &(himu->R), &A1);

	for(uint8_t i = 0; i < 9; i++)himu->OQ_Data[i] = A1_Data[i];

	A1_Data[0] += G * G * himu->Pw_Data[4];
	A1_Data[1] -= G * G * himu->Pw_Data[3];
	A1_Data[3] -= G * G * himu->Pw_Data[1];
	A1_Data[4] += G * G * himu->Pw_Data[0];

	arm_mat_inverse_f32(&A1, &(himu->D));

	/*
	himu->sigma = himu->Rx*himu->Rx*himu->D_Data[0] +
			himu->Rx*himu->Ry*himu->D_Data[1] +
			himu->Rx*himu->Rz*himu->D_Data[2] +
			himu->Ry*himu->Rx*himu->D_Data[3] +
			himu->Ry*himu->Ry*himu->D_Data[4] +
			himu->Ry*himu->Rz*himu->D_Data[5] +
			himu->Rz*himu->Rx*himu->D_Data[6] +
			himu->Rz*himu->Ry*himu->D_Data[7] +
			himu->Rz*himu->Rz*himu->D_Data[8];
	*/
	return;

}

void Calc_Gain(IMU_HandleTypeDef *himu){
	float32_t A_Data[9] = {
		-G*himu->D_Data[3], -G*himu->D_Data[4], -G*himu->D_Data[5],
		 G*himu->D_Data[0],  G*himu->D_Data[1],  G*himu->D_Data[2],
		              0.0f,               0.0f,               0.0f
	};

	arm_matrix_instance_f32 A;
	arm_mat_init_f32(&A, 3, 3, A_Data);

	arm_mat_mult_f32(&(himu->Pw), &A, &(himu->K1));
	arm_mat_mult_f32(&(himu->Pc), &A, &(himu->K2));
	return;

}

void Correct_Err(IMU_HandleTypeDef *himu){
	float32_t Delta_Quat[4];
	float32_t temp[4] = {himu->Quat[0], himu->Quat[1], himu->Quat[2], himu->Quat[3]};
	arm_mat_mult_f32(&(himu->K1), &(himu->r), &(himu->DeltaTheta));
	arm_mat_mult_f32(&(himu->K2), &(himu->r), &(himu->DeltaBias));

	// Bias Update
	himu->Gx_bias += himu->DeltaBias_Data[0];
	himu->Gy_bias += himu->DeltaBias_Data[1];
	himu->Gz_bias += himu->DeltaBias_Data[2];

	Exp_q((float *)himu->DeltaTheta_Data, Delta_Quat);
	arm_quaternion_product_single_f32(Delta_Quat, temp, himu->Quat);
	arm_quaternion_normalize_f32(himu->Quat, himu->Quat, 1);

	return;

}

void Correct_Cov(IMU_HandleTypeDef *himu){
	float32_t X1_Data[9] = {
		G*himu->K1_Data[3],  G*himu->K1_Data[4],  G*himu->K1_Data[5],
	   -G*himu->K1_Data[0], -G*himu->K1_Data[1], -G*himu->K1_Data[2],
					  0.0f,               0.0f,               0.0f
	};
	float32_t X2_Data[9] = {
		G*himu->K2_Data[3],  G*himu->K2_Data[4],  G*himu->K2_Data[5],
	   -G*himu->K2_Data[0], -G*himu->K2_Data[1], -G*himu->K2_Data[2],
					  0.0f,               0.0f,               0.0f
	};
	float32_t A1_Data[9] = {
		-2 + X1_Data[0],      X1_Data[3],      X1_Data[6],
		     X1_Data[1], -2 + X1_Data[4],      X1_Data[7],
		     X1_Data[2],      X1_Data[5], -2 + X1_Data[8]
	};
	float32_t A2_Data[9];
	float32_t A3_Data[9];
	float32_t A4_Data[9] = {
		himu->K1_Data[0], himu->K1_Data[3], himu->K1_Data[6],
		himu->K1_Data[1], himu->K1_Data[4], himu->K1_Data[7],
	    himu->K1_Data[2], himu->K1_Data[5], himu->K1_Data[8]
	};

	arm_matrix_instance_f32 X1;
	arm_mat_init_f32(&X1, 3, 3, X1_Data);
	arm_matrix_instance_f32 X2;
	arm_mat_init_f32(&X2, 3, 3, X2_Data);
	arm_matrix_instance_f32 A1;
	arm_mat_init_f32(&A1, 3, 3, A1_Data);
	arm_matrix_instance_f32 A2;
	arm_mat_init_f32(&A2, 3, 3, A2_Data);
	arm_matrix_instance_f32 A3;
	arm_mat_init_f32(&A3, 3, 3, A3_Data);
	arm_matrix_instance_f32 A4;
	arm_mat_init_f32(&A4, 3, 3, A4_Data);


	arm_mat_mult_f32(&(himu->K1), &(himu->OQ), &A3);
	arm_mat_mult_f32(&A3, &A4, &A2);
	arm_mat_mult_f32(&(himu->Pw), &A1, &A4);
	arm_mat_mult_f32(&X1, &A4, &A1);

	for (uint8_t i = 0; i < 9; i++){
		himu->Pw_Data[i] += A2_Data[i] + A1_Data[i];
	}
	/*
	arm_mat_trans_f32(&(himu->K2), &A4);
	arm_mat_mult_f32(&A3, &A4, &A2);

	A3_Data[0] = -1 + X2_Data[0];
	A3_Data[1] = X2_Data[3];
	A3_Data[2] = X2_Data[6];
	A3_Data[3] = X2_Data[1];
	A3_Data[4] = -1 + X2_Data[4];
	A3_Data[5] = X2_Data[7];
	A3_Data[6] = X2_Data[2];
	A3_Data[7] = X2_Data[5];
	A3_Data[8] = -1 + X2_Data[8];

	arm_mat_mult_f32(&(himu->Pc), &A3, &A1);
	arm_mat_mult_f32(&X1, &A1, &A3);
	arm_mat_mult_f32(&(himu->Pc), &X2, &A1);

	for (uint8_t i = 0; i < 9; i++){
		himu->Pc_Data[i] += A2_Data[i] + A3_Data[i] - A1_Data[i];
	}

	arm_mat_mult_f32(&(himu->K2), &(himu->OQ), &A3);
	arm_mat_mult_f32(&A3, &A4, &A2);

	A1_Data[0] = -2 + X2_Data[0];
	A1_Data[1] = X2_Data[3];
	A1_Data[2] = X2_Data[6];
	A1_Data[3] = X2_Data[1];
	A1_Data[4] = -2 + X2_Data[4];
	A1_Data[5] = X2_Data[7];
	A1_Data[6] = X2_Data[2];
	A1_Data[7] = X2_Data[5];
	A1_Data[8] = -2 + X2_Data[8];

	arm_mat_mult_f32(&(himu->Pb), &A1, &A3);
	arm_mat_mult_f32(&X2, &A3, &A1);

	for (uint8_t i = 0; i < 9; i++){
		himu->Pb_Data[i] += A2_Data[i] + A1_Data[i];
	}
	*/
	return;
}

void Exp_q(const float *Phi, float32_t *qr){
	float32_t Norm;
	arm_sqrt_f32(Phi[0]*Phi[0] + Phi[1]*Phi[1] + Phi[2]*Phi[2], &Norm);
	if (Norm < 1e-4f){
		qr[0] = 1.0f;
		qr[1] = 0.0f;
		qr[2] = 0.0f;
		qr[3] = 0.0f;
		return;
	}
	float32_t temp = arm_sin_f32(Norm*0.5f)/Norm;
	qr[0] = arm_cos_f32(Norm*0.5f);
	qr[1] = Phi[0]*temp;
	qr[2] = Phi[1]*temp;
	qr[3] = Phi[2]*temp;
	return;
}

void IMU_Calibrate(IMU_HandleTypeDef *himu, uint32_t n){
	static float Sum_Ax = 0.0f;
	static float Sum_Ay = 0.0f;
	static float Sum_Az = 0.0f;
	static float Sum_Gx = 0.0f;
	static float Sum_Gy = 0.0f;
	static float Sum_Gz = 0.0f;
	static float Sum_Ax_Squared = 0.0f;
	static float Sum_Ay_Squared = 0.0f;
	static float Sum_Az_Squared = 0.0f;
	static float Sum_Gx_Squared = 0.0f;
	static float Sum_Gy_Squared = 0.0f;
	static float Sum_Gz_Squared = 0.0f;
	static uint32_t i = 0;

	if (i > n){
		// Flag
		himu->Calibrated = 0x01;

		// Bias
		himu->Ax_bias = Sum_Ax / n;
		himu->Ay_bias = Sum_Ay / n;
		himu->Az_bias = Sum_Az / n;

		himu->Gx_bias = Sum_Gx / n;
		himu->Gy_bias = Sum_Gy / n;
		himu->Gz_bias = Sum_Gz / n;

		// Variance
		Qw_Data[0] = (Sum_Gx_Squared - n*himu->Gx_bias*himu->Gx_bias) /(n-1);
		Qw_Data[4] = (Sum_Gy_Squared - n*himu->Gy_bias*himu->Gy_bias) /(n-1);
		Qw_Data[8] = (Sum_Gz_Squared - n*himu->Gz_bias*himu->Gz_bias) /(n-1);

		Qa_Data[0] = (Sum_Ax_Squared - n*himu->Ax_bias*himu->Ax_bias) /(n-1);
		Qa_Data[4] = (Sum_Ay_Squared - n*himu->Ay_bias*himu->Ay_bias) /(n-1);
		Qa_Data[8] = (Sum_Az_Squared - n*himu->Az_bias*himu->Az_bias) /(n-1);

		return;
	}

	i++;
	Sum_Ax += himu->Acc_x;
	Sum_Ay += himu->Acc_y;
	Sum_Az += himu->Acc_z - G;

	Sum_Ax_Squared += himu->Acc_x*himu->Acc_x;
	Sum_Ay_Squared += himu->Acc_y*himu->Acc_y;
	Sum_Az_Squared += (himu->Acc_z - G)*(himu->Acc_z - G);

	Sum_Gx += himu->Gyr_x;
	Sum_Gy += himu->Gyr_y;
	Sum_Gz += himu->Gyr_z;

	Sum_Gx_Squared += himu->Gyr_x*himu->Gyr_x;
	Sum_Gy_Squared += himu->Gyr_y*himu->Gyr_y;
	Sum_Gz_Squared += himu->Gyr_z*himu->Gyr_z;


	return;
}

void Quaternion_To_Euler(IMU_HandleTypeDef *himu)
{
    float32_t qw = himu->Quat[0];
    float32_t qx = himu->Quat[1];
    float32_t qy = himu->Quat[2];
    float32_t qz = himu->Quat[3];

    himu->Roll = 180*atan2f(
        2.0f * (qw*qx + qy*qz),
        1.0f - 2.0f * (qx*qx + qy*qy)
    )/M_PI;

    float32_t sin_pitch = 2.0f * (qw*qy - qz*qx);

    if (sin_pitch > 1.0f)
        sin_pitch = 1.0f;
    else if (sin_pitch < -1.0f)
        sin_pitch = -1.0f;

    himu->Pitch = 180*asinf(sin_pitch)/M_PI;

    himu->Yaw = 180*atan2f(
        2.0f * (qw*qz + qx*qy),
        1.0f - 2.0f * (qy*qy + qz*qz)
    )/M_PI;
}

