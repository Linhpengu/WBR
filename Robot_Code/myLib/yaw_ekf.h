//#ifndef __YAW_EKF_H__
//#define __YAW_EKF_H__

//#ifdef __cplusplus
//extern "C" {
//#endif

//#include "arm_math.h"

///* ============================================================
// * Differential Drive Yaw EKF  —  3-State / 3-Measurement
// * ============================================================
// * State vector X = [ yaw, yaw_rate_true, gyro_bias ]
// * Meas vector  Z = [ omega_left, omega_right, gyro_z ]
// * ============================================================ */

//typedef struct {
//    float32_t X_data[3];
//    float32_t X_pred_data[3];
//    arm_matrix_instance_f32 X_mat;
//    arm_matrix_instance_f32 X_pred_mat;

//    float32_t P_data[9];
//    float32_t Q_data[9];
//    arm_matrix_instance_f32 P_mat;
//    arm_matrix_instance_f32 Q_mat;

//    float32_t R_data[9];
//    arm_matrix_instance_f32 R_mat;

//    float32_t H_data[9];
//    arm_matrix_instance_f32 H_mat;

//    float32_t Phi_data[9];
//    arm_matrix_instance_f32 Phi_mat;

//    float32_t K_data[9];
//    arm_matrix_instance_f32 K_mat;

//    float32_t S_data[9];
//    float32_t S_inv_data[9];
//    arm_matrix_instance_f32 S_mat;
//    arm_matrix_instance_f32 S_inv_mat;

//    float32_t wheel_radius;
//    float32_t track_width;

//} YawEKF_t;

//void YawEKF_Init(YawEKF_t* ekf, float32_t track_width, float32_t wheel_radius);
//void YawEKF_Update(YawEKF_t* ekf, float32_t dt, float32_t v_forward, 
//                   float32_t w_left, float32_t w_right, float32_t gyro_z);

//#ifdef __cplusplus
//}
//#endif
//#endif /* __YAW_EKF_H__ */

#ifndef __YAW_EKF_H__
#define __YAW_EKF_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "arm_math.h"

/* ============================================================
 * Differential Drive Yaw EKF  —  3-State / 4-Measurement
 * ============================================================
 * State vector X = [ yaw, yaw_rate_true, gyro_bias ]
 * Meas vector  Z = [ omega_left, omega_right, gyro_z, bno_yaw ]
 * ============================================================ */

typedef struct {
    float32_t X_data[3];
    float32_t X_pred_data[3];
    arm_matrix_instance_f32 X_mat;
    arm_matrix_instance_f32 X_pred_mat;

    float32_t P_data[9];
    float32_t Q_data[9];
    arm_matrix_instance_f32 P_mat;
    arm_matrix_instance_f32 Q_mat;

    // R and S matrices expand to 4x4 to handle the 4th measurement
    float32_t R_data[16];
    arm_matrix_instance_f32 R_mat;

    // H expands to 4x3 (4 measurements, 3 states)
    float32_t H_data[12];
    arm_matrix_instance_f32 H_mat;

    float32_t Phi_data[9];
    arm_matrix_instance_f32 Phi_mat;

    // K expands to 3x4 
    float32_t K_data[12];
    arm_matrix_instance_f32 K_mat;
		
		float32_t V_data[4];
    float32_t S_data[16];
    float32_t S_inv_data[16];
    arm_matrix_instance_f32 S_mat;
    arm_matrix_instance_f32 S_inv_mat;

    float32_t wheel_radius;
    float32_t track_width;

} YawEKF_t;

void YawEKF_Init(YawEKF_t* ekf, float32_t track_width, float32_t wheel_radius);
void YawEKF_Update(YawEKF_t* ekf, float32_t dt, float32_t v_forward, 
                   float32_t w_left, float32_t w_right, float32_t gyro_z, float32_t true_yaw);

#ifdef __cplusplus
}
#endif
#endif /* __YAW_EKF_H__ */