#ifndef __WIP_EKF_H__
#define __WIP_EKF_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "arm_math.h"

/* ============================================================
 * Standard WIP EKF  —  5-State (With Theta Bias)
 * ============================================================
 * State vector  x = [ x, x_dot, theta_true, theta_dot, theta_bias ]
 *
 * Dimensions:
 * State  X : 5 x 1
 * P, Q   : 5 x 5  (25 elements)
 * R      : 4 x 4  (16 elements)
 * H      : 4 x 5  (20 elements)
 * K      : 5 x 4  (20 elements)
 * S      : 4 x 4  (16 elements)
 * F/Phi  : 5 x 5  (25 elements)
 * ============================================================ */

/* ---- Measurement indices (Z vector) ---- */
#define EKF_Z_POS       0   
#define EKF_Z_VEL       1   
#define EKF_Z_PITCH     2   
#define EKF_Z_PITCHRATE 3   

/* ---- Output indices (out_state vector) ---- */
#define EKF_OUT_X            0
#define EKF_OUT_XDOT         1
#define EKF_OUT_THETA        2
#define EKF_OUT_THETADOT     3
#define EKF_OUT_THETABIAS    4

typedef struct {

    /* ---- State & Prediction (5 x 1) ---- */
    float32_t X_data[5];
    float32_t X_pred_data[5];
    arm_matrix_instance_f32 X_mat;
    arm_matrix_instance_f32 X_pred_mat;

    /* ---- Covariance / Noise (5 x 5) ---- */
    float32_t P_data[25];
    float32_t Q_data[25];
    arm_matrix_instance_f32 P_mat;
    arm_matrix_instance_f32 Q_mat;

    /* ---- Measurement Noise (4 x 4) ---- */
    float32_t R_data[16];
    arm_matrix_instance_f32 R_mat;

    /* ---- Observation Matrix H (4 x 5) ---- */
    float32_t H_data[20];
    arm_matrix_instance_f32 H_mat;

    /* ---- Jacobian / State Transition (5 x 5) ---- */
    float32_t F_data[25];
    float32_t Phi_data[25];
    arm_matrix_instance_f32 F_mat;
    arm_matrix_instance_f32 Phi_mat;
		
		float32_t V_data[4];
    /* ---- Kalman Gain (5 x 4) ---- */
    float32_t K_data[20];
    arm_matrix_instance_f32 K_mat;

    /* ---- Innovation Covariance S (4 x 4) ---- */
    float32_t S_data[16];
    float32_t S_inv_data[16];
    arm_matrix_instance_f32 S_mat;
    arm_matrix_instance_f32 S_inv_mat;

    /* ---- Exported results ---- */
    float32_t theta_true; 
    float32_t theta_bias; 

} WipEKF_t;

void WipEKF_Init(WipEKF_t* ekf);
void WipEKF_Update(WipEKF_t* ekf,
                   float32_t  dt,
                   float32_t  tau_x,
                   float32_t  tau_theta,
                   float32_t  l,
                   const float32_t* Z_data,
                   float32_t* out_state);

#ifdef __cplusplus
}
#endif
#endif /* __WIP_EKF_H__ */