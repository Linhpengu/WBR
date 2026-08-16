////#ifndef __KALMAN_FILTER_H
////#define __KALMAN_FILTER_H

////#ifdef __cplusplus
////extern "C" {
////#endif

////#include "arm_math.h"

////typedef struct {
////    // State arrays (4x1)
////    float32_t X_data[4];       // Current State
////    float32_t X_pred_data[4];  // Predicted State
////    
////    // Matrix arrays (4x4 = 16 elements)
////    float32_t P_data[16];      // Covariance
////    float32_t Q_data[16];      // Process Noise
////    float32_t R_data[16];      // Measurement Noise
////    
////    // CMSIS-DSP Matrix Instances (These wrap the raw arrays above)
////    arm_matrix_instance_f32 X_mat;
////    arm_matrix_instance_f32 X_pred_mat;
////    
////    arm_matrix_instance_f32 P_mat;
////    arm_matrix_instance_f32 Q_mat;
////    arm_matrix_instance_f32 R_mat;
////    
////    // Working memory buffers required for CMSIS-DSP matrix math
////    float32_t F_data[16];
////    float32_t Phi_data[16];
////    float32_t S_data[16];
////    float32_t S_inv_data[16];
////    float32_t K_data[16];
////    
////    arm_matrix_instance_f32 F_mat;
////    arm_matrix_instance_f32 Phi_mat;
////    arm_matrix_instance_f32 S_mat;
////    arm_matrix_instance_f32 S_inv_mat;
////    arm_matrix_instance_f32 K_mat;
////    
////} WipEKF_t;

////void WipEKF_Init(WipEKF_t* ekf);
////void WipEKF_Update(WipEKF_t* ekf, float32_t dt, float32_t tau_x, float32_t tau_theta, float32_t l, const float32_t* Z_data, float32_t* out_state);

////#ifdef __cplusplus
////}
////#endif

////#endif // WIP_EKF_H

//#ifndef __KALMAN_FILTER_H__
//#define __KALMAN_FILTER_H__

//#ifdef __cplusplus
//extern "C" {
//#endif

//#include "arm_math.h"

///* ============================================================
// * Augmented WIP EKF  —  5-State
// * ============================================================
// * State vector  x = [ x, x_dot, theta, theta_dot, theta_bias ]
// *
// *   theta_bias  : Slowly-drifting pitch offset caused by
// *                 mechanical mismatch (leg geometry error,
// *                 IMU mounting angle, COG asymmetry).
// *
// * True corrected pitch for the LQR / COG calculation:
// *   theta_true  = theta - theta_bias
// *
// * Dimensions:
// *   State  X : 5 x 1
// *   P, Q   : 5 x 5  (25 elements)
// *   R      : 4 x 4  (16 elements)   — 4 measurements
// *   H      : 4 x 5  (20 elements)   — observation matrix
// *   K      : 5 x 4  (20 elements)   — Kalman gain
// *   S      : 4 x 4  (16 elements)   — innovation covariance
// *   F/Phi  : 5 x 5  (25 elements)   — Jacobian / STM
// * ============================================================ */

///* ---- Measurement indices (Z vector) ---- */
//#define EKF_Z_POS       0   /* wheel-encoder position  (m)     */
//#define EKF_Z_VEL       1   /* wheel-encoder velocity  (m/s)   */
//#define EKF_Z_PITCH     2   /* FK / IMU pitch angle    (rad)   */
//#define EKF_Z_PITCHRATE 3   /* IMU gyro pitch rate     (rad/s) */

///* ---- Output indices (out_state vector) ---- */
//#define EKF_OUT_X            0
//#define EKF_OUT_XDOT         1
//#define EKF_OUT_THETA        2   /* raw estimated pitch          */
//#define EKF_OUT_THETADOT     3
//#define EKF_OUT_THETA_BIAS   4   /* mechanical mismatch estimate */
//#define EKF_OUT_THETA_TRUE   5   /* = theta - theta_bias         */

//typedef struct {

//    /* ---- State & Prediction (5 x 1) ---- */
//    float32_t X_data[5];
//    float32_t X_pred_data[5];
//    arm_matrix_instance_f32 X_mat;
//    arm_matrix_instance_f32 X_pred_mat;

//    /* ---- Covariance / Noise (5 x 5) ---- */
//    float32_t P_data[25];
//    float32_t Q_data[25];
//    arm_matrix_instance_f32 P_mat;
//    arm_matrix_instance_f32 Q_mat;

//    /* ---- Measurement Noise (4 x 4) ---- */
//    float32_t R_data[16];
//    arm_matrix_instance_f32 R_mat;

//    /* ---- Observation Matrix H (4 x 5) ---- */
//    float32_t H_data[20];
//    arm_matrix_instance_f32 H_mat;

//    /* ---- Jacobian / State Transition (5 x 5) ---- */
//    float32_t F_data[25];
//    float32_t Phi_data[25];
//    arm_matrix_instance_f32 F_mat;
//    arm_matrix_instance_f32 Phi_mat;

//    /* ---- Kalman Gain (5 x 4) ---- */
//    float32_t K_data[20];
//    arm_matrix_instance_f32 K_mat;

//    /* ---- Innovation Covariance S (4 x 4) ---- */
//    float32_t S_data[16];
//    float32_t S_inv_data[16];
//    arm_matrix_instance_f32 S_mat;
//    arm_matrix_instance_f32 S_inv_mat;

//    /* ---- Exported results (filled by WipEKF_Update) ---- */
//    float32_t theta_bias;    /* mechanical pitch mismatch (rad) */
//    float32_t theta_true;    /* corrected pitch = theta - bias  */
//    float32_t cog_pitch_corr;/* for direct use in COG solver    */

//} WipEKF_t;

//void WipEKF_Init(WipEKF_t* ekf);
//void WipEKF_Update(WipEKF_t* ekf,
//                   float32_t  dt,
//                   float32_t  tau_x,
//                   float32_t  tau_theta,
//                   float32_t  l,
//                   const float32_t* Z_data,
//                   float32_t* out_state);

//#ifdef __cplusplus
//}
//#endif
//#endif /* __KALMAN_FILTER_H__ */