#include "yaw_ekf.h"
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

static void set_identity(float32_t* mat, int n) {
    memset(mat, 0, n * n * sizeof(float32_t));
    for (int i = 0; i < n; i++) mat[i * n + i] = 1.0f;
}

void YawEKF_Init(YawEKF_t* ekf, float32_t track_width, float32_t wheel_radius) {
    memset(ekf, 0, sizeof(YawEKF_t));
    
    ekf->track_width = track_width;
    ekf->wheel_radius = wheel_radius;

    // 3x1 and 3x3 Matrices
    arm_mat_init_f32(&ekf->X_mat,      3, 1, ekf->X_data);
    arm_mat_init_f32(&ekf->X_pred_mat, 3, 1, ekf->X_pred_data);
    arm_mat_init_f32(&ekf->P_mat,      3, 3, ekf->P_data);
    arm_mat_init_f32(&ekf->Q_mat,      3, 3, ekf->Q_data);
    arm_mat_init_f32(&ekf->Phi_mat,    3, 3, ekf->Phi_data);
    
    // Expanded Matrices for 4 Measurements
    arm_mat_init_f32(&ekf->R_mat,      4, 4, ekf->R_data);
    arm_mat_init_f32(&ekf->H_mat,      4, 3, ekf->H_data);
    arm_mat_init_f32(&ekf->K_mat,      3, 4, ekf->K_data);
    arm_mat_init_f32(&ekf->S_mat,      4, 4, ekf->S_data);
    arm_mat_init_f32(&ekf->S_inv_mat,  4, 4, ekf->S_inv_data);

    set_identity(ekf->P_data, 3);
    for (int i = 0; i < 9; i++) ekf->P_data[i] *= 0.01f;
    ekf->P_data[8] = 0.0001f;  // gyro bias

    /* ---- Process Noise (Q) ---- */
    set_identity(ekf->Q_data, 3);
    ekf->Q_data[0] = 0.001f;    // Yaw angle drift
    ekf->Q_data[4] = 0.05f;     // Yaw rate variation
    ekf->Q_data[8] = 1e-7f;    // Gyro bias (slow learning)

    /* ---- Measurement Noise (R) (4x4) ---- */
    set_identity(ekf->R_data, 4);
    ekf->R_data[0]  = 0.000365f;   // Left wheel encoder noise
    ekf->R_data[5]  = 0.000365f;   // Right wheel encoder noise
    ekf->R_data[10] = 0.000101f;   // IMU Gyro noise
    ekf->R_data[15] = 0.01f;       // BNO055 Absolute Yaw noise -> control the stiffness of the true yaw angle

    /* ---- Differential Drive Observation Matrix (H) (4x3) ---- */
    memset(ekf->H_data, 0, 12 * sizeof(float32_t));
    float32_t diff_ratio = track_width / (2.0f * wheel_radius);
    
    // Row 0: Left Wheel = 0*yaw - (W/2R)*yaw_rate + 0*bias
    ekf->H_data[1] = -diff_ratio; 
    
    // Row 1: Right Wheel = 0*yaw + (W/2R)*yaw_rate + 0*bias
    ekf->H_data[4] = diff_ratio;  
    
    // Row 2: IMU Gyro = 0*yaw + 1.0*yaw_rate + 1.0*bias
    ekf->H_data[7] = 1.0f;        
    ekf->H_data[8] = 1.0f;        

    // Row 3: BNO055 Yaw = 1.0*yaw + 0*yaw_rate + 0*bias
    ekf->H_data[9] = 1.0f;
}

void YawEKF_Update(YawEKF_t* ekf, float32_t dt, float32_t v_forward, 
                   float32_t w_left, float32_t w_right, float32_t gyro_z, float32_t true_yaw) 
{
    float32_t yaw       = ekf->X_data[0];
    float32_t yaw_rate  = ekf->X_data[1];
    float32_t gyro_bias = ekf->X_data[2];

    /* 1. PREDICT STATE (Constant Velocity) */
    ekf->X_pred_data[0] = yaw + yaw_rate * dt;
    ekf->X_pred_data[1] = yaw_rate;
    ekf->X_pred_data[2] = gyro_bias;
    
    // Keep internal prediction wrapped safely between -PI and PI
    while (ekf->X_pred_data[0] > M_PI)  ekf->X_pred_data[0] -= 2.0f * M_PI;
    while (ekf->X_pred_data[0] < -M_PI) ekf->X_pred_data[0] += 2.0f * M_PI;

    /* 2. STATE TRANSITION MATRIX (Phi) */
    set_identity(ekf->Phi_data, 3);
    ekf->Phi_data[1] = dt;

    /* 3. PREDICT COVARIANCE */
    float32_t tmp9a_data[9], tmp9b_data[9], PhiT_data[9];
    arm_matrix_instance_f32 tmp9a = {3,3, tmp9a_data};
    arm_matrix_instance_f32 tmp9b = {3,3, tmp9b_data};
    arm_matrix_instance_f32 PhiT  = {3,3, PhiT_data};

    arm_mat_mult_f32(&ekf->Phi_mat, &ekf->P_mat, &tmp9a);
    arm_mat_trans_f32(&ekf->Phi_mat, &PhiT);
    arm_mat_mult_f32(&tmp9a, &PhiT, &tmp9b);
    arm_mat_add_f32(&tmp9b, &ekf->Q_mat, &ekf->P_mat);

    /* 4. MEASUREMENT PREDICTION (HX is now 4x1) */
    float32_t HX_data[4];
    arm_matrix_instance_f32 HX_mat = {4, 1, HX_data};
    arm_mat_mult_f32(&ekf->H_mat, &ekf->X_pred_mat, &HX_mat);

    // Feedforward the forward linear velocity into the wheel speed predictions
    float32_t base_wheel_speed = v_forward / ekf->wheel_radius;
    HX_data[0] += base_wheel_speed; // Expected Left Wheel Speed
    HX_data[1] += base_wheel_speed; // Expected Right Wheel Speed

    /* 5. INNOVATION (V = Z - Expected_Z) (4x1) */
    float32_t Z_arr[4] = {w_left, w_right, gyro_z, true_yaw};
    arm_matrix_instance_f32 Z_mat = {4, 1, Z_arr};
    
//    float32_t V_data[4];
//    arm_matrix_instance_f32 V_mat = {4, 1, V_data};
		arm_matrix_instance_f32 V_mat = {4, 1, ekf->V_data};
    arm_mat_sub_f32(&Z_mat, &HX_mat, &V_mat);

    // CRITICAL: We must mathematically wrap the yaw innovation!
    // Otherwise, jumping from 179 deg to -179 deg creates a fake 358 deg error.
    while ( ekf->V_data[3] > M_PI)   ekf->V_data[3] -= 2.0f * M_PI;
    while ( ekf->V_data[3] < -M_PI)  ekf->V_data[3] += 2.0f * M_PI;

    /* 6. INNOVATION COVARIANCE (S = H*P*H^T + R) */
    float32_t HT_data[12], PH_data[12], HPHT_data[16];
    arm_matrix_instance_f32 HT_mat   = {3, 4, HT_data};    // H^T is 3x4
    arm_matrix_instance_f32 PH_mat   = {3, 4, PH_data};    // P*H^T is 3x4
    arm_matrix_instance_f32 HPHT_mat = {4, 4, HPHT_data};  // H*P*H^T is 4x4

    arm_mat_trans_f32(&ekf->H_mat, &HT_mat);
    arm_mat_mult_f32(&ekf->P_mat, &HT_mat, &PH_mat);
    arm_mat_mult_f32(&ekf->H_mat, &PH_mat, &HPHT_mat);
    arm_mat_add_f32(&HPHT_mat, &ekf->R_mat, &ekf->S_mat);

    /* 7. KALMAN GAIN (K = PH * S_inv) */
//    arm_mat_inverse_f32(&ekf->S_mat, &ekf->S_inv_mat);     // Inverting the 4x4
		if (arm_mat_inverse_f32(&ekf->S_mat, &ekf->S_inv_mat) != ARM_MATH_SUCCESS) {
        // If inversion fails, the matrix is singular. 
        // Abort the measurement update and trust the prediction for this loop.
        memcpy(ekf->X_data, ekf->X_pred_data, 3 * sizeof(float32_t));
        return;
		}
    arm_mat_mult_f32(&PH_mat, &ekf->S_inv_mat, &ekf->K_mat);

    /* 8. UPDATE STATE */
    float32_t KV_data[3];
    arm_matrix_instance_f32 KV_mat = {3, 1, KV_data};
    arm_mat_mult_f32(&ekf->K_mat, &V_mat, &KV_mat);        // K(3x4) * V(4x1) = KV(3x1)
    arm_mat_add_f32(&ekf->X_pred_mat, &KV_mat, &ekf->X_mat);

    // Keep final updated state wrapped
    while (ekf->X_data[0] > M_PI)  ekf->X_data[0] -= 2.0f * M_PI;
    while (ekf->X_data[0] < -M_PI) ekf->X_data[0] += 2.0f * M_PI;

    /* 9. UPDATE COVARIANCE (P = (I - K*H) * P) */
    float32_t KH_data[9], IKH_data[9];
    arm_matrix_instance_f32 KH_mat  = {3, 3, KH_data};
    arm_matrix_instance_f32 IKH_mat = {3, 3, IKH_data};

    arm_mat_mult_f32(&ekf->K_mat, &ekf->H_mat, &KH_mat);   // K(3x4) * H(4x3) = KH(3x3)
    set_identity(IKH_data, 3);
    arm_mat_sub_f32(&IKH_mat, &KH_mat, &IKH_mat);
    arm_mat_mult_f32(&IKH_mat, &ekf->P_mat, &tmp9a);
    memcpy(ekf->P_data, tmp9a_data, 9 * sizeof(float32_t));

    /* Force Symmetry */
    for(int r = 0; r < 3; r++) {
        for(int c = r + 1; c < 3; c++) {
            float32_t avg = (ekf->P_data[r*3+c] + ekf->P_data[c*3+r]) * 0.5f;
            ekf->P_data[r*3+c] = avg;
            ekf->P_data[c*3+r] = avg;
					// Force Positivity on the diagonal
					if (ekf->P_data[r*3+r] < 1e-6f) {
							ekf->P_data[r*3+r] = 1e-6f;
					}
        }
    }
}

