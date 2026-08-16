////#include "kalman_filter.h"
////#include <string.h>

////// Helper to set a 4x4 matrix to Identity
////static void set_identity_4x4(float32_t* mat) {
////    memset(mat, 0, 16 * sizeof(float32_t));
////    mat[0]  = 1.0f;
////    mat[5]  = 1.0f;
////    mat[10] = 1.0f;
////    mat[15] = 1.0f;
////}

////void WipEKF_Init(WipEKF_t* ekf) {
////    // 1. Initialize all internal memory to zero
////    memset(ekf, 0, sizeof(WipEKF_t));

////    // 2. Initialize CMSIS-DSP Matrix Instances (Rows, Cols, Data Pointer)
////    arm_mat_init_f32(&(ekf->X_mat),      4, 1, ekf->X_data);
////    arm_mat_init_f32(&(ekf->X_pred_mat), 4, 1, ekf->X_pred_data);
////    
////    arm_mat_init_f32(&(ekf->P_mat), 4, 4, ekf->P_data);
////    arm_mat_init_f32(&(ekf->Q_mat), 4, 4, ekf->Q_data);
////    arm_mat_init_f32(&(ekf->R_mat), 4, 4, ekf->R_data);
////    
////    arm_mat_init_f32(&(ekf->F_mat),     4, 4, ekf->F_data);
////    arm_mat_init_f32(&(ekf->Phi_mat),   4, 4, ekf->Phi_data);
////    arm_mat_init_f32(&(ekf->S_mat),     4, 4, ekf->S_data);
////    arm_mat_init_f32(&(ekf->S_inv_mat), 4, 4, ekf->S_inv_data);
////    arm_mat_init_f32(&(ekf->K_mat),     4, 4, ekf->K_data);

////    // 3. Setup Initial P Matrix (I * 0.01)
////    set_identity_4x4(ekf->P_data);
////    for(int i = 0; i < 16; i++) {
////        ekf->P_data[i] *= 0.01f;
////    }

////    // 4. Setup Q Matrix (Process Noise)
////    set_identity_4x4(ekf->Q_data);
////    ekf->Q_data[0]  = 1e-4f; // x
////    ekf->Q_data[5]  = 0.8f;  // x_dot
////    ekf->Q_data[10] = 1e-4f; // theta
////    ekf->Q_data[15] = 0.01f;  // theta_dot

////    // 5. Setup R Matrix (Measurement Noise)
////    set_identity_4x4(ekf->R_data);
////    ekf->R_data[0]  = 1e-4f;  // encoder x
////    ekf->R_data[5]  = 0.001f;     // encoder x_dot
////    ekf->R_data[10] = 0.00000304f; // FK Pitch
////    ekf->R_data[15] = 0.001f;   // IMU pitch rate
////}

////void WipEKF_Update(WipEKF_t* ekf, float32_t dt, float32_t tau_x, float32_t tau_theta, float32_t l, const float32_t* Z_data, float32_t* out_state) {
////    
////    // Extract current state
////    float32_t x         = ekf->X_data[0];
////    float32_t x_dot     = ekf->X_data[1];
////    float32_t theta     = ekf->X_data[2];
////    float32_t theta_dot = ekf->X_data[3];

////    float32_t l2 = l * l;

////    // ====================================================================
////    // STEP 1: EVALUATE THE PHYSICS MODEL
////    // ====================================================================
////    float32_t inv_det = 1.0f / (0.76092f * l2 + 0.10493f);
////    
////    float32_t x_ddot = (((tau_x - 0.1f * x_dot) * (2.46f * l2 + 0.037889f)) - 
////                        (2.46f * l * (tau_theta - 0.002852f * theta_dot + 0.050929f * x_dot + 24.133f * l * theta))) * inv_det;

////    float32_t theta_ddot = ((2.7693f * (tau_theta - 0.002852f * theta_dot + 0.050929f * x_dot + 24.133f * l * theta)) - 
////                            (2.46f * l * (tau_x - 0.1f * x_dot))) * inv_det;

////    // ====================================================================
////    // STEP 2: PREDICT STATE (X_pred)
////    // ====================================================================
////    ekf->X_pred_data[0] = x + x_dot * dt;
////    ekf->X_pred_data[1] = x_dot + x_ddot * dt;
////    ekf->X_pred_data[2] = theta + theta_dot * dt;
////    ekf->X_pred_data[3] = theta_dot + theta_ddot * dt;

////    // ====================================================================
////    // STEP 3: PREDICT COVARIANCE (P_pred = Phi * P * Phi^T + Q)
////    // ====================================================================
////    memset(ekf->F_data, 0, 16 * sizeof(float32_t));

////    // Assign Jacobian (Row-major: index = row * 4 + col)
////    ekf->F_data[1]  = 1.0f; // F(0,1)
////    ekf->F_data[11] = 1.0f; // F(2,3)

////    // Row 2 derivatives
////    ekf->F_data[5]  = -(0.246f * l2 + 0.12528f * l + 0.0037889f) * inv_det; // F(1,1)
////    ekf->F_data[6]  = -(59.367f * l2) * inv_det;                            // F(1,2) (Manually reduced from e+34/e+32)
////    ekf->F_data[7]  = (0.007016f * l) * inv_det;                            // F(1,3) (Manually reduced from e+38/e+40)

////    // Row 4 derivatives
////    ekf->F_data[13] = (0.246f * l + 0.14104f) * inv_det;                    // F(3,1)
////    ekf->F_data[14] = (66.831f * l) * inv_det;                              // F(3,2)
////    ekf->F_data[15] = -0.007898f * inv_det;                                 // F(3,3)

////    // Phi = I + F*dt
////    arm_mat_scale_f32(&(ekf->F_mat), dt, &(ekf->Phi_mat)); 
////    ekf->Phi_data[0] += 1.0f;
////    ekf->Phi_data[5] += 1.0f;
////    ekf->Phi_data[10] += 1.0f;
////    ekf->Phi_data[15] += 1.0f;

////    // Temporary workspaces for matrix multiplication
////    float32_t temp_mat1_data[16]; arm_matrix_instance_f32 temp_mat1; arm_mat_init_f32(&temp_mat1, 4, 4, temp_mat1_data);
////    float32_t temp_mat2_data[16]; arm_matrix_instance_f32 temp_mat2; arm_mat_init_f32(&temp_mat2, 4, 4, temp_mat2_data);
////    float32_t Phi_T_data[16];     arm_matrix_instance_f32 Phi_T;     arm_mat_init_f32(&Phi_T, 4, 4, Phi_T_data);

////    // P_pred = (Phi * P) * Phi^T + Q
////    arm_mat_mult_f32(&(ekf->Phi_mat), &(ekf->P_mat), &temp_mat1); // temp1 = Phi * P
////    arm_mat_trans_f32(&(ekf->Phi_mat), &Phi_T);                   // Transpose Phi
////    arm_mat_mult_f32(&temp_mat1, &Phi_T, &temp_mat2);             // temp2 = (Phi * P) * Phi^T
////    
////    // Store P_pred directly back into P_mat for memory efficiency
////    arm_mat_add_f32(&temp_mat2, &(ekf->Q_mat), &(ekf->P_mat));    // P_mat is now P_pred

////    // ====================================================================
////    // STEP 4: MEASUREMENT UPDATE
////    // ====================================================================
////    // Z matrix
////    float32_t Z_arr[4] = {Z_data[0], Z_data[1], Z_data[2], Z_data[3]};
////    arm_matrix_instance_f32 Z_mat; arm_mat_init_f32(&Z_mat, 4, 1, Z_arr);

////    // V = Z - X_pred
////    float32_t V_data[4]; arm_matrix_instance_f32 V_mat; arm_mat_init_f32(&V_mat, 4, 1, V_data);
////    arm_mat_sub_f32(&Z_mat, &(ekf->X_pred_mat), &V_mat);

////    // S = P_pred + R
////    arm_mat_add_f32(&(ekf->P_mat), &(ekf->R_mat), &(ekf->S_mat));

////    // K = P_pred * S^-1
////    arm_mat_inverse_f32(&(ekf->S_mat), &(ekf->S_inv_mat));
////    arm_mat_mult_f32(&(ekf->P_mat), &(ekf->S_inv_mat), &(ekf->K_mat));

////    // X = X_pred + (K * V)
////    float32_t KV_data[4]; arm_matrix_instance_f32 KV_mat; arm_mat_init_f32(&KV_mat, 4, 1, KV_data);
////    arm_mat_mult_f32(&(ekf->K_mat), &V_mat, &KV_mat);
////    arm_mat_add_f32(&(ekf->X_pred_mat), &KV_mat, &(ekf->X_mat)); // Final State

////    // P = P_pred - (K * P_pred) 
////    arm_mat_mult_f32(&(ekf->K_mat), &(ekf->P_mat), &temp_mat1); // temp1 = K * P_pred
////    arm_mat_sub_f32(&(ekf->P_mat), &temp_mat1, &(ekf->P_mat));  // Final Covariance (Overwrites P_pred buffer)

////    // Export output
////    if(out_state != NULL) {
////        out_state[0] = ekf->X_data[0];
////        out_state[1] = ekf->X_data[1];
////        out_state[2] = ekf->X_data[2];
////        out_state[3] = ekf->X_data[3];
////    }
////}

///* ============================================================
// * kalman_filter.c
// * Augmented 5-State EKF for Wheeled Inverted Pendulum
// *
// * State:  X = [ x, x_dot, theta, theta_dot, theta_bias ]
// *
// *   theta_bias is a slowly-varying pitch offset that captures:
// *     - IMU mounting angle error
// *     - Leg geometry / COG asymmetry
// *     - Any persistent mechanical pitch mismatch
// *
// *   The corrected pitch  theta_true = theta - theta_bias
// *   is exported and should be fed to the LQR and COG solver
// *   instead of the raw IMU pitch.
// *
// * Matrix dimensions:
// *   X, X_pred  : 5 x 1
// *   P, Q, F,Phi: 5 x 5   (row-major, index = row*5 + col)
// *   R, S, S_inv: 4 x 4
// *   H          : 4 x 5
// *   K          : 5 x 4
// * ============================================================ */

//#include "kalman_filter.h"
//#include <string.h>
//#include <math.h>

///* ============================================================
// * Helpers
// * ============================================================ */

///* Set a square N×N matrix to identity (row-major flat array) */
//static void set_identity(float32_t* mat, int n)
//{
//    memset(mat, 0, n * n * sizeof(float32_t));
//    for (int i = 0; i < n; i++)
//        mat[i * n + i] = 1.0f;
//}

///* ============================================================
// * WipEKF_Init
// * ============================================================ */
//void WipEKF_Init(WipEKF_t* ekf)
//{
//    memset(ekf, 0, sizeof(WipEKF_t));

//    /* ---- Bind CMSIS-DSP instances to flat arrays ---- */

//    /* State vectors  (5 x 1) */
//    arm_mat_init_f32(&ekf->X_mat,      5, 1, ekf->X_data);
//    arm_mat_init_f32(&ekf->X_pred_mat, 5, 1, ekf->X_pred_data);

//    /* Covariance / process noise  (5 x 5) */
//    arm_mat_init_f32(&ekf->P_mat, 5, 5, ekf->P_data);
//    arm_mat_init_f32(&ekf->Q_mat, 5, 5, ekf->Q_data);

//    /* Measurement noise  (4 x 4) */
//    arm_mat_init_f32(&ekf->R_mat, 4, 4, ekf->R_data);

//    /* Observation matrix  (4 x 5) */
//    arm_mat_init_f32(&ekf->H_mat, 4, 5, ekf->H_data);

//    /* Jacobian / STM  (5 x 5) */
//    arm_mat_init_f32(&ekf->F_mat,   5, 5, ekf->F_data);
//    arm_mat_init_f32(&ekf->Phi_mat, 5, 5, ekf->Phi_data);

//    /* Kalman gain  (5 x 4) */
//    arm_mat_init_f32(&ekf->K_mat, 5, 4, ekf->K_data);

//    /* Innovation covariance  (4 x 4) */
//    arm_mat_init_f32(&ekf->S_mat,     4, 4, ekf->S_data);
//    arm_mat_init_f32(&ekf->S_inv_mat, 4, 4, ekf->S_inv_data);

//    /* ---- Initial covariance  P = I * 0.01 ---- */
//    set_identity(ekf->P_data, 5);
//    for (int i = 0; i < 25; i++)
//        ekf->P_data[i] *= 0.01f;
//				
//		ekf->P_data[24] = 1e-5f;
//    /* ---- Process noise Q (diagonal) ---- */
//    /*
//     * Tuning guide:
//     *   Q[0]  (x)          : small — wheel odometry is reliable
//     *   Q[1]  (x_dot)      : medium — wheel velocity has some slip noise
//     *   Q[2]  (theta)      : small — pitch angle changes smoothly
//     *   Q[3]  (theta_dot)  : medium — gyro noise
//     *   Q[4]  (theta_bias) : VERY small — bias drifts slowly
//     *                        Increase if mismatch changes fast (e.g. leg height changes)
//     *                        Decrease if you want a stable long-term estimate
//     */
//    set_identity(ekf->Q_data, 5);
//    ekf->Q_data[0]  = 1e-4f;   /* x           */
//    ekf->Q_data[6]  = 0.8f;    /* x_dot       */
//    ekf->Q_data[12] = 0.1f;    /* theta       */
//    ekf->Q_data[18] = 0.01f;   /* theta_dot   */
//    ekf->Q_data[24] = 1e-9f;   /* theta_bias  ← key tuning knob */

//    /* ---- Measurement noise R (diagonal, 4 x 4) ---- */
//    /*
//     * Tuning guide:
//     *   R[0]  (wheel pos)      : very small — encoder is accurate
//     *   R[1]  (wheel vel)      : small — encoder derivative, some noise
//     *   R[2]  (FK pitch)       : small — FK from kinematics solver
//     *   R[3]  (IMU pitch rate) : small — BNO055 gyro in IMU mode
//     */
//    set_identity(ekf->R_data, 4);
//    ekf->R_data[0]  = 0.000011f;    /* encoder pos  (m)    */
//    ekf->R_data[5]  = 0.000365f;    /* encoder vel  (m/s)  */
//    ekf->R_data[10] = 0.000101f;    /* FK pitch     (rad)  */
//    ekf->R_data[15] = 0.005708f;    /* gyro rate    (rad/s)*/

//    /* ---- Observation matrix H  (4 x 5) ----
//     *
//     * We directly observe x, x_dot, theta, theta_dot.
//     * theta_bias is NOT directly observed — only inferred.
//     *
//     *         x   xd  θ   θd  θb
//     *   H = [ 1   0   0   0   0  ]   ← wheel position
//     *       [ 0   1   0   0   0  ]   ← wheel velocity
//     *       [ 0   0   1   0  -1  ]   ← pitch  (measurement = theta - theta_bias)
//     *       [ 0   0   0   1   0  ]   ← pitch rate
//     *
//     * The H[2,4] = -1 entry is the key:
//     *   z_pitch = theta_true = theta - theta_bias
//     *   => the sensor sees (theta - theta_bias), not raw theta.
//     *   This lets the EKF separate real lean from mechanical offset.
//     */
//    memset(ekf->H_data, 0, 20 * sizeof(float32_t));
//    ekf->H_data[0]  =  1.0f;   /* row 0, col 0: x           */
//    ekf->H_data[6]  =  1.0f;   /* row 1, col 1: x_dot       */
//    ekf->H_data[12] =  1.0f;   /* row 2, col 2: theta       */
//    ekf->H_data[14] =  0.0f;   /* CHANGED FROM -1.0f: Just use raw theta */
//    ekf->H_data[18] =  1.0f;   /* row 3, col 3: theta_dot   */
//}

///* ============================================================
// * WipEKF_Update
// * ============================================================ */
//void WipEKF_Update(WipEKF_t*        ekf,
//                   float32_t        dt,
//                   float32_t        tau_x,
//                   float32_t        tau_theta,
//                   float32_t        l,
//                   const float32_t* Z_data,
//                   float32_t*       out_state)
//{
//    /* ----------------------------------------------------------------
//     * Extract current state
//     * ---------------------------------------------------------------- */
//    float32_t x          = ekf->X_data[0];
//    float32_t x_dot      = ekf->X_data[1];
//    float32_t theta      = ekf->X_data[2];
//    float32_t theta_dot  = ekf->X_data[3];
//    float32_t theta_bias = ekf->X_data[4];

//    /* Use the bias-corrected pitch for the physics model
//     * — the model expects the TRUE lean angle, not the raw IMU reading */
//    float32_t theta_true = theta - theta_bias;

//    float32_t l2 = l * l;

//    /* ================================================================
//     * STEP 1: PHYSICS MODEL  f(x, u)
//     *
//     * Linearised WIP dynamics (from your system-ID).
//     * Only 4 states are driven; theta_bias dot = 0 (random walk).
//     * ================================================================ */
//    float32_t inv_det = 1.0f / (0.76092f * l2 + 0.10493f);

//    float32_t x_ddot =
//        ( ((tau_x     - 0.1f      * x_dot)    * (2.46f * l2 + 0.037889f))
//        - (2.46f * l  * (tau_theta - 0.002852f * theta_dot
//                                   + 0.050929f * x_dot
//                                   + 24.133f   * l * theta_true)) )
//        * inv_det;

//    float32_t theta_ddot =
//        ( (2.7693f * (tau_theta - 0.002852f * theta_dot
//                                + 0.050929f * x_dot
//                                + 24.133f   * l * theta_true))
//        - (2.46f * l * (tau_x   - 0.1f      * x_dot)) )
//        * inv_det;

//    /* ================================================================
//     * STEP 2: PREDICT STATE  X_pred = f(X, u) * dt + X
//     * ================================================================ */
//    ekf->X_pred_data[0] = x         + x_dot      * dt;
//    ekf->X_pred_data[1] = x_dot     + x_ddot     * dt;
//    ekf->X_pred_data[2] = theta     + theta_dot  * dt;
//    ekf->X_pred_data[3] = theta_dot + theta_ddot * dt;
//    ekf->X_pred_data[4] = theta_bias;              /* bias is a random walk — predicted as constant */

//    /* ================================================================
//     * STEP 3: JACOBIAN F  (5 x 5, row-major, index = row*5 + col)
//     *
//     * F = df/dx  evaluated at current state.
//     * Row 4 (theta_bias) is all zeros — bias has no self-dynamics.
//     * Col 4 (theta_bias) affects rows 1 and 3 because theta_true = theta - theta_bias.
//     * ================================================================ */
//    memset(ekf->F_data, 0, 25 * sizeof(float32_t));

//    /* F(0,1) = 1  :  dx/d(x_dot) = 1 */
//    ekf->F_data[1]  = 1.0f;

//    /* F(2,3) = 1  :  d(theta)/d(theta_dot) = 1 */
//    ekf->F_data[13] = 1.0f;

//    /* Row 1  d(x_ddot)/d(*) */
//    float32_t dxdd_dxd    = -(0.246f  * l2 + 0.12528f * l + 0.0037889f) * inv_det;
//    float32_t dxdd_dtheta = -(59.367f * l2) * inv_det;
//    float32_t dxdd_dthetad = (0.007016f * l) * inv_det;

//    ekf->F_data[6]  = dxdd_dxd;          /* F(1,1) */
//    ekf->F_data[7]  = dxdd_dtheta;       /* F(1,2) */
//    ekf->F_data[8]  = dxdd_dthetad;      /* F(1,3) */
//    ekf->F_data[9]  = -dxdd_dtheta;      /* F(1,4) = -F(1,2)  because d/d(theta_bias) = -d/d(theta_true) */

//    /* Row 3  d(theta_ddot)/d(*) */
//    float32_t dtdd_dxd     = ( 0.246f  * l + 0.14104f) * inv_det;
//    float32_t dtdd_dtheta  = ( 66.831f * l) * inv_det;
//    float32_t dtdd_dthetad = -0.007898f * inv_det;

//    ekf->F_data[16] =  dtdd_dxd;           /* F(3,1) */
//    ekf->F_data[17] =  dtdd_dtheta;        /* F(3,2) */
//    ekf->F_data[18] =  dtdd_dthetad;       /* F(3,3) */
//    ekf->F_data[19] = -dtdd_dtheta;        /* F(3,4) = -F(3,2) */

//    /* ================================================================
//     * STEP 4: STATE TRANSITION MATRIX  Phi = I + F * dt
//     * ================================================================ */
//    arm_mat_scale_f32(&ekf->F_mat, dt, &ekf->Phi_mat);

//    /* Add identity to Phi in-place */
//    ekf->Phi_data[0]  += 1.0f;   /* (0,0) */
//    ekf->Phi_data[6]  += 1.0f;   /* (1,1) */
//    ekf->Phi_data[12] += 1.0f;   /* (2,2) */
//    ekf->Phi_data[18] += 1.0f;   /* (3,3) */
//    ekf->Phi_data[24] += 1.0f;   /* (4,4) bias row — stays 1 */

//    /* ================================================================
//     * STEP 5: PREDICT COVARIANCE  P_pred = Phi * P * Phi^T + Q
//     * ================================================================ */
//    float32_t tmp55a_data[25]; arm_matrix_instance_f32 tmp55a; arm_mat_init_f32(&tmp55a, 5, 5, tmp55a_data);
//    float32_t tmp55b_data[25]; arm_matrix_instance_f32 tmp55b; arm_mat_init_f32(&tmp55b, 5, 5, tmp55b_data);
//    float32_t PhiT_data[25];   arm_matrix_instance_f32 PhiT;   arm_mat_init_f32(&PhiT,   5, 5, PhiT_data);

//    arm_mat_mult_f32(&ekf->Phi_mat, &ekf->P_mat, &tmp55a);   /* tmp55a = Phi * P          */
//    arm_mat_trans_f32(&ekf->Phi_mat, &PhiT);                  /* PhiT   = Phi^T            */
//    arm_mat_mult_f32(&tmp55a, &PhiT, &tmp55b);                /* tmp55b = Phi * P * Phi^T  */
//    arm_mat_add_f32(&tmp55b, &ekf->Q_mat, &ekf->P_mat);       /* P_mat  = P_pred = ... + Q */

//    /* ================================================================
//     * STEP 6: INNOVATION  V = Z - H * X_pred
//     * ================================================================ */
//    float32_t Z_arr[4] = { Z_data[0], Z_data[1], Z_data[2], Z_data[3] };
//    arm_matrix_instance_f32 Z_mat; arm_mat_init_f32(&Z_mat, 4, 1, Z_arr);

//    /* H * X_pred  =>  (4x5) * (5x1) = (4x1) */
//    float32_t HX_data[4]; arm_matrix_instance_f32 HX_mat; arm_mat_init_f32(&HX_mat, 4, 1, HX_data);
//    arm_mat_mult_f32(&ekf->H_mat, &ekf->X_pred_mat, &HX_mat);

//    float32_t V_data[4]; arm_matrix_instance_f32 V_mat; arm_mat_init_f32(&V_mat, 4, 1, V_data);
//    arm_mat_sub_f32(&Z_mat, &HX_mat, &V_mat);

//    /* ================================================================
//     * STEP 7: INNOVATION COVARIANCE  S = H * P_pred * H^T + R
//     * ================================================================ */
//    float32_t HT_data[20];   arm_matrix_instance_f32 HT_mat;   arm_mat_init_f32(&HT_mat,   5, 4, HT_data);
//    float32_t PH_data[20];   arm_matrix_instance_f32 PH_mat;   arm_mat_init_f32(&PH_mat,   5, 4, PH_data);
//    float32_t HPHT_data[16]; arm_matrix_instance_f32 HPHT_mat; arm_mat_init_f32(&HPHT_mat, 4, 4, HPHT_data);

//    arm_mat_trans_f32(&ekf->H_mat, &HT_mat);                  /* HT    = H^T              */
//    arm_mat_mult_f32(&ekf->P_mat, &HT_mat, &PH_mat);          /* PH    = P_pred * H^T     */
//    arm_mat_mult_f32(&ekf->H_mat, &PH_mat, &HPHT_mat);        /* HPHT  = H * P_pred * H^T */
//    arm_mat_add_f32(&HPHT_mat, &ekf->R_mat, &ekf->S_mat);     /* S     = HPHT + R         */

//    /* ================================================================
//     * STEP 8: KALMAN GAIN  K = P_pred * H^T * S^-1
//     *
//     * S^-1 is 4x4 — much cheaper than inverting a 5x5 matrix.
//     * ================================================================ */
//    arm_mat_inverse_f32(&ekf->S_mat, &ekf->S_inv_mat);        /* S_inv = S^-1             */
//    arm_mat_mult_f32(&PH_mat, &ekf->S_inv_mat, &ekf->K_mat);  /* K     = PH * S^-1        */
//                                                                /* K is (5x4) * (4x4) = 5x4 */

//    /* ================================================================
//     * STEP 9: STATE UPDATE  X = X_pred + K * V
//     * ================================================================ */
//    float32_t KV_data[5]; arm_matrix_instance_f32 KV_mat; arm_mat_init_f32(&KV_mat, 5, 1, KV_data);
//    arm_mat_mult_f32(&ekf->K_mat, &V_mat, &KV_mat);           /* KV = K * V  (5x4)*(4x1)=5x1 */
//    arm_mat_add_f32(&ekf->X_pred_mat, &KV_mat, &ekf->X_mat);  /* X  = X_pred + KV              */

//    /* ================================================================
//     * STEP 10: COVARIANCE UPDATE  P = (I - K*H) * P_pred
//     *
//     * Joseph form for numerical stability:
//     *   P = (I - KH) * P_pred * (I - KH)^T + K * R * K^T
//     *
//     * Using simplified form here (acceptable for float32 with small dt):
//     *   P = P_pred - K * H * P_pred
//     * ================================================================ */
//    float32_t KH_data[25]; arm_matrix_instance_f32 KH_mat; arm_mat_init_f32(&KH_mat, 5, 5, KH_data);
//    float32_t IKH_data[25]; arm_matrix_instance_f32 IKH_mat; arm_mat_init_f32(&IKH_mat, 5, 5, IKH_data);

//    arm_mat_mult_f32(&ekf->K_mat, &ekf->H_mat, &KH_mat);       /* KH   = K * H    (5x4)*(4x5)=5x5 */

//    /* IKH = I - KH  (avoid compound literal for MSVC/C89 compatibility) */
//    set_identity(IKH_data, 5);
//    arm_matrix_instance_f32 I5_mat;
//    arm_mat_init_f32(&I5_mat, 5, 5, IKH_data);   /* I5_mat wraps identity in IKH_data */
//    arm_mat_sub_f32(&I5_mat, &KH_mat, &IKH_mat); /* IKH_mat = I - KH                  */

//    arm_mat_mult_f32(&IKH_mat, &ekf->P_mat, &tmp55a);           /* tmp55a = (I-KH) * P_pred */
//    memcpy(ekf->P_data, tmp55a_data, 25 * sizeof(float32_t));   /* P = result               */
//		
//		// ================================================================
//    // STEP 10.5: FORCE COVARIANCE SYMMETRY (Anti-Explosion Patch)
//    // Prevents float32 rounding errors from blowing up the filter over time
//    // ================================================================
//    for(int row = 0; row < 5; row++) {
//        for(int col = row + 1; col < 5; col++) {
//            // Average the mirrored elements and overwrite them
//            float32_t avg = (ekf->P_data[row*5 + col] + ekf->P_data[col*5 + row]) * 0.5f;
//            ekf->P_data[row*5 + col] = avg;
//            ekf->P_data[col*5 + row] = avg;
//        }
//    }

//    /* ================================================================
//     * STEP 11: EXPORT RESULTS
//     * ================================================================ */
//    ekf->theta_bias     = ekf->X_data[4];
//    ekf->theta_true     = ekf->X_data[2]- ekf->X_data[4];
//    ekf->cog_pitch_corr = ekf->theta_true;   /* ready for COG solver */

//    if (out_state != NULL) {
//        out_state[EKF_OUT_X]          = ekf->X_data[0];
//        out_state[EKF_OUT_XDOT]       = ekf->X_data[1];
//        out_state[EKF_OUT_THETA]      = ekf->X_data[2];
//        out_state[EKF_OUT_THETADOT]   = ekf->X_data[3];
//        out_state[EKF_OUT_THETA_BIAS] = ekf->X_data[4];
//        out_state[EKF_OUT_THETA_TRUE] = ekf->theta_true;
//    }
//}

