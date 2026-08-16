#include "wip_ekf.h"
#include <string.h>
#include <math.h>

/* ============================================================
 * Helpers
 * ============================================================ */
static void set_identity(float32_t* mat, int n)
{
    memset(mat, 0, n * n * sizeof(float32_t));
    for (int i = 0; i < n; i++)
        mat[i * n + i] = 1.0f;
}

/* ============================================================
 * WipEKF_Init
 * ============================================================ */
void WipEKF_Init(WipEKF_t* ekf)
{
    memset(ekf, 0, sizeof(WipEKF_t));

    /* ---- Bind CMSIS-DSP instances to flat arrays ---- */
    arm_mat_init_f32(&ekf->X_mat,      5, 1, ekf->X_data);
    arm_mat_init_f32(&ekf->X_pred_mat, 5, 1, ekf->X_pred_data);

    arm_mat_init_f32(&ekf->P_mat, 5, 5, ekf->P_data);
    arm_mat_init_f32(&ekf->Q_mat, 5, 5, ekf->Q_data);
    
    arm_mat_init_f32(&ekf->R_mat, 4, 4, ekf->R_data);
    arm_mat_init_f32(&ekf->H_mat, 4, 5, ekf->H_data); /* H is now 4x5 */

    arm_mat_init_f32(&ekf->F_mat,   5, 5, ekf->F_data);
    arm_mat_init_f32(&ekf->Phi_mat, 5, 5, ekf->Phi_data);

    arm_mat_init_f32(&ekf->K_mat, 5, 4, ekf->K_data); /* K is now 5x4 */
    arm_mat_init_f32(&ekf->S_mat,     4, 4, ekf->S_data);
    arm_mat_init_f32(&ekf->S_inv_mat, 4, 4, ekf->S_inv_data);

    /* ---- Initial covariance  P = I * 0.01 ---- */
    set_identity(ekf->P_data, 5);
    for (int i = 0; i < 25; i++)
        ekf->P_data[i] *= 0.01f;
				
		ekf->P_data[24] = 0.0001f;
				
    /* ---- Process noise Q (5x5 diagonal) ---- */
    set_identity(ekf->Q_data, 5);
    ekf->Q_data[0]  = 0.001f;   /* x            */
    ekf->Q_data[6]  = 0.001f;   /* x_dot        */
    ekf->Q_data[12] = 0.0001f;  /* theta_true   */
    ekf->Q_data[18] = 0.005f;  /* theta_dot    */
    ekf->Q_data[24] = 1e-7f; /* CRITICAL TUNING: Bias process noise. 
       Keep this VERY small so it acts as a slow-moving average, not jitter. */

    /* ---- Measurement noise R (4x4 diagonal) ---- */
    set_identity(ekf->R_data, 4);
    ekf->R_data[0]  = 0.000011f;    /* encoder pos  (m)    */
    ekf->R_data[5]  = 0.000365f;    /* encoder vel  (m/s)  */
    ekf->R_data[10] = 0.000101f;    /* raw pitch    (rad)  */
    ekf->R_data[15] = 0.005708f;    /* gyro rate    (rad/s)*/

    /* ---- Observation matrix H (4 x 5) ----
     * Maps the 5 states to the 4 measurements.
     * Z_pitch = 1.0*theta_true + 1.0*theta_bias
     */
    memset(ekf->H_data, 0, 20 * sizeof(float32_t));
    ekf->H_data[0]  = 1.0f; /* Row 0: pos Maps to X_data[0] */
    ekf->H_data[6]  = 1.0f; /* Row 1: vel Maps to X_data[1] */
    
    ekf->H_data[12] = 1.0f; /* Row 2: pitch Maps to theta_true X_data[2] */
    ekf->H_data[14] = 1.0f; /* Row 2: pitch ALSO maps to theta_bias X_data[4] */
    
    ekf->H_data[18] = 1.0f; /* Row 3: gyro Maps to theta_dot X_data[3] */
}

/* ============================================================
 * WipEKF_Update
 * ============================================================ */
void WipEKF_Update(WipEKF_t* ekf,
                   float32_t        dt,
                   float32_t        tau_x,
                   float32_t        tau_theta,
                   float32_t        l,
                   const float32_t* Z_data,
                   float32_t* out_state)
{
    /* ----------------------------------------------------------------
     * Extract current state
     * ---------------------------------------------------------------- */
    float32_t x          = ekf->X_data[0];
    float32_t x_dot      = ekf->X_data[1];
    float32_t theta      = ekf->X_data[2]; /* True physics theta */
    float32_t theta_dot  = ekf->X_data[3];
    float32_t theta_bias = ekf->X_data[4]; 

    float32_t l2 = l * l;

    /* ================================================================
     * STEP 1: PHYSICS MODEL  f(x, u)
     * ================================================================ */
    float32_t inv_det = 1.0f / (0.76092f * l2 + 0.10493f);

    float32_t x_ddot =
        ( ((tau_x     - 0.1f      * x_dot)    * (2.46f * l2 + 0.037889f))
        - (2.46f * l  * (tau_theta - 0.002852f * theta_dot
                                   + 0.050929f * x_dot
                                   + 24.133f   * l * theta)) )
        * inv_det;

    float32_t theta_ddot =
        ( (2.7693f * (tau_theta - 0.002852f * theta_dot
                                + 0.050929f * x_dot
                                + 24.133f   * l * theta))
        - (2.46f * l * (tau_x   - 0.1f      * x_dot)) )
        * inv_det;

    /* ================================================================
     * STEP 2: PREDICT STATE  X_pred = f(X, u) * dt + X
     * ================================================================ */
    ekf->X_pred_data[0] = x          + x_dot      * dt;
    ekf->X_pred_data[1] = x_dot      + x_ddot     * dt;
    ekf->X_pred_data[2] = theta      + theta_dot  * dt;
    ekf->X_pred_data[3] = theta_dot  + theta_ddot * dt;
    ekf->X_pred_data[4] = theta_bias; /* Bias is constant in prediction */

    /* ================================================================
     * STEP 3: JACOBIAN F  (5 x 5, row-major, index = row*5 + col)
     * ================================================================ */
    memset(ekf->F_data, 0, 25 * sizeof(float32_t));

    /* F(0,1) = 1  :  dx/d(x_dot) = 1 */
    ekf->F_data[1]  = 1.0f;

    /* F(2,3) = 1  :  d(theta)/d(theta_dot) = 1 */
    ekf->F_data[13] = 1.0f;

    /* Row 1  d(x_ddot)/d(*) */
    float32_t dxdd_dxd     = -(0.246f  * l2 + 0.12528f * l + 0.0037889f) * inv_det;
    float32_t dxdd_dtheta  = -(59.367f * l2) * inv_det;
    float32_t dxdd_dthetad =  (0.007016f * l) * inv_det;

    ekf->F_data[6]  = dxdd_dxd;          /* F(1,1) */
    ekf->F_data[7]  = dxdd_dtheta;       /* F(1,2) */
    ekf->F_data[8]  = dxdd_dthetad;      /* F(1,3) */

    /* Row 3  d(theta_ddot)/d(*) */
    float32_t dtdd_dxd     = ( 0.246f  * l + 0.14104f) * inv_det;
    float32_t dtdd_dtheta  = ( 66.831f * l) * inv_det;
    float32_t dtdd_dthetad = -0.007898f * inv_det;

    ekf->F_data[16] = dtdd_dxd;          /* F(3,1) */
    ekf->F_data[17] = dtdd_dtheta;       /* F(3,2) */
    ekf->F_data[18] = dtdd_dthetad;      /* F(3,3) */

    /* ================================================================
     * STEP 4: STATE TRANSITION MATRIX  Phi = I + F * dt
     * ================================================================ */
    arm_mat_scale_f32(&ekf->F_mat, dt, &ekf->Phi_mat);

    /* Add identity to 5x5 Phi in-place */
    ekf->Phi_data[0]  += 1.0f;   
    ekf->Phi_data[6]  += 1.0f;   
    ekf->Phi_data[12] += 1.0f;   
    ekf->Phi_data[18] += 1.0f; 
    ekf->Phi_data[24] += 1.0f;  

    /* ================================================================
     * STEP 5: PREDICT COVARIANCE  P_pred = Phi * P * Phi^T + Q
     * ================================================================ */
    float32_t tmp25a_data[25]; arm_matrix_instance_f32 tmp25a; arm_mat_init_f32(&tmp25a, 5, 5, tmp25a_data);
    float32_t tmp25b_data[25]; arm_matrix_instance_f32 tmp25b; arm_mat_init_f32(&tmp25b, 5, 5, tmp25b_data);
    float32_t PhiT_data[25];   arm_matrix_instance_f32 PhiT;   arm_mat_init_f32(&PhiT,   5, 5, PhiT_data);

    arm_mat_mult_f32(&ekf->Phi_mat, &ekf->P_mat, &tmp25a);    
    arm_mat_trans_f32(&ekf->Phi_mat, &PhiT);                  
    arm_mat_mult_f32(&tmp25a, &PhiT, &tmp25b);                
    arm_mat_add_f32(&tmp25b, &ekf->Q_mat, &ekf->P_mat);       

    /* ================================================================
     * STEP 6: INNOVATION  V = Z - H * X_pred
     * ================================================================ */
    float32_t Z_arr[4] = { Z_data[0], Z_data[1], Z_data[2], Z_data[3] };
    arm_matrix_instance_f32 Z_mat; arm_mat_init_f32(&Z_mat, 4, 1, Z_arr);

    float32_t HX_data[4]; arm_matrix_instance_f32 HX_mat; arm_mat_init_f32(&HX_mat, 4, 1, HX_data);
    arm_mat_mult_f32(&ekf->H_mat, &ekf->X_pred_mat, &HX_mat);

//    float32_t V_data[4]; arm_matrix_instance_f32 V_mat; arm_mat_init_f32(&V_mat, 4, 1, V_data);
		arm_matrix_instance_f32 V_mat = {4, 1, ekf->V_data};
    arm_mat_sub_f32(&Z_mat, &HX_mat, &V_mat);

    /* ================================================================
     * STEP 7: INNOVATION COVARIANCE  S = H * P_pred * H^T + R
     * ================================================================ */
    float32_t HT_data[20];   arm_matrix_instance_f32 HT_mat;   arm_mat_init_f32(&HT_mat,   5, 4, HT_data);
    float32_t PH_data[20];   arm_matrix_instance_f32 PH_mat;   arm_mat_init_f32(&PH_mat,   5, 4, PH_data);
    float32_t HPHT_data[16]; arm_matrix_instance_f32 HPHT_mat; arm_mat_init_f32(&HPHT_mat, 4, 4, HPHT_data);

    arm_mat_trans_f32(&ekf->H_mat, &HT_mat);                  
    arm_mat_mult_f32(&ekf->P_mat, &HT_mat, &PH_mat);          
    arm_mat_mult_f32(&ekf->H_mat, &PH_mat, &HPHT_mat);        
    arm_mat_add_f32(&HPHT_mat, &ekf->R_mat, &ekf->S_mat);     

    /* ================================================================
     * STEP 8: KALMAN GAIN  K = P_pred * H^T * S^-1
     * ================================================================ */
//    arm_mat_inverse_f32(&ekf->S_mat, &ekf->S_inv_mat);   
		arm_status inv_status = arm_mat_inverse_f32(&ekf->S_mat, &ekf->S_inv_mat);
		if (inv_status != ARM_MATH_SUCCESS) {
				// If inversion fails, skip the update step to prevent explosion.
				// Fall back to the predicted state for this loop.
				memcpy(ekf->X_data, ekf->X_pred_data, 5 * sizeof(float32_t));
				// You might also want to slightly increase P_mat diagonally here to recover
				return; 
		}		
    arm_mat_mult_f32(&PH_mat, &ekf->S_inv_mat, &ekf->K_mat);  

    /* ================================================================
     * STEP 9: STATE UPDATE  X = X_pred + K * V
     * ================================================================ */
    float32_t KV_data[5]; arm_matrix_instance_f32 KV_mat; arm_mat_init_f32(&KV_mat, 5, 1, KV_data);
    arm_mat_mult_f32(&ekf->K_mat, &V_mat, &KV_mat);           
    arm_mat_add_f32(&ekf->X_pred_mat, &KV_mat, &ekf->X_mat);  

    /* ================================================================
     * STEP 10: COVARIANCE UPDATE  P = (I - K*H) * P_pred
     * ================================================================ */
    float32_t KH_data[25]; arm_matrix_instance_f32 KH_mat; arm_mat_init_f32(&KH_mat, 5, 5, KH_data);
    float32_t IKH_data[25]; arm_matrix_instance_f32 IKH_mat; arm_mat_init_f32(&IKH_mat, 5, 5, IKH_data);

    arm_mat_mult_f32(&ekf->K_mat, &ekf->H_mat, &KH_mat);       

    set_identity(IKH_data, 5);
    arm_matrix_instance_f32 I5_mat;
    arm_mat_init_f32(&I5_mat, 5, 5, IKH_data);   
    arm_mat_sub_f32(&I5_mat, &KH_mat, &IKH_mat); 

    arm_mat_mult_f32(&IKH_mat, &ekf->P_mat, &tmp25a);           
    memcpy(ekf->P_data, tmp25a_data, 25 * sizeof(float32_t));   
        
    // ================================================================
    // STEP 10.5: FORCE COVARIANCE SYMMETRY (Anti-Explosion Patch)
    // ================================================================
    for(int row = 0; row < 5; row++) {
        for(int col = row + 1; col < 5; col++) {
            float32_t avg = (ekf->P_data[row*5 + col] + ekf->P_data[col*5 + row]) * 0.5f;
            ekf->P_data[row*5 + col] = avg;
            ekf->P_data[col*5 + row] = avg;
        }
				// After your symmetry patch, add a positivity enforcement:
				for(int i = 0; i < 5; i++) {
						if (ekf->P_data[i*5 + i] < 1e-6f) {
								ekf->P_data[i*5 + i] = 1e-6f; // Clamp to small positive value
						}
				}
    }

    /* ================================================================
     * STEP 11: EXPORT RESULTS
     * ================================================================ */
    ekf->theta_true = ekf->X_data[2]; 
    ekf->theta_bias = ekf->X_data[4];

    if (out_state != NULL) {
        out_state[EKF_OUT_X]         = ekf->X_data[0];
        out_state[EKF_OUT_XDOT]      = ekf->X_data[1];
        out_state[EKF_OUT_THETA]     = ekf->X_data[2];
        out_state[EKF_OUT_THETADOT]  = ekf->X_data[3];
        out_state[EKF_OUT_THETABIAS] = ekf->X_data[4];
    }
}