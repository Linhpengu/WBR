#include "kinematics.h"
#include "helpers.h"

bool solve_passive_joints(float theta_4, float L2, float L3, float L4, float L23, float *theta_2, float *theta_3) 
{
    // 1. Calculate the starting point of the passive chain (End of Link L2)
    float Bx = L2 * cosf(theta_4);
    float By = L2 * sinf(theta_4);
    
    // 2. Vector from Point B to the Target Point D at (L4, 0)
    float Vx = L4 - Bx;
    float Vy = 0.0f - By;
    
    // 3. Distance required to bridge the gap
    // hypotf is the single-precision hardware optimized version
    float dist = hypotf(Vx, Vy); 
    
    // 4. Check physical limits
    if ((dist > (L23 + L3)) || (dist < fabsf(L23 - L3))) {
        // Safety fallback to prevent downstream NaNs in your controller
        *theta_2 = 0.0f;
        *theta_3 = 0.0f;
        return false; // Early exit, flag to the control loop that limits were breached!
    }
    
    // 5. Law of Cosines to find interior angles
    float cos_alpha = ((L23 * L23) + (dist * dist) - (L3 * L3)) / (2.0f * L23 * dist);
    float cos_beta  = ((L23 * L23) + (L3 * L3) - (dist * dist)) / (2.0f * L23 * L3);
    
    // Clamp to [-1.0, 1.0] to prevent NaN errors from floating point precision limits
    cos_alpha = clamp(cos_alpha, -1.0f, 1.0f);
    cos_beta  = clamp(cos_beta, -1.0f, 1.0f);
    
    float alpha = acosf(cos_alpha);
    float beta  = acosf(cos_beta);
    
    // 6. Calculate the absolute angle of the vector bridging the gap
    float gamma = atan2f(Vy, Vx);
    
    // 7. Calculate absolute angle of Link L23
    float theta_L23_abs = gamma - alpha;
    
    // 8. Convert back to your relative joint angle definitions
    float raw_theta_2 = theta_L23_abs - theta_4;
    
    // Normalize theta_2 to be strictly between -PI and PI
    *theta_2 = atan2f(sinf(raw_theta_2), cosf(raw_theta_2));
    
    // theta_3 is the relative angle between L23 and L3.
    *theta_3 = M_PI - beta;

    return true; // Kinematics solved successfully
}

void leg_kinematics(float theta_4, float theta_base, const RobotParams_t* p, LegKinematicsResult_t* res){
// 1. Solve passive joints using the previously translated C function
    // Assuming solve_passive_joints_base now returns a bool as discussed previously
    bool kinematics_safe = solve_passive_joints(theta_4, p->L2, p->L3, p->L4, p->L23, &res->theta_2, &res->theta_3);
    
    if (!kinematics_safe) {
        res->solver_success = false;
        return; // Exit early to save CPU cycles if limits were breached
    }

    // --- PRE-COMPUTE REPEATING ANGLES ---
    // This optimization drastically reduces FPU load on the STM32
    float t_base_alpha      = theta_base + p->alpha;
    float t_base_t4_gamma   = theta_base + theta_4 + p->gamma;
    float t_base_t4_t2_g    = t_base_t4_gamma + res->theta_2;
    float t_base_t4_t2_t3_g = t_base_t4_t2_g + res->theta_3;

    // --- PRE-COMPUTE TRIGONOMETRY ---
    float cos_b_alpha = cosf(t_base_alpha);
    float sin_b_alpha = sinf(t_base_alpha);
    
    float cos_t4_g = cosf(t_base_t4_gamma);
    float sin_t4_g = sinf(t_base_t4_gamma);
    
    float cos_t2_g = cosf(t_base_t4_t2_g);
    float sin_t2_g = sinf(t_base_t4_t2_g);
    
    float cos_t3_g = cosf(t_base_t4_t2_t3_g);
    float sin_t3_g = sinf(t_base_t4_t2_t3_g);

    // --- APPLY KINEMATICS ---
    // Base COG
    res->b_x4.x = p->L5 * cos_b_alpha;
    res->b_x4.y = p->L5 * sin_b_alpha;
    
    // Link 2 (Thigh): Origin -> Knee
    res->b_x2.x  = p->Lcog_2 * cos_t4_g;
    res->b_x2.y  = p->Lcog_2 * sin_t4_g; 
    
    res->b_xe2.x = p->L2 * cos_t4_g;
    res->b_xe2.y = p->L2 * sin_t4_g; 
     
    // Link 1
    res->b_x1.x  = res->b_xe2.x - (p->L1 - p->Lcog_1) * cos_t2_g;
    res->b_x1.y  = res->b_xe2.y - (p->L1 - p->Lcog_1) * sin_t2_g;
    
    res->b_xe1.x = res->b_xe2.x - p->L1 * cos_t2_g;
    res->b_xe1.y = res->b_xe2.y - p->L1 * sin_t2_g;
    
    // Link 23 connection
    res->b_xe23.x = res->b_xe2.x + p->L23 * cos_t2_g;
    res->b_xe23.y = res->b_xe2.y + p->L23 * sin_t2_g;
    
    // Link 3
    res->b_x3.x  = res->b_xe23.x + p->Lcog_3 * cos_t3_g;
    res->b_x3.y  = res->b_xe23.y + p->Lcog_3 * sin_t3_g;
    
    res->b_xe3.x = res->b_xe23.x + p->L3 * cos_t3_g;
    res->b_xe3.y = res->b_xe23.y + p->L3 * sin_t3_g;
    
    // --- VERIFY LOOP CLOSURE ---
    // Distance from Origin [0;0] using hardware hypotf
    float calculated_distance = hypotf(res->b_xe3.x, res->b_xe3.y);
    float gap_error = fabsf(calculated_distance - p->L4);

    if (gap_error > 1e-4f) {
        // Loop did not close (mechanically impossible or guess was too far)
        res->solver_success = false;
    } else {
        res->solver_success = true;
    }
}

void solve_global_cog(LegKinematicsResult_t* left_leg_res, LegKinematicsResult_t* right_leg_res,const RobotParams_t* p, GlobalCOG_t* cog){
	// 1. Extract masses from the parameter struct
    // Based on your previous config: [0]=Base, [1]=m3, [3]=m2, [5]=m1, [7]=Wheel
    float m_b     = p->mass_values[0]; 
    float m3      = p->mass_values[1];
    float m2      = p->mass_values[3]; 
    float m1      = p->mass_values[5]; 
    float m_wheel = p->mass_values[7]; 
    
    // Calculate total mass
    float total_mass = m_b + 2.0f * (m1 + m2 + m3 + m_wheel);
    
    // FPU Optimization: Multiplication is faster than division on STM32
    float inv_total_mass = 1.0f / total_mass; 

    // 2. Mass Moments (Left Leg)
    float mm_x_L = m_wheel * left_leg_res->b_xe1.x + 
                   m1      * left_leg_res->b_x1.x  + 
                   m2      * left_leg_res->b_x2.x  + 
                   m3      * left_leg_res->b_x3.x;
                   
    float mm_z_L = m_wheel * left_leg_res->b_xe1.y + 
                   m1      * left_leg_res->b_x1.y  + 
                   m2      * left_leg_res->b_x2.y  + 
                   m3      * left_leg_res->b_x3.y;

    // 3. Mass Moments (Right Leg)
    float mm_x_R = m_wheel * right_leg_res->b_xe1.x + 
                   m1      * right_leg_res->b_x1.x  + 
                   m2      * right_leg_res->b_x2.x  + 
                   m3      * right_leg_res->b_x3.x;
                   
    float mm_z_R = m_wheel * right_leg_res->b_xe1.y+ 
                   m1      * right_leg_res->b_x1.y + 
                   m2      * right_leg_res->b_x2.y + 
                   m3      * right_leg_res->b_x3.y;

    // 4. Global CoG 
    // (Assuming the base CoG `b_x4` is shared, we just pull it from the left leg's struct)
    float global_cog_x = (m_b * left_leg_res->b_x4.x + mm_x_L + mm_x_R) * inv_total_mass;
    float global_cog_z = (m_b * left_leg_res->b_x4.y + mm_z_L + mm_z_R) * inv_total_mass;

    // 5. True Center of the Wheel Axle 
    // Multiply by 0.5f instead of dividing by 2.0f
    float center_axle_x = (left_leg_res->b_xe1.x + right_leg_res->b_xe1.x) * 0.5f;
    float center_axle_z = (left_leg_res->b_xe1.y + right_leg_res->b_xe1.y) * 0.5f;

    // 6. Final Global Deltas
    float delta_x = global_cog_x - center_axle_x;
    float delta_z = global_cog_z - center_axle_z;
    
    // 7. Calculate Outputs and store directly into the output struct
    // Single-precision hardware FPU hypot function
    cog->rod_length = hypotf(delta_x, delta_z);

    cog->left_leg_length  = hypotf(left_leg_res->b_xe1.x, left_leg_res->b_xe1.y);
    cog->right_leg_length = hypotf(right_leg_res->b_xe1.x, right_leg_res->b_xe1.y);

    // Ensure p->L_track is added to your RobotParams_t struct!
    cog->cog_roll   = -asinf((cog->left_leg_length - cog->right_leg_length) / ( 2*p->L_track)); 
    cog->cog_pitch  = -atan2f(delta_x, delta_z);
}

//------- END OF THE FILE -------//