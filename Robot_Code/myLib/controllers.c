#include "controllers.h"
#include <stddef.h> // Required for NULL
// --- Roll Controller Logic ---
void LegRollController_Update(LegRollController_t* ctrl, float imu_roll, float roll_dot_est, 
                              float cog_roll) {
																
    const float RAD_PER_METER = 4.8869f;
    const float ALPHA_GYRO = 0.2f;

    float ground_slope     = imu_roll - cog_roll;
																
    if (fabs(ground_slope) < 0.0087f) {
        ground_slope = 0.0f;
        roll_dot_est = 0.0f; // Ignore gyro noise when basically level
    }
		
    float delta_z_required = ctrl->L_track * tanf(ground_slope);
    float feedforward_comp = delta_z_required * RAD_PER_METER;
		
    ctrl->filtered_roll_dot = (ALPHA_GYRO * roll_dot_est) + 
                              ((1.0f - ALPHA_GYRO) * ctrl->filtered_roll_dot);

    ctrl->roll_error_integral += imu_roll * ctrl->control_dt;
    ctrl->roll_error_integral  = CLAMP(ctrl->roll_error_integral, -0.2f, 0.2f);

    float pid_comp = (ctrl->Kp * imu_roll) + 
                     (ctrl->Ki * ctrl->roll_error_integral) + 
                     (ctrl->Kd * roll_dot_est);

    float raw_roll_comp 	= feedforward_comp + pid_comp;
    float total_roll_comp = CLAMP(raw_roll_comp, -0.384f, 0.384f);
		
		ctrl -> roll_command = total_roll_comp;
}
															
float Update_Pitch_PID(PID_Controller_t* pid, float target, float actual, float dt) {
    float error = target - actual;
    
    // Proportional
    float p_term = pid->Kp * error;
    
    // Integral (with anti-windup)
    pid->integral += error * dt;
    pid->integral = CLAMP(pid->integral, -pid->output_limit/pid->Ki, pid->output_limit/pid->Ki);
    float i_term = pid->Ki * pid->integral;
    
    // Derivative (on measurement to avoid kick)
    // Note: 'actual' is raw_pitch
    float derivative = (actual - pid->prev_error) / dt;
    float d_term = -pid->Kd * derivative; 
    
    pid->prev_error = actual;
    
    float output = p_term + i_term + d_term;
    return CLAMP(output, -pid->output_limit, pid->output_limit);
}

// Internal struct to hold the hardcoded calibration points
typedef struct {
    float thigh_angle;
    float pitch_offset;
    float K[4];
} LqrConfig_t;

// Hardcoded configurations (Stored in Flash memory)
static const LqrConfig_t config_high = {
    .thigh_angle = -1.5097f,
    .pitch_offset = 0.16807f,
    .K = {-0.1880f, -0.7307f, -4.2679f, -0.9186f}
};   
              
//  K = {  -0.1978f, -0.8036f, -3.3975f, -0.6281f}              
static const LqrConfig_t config_mid = {
    .thigh_angle = -1.1680f,
    .pitch_offset = 0.1953216678f,
    .K = {  -0.2236f, -1.0571f,  -4.0493f, -0.7474f}
};                 
              
static const LqrConfig_t config_low = {
    .thigh_angle = -0.8189f,
    .pitch_offset = 0.28f,
    .K = {-0.1936f,  -0.7675f, -3.5452f,  -0.6432f}
};

// The main interpolation function
// Main interpolation function for LQR control loop
void Update_LQR_Gains(const float current_thigh_angle, LqrGains_t* const out_gains) 
{
    // 1. Safety check for null pointer
    if (out_gains == NULL) {
        return; 
    }

    // 2. Clamp to Highest Height (Most negative angle)
    if (current_thigh_angle <= config_high.thigh_angle) {
        out_gains->pitch_offset = config_high.pitch_offset;
        
        // Loop unrolled for faster FPU execution
        out_gains->K[0] = config_high.K[0];
        out_gains->K[1] = config_high.K[1];
        out_gains->K[2] = config_high.K[2];
        out_gains->K[3] = config_high.K[3];
    } 
    // 3. Clamp to Lowest Height (Least negative angle)
    else if (current_thigh_angle >= config_low.thigh_angle) {
        out_gains->pitch_offset = config_low.pitch_offset;
        
        out_gains->K[0] = config_low.K[0];
        out_gains->K[1] = config_low.K[1];
        out_gains->K[2] = config_low.K[2];
        out_gains->K[3] = config_low.K[3];
    } 
    // 4. Interpolate between High and Middle
    else if (current_thigh_angle < config_mid.thigh_angle) {
        // Pre-calculate the denominator to prevent division by zero if configs are accidentally set equal
        float range = config_mid.thigh_angle - config_high.thigh_angle;
        if (range == 0.0f) range = 0.0001f; 
        
        float t = (current_thigh_angle - config_high.thigh_angle) / range;
                  
        out_gains->pitch_offset = config_high.pitch_offset + t * (config_mid.pitch_offset - config_high.pitch_offset);
        
        out_gains->K[0] = config_high.K[0] + t * (config_mid.K[0] - config_high.K[0]);
        out_gains->K[1] = config_high.K[1] + t * (config_mid.K[1] - config_high.K[1]);
        out_gains->K[2] = config_high.K[2] + t * (config_mid.K[2] - config_high.K[2]);
        out_gains->K[3] = config_high.K[3] + t * (config_mid.K[3] - config_high.K[3]);
    } 
    // 5. Interpolate between Middle and Low
    else {
        float range = config_low.thigh_angle - config_mid.thigh_angle;
        if (range == 0.0f) range = 0.0001f;
        
        float t = (current_thigh_angle - config_mid.thigh_angle) / range;
                  
        out_gains->pitch_offset = config_mid.pitch_offset + t * (config_low.pitch_offset - config_mid.pitch_offset);
        
        out_gains->K[0] = config_mid.K[0] + t * (config_low.K[0] - config_mid.K[0]);
        out_gains->K[1] = config_mid.K[1] + t * (config_low.K[1] - config_mid.K[1]);
        out_gains->K[2] = config_mid.K[2] + t * (config_low.K[2] - config_mid.K[2]);
        out_gains->K[3] = config_mid.K[3] + t * (config_low.K[3] - config_mid.K[3]);
    }
}

