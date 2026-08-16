#ifndef __CONTROLLERS_H
#define __CONTROLLERS_H

#include <math.h>
#define CLAMP(x, low, high) fmaxf((low), fminf((high), (x)))
// --- Roll Controller Structure ---
typedef struct {
    float L_track;
    float Kp;
    float Ki;
    float Kd;
    float thigh_alpha;
    float control_dt;
    
    float filtered_roll_dot;
    float roll_error_integral;
		float roll_command;
} LegRollController_t;

typedef struct{
	float l_gain[4];
	float m_gain[5];
	float h_gain[4];
}LQRController_t;


// --- PID Controller Structure ---

typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float prev_error;
    float output_limit;
} PID_Controller_t;

// --- LQR Controller Structure ---
typedef struct {
    float K[4];
    float pitch_offset;
} LqrGains_t;


// --- Control Functions ---
float Update_Pitch_PID(PID_Controller_t* pid, float target, float actual, float dt);
void LegRollController_Update(LegRollController_t* ctrl, float imu_roll, float roll_dot_est, float cog_roll);
void Update_LQR_Gains(float current_thigh_angle, LqrGains_t* out_gains);
#endif