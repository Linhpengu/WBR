#ifndef __KINEMATICS_H
#define __KINEMATICS_H

#include <math.h>
#include <stdbool.h>
#include "params.h"

// Define Pi if the compiler doesn't provide it automatically
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#define TO_RAD 0.01745329251f
#endif

// Simple 2D Point structure
typedef struct {
    float x;
    float y;
} Point2D_t;

// Forward Kinematics results
typedef struct {
    float theta_2;
    float theta_3;
    Point2D_t b_x4;
    Point2D_t b_x2;
    Point2D_t b_xe2;
    Point2D_t b_x1;
    Point2D_t b_xe1;
    Point2D_t b_xe23;
    Point2D_t b_x3;
    Point2D_t b_xe3;
    bool solver_success;
} LegKinematicsResult_t;

typedef struct {
	 float rod_length;
	 float cog_pitch; // pitch
	 float cog_roll;   // roll
	 float left_leg_length;
	 float right_leg_length;
} GlobalCOG_t;


bool solve_passive_joints(float theta_4, float L2, float L3, float L4, float L23, float *theta_2, float *theta_3);
void leg_kinematics(float theta_4, float theta_base, const RobotParams_t* p, LegKinematicsResult_t* res);
void solve_global_cog(LegKinematicsResult_t* left_leg_res, LegKinematicsResult_t* right_leg_res,const RobotParams_t* p, GlobalCOG_t* cog);

#endif