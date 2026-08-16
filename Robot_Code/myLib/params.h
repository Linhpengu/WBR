#ifndef PARAMS_H
#define PARAMS_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Structure containing all physical and kinematic parameters 
 * for the robot leg/base.
 */
typedef struct {
    // Kinematic Link Lengths (meters)
    float L1;
    float L2;
    float L3;
    float L4;
    float L5;
    float L23;

    // Center of Gravity offsets (meters)
    float Lcog_1;
    float Lcog_2;
    float Lcog_3;

    // Angles and Radii (radians / meters)
    float r;
    float alpha;
    float gamma;
    float theta2_offset;
	
    // Link Masses (kg)
    // [0]=Base, [1,2]=?, [3,4]=?, [5,6]=?, [7,8]=?
    float mass_values[9];
		
		// dynamics params
		float L_track;

} RobotParams_t;

/**
 * @brief Default parameter values extracted from configuration.
 * Use this macro to safely initialize the struct in your application.
 */

// Compute again: L5, theata2 offset, mass values, alpha, Lcog_1, Lcog_2, Lcog_3
#define ROBOT_PARAMS_DEFAULT { \
	.L1            = 0.140f, \
	.L2            = 0.150f, \
	.L3            = 0.140f, \
	.L4            = 0.080f, \
	.L5            = 0.0266f, \
	.L23           = 0.040f, \
	.Lcog_1        = 0.0805f,\
	.Lcog_2        = 0.068f, \
	.Lcog_3        = 0.1400f, \
	.r             = 0.0560f, \
	.alpha         = -3.5767, \
	.gamma         = 0.5642f, \
	.theta2_offset = -1.168f, \
	.mass_values   = { 2.46f, 0.073f, 0.073f, \
										 0.1f, 0.1f, 0.403f, \
										 0.403f, 0.184f, 0.184f }, \
	.L_track = 0.3840f,\
}

#ifdef __cplusplus
}
#endif

#endif // PARAMS_H