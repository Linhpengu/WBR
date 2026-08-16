#ifndef __SYSID_H__
#define __SYSID_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <math.h>
#define M_PI 3.14159265358979323846f

// --- Logarithmic Chirp Structure ---
typedef struct {
    float f_start;
    float f_end;
    float T_duration;
    float amplitude;
    float dt;
    
    float current_time;
    float current_phase;
    float current_freq;
    float freq_multiplier; // Pre-computed exponential step
    uint8_t active;
} LogChirp_t;

// --- PRBS (Pseudo-Random Binary Sequence) Structure ---
typedef struct {
    float amplitude;
    float T_duration;
    float dt;
    
    float hold_time;           // How long to hold each bit (controls bandwidth)
    float time_since_switch;   // Timer for holding bits
    float current_time;
    
    uint32_t lfsr;             // 31-bit Shift Register state
    float current_output;      // Current +/- amplitude
    uint8_t active;
} PRBS_t;


void  Chirp_Init(LogChirp_t* chirp, float f0, float f1, float duration, float amp, float dt) ;
float Chirp_Update(LogChirp_t* chirp);
void PRBS_Init(PRBS_t* prbs, float amplitude, float hold_time, float duration, float dt);
float PRBS_Update(PRBS_t* prbs);
float SquareWave_Update(float amplitude, float frequency, float current_time, float duration);
	
#ifdef __cplusplus
}
#endif

#endif 