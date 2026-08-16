#include "sysid.h"

// --- Initialize the Chirp ---
void Chirp_Init(LogChirp_t* chirp, float f0, float f1, float duration, float amp, float dt) {
    chirp->f_start = f0;
    chirp->f_end = f1;
    chirp->T_duration = duration;
    chirp->amplitude = amp;
    chirp->dt = dt;
    
    chirp->current_time = 0.0f;
    chirp->current_phase = 0.0f;
    chirp->current_freq = f0;
    
    // The mathematical magic: (f1/f0)^(dt/T). 
    // We only calculate this heavy powf() once during initialization.
    chirp->freq_multiplier = powf(f1 / f0, dt / duration); 
    chirp->active = 1;
}

// --- Update the Chirp (Call this every 3ms) ---
float Chirp_Update(LogChirp_t* chirp) {
    if (!chirp->active) return 0.0f;

    // 1. Calculate output
    float output = chirp->amplitude * sinf(chirp->current_phase);

    // 2. Update phase (Integral of frequency: d_phase = 2*PI*f*dt)
    chirp->current_phase += 2.0f * M_PI * chirp->current_freq * chirp->dt;

    // Keep phase within [0, 2*PI] to prevent float precision loss over long runs
    if (chirp->current_phase > 2.0f * M_PI) {
        chirp->current_phase -= 2.0f * M_PI;
    }

    // 3. Update frequency exponentially
    chirp->current_freq *= chirp->freq_multiplier;

    // 4. Update time and check end condition
    chirp->current_time += chirp->dt;
    if (chirp->current_time > chirp->T_duration) {
        chirp->active = 0; // Turn off automatically when time is up
        output = 0.0f;
    }

    return output;
}

// --- Square Wave for Validation (Call this every 3ms) ---
float SquareWave_Update(float amplitude, float frequency, float current_time, float duration) {
    if (current_time > duration) return 0.0f;
    
    // Matches your MATLAB: 0.2 * sign(sin(2*pi*0.2*t))
    float val = sinf(2.0f * M_PI * frequency * current_time);
    return (val >= 0.0f) ? amplitude : -amplitude;
}


// --- Initialize the PRBS ---
void PRBS_Init(PRBS_t* prbs, float amplitude, float hold_time, float duration, float dt) {
    prbs->amplitude = amplitude;
    prbs->hold_time = hold_time;
    prbs->T_duration = duration;
    prbs->dt = dt;
    
    prbs->current_time = 0.0f;
    prbs->time_since_switch = hold_time; // Trigger a shift on the very first update
    
    // Seed the LFSR. Any non-zero value works. 
    // 0xACE1 is a traditional starting seed.
    prbs->lfsr = 0xACE1u; 
    
    prbs->current_output = amplitude;
    prbs->active = 1;
}

// --- Update the PRBS (Call this every 3ms, same as Chirp) ---
float PRBS_Update(PRBS_t* prbs) {
    if (!prbs->active) return 0.0f;

    // 1. Check if experiment duration is over
    prbs->current_time += prbs->dt;
    if (prbs->current_time > prbs->T_duration) {
        prbs->active = 0;
        return 0.0f;
    }

    // 2. Check if it is time to generate a new random bit
    prbs->time_since_switch += prbs->dt;
    if (prbs->time_since_switch >= prbs->hold_time) {
        prbs->time_since_switch = 0.0f; 

        // 3. Shift the LFSR (Using a 31-bit Fibonacci LFSR: taps at 31 and 28)
        // Polynomial: x^31 + x^28 + 1. 
        // This guarantees the pattern will not repeat for over 2 billion cycles.
        uint32_t bit = ((prbs->lfsr >> 30) ^ (prbs->lfsr >> 27)) & 1u;
        prbs->lfsr = (prbs->lfsr << 1) | bit;

        // 4. Map the lowest bit (0 or 1) to (-amplitude or +amplitude)
        if (prbs->lfsr & 1u) {
            prbs->current_output = prbs->amplitude;
        } else {
            prbs->current_output = -prbs->amplitude;
        }
    }

    return prbs->current_output;
}

