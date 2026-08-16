#include <math.h>
#include <stdbool.h>


// Fast inline function to replace std::clamp
static inline float clamp(float value, float min, float max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}



