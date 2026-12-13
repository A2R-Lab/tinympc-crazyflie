#pragma once
// Project limits for the airborne bowl phase. Takeoff has its own PID limits.
// Angles are separate absolute Euler components in degrees.
#define BOWL_TILT_DEG 35
#define BOWL_RADIUS_CM 29
#define BOWL_TILT_RAD (BOWL_TILT_DEG * 0.01745329251994329577f)
#define BOWL_RADIUS_M (BOWL_RADIUS_CM * 0.01f)
