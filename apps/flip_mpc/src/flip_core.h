#pragma once
#include "rotor26.h"
#define FLIP_H 12
#define FLIP_NX 16
#define FLIP_NU 4
#define FLIP_RHO 2.f
#define FLIP_STAGES FLIP_H
#ifndef FLIP_ITERATIONS
#define FLIP_ITERATIONS 5
#endif
void flipCoreReset(const float initial_u[4]);
void flipCoreShift(void);
int flipCoreSolve(int phase,const float error[16],float out[4]);
void refresh26(const Id26 *s);
float hover26(void);
float delta26(int i);
