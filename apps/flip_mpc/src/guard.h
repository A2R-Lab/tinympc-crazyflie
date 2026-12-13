#pragma once
#include <stdint.h>
// Four independent age fields. 0xffff means no reply. A *fresh* zero is
// a measured stop and never eligible for model-based substitution.
enum R30Status { DIRECT30=0, ESTIMATED30=1, BACKUP30=2, BAD_BACKUP30=3 };
enum R30Reason { OK30, CLOCK30, INPUT30, ROTOR30, GAP30, STATE30, MODEL30 };
void init30(int mode,float center,const float gain[4],const float speeds[4]);
int tick30(int k,uint32_t us,const uint16_t age[4],const float prev[4],
           const float queued[4],const float rpm[4],const float gyro[3],
           const float velocity[2],const float error[12],const float path[][10],
           const float backup[4],float out[49]);
unsigned diagnostics30(int index);
