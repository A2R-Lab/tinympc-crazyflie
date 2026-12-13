#pragma once
#include "tinympc/tiny_api.hpp"
#include <stdint.h>
int mr_init();
int mr_prepare_frame(unsigned index,bool first);
void mr_restore();
int mr_refresh(unsigned policy);
int mr_solve();
void mr_input(float out[4]);
unsigned mr_frame_count();
int mr_scenario(unsigned frame);
unsigned mr_riccati_iterations();
uint32_t mr_snapshot_hash();
