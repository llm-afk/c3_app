#pragma once

#include "axis_encoder_table.h"

enum { PAIR_BINS = 256, PAIR_MAX_TURNS = 8, PAIR_SOLVE_TICKS = 16 };

void axis_pair_sample(unsigned turn, unsigned bin, uint16_t raw, uint16_t sec, uint16_t ref);
bool axis_pair_step(unsigned tick, unsigned turns, int sign, uint16_t start, bool backward);
bool axis_pair_result(int16_t q6[4]);
float axis_pair_residual(unsigned bin, const int16_t q6[4]);
