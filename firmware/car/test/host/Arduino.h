// Stand-in for the Arduino core when the controllers (g0.h, g2.h) run on a computer
// (test/sim_charts.cpp supplies millis() from its simulated clock).
#pragma once
#include <math.h>
#include <stdint.h>
uint32_t millis();
