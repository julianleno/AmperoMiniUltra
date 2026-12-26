/*
 * Bloco AMP com NAM A2-Lite para a Ampero Mini: recebe e devolve 64 amostras
 * mono a 44,1 kHz e roda o modelo a 48 kHz, a taxa em que ele foi treinado.
 * A2-Lite NAM amp block for the Ampero Mini: 64 mono samples in and out at
 * 44.1 kHz, with the model run at 48 kHz, the rate it was trained at.
 */
#ifndef AMP_NAM_H
#define AMP_NAM_H

#include <stdint.h>

#define AMP_NAM_BLOCK 64

/* Loads a .namb A2-Lite capture and clears the state. 0 = ok, -1 = rejected. */
int amp_nam_load(const void* namb, uint32_t size);

/* AMP_NAM_BLOCK samples in, AMP_NAM_BLOCK samples out, at 44.1 kHz. */
void amp_nam_process(const float* in, float* out);

/* The engine alone with no rate conversion (n <= 64), for comparison. */
void amp_nam_engine_only(const float* in, float* out, int n);

/* Lowest and highest output FIFO fill seen before a pop, for the test. */
extern int amp_nam_fifo_min, amp_nam_fifo_max;

#endif
