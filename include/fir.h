// fir.h  --  Decimating low-pass FIR (polyphase).
//
// Replaces the Part 1 box-average decimator. A windowed-sinc low-pass applied
// as a decimating FIR: only the output samples that survive decimation are
// computed. Anti-aliases the slice properly so strong adjacent signals do not
// leak into a tone's Goertzel bin.
//
// Pure DSP -- knows nothing of tones or Morse.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef FIR_H
#define FIR_H

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

//
// Decimating FIR state. Complex input, complex output.
//

typedef struct {
	float   *taps;            // FIR coefficients (real, symmetric LPF)
	uint32_t ntaps;

	float complex *hist;      // delay line
	uint32_t hpos;            // write index into hist (circular)

	uint32_t decim;           // decimation factor
	uint32_t phase;           // input counter toward next output
} fir_decimator;

//
// Initialise with a given decimation factor and tap count. The cutoff is set
// to the output Nyquist (0.5 / decim of input rate) with a small transition
// margin. Returns 0 on success, non-zero on allocation failure.
//

int fir_init(fir_decimator *f, uint32_t decim, uint32_t ntaps);

//
// Release internal buffers.
//

void fir_free(fir_decimator *f);

//
// Push one input sample. Returns true and writes *out when a decimated output
// sample is ready (every `decim` inputs).
//

bool fir_push(fir_decimator *f, float complex in, float complex *out);

#endif // FIR_H
