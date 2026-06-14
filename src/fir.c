// fir.c  --  Decimating low-pass FIR.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "fir.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

//
// Build a windowed-sinc low-pass. Cutoff fc is in cycles/sample (0..0.5).
// A Hamming window tames sidelobes so strong adjacent signals do not leak.
//

static void design_lpf(float *taps, uint32_t n, double fc)
{
	double sum = 0.0;
	double mid = (n - 1) / 2.0;
	for (uint32_t i = 0; i < n; i++) {
		double x = (double)i - mid;
		double sinc = (x == 0.0) ? 2.0 * fc
		                         : sin(2.0 * M_PI * fc * x) / (M_PI * x);
		double w = 0.54 - 0.46 * cos(2.0 * M_PI * i / (n - 1)); // Hamming
		double t = sinc * w;
		taps[i] = (float)t;
		sum += t;
	}
	// Normalise to unity DC gain.
	if (sum != 0.0)
		for (uint32_t i = 0; i < n; i++)
			taps[i] /= (float)sum;
}

int fir_init(fir_decimator *f, uint32_t decim, uint32_t ntaps)
{
	if (decim < 1)
		decim = 1;
	if (ntaps < 8)
		ntaps = 8;

	memset(f, 0, sizeof(*f));
	f->taps = malloc(ntaps * sizeof(*f->taps));
	f->hist = calloc(ntaps, sizeof(*f->hist));
	if (!f->taps || !f->hist) {
		free(f->taps);
		free(f->hist);
		return -1;
	}
	f->ntaps = ntaps;
	f->decim = decim;
	f->phase = 0;
	f->hpos  = 0;

	// Cutoff just below the output Nyquist (0.5/decim) with a small margin so
	// the transition band sits inside the discarded spectrum.
	double fc = 0.45 / (double)decim;
	design_lpf(f->taps, ntaps, fc);
	return 0;
}

void fir_free(fir_decimator *f)
{
	free(f->taps);
	free(f->hist);
	f->taps = NULL;
	f->hist = NULL;
}

//
// Push one input sample into the delay line. Only when a decimated output is
// due (every `decim` inputs) do we compute the dot product -- the polyphase
// efficiency is simply skipping the convolution on discarded phases.
//

bool fir_push(fir_decimator *f, float complex in, float complex *out)
{
	f->hist[f->hpos] = in;
	f->hpos = (f->hpos + 1) % f->ntaps;

	if (++f->phase < f->decim)
		return false;
	f->phase = 0;

	// Convolve: newest sample is at hpos-1, walking backwards through history
	// against taps[0..ntaps-1].
	float complex acc = 0.0f + 0.0f * I;
	uint32_t idx = f->hpos;            // oldest sample position
	for (uint32_t k = 0; k < f->ntaps; k++) {
		acc += f->hist[idx] * f->taps[f->ntaps - 1 - k];
		idx = (idx + 1) % f->ntaps;
	}
	*out = acc;
	return true;
}
