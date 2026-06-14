// detect.c  --  Signal-peak detection off the wide FFT.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "detect.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

//
// Per-bin noise-floor tracker rates. The floor estimates NOISE, not signal.
// It is updated only from magnitudes that look like noise (within the SNR of
// the current floor); when a bin is clearly in signal the floor is frozen, so
// repeated transmissions never drag it up and detection behaves identically on
// every transmission.
//

#define FLOOR_UP    0.0001f
#define FLOOR_DOWN  0.05f

//
// Frames to let the per-bin floors settle before peaks are reported.
//

#define DET_WARMUP_FRAMES  20

int detect_init(detector *d, uint32_t nbins, double center_hz, double work_rate)
{
	memset(d, 0, sizeof(*d));
	d->bins = calloc(nbins, sizeof(*d->bins));
	if (!d->bins)
		return -1;
	d->nbins     = nbins;
	d->center_hz = center_hz;
	d->work_rate = work_rate;
	d->seeded    = false;
	d->warmup    = DET_WARMUP_FRAMES;
	for (uint32_t i = 0; i < nbins; i++)
		d->bins[i].floor_db = -120.0f;
	return 0;
}

void detect_free(detector *d)
{
	free(d->bins);
	d->bins = NULL;
}

//
// Absolute frequency of an FFT bin. Natural FFT order: 0..N/2-1 positive
// offsets, N/2..N-1 negative (wrap).
//

static double bin_to_hz(const detector *d, uint32_t bin)
{
	int32_t k = (int32_t)bin;
	if (bin >= d->nbins / 2)
		k -= (int32_t)d->nbins;
	return d->center_hz + (double)k * d->work_rate / (double)d->nbins;
}

uint32_t detect_frame(detector *d, const float *mag_db,
                      det_peak *peaks, uint32_t max_peaks)
{
	// First frame: seed every bin's floor to the cross-bin median magnitude
	// (the noise level regardless of which bins carry signal), so a bin that is
	// mid-signal at start does not poison its own floor.
	if (!d->seeded) {
		float *tmp = malloc(d->nbins * sizeof(*tmp));
		if (tmp) {
			memcpy(tmp, mag_db, d->nbins * sizeof(*tmp));
			for (uint32_t a = 1; a < d->nbins; a++) {
				float key = tmp[a];
				int b = (int)a - 1;
				while (b >= 0 && tmp[b] > key) { tmp[b + 1] = tmp[b]; b--; }
				tmp[b + 1] = key;
			}
			float med = tmp[d->nbins / 2];
			for (uint32_t i = 0; i < d->nbins; i++)
				d->bins[i].floor_db = med;
			free(tmp);
		} else {
			for (uint32_t i = 0; i < d->nbins; i++)
				d->bins[i].floor_db = mag_db[i];
		}
		d->seeded = true;
		return 0;
	}

	bool armed = (d->warmup == 0);
	if (d->warmup > 0)
		d->warmup--;

	// Pass 1: update per-bin floor (signal-immune), smoothed level, accumulator.
	for (uint32_t i = 0; i < d->nbins; i++) {
		det_bin *b = &d->bins[i];
		float m = mag_db[i];

		float over_db = m - b->floor_db;
		if (over_db < (float)DET_SNR_DB) {
			if (m > b->floor_db)
				b->floor_db += (m - b->floor_db) * FLOOR_UP;
			else
				b->floor_db += (m - b->floor_db) * FLOOR_DOWN;
		}
		// else: in signal -> floor frozen.

		float excess = m - b->floor_db;
		if (excess < 0.0f)
			excess = 0.0f;
		if (excess > b->level)
			b->level = excess;                         // fast attack
		else
			b->level += (excess - b->level) * 0.02f;   // slow decay

		bool is_over = over_db >= (float)DET_SNR_DB;
		if (is_over)
			b->activity += DET_CHARGE;
		else
			b->activity -= DET_DISCHARGE;
		if (b->activity < 0.0f)
			b->activity = 0.0f;
		if (b->activity > DET_ACT_MAX)
			b->activity = DET_ACT_MAX;
	}

	if (!armed)
		return 0;

	// Pass 2: report peaks. Walk contiguous runs where the accumulator is at or
	// above the peak level (i.e. genuinely keyed signal, not transient noise),
	// and report each run once at its highest-level bin. Wrap-aware: a run that
	// touches both ends of the array (a DC-centred signal) is merged.
	uint32_t n = 0;

	// Find runs over the whole array; collect peak bins. To handle wrap, after
	// the linear scan, if both bin 0 and bin nbins-1 are "in a run", the two
	// end runs belong to the same signal -- merge by dropping the later peak if
	// it is within the guard of the earlier across the wrap.
	uint32_t i = 0;
	bool started_at_zero = false;
	uint32_t first_peak_bin = 0;
	bool have_first = false;

	while (i < d->nbins && n < max_peaks) {
		if (d->bins[i].activity < DET_PEAK_LEVEL) { i++; continue; }

		uint32_t peak = i;
		uint32_t run_start = i;
		while (i < d->nbins && d->bins[i].activity >= DET_PEAK_LEVEL) {
			if (d->bins[i].level > d->bins[peak].level)
				peak = i;
			i++;
		}
		uint32_t run_end = i;   // exclusive

		// Track wrap: a run touching bin 0 and a run touching the last bin are
		// the same signal.
		if (run_start == 0)
			started_at_zero = true;
		bool touches_end = (run_end == d->nbins);

		// If this end-run wraps into the zero-run, skip reporting a duplicate.
		if (touches_end && started_at_zero && have_first) {
			uint32_t gap = d->nbins - peak + first_peak_bin;
			if (gap <= DET_PEAK_GUARD)
				continue;   // same signal as the first peak
		}

		peaks[n].freq_hz = bin_to_hz(d, peak);
		peaks[n].bin     = peak;
		peaks[n].level   = d->bins[peak].level;
		if (!have_first) { first_peak_bin = peak; have_first = true; }
		n++;
	}

	return n;
}
