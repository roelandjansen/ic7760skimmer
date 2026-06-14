// detect.c  --  Active-tone detection off the wide FFT.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "detect.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

//
// Per-bin noise-floor tracker rates. The floor follows the bin's magnitude
// slowly upward and a little faster downward, so a steady carrier sitting in a
// bin is not learned as noise (slow up) while a fading signal lets the floor
// recover (faster down).
//

#define FLOOR_UP    0.002f
#define FLOOR_DOWN  0.02f

int detect_init(detector *d, uint32_t nbins, double center_hz, double work_rate)
{
	memset(d, 0, sizeof(*d));
	d->bins = calloc(nbins, sizeof(*d->bins));
	if (!d->bins)
		return -1;
	d->nbins     = nbins;
	d->center_hz = center_hz;
	d->work_rate = work_rate;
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
// Absolute frequency of an FFT bin. Natural FFT order: 0..N/2-1 are positive
// offsets, N/2..N-1 are negative (wrap). Map to a signed offset around centre.
//

static double bin_to_hz(const detector *d, uint32_t bin)
{
	int32_t k = (int32_t)bin;
	if (bin >= d->nbins / 2)
		k -= (int32_t)d->nbins;        // negative-frequency half
	return d->center_hz + (double)k * d->work_rate / (double)d->nbins;
}

uint32_t detect_frame(detector *d, const float *mag_db,
                      det_event *ev, uint32_t max_ev)
{
	uint32_t nev = 0;

	for (uint32_t i = 0; i < d->nbins; i++) {
		det_bin *b = &d->bins[i];
		float m = mag_db[i];

		// Update the adaptive floor.
		if (m > b->floor_db)
			b->floor_db += (m - b->floor_db) * FLOOR_UP;
		else
			b->floor_db += (m - b->floor_db) * FLOOR_DOWN;

		bool over = (m - b->floor_db) >= (float)DET_SNR_DB;

		if (over) {
			b->above++;
			b->below = 0;
		} else {
			b->below++;
			b->above = 0;
		}

		// Spawn: enough consecutive frames above floor, not yet active.
		if (!b->active && b->above >= DET_SPAWN_FRAMES) {
			b->active = true;
			if (nev < max_ev) {
				ev[nev].freq_hz = bin_to_hz(d, i);
				ev[nev].bin     = i;
				ev[nev].spawned = true;
				nev++;
			}
		}
		// Retire: enough consecutive frames below floor, currently active.
		else if (b->active && b->below >= DET_RETIRE_FRAMES) {
			b->active = false;
			if (nev < max_ev) {
				ev[nev].freq_hz = bin_to_hz(d, i);
				ev[nev].bin     = i;
				ev[nev].spawned = false;
				nev++;
			}
		}
	}

	return nev;
}
