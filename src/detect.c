// detect.c  --  Active-tone detection off the wide FFT.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "detect.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

//
// Per-bin noise-floor tracker rates. The floor must estimate NOISE, not the
// signal, even though a keyed CW bin alternates between signal and noise every
// element. So rising toward a louder magnitude (signal present) is made very
// slow, while falling toward a quieter magnitude (key-up gap, into noise) is
// moderate. The strong asymmetry keeps the floor pinned near the noise level
// across keying, so the signal stays many dB above it on every frame.
//

#define FLOOR_UP    0.0001f
#define FLOOR_DOWN  0.05f

//
// Frames to let the per-bin floors settle before detection is armed. Prevents
// the cold-start transient (floor far below signal) from spawning every bin.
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

void detect_clear_bin(detector *d, uint32_t bin)
{
	// Clear the active bin nearest the given bin within the peak guard (the
	// active flag may sit a couple of bins off the tone's recorded bin after
	// peak wander). Resetting level/activity lets the frequency re-detect.
	uint32_t lo = (bin >= DET_PEAK_GUARD) ? bin - DET_PEAK_GUARD : 0;
	uint32_t hi = (bin + DET_PEAK_GUARD < d->nbins) ? bin + DET_PEAK_GUARD
	                                                : d->nbins - 1;
	for (uint32_t j = lo; j <= hi; j++) {
		if (d->bins[j].active) {
			d->bins[j].active   = false;
			d->bins[j].level    = 0.0f;
			d->bins[j].activity = 0.0f;
		}
	}
}

uint32_t detect_frame(detector *d, const float *mag_db,
                      det_event *ev, uint32_t max_ev)
{
	uint32_t nev = 0;

	// First frame: seed every bin's floor to the cross-bin median magnitude,
	// which is the noise level regardless of which bins carry signal. Seeding
	// a signal-bearing bin to its own (signal) magnitude would poison its
	// floor and delay detection for seconds; the median avoids that.
	if (!d->seeded) {
		// Copy magnitudes, partial-select the median via a simple approach.
		float *tmp = malloc(d->nbins * sizeof(*tmp));
		if (tmp) {
			memcpy(tmp, mag_db, d->nbins * sizeof(*tmp));
			// Insertion-ish: for a robust noise estimate we only need a low
			// percentile, so sort a copy (nbins is small: <= a few k).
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

	// Pass 1: update per-bin floor, smoothed level, and activity accumulator.
	for (uint32_t i = 0; i < d->nbins; i++) {
		det_bin *b = &d->bins[i];
		float m = mag_db[i];

		// Update the floor ONLY from magnitudes that look like noise -- i.e.
		// within the detection threshold of the current floor. When the bin is
		// clearly in signal (magnitude well above floor), the floor is frozen.
		// This makes the floor immune to transmissions: no matter how often or
		// how long a frequency is keyed, repeated signal never drags the floor
		// up, so detection behaves identically on every transmission rather
		// than drifting with the operator's rhythm.
		float over_db = m - b->floor_db;
		if (over_db < (float)DET_SNR_DB) {
			// Noise (or key-up gap): track it. Rise slowly, fall moderately.
			if (m > b->floor_db)
				b->floor_db += (m - b->floor_db) * FLOOR_UP;
			else
				b->floor_db += (m - b->floor_db) * FLOOR_DOWN;
		}
		// else: in signal -> floor frozen this frame.

		float excess = m - b->floor_db;
		if (excess < 0.0f)
			excess = 0.0f;
		if (excess > b->level)
			b->level = excess;                         // fast attack
		else
			b->level += (excess - b->level) * 0.02f;   // slow decay

		bool over = (m - b->floor_db) >= (float)DET_SNR_DB;
		if (over)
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

	// Pass 2: segment contiguous runs of "in-signal" bins and represent each
	// run by ONE tone at its peak. A strong clean carrier leaks energy across a
	// wide contiguous band (FFT sidelobes), so per-bin peak-picking would spawn
	// many tones on that leakage plateau. Treating a contiguous over-threshold
	// region as a single signal collapses it to one tone, while two stations
	// separated by a noise valley form two runs and stay distinct.
	//
	// "In-signal" uses the smoothed level with a little hysteresis below the
	// hard SNR so a run is not chopped by momentary keying dips.
	float enter = (float)DET_SNR_DB;
	float stay  = (float)DET_SNR_DB * 0.5f;

	// Clear active flags; pass 2 re-marks the bin holding each run's peak.
	// Reconcile detected signal runs against active bins. b->active is the
	// persistent "a tone exists near here" flag. Sweep A spawns new runs and
	// re-centres existing ones onto their wandering peak; Sweep B retires bins
	// whose neighbourhood has gone quiet.
	uint32_t i = 0;

	// Sweep A: find run peaks and spawn / re-centre.
	while (i < d->nbins) {
		// Skip until a run starts (level >= enter).
		if (d->bins[i].level < enter) { i++; continue; }

		uint32_t start = i;
		uint32_t peak  = i;
		// Extend the run while level stays above the lower 'stay' threshold.
		while (i < d->nbins && d->bins[i].level >= stay) {
			if (d->bins[i].level > d->bins[peak].level)
				peak = i;
			i++;
		}
		uint32_t end = i;   // exclusive

		// Require the run to actually contain signal activity (charged
		// accumulator at the peak), so noise wiggles above 'stay' but never
		// truly keyed do not spawn.
		if (d->bins[peak].activity < DET_SPAWN_LEVEL)
			continue;

		// Is there already an active bin within this run (or its guard)? The
		// search WRAPS around the FFT array boundary: a signal at the tuned
		// frequency sits at DC (bin 0) with skirts straddling bins 0..G and
		// (N-G)..(N-1), which are opposite ends of the array. Without wrap-aware
		// coverage those two halves would be seen as two runs and spawn two
		// tones for one signal. Checking the guard modulo nbins keeps it single.
		int active_bin = -1;
		int gspan = (int)(end - start) + 2 * DET_PEAK_GUARD;
		int gstart = (int)start - DET_PEAK_GUARD;
		for (int off = 0; off < gspan; off++) {
			uint32_t j = (uint32_t)((gstart + off + (int)d->nbins) % d->nbins);
			if (d->bins[j].active) { active_bin = (int)j; break; }
		}

		if (active_bin < 0) {
			// New signal: spawn at the peak.
			d->bins[peak].active = true;
			if (nev < max_ev) {
				ev[nev].freq_hz = bin_to_hz(d, peak);
				ev[nev].bin     = peak;
				ev[nev].spawned = true;
				nev++;
			}
		} else if ((uint32_t)active_bin != peak) {
			// Same signal, peak wandered: move the active flag to the new peak.
			// Carry the accumulator/level so the signal stays "alive" and the
			// old bin does not later trigger a spurious retire. No event: the
			// tone (matched within bin tolerance) is unaffected.
			d->bins[peak].active   = true;
			d->bins[peak].activity = d->bins[active_bin].activity;
			d->bins[peak].level    = d->bins[active_bin].level;
			d->bins[active_bin].active   = false;
			d->bins[active_bin].activity = 0.0f;
			d->bins[active_bin].level    = 0.0f;
		}
	}

	// Sweep B: retire an active bin only when its whole neighbourhood has gone
	// quiet -- not merely because the peak shifted off this exact bin. Checking
	// the guard window prevents the wander-churn that would otherwise retire and
	// respawn (and restart the decoder) repeatedly during one transmission.
	for (uint32_t k = 0; k < d->nbins; k++) {
		det_bin *b = &d->bins[k];
		if (!b->active)
			continue;

		// Still signal anywhere in the guard window? Wrap-aware, matching the
		// circular FFT array (DC-centred signals straddle the 0/N-1 boundary).
		bool nearby_signal = false;
		for (int off = -DET_PEAK_GUARD; off <= DET_PEAK_GUARD; off++) {
			uint32_t j = (uint32_t)(((int)k + off + (int)d->nbins) % d->nbins);
			if (d->bins[j].level >= stay) { nearby_signal = true; break; }
		}

		if (!nearby_signal || b->activity <= DET_RETIRE_LEVEL) {
			b->active   = false;
			b->level    = 0.0f;
			b->activity = 0.0f;
			if (nev < max_ev) {
				ev[nev].freq_hz = bin_to_hz(d, k);
				ev[nev].bin     = k;
				ev[nev].spawned = false;
				nev++;
			}
		}
	}

	return nev;
}
