// detect.h  --  Active-tone detection off the wide FFT.
//
// Runs the slow display FFT's magnitude through an adaptive per-bin noise
// floor and peak-picks bins that stand above it. Hysteresis prevents a bin
// from spawning/retiring a tone every frame: a bin must exceed threshold for
// SPAWN_FRAMES to become active, and fall below for RETIRE_FRAMES to clear.
//
// Emits candidate tone frequencies in absolute Hz. Knows bins and Hz; knows
// nothing about Goertzel envelopes or Morse.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef DETECT_H
#define DETECT_H

#include <stdbool.h>
#include <stdint.h>

//
// Hysteresis / threshold tunables
//

#define DET_SPAWN_FRAMES   3       // frames above floor to mark a bin active
#define DET_RETIRE_FRAMES  8       // frames below floor to clear it
#define DET_SNR_DB         8.0     // dB above adaptive floor to count as signal

//
// Per-bin tracking state.
//

typedef struct {
	float    floor_db;        // adaptive noise floor for this bin
	uint16_t above;           // consecutive frames above threshold
	uint16_t below;           // consecutive frames below threshold
	bool     active;          // currently considered a tone
} det_bin;

//
// Detector over an FFT of nbins bins covering [center - rate/2, center + rate/2].
//

typedef struct {
	uint32_t nbins;
	double   center_hz;
	double   work_rate;       // baseband sample rate feeding the FFT
	det_bin *bins;
} detector;

//
// A detection event: a bin that just became active or just retired.
//

typedef struct {
	double   freq_hz;         // absolute centre frequency of the bin
	uint32_t bin;             // FFT bin index
	bool     spawned;         // true: became active; false: retired
} det_event;

//
// Lifecycle.
//

int  detect_init(detector *d, uint32_t nbins, double center_hz, double work_rate);
void detect_free(detector *d);

//
// Feed one FFT magnitude-dB frame (nbins values, natural FFT bin order).
// Writes up to max_ev spawn/retire events into ev; returns the event count.
//

uint32_t detect_frame(detector *d, const float *mag_db,
                      det_event *ev, uint32_t max_ev);

#endif // DETECT_H
