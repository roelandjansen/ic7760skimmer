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

// Detection threshold and the leaky activity accumulator that tolerates CW
// keying. A bin is "over" when it stands DET_SNR_DB above its adaptive floor.
// Over-frames charge the accumulator, under-frames discharge it more slowly;
// the bin activates at DET_SPAWN_LEVEL and retires at DET_RETIRE_LEVEL. This
// lets a keyed signal (over threshold only during marks) accumulate and hold,
// while brief noise excursions never reach the spawn level.
//

#define DET_SNR_DB        8.0f    // dB above adaptive floor to count as signal
#define DET_CHARGE        1.0f    // accumulator gain per over-threshold frame
#define DET_DISCHARGE     0.5f    // accumulator loss per under-threshold frame
#define DET_ACT_MAX       8.0f    // accumulator ceiling (bounds hold time)
#define DET_SPAWN_LEVEL   5.0f    // activate a bin at/above this charge
#define DET_RETIRE_LEVEL  0.5f    // deactivate a bin at/below this charge

//
// Local-maximum guard: a bin may spawn only if its smoothed level is the
// highest within +/- DET_PEAK_GUARD bins. This collapses one strong signal's
// spectral skirts (which monotonically descend from the carrier peak) into a
// single tone, while two distinct stations -- each its own local maximum with
// a valley between -- both still spawn. The neighbourhood bounds how close two
// peaks may be and still be separated.
//

#define DET_PEAK_GUARD    8       // +/- bins for the local-maximum test

//
// Per-bin tracking state.
//

typedef struct {
	float    floor_db;        // adaptive noise floor for this bin
	float    activity;        // leaky accumulator of over-threshold frames
	float    level;           // smoothed over-floor excess, for local-max test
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
	bool     seeded;          // first frame seeds the floors directly
	uint32_t warmup;          // frames remaining before spawning is armed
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

//
// Release a bin's active state. Called when the tone pool culls a tone that
// the detector spawned (e.g. a noise spawn that never decoded real CW), so the
// detector and pool stay in sync and the frequency can be re-detected cleanly.
//

void detect_clear_bin(detector *d, uint32_t bin);

#endif // DETECT_H
