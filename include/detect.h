// detect.h  --  Signal-peak detection off the wide FFT.
//
// The detector is a STATELESS-OUTPUT peak finder: it maintains per-bin adaptive
// floor and a leaky activity accumulator (so keyed CW, which is over threshold
// only during marks, is tracked smoothly), and each frame it REPORTS the set of
// current signal peaks -- bin, absolute Hz, and level. It holds no notion of
// which peaks have tones; that bookkeeping lives entirely in the caller's tone
// pool, the single source of truth. This removes the dual-state desync between
// a detector "active" flag and the pool that previously wedged frequencies.
//
// Knows bins and Hz; knows nothing about Goertzel envelopes or Morse.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef DETECT_H
#define DETECT_H

#include <stdbool.h>
#include <stdint.h>

//
// Detection threshold and the leaky activity accumulator that tolerates CW
// keying. A bin is "over" when it stands DET_SNR_DB above its adaptive floor.
// Over-frames charge the accumulator, under-frames discharge it; a bin counts
// as a peak when its accumulator is at/above DET_PEAK_LEVEL. This lets a keyed
// signal (over threshold only during marks) accumulate and hold across gaps,
// while brief noise excursions never reach the level.
//

#define DET_SNR_DB        12.0f   // dB above adaptive floor to count as signal
#define DET_CHARGE        1.0f    // accumulator gain per over-threshold frame
#define DET_DISCHARGE     0.5f    // accumulator loss per under-threshold frame
#define DET_ACT_MAX       8.0f    // accumulator ceiling (bounds hold time)
#define DET_PEAK_LEVEL    5.0f    // accumulator at/above this -> bin is a peak

//
// Guard for run-segmentation: contiguous over-threshold bins are one signal,
// reported at the run's peak. The guard also bounds how close two peaks may sit
// and still be reported separately.
//

#define DET_PEAK_GUARD    8       // +/- bins around a peak considered one signal

//
// Per-bin tracking state. No "active" flag: the detector does not track tone
// lifecycle, only signal presence.
//

typedef struct {
	float    floor_db;        // adaptive noise floor for this bin
	float    activity;        // leaky accumulator of over-threshold frames
	float    level;           // smoothed over-floor excess (dB), for peak compare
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
	uint32_t warmup;          // frames before peaks are reported
} detector;

//
// A reported signal peak.
//

typedef struct {
	double   freq_hz;         // absolute centre frequency of the peak bin
	uint32_t bin;             // FFT bin index of the peak
	float    level;           // smoothed over-floor level (dB) at the peak
} det_peak;

//
// Lifecycle.
//

int  detect_init(detector *d, uint32_t nbins, double center_hz, double work_rate);
void detect_free(detector *d);

//
// Feed one FFT magnitude-dB frame (nbins values, natural FFT bin order) and
// update per-bin tracking. Writes the current signal peaks into peaks[] (up to
// max_peaks) and returns the peak count. Returns 0 during warmup. Wrap-aware:
// a signal at DC straddling the array ends is reported as one peak.
//

uint32_t detect_frame(detector *d, const float *mag_db,
                      det_peak *peaks, uint32_t max_peaks);

#endif // DETECT_H
