// tones.h  --  Managed tone pool + per-tone Goertzel envelope extraction.
//
// Owns the lifecycle of active tones. A tone is allocated when detect spawns
// one and evicted when it retires or goes silent. Each live tone runs a
// Goertzel filter tuned to its exact frequency, producing a keying-envelope
// magnitude sample at the envelope rate, which is fed to its cw_decoder.
//
// Pool sizing follows span: roughly span/500 Hz tones, capped, so a 10 kHz
// slice holds a handful and a 70 kHz segment holds many without unbounded
// growth.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef TONES_H
#define TONES_H

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#include "decode.h"

//
// Limits
//

#define TONE_POOL_CAP      64      // hard ceiling on simultaneous tones
#define TONE_TEXT_LEN      96      // rolling decoded-text ring per tone
#define TONE_SILENCE_MS    3000    // evict a tone silent this long

//
// One single-bin complex DFT per tone (Goertzel-style block estimator),
// retuned to the tone's signed offset within the baseband slice. Complex so
// that offsets above and below band centre are distinguished.
//

typedef struct {
	float complex w;          // per-sample phasor exp(-j*2*pi*k)
	float complex phase;      // running phasor, advanced each sample
	float complex acc;        // accumulated sum over the block
	uint32_t n;               // block length
	uint32_t i;               // samples into current block
} goertzel;

//
// A live tone.
//

typedef struct {
	bool     used;
	double   freq_hz;
	uint32_t bin;

	goertzel g;
	cw_decoder dec;

	char     text[TONE_TEXT_LEN];   // rolling decoded text
	uint32_t text_len;

	double   snr_db;                // last detection SNR, for UI
	uint64_t last_activity_ms;      // for silence eviction
} tone;

//
// The pool.
//

typedef struct {
	tone     items[TONE_POOL_CAP];
	uint32_t cap;             // effective cap (<= TONE_POOL_CAP), span-derived
	double   center_hz;       // band centre, to compute signed tone offsets
	double   work_rate;       // baseband rate feeding Goertzel
	double   env_rate_hz;     // envelope output rate (work_rate / goertzel n)
	uint32_t goertzel_n;      // Goertzel block length (sets env rate)
} tone_pool;

//
// Lifecycle.
//

void tones_init(tone_pool *p, double center_hz, double work_rate, double span_hz);

//
// Spawn / find / evict, keyed by FFT bin.
//

tone *tones_spawn(tone_pool *p, double freq_hz, uint32_t bin, uint64_t now_ms);
tone *tones_find(tone_pool *p, uint32_t bin);
void  tones_evict(tone_pool *p, uint32_t bin);

//
// Feed one baseband complex sample to all live tones. Decoded characters are
// appended to each tone's rolling text. now_ms drives silence eviction.
//

void tones_push(tone_pool *p, float complex sample, uint64_t now_ms);

#endif // TONES_H
