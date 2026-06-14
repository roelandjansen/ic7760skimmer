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

//
// A signal's FFT peak can wander by a bin or two during a transmission (energy
// shifting between adjacent bins, slight drift). Tones are therefore matched to
// detection events within this bin tolerance rather than by exact bin, so a
// wandering peak updates the existing tone instead of spawning a duplicate or
// leaking the pool slot on retire.
//

#define TONE_BIN_TOLERANCE 4

//
// False-spawn cull. A tone that fails to produce real CW within a grace period
// is a noise/birdie spawn, not a signal. If it has not LOCKED and produced at
// least a few decoded characters by TONE_GRACE_MS after spawning, it is culled.
// This keeps band noise and transient birdies from filling the table with
// phantom tones that never decode anything.
//

#define TONE_GRACE_MS      4000    // time to prove itself as real CW
#define TONE_MIN_CHARS     4       // chars within grace to be considered real

//
// A tone with no genuine keying activity for this long is "stale": its prior
// signal ended. A detection re-spawn matching a stale tone is a NEW call on a
// recently-used frequency, so the decoder is reset for a clean copy.
//

#define TONE_STALE_MS      1500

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

	uint64_t spawn_ms;              // when the tone was created
	uint32_t decoded_chars;         // count of real chars produced
	double   snr_db;                // last detection SNR, for UI
	uint64_t last_activity_ms;      // genuine-keying timestamp
	uint64_t last_seen_frame;       // last detection frame a peak matched this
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
// Stateless reconciliation against the detector's reported peaks. The tone pool
// is the single source of truth for which tones exist; there is no detector-side
// active flag to desync.
//
// tones_observe_peak: a peak was reported this frame at (freq_hz, bin). If a
//   tone exists within bin tolerance, mark it seen this frame (and re-centre /
//   reset-if-stale). Otherwise spawn a new tone. `frame` is the current
//   detection frame counter; `now_ms` the wall clock.
//
// tones_retire_unseen: retire any tone not matched by a peak for more than
//   `max_unseen` frames (its signal is gone). Flushes pending decode.
//

tone *tones_observe_peak(tone_pool *p, double freq_hz, uint32_t bin,
                         uint64_t frame, uint64_t now_ms);
void  tones_retire_unseen(tone_pool *p, uint64_t frame, uint32_t max_unseen);

tone *tones_find(tone_pool *p, uint32_t bin);

//
// Feed one baseband complex sample to all live tones; decoded characters are
// appended to each tone's rolling text.
//

void tones_push(tone_pool *p, float complex sample, uint64_t now_ms);

//
// Cull false spawns: tones that passed the grace period without becoming real
// CW (locked + enough resolved chars).
//

uint32_t tones_cull(tone_pool *p, uint64_t now_ms,
                    uint32_t *culled_bins, uint32_t max_culled);

#endif // TONES_H
