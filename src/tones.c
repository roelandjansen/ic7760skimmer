// tones.c  --  Managed tone pool + per-tone Goertzel envelope extraction.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "tones.h"
#include "morse.h"

#include <math.h>
#include <string.h>

//
// Target envelope rate: fast enough to resolve dot edges for fast CW. At
// ~200 Hz a 40 WPM dot (~30 ms) spans ~6 envelope samples -- enough for the
// decoder's debounce and timing. The Goertzel block length is derived from the
// work rate to hit roughly this.
//

#define TARGET_ENV_RATE_HZ  200.0

//
// Tune the single-bin complex DFT to a tone's SIGNED offset from band centre.
// f_off may be negative (tone below centre). sample_rate is the baseband work
// rate. Over a block of n complex samples it integrates the projection onto
// the offset frequency; the magnitude is the tone's envelope sample.
//

static void goertzel_set(goertzel *g, double f_off, double sample_rate, uint32_t n)
{
	double k = f_off / sample_rate;            // cycles/sample, signed
	double ph = -2.0 * M_PI * k;
	g->w     = (float complex)(cos(ph) + sin(ph) * I);
	g->phase = 1.0f + 0.0f * I;                // phasor starts at 1
	g->acc   = 0.0f + 0.0f * I;
	g->n     = n;
	g->i     = 0;
}

//
// Push one COMPLEX baseband sample. Returns true and writes *mag (the tone's
// envelope magnitude for this block) when a block completes, then resets.
//

static bool goertzel_push(goertzel *g, float complex sample, double *mag)
{
	g->acc   += sample * g->phase;             // project onto -offset phasor
	g->phase *= g->w;                          // advance phasor

	if (++g->i < g->n)
		return false;

	*mag = cabs(g->acc) / (double)g->n;        // normalised magnitude

	// Reset for the next block; renormalise phasor against drift.
	g->acc   = 0.0f + 0.0f * I;
	g->phase = 1.0f + 0.0f * I;
	g->i     = 0;
	return true;
}

void tones_init(tone_pool *p, double center_hz, double work_rate, double span_hz)
{
	memset(p, 0, sizeof(*p));
	p->center_hz = center_hz;
	p->work_rate = work_rate;

	// Goertzel block length to hit ~TARGET_ENV_RATE_HZ envelope output.
	uint32_t n = (uint32_t)lround(work_rate / TARGET_ENV_RATE_HZ);
	if (n < 8)
		n = 8;
	p->goertzel_n  = n;
	p->env_rate_hz = work_rate / (double)n;

	// Pool cap follows span: ~one tone per 500 Hz, clamped to the hard cap.
	uint32_t want = (uint32_t)(span_hz / 500.0) + 1;
	if (want > TONE_POOL_CAP)
		want = TONE_POOL_CAP;
	if (want < 1)
		want = 1;
	p->cap = want;
}

tone *tones_find(tone_pool *p, uint32_t bin)
{
	// Nearest used tone within the bin tolerance (handles peak wander).
	tone *best = NULL;
	uint32_t best_d = TONE_BIN_TOLERANCE + 1;
	for (uint32_t i = 0; i < p->cap; i++) {
		if (!p->items[i].used)
			continue;
		uint32_t d = (p->items[i].bin > bin)
		           ? p->items[i].bin - bin
		           : bin - p->items[i].bin;
		if (d <= TONE_BIN_TOLERANCE && d < best_d) {
			best_d = d;
			best = &p->items[i];
		}
	}
	return best;
}

tone *tones_observe_peak(tone_pool *p, double freq_hz, uint32_t bin,
                         uint64_t frame, uint64_t now_ms)
{
	tone *existing = tones_find(p, bin);
	if (existing) {
		// Existing signal seen again this frame: re-centre on the current peak
		// and mark it seen.
		existing->freq_hz         = freq_hz;
		existing->bin             = bin;
		existing->last_seen_frame = frame;
		// If it had gone stale (its prior signal ended, only silence/garbage
		// followed) this is really a NEW call arriving on a recently-used
		// frequency: reset the decoder for a clean copy.
		if (now_ms - existing->last_activity_ms > TONE_STALE_MS) {
			cw_decode_init(&existing->dec, p->env_rate_hz);
			goertzel_set(&existing->g, freq_hz - p->center_hz,
			             p->work_rate, p->goertzel_n);
			existing->text[0]       = '\0';
			existing->text_len      = 0;
			existing->decoded_chars = 0;
			existing->spawn_ms      = now_ms;
			existing->last_activity_ms = now_ms;
		}
		return existing;
	}

	for (uint32_t i = 0; i < p->cap; i++) {
		tone *t = &p->items[i];
		if (t->used)
			continue;
		memset(t, 0, sizeof(*t));
		t->used            = true;
		t->freq_hz         = freq_hz;
		t->bin             = bin;
		t->spawn_ms        = now_ms;
		t->last_activity_ms = now_ms;
		t->last_seen_frame = frame;
		goertzel_set(&t->g, freq_hz - p->center_hz, p->work_rate, p->goertzel_n);
		cw_decode_init(&t->dec, p->env_rate_hz);
		return t;
	}
	return NULL;            // pool full
}

//
// Flush and drop one tone.
//

static void tone_drop(tone *t)
{
	for (char c = cw_decode_flush(&t->dec); c; c = cw_decode_push(&t->dec, 0.0f))
		if (t->text_len < TONE_TEXT_LEN - 1)
			t->text[t->text_len++] = c;
	t->used = false;
}

void tones_retire_unseen(tone_pool *p, uint64_t frame, uint32_t max_unseen)
{
	for (uint32_t i = 0; i < p->cap; i++) {
		tone *t = &p->items[i];
		if (!t->used)
			continue;
		// frame counter is monotonic; guard against underflow on first frames.
		if (frame >= t->last_seen_frame
		    && frame - t->last_seen_frame > max_unseen)
			tone_drop(t);
	}
}

//
// Append a decoded char to a tone's rolling text, scrolling when full.
//

static void text_append(tone *t, char c)
{
	if (t->text_len < TONE_TEXT_LEN - 1) {
		t->text[t->text_len++] = c;
		t->text[t->text_len] = '\0';
	} else {
		memmove(t->text, t->text + 1, TONE_TEXT_LEN - 2);
		t->text[TONE_TEXT_LEN - 2] = c;
		t->text[TONE_TEXT_LEN - 1] = '\0';
	}
}

void tones_push(tone_pool *p, float complex sample, uint64_t now_ms)
{
	for (uint32_t i = 0; i < p->cap; i++) {
		tone *t = &p->items[i];
		if (!t->used)
			continue;

		// Feed the full complex baseband sample; the complex Goertzel is tuned
		// to the tone's signed offset and integrates over its block.
		double mag;
		if (!goertzel_push(&t->g, sample, &mag))
			continue;

		// Decide whether this envelope sample is genuine keying or post-signal
		// noise. Once a tone has established a mark level, a sample well below a
		// fraction of that level is silence/noise -- feed the decoder a hard
		// zero so it reads clean space (flushes any pending char and idles)
		// rather than letting noise ride the stale adapted threshold and decode
		// into garbage after the real signal stops. This is what made a tone
		// keep emitting junk after the operator stopped sending.
		float fed = (float)mag;
		bool established = t->dec.mark_level > 4.0f * t->dec.noise_level
		                && t->dec.mark_level > 1e-6f;
		if (established && (float)mag < 0.5f * t->dec.mark_level)
			fed = 0.0f;                       // treat as clean silence

		char c = cw_decode_push(&t->dec, fed);
		if (c) {
			text_append(t, c);
			if (c != ' ' && c != '?')
				t->decoded_chars++;       // count only real, resolved chars
		}

		// Update activity only on genuine keying (a sample near the mark level),
		// NOT on post-signal noise. This lets the tone go quiet when the signal
		// stops so detection retires it normally instead of the noise tail
		// keeping it alive in a garbage-producing limbo.
		if (established && (float)mag > 0.8f * t->dec.mark_level)
			t->last_activity_ms = now_ms;
	}

	// NOTE: tone lifecycle (spawn AND retire) is owned solely by detection,
	// which retires a tone when its bin's signal is gone and clears the bin's
	// detection state at the same time. The pool deliberately does NOT run an
	// independent silence timer here: two competing eviction authorities could
	// desync (detector bin marked active with no tone in the pool, or vice
	// versa), which would block re-detection on that frequency. Eviction
	// happens only via tones_evict() called from the detection retire event,
	// or via tones_cull() for false spawns (see below).
}

uint32_t tones_cull(tone_pool *p, uint64_t now_ms,
                    uint32_t *culled_bins, uint32_t max_culled)
{
	uint32_t n = 0;
	for (uint32_t i = 0; i < p->cap; i++) {
		tone *t = &p->items[i];
		if (!t->used)
			continue;
		// Past the grace period and still not real CW (not locked, too few
		// resolved characters)? It is a noise/birdie spawn -- cull it.
		if (now_ms - t->spawn_ms < TONE_GRACE_MS)
			continue;
		if (t->dec.state == DEC_LOCKED && t->decoded_chars >= TONE_MIN_CHARS)
			continue;                          // proven real, keep it

		uint32_t bin = t->bin;
		t->used = false;
		if (n < max_culled)
			culled_bins[n++] = bin;
	}
	return n;
}
