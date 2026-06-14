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
	for (uint32_t i = 0; i < p->cap; i++)
		if (p->items[i].used && p->items[i].bin == bin)
			return &p->items[i];
	return NULL;
}

tone *tones_spawn(tone_pool *p, double freq_hz, uint32_t bin, uint64_t now_ms)
{
	tone *existing = tones_find(p, bin);
	if (existing)
		return existing;

	for (uint32_t i = 0; i < p->cap; i++) {
		tone *t = &p->items[i];
		if (t->used)
			continue;
		memset(t, 0, sizeof(*t));
		t->used    = true;
		t->freq_hz = freq_hz;
		t->bin     = bin;
		t->last_activity_ms = now_ms;     // born now; do not evict immediately
		goertzel_set(&t->g, freq_hz - p->center_hz, p->work_rate, p->goertzel_n);
		cw_decode_init(&t->dec, p->env_rate_hz);
		return t;
	}
	return NULL;            // pool full
}

void tones_evict(tone_pool *p, uint32_t bin)
{
	tone *t = tones_find(p, bin);
	if (!t)
		return;
	// Flush any pending decoded character before dropping the tone.
	for (char c = cw_decode_flush(&t->dec); c; c = cw_decode_push(&t->dec, 0.0f))
		if (t->text_len < TONE_TEXT_LEN - 1)
			t->text[t->text_len++] = c;
	t->used = false;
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

		// Feed the envelope magnitude to the decoder.
		char c = cw_decode_push(&t->dec, (float)mag);
		if (c)
			text_append(t, c);

		// Keep the tone alive while there is signal activity, not only when a
		// character completes. The decoder's mark/noise trackers define the
		// keyed level; any envelope sample above the midpoint counts as
		// activity. Without this a station still being decoded (mid-acquisition
		// or sending long marks) would age out and be evicted before it locks.
		float mid = t->dec.noise_level
		          + 0.5f * (t->dec.mark_level - t->dec.noise_level);
		if ((float)mag > mid && t->dec.mark_level > t->dec.noise_level)
			t->last_activity_ms = now_ms;
	}

	// NOTE: tone lifecycle (spawn AND retire) is owned solely by detection,
	// which retires a tone when its bin's signal is gone and clears the bin's
	// detection state at the same time. The pool deliberately does NOT run an
	// independent silence timer here: two competing eviction authorities could
	// desync (detector bin marked active with no tone in the pool, or vice
	// versa), which would block re-detection on that frequency. Eviction
	// happens only via tones_evict() called from the detection retire event.
}
