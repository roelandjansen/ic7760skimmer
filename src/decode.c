// decode.c  --  Per-tone CW decoder.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "decode.h"
#include "morse.h"

#include <math.h>
#include <string.h>

//
// Tracker rates: how fast the noise/mark estimates follow the envelope.
// Noise tracks down fast, up slow (so a burst doesn't raise the floor);
// mark tracks up fast, down slow (so a gap doesn't drop the mark level).
//

#define NOISE_UP    0.0005f
#define NOISE_DOWN  0.05f
#define MARK_UP     0.05f
#define MARK_DOWN   0.0005f

#define MS_PER_BIN  ((double)DEC_HIST_MAX_MS / (double)DEC_HIST_BINS)

//
// Schmitt-trigger hysteresis: key-down crossing sits above key-up crossing so
// noise hovering near the midpoint cannot rattle the keyed state. Expressed as
// fractions of the (mark - noise) span around its midpoint.
//

#define SCHMITT_HI  0.60f
#define SCHMITT_LO  0.40f

//
// Shortest run accepted as a real element/gap. Sub-dot blips (noise spikes)
// are folded into the surrounding run rather than spawning spurious elements.
// Expressed in ms; a true dot is never this short for sane WPM (<= ~80 WPM).
//

#define MIN_ELEMENT_MS  10.0

//
// Minimum runs recorded before the dot/dash split is trusted.
//

#define ACQUIRE_RUNS  12

void cw_decode_init(cw_decoder *d, double env_rate_hz)
{
	memset(d, 0, sizeof(*d));
	d->env_rate_hz = env_rate_hz;
	d->state       = DEC_ACQUIRING;
	d->noise_level = 0.0f;
	d->mark_level  = 0.0f;
	// Debounce ~6 ms of envelope: rejects chatter below a fast dot.
	d->debounce    = (uint32_t)(0.006 * env_rate_hz);
	if (d->debounce < 1)
		d->debounce = 1;
	// Conservative defaults until learned (≈20 WPM): dot 60 ms.
	d->dot_ms         = 60.0;
	d->dash_thresh_ms = 120.0;
	d->char_gap_ms    = 180.0;
	d->word_gap_ms    = 420.0;
	d->wpm            = 1200.0 / d->dot_ms;
}

//
// Output queue: push one or two chars per call, drain one per cw_decode_push.
//

static void outq_put(cw_decoder *d, char c)
{
	uint8_t next = (uint8_t)((d->outq_tail + 1) % sizeof(d->outq));
	if (next == d->outq_head)
		return;                      // full; drop (shouldn't happen with size 4)
	d->outq[d->outq_tail] = c;
	d->outq_tail = next;
}

static char outq_get(cw_decoder *d)
{
	if (d->outq_head == d->outq_tail)
		return 0;
	char c = d->outq[d->outq_head];
	d->outq_head = (uint8_t)((d->outq_head + 1) % sizeof(d->outq));
	return c;
}

//
// Record a completed run (mark or space) into the right histogram.
//

static void hist_add(cw_decoder *d, bool is_mark, uint32_t len_samples)
{
	double ms = 1000.0 * (double)len_samples / d->env_rate_hz;
	int b = (int)(ms / MS_PER_BIN);
	if (b < 0) b = 0;
	if (b >= DEC_HIST_BINS) b = DEC_HIST_BINS - 1;
	if (is_mark)
		d->mark_hist[b]++;
	else
		d->space_hist[b]++;
	d->hist_count++;
}

//
// Estimate the dot length as the centre of the *lower* mark cluster. Dots are
// the shortest real marks and (in text) the most common, so the lower mode of
// the mark histogram is the dot. Returns dot length in ms, or 0 if too little
// data. Robust to jitter: it needs only the dot mode, not a clean valley.
//

static double estimate_dot_ms(const uint32_t *h)
{
	// Total samples, to set a noise threshold that ignores sparse bins.
	uint32_t total = 0;
	for (int i = 0; i < DEC_HIST_BINS; i++)
		total += h[i];
	if (total < 4)
		return 0.0;
	// A bin must hold at least this many to count as a real cluster, not a
	// stray noise/transition sample.
	uint32_t floor = total / 16;
	if (floor < 2)
		floor = 2;

	// The dot is the *lowest-duration* significant cluster. Find the first bin
	// (lowest duration) that exceeds the floor, then take a count-weighted mean
	// over the contiguous significant run around it.
	int start = -1;
	for (int i = 1; i < DEC_HIST_BINS; i++)
		if (h[i] >= floor) { start = i; break; }
	if (start < 0)
		return 0.0;

	int end = start;
	while (end + 1 < DEC_HIST_BINS && h[end + 1] >= floor)
		end++;

	double num = 0, den = 0;
	for (int i = start; i <= end; i++) {
		num += (double)h[i] * (i + 0.5) * MS_PER_BIN;
		den += h[i];
	}
	return den > 0 ? num / den : 0.0;
}

//
// Re-learn timing from the histograms. The dot is the lower mark mode; the
// dash threshold is placed at 2x dot (the 1-unit/3-unit midpoint), which is
// stable under timing jitter. Space boundaries derive from the learned dot.
//

static void relearn(cw_decoder *d)
{
	double dot = estimate_dot_ms(d->mark_hist);
	if (dot > 0.0) {
		d->dot_ms         = dot;
		d->dash_thresh_ms = 2.0 * dot;     // midpoint of 1-unit dot, 3-unit dash
		d->wpm            = 1200.0 / dot;
		if (d->hist_count >= ACQUIRE_RUNS)
			d->state = DEC_LOCKED;
	}

	// Spaces: element gap ≈ dot, char gap ≈ 3 dot, word gap ≈ 7 dot. Set
	// boundaries at the standard midpoints (2 and 5 dots); robust when the
	// space histogram is sparse.
	d->char_gap_ms = 2.0 * d->dot_ms;   // > this ends a character
	d->word_gap_ms = 5.0 * d->dot_ms;   // > this ends a word
}

//
// Close the current element string into a character (or word break).
// Returns the produced char, or 0.
//

static char flush_char(cw_decoder *d)
{
	if (d->n_elements == 0)
		return 0;
	d->elements[d->n_elements] = '\0';
	char c = morse_decode(d->elements);
	d->n_elements = 0;
	return c;
}

//
// Process a completed mark run: classify dot vs dash, append element.
//

static void end_mark(cw_decoder *d, uint32_t len)
{
	hist_add(d, true, len);
	double ms = 1000.0 * (double)len / d->env_rate_hz;
	if (d->n_elements < DEC_MAX_ELEMENTS)
		d->elements[d->n_elements++] = (ms >= d->dash_thresh_ms) ? '-' : '.';
}

//
// Process a completed space run: maybe end a character / word. Queues any
// produced output (a char, and for a word gap, a following space).
//

static void end_space(cw_decoder *d, uint32_t len)
{
	hist_add(d, false, len);
	double ms = 1000.0 * (double)len / d->env_rate_hz;
	if (ms >= d->word_gap_ms) {
		char c = flush_char(d);
		if (c)
			outq_put(d, c);
		outq_put(d, ' ');            // explicit word break
	} else if (ms >= d->char_gap_ms) {
		char c = flush_char(d);
		if (c)
			outq_put(d, c);
	}
	// element gap: nothing emitted
}

char cw_decode_push(cw_decoder *d, float env)
{
	// Drain any queued output first (one char per call).
	char queued = outq_get(d);
	if (queued)
		return queued;

	// --- dual-level tracker ---
	if (env < d->noise_level)
		d->noise_level += (env - d->noise_level) * NOISE_DOWN;
	else
		d->noise_level += (env - d->noise_level) * NOISE_UP;

	if (env > d->mark_level)
		d->mark_level += (env - d->mark_level) * MARK_UP;
	else
		d->mark_level += (env - d->mark_level) * MARK_DOWN;

	// --- Schmitt trigger: separate up/down crossings around the midpoint ---
	// Require a minimum span before trusting the trigger; during the silent
	// lead-in (degenerate span) force key-up so startup noise cannot key.
	float span = d->mark_level - d->noise_level;
	float min_span = 0.15f * d->mark_level + 1e-6f;
	if (span < min_span) {
		d->key_down = false;
	} else {
		float hi = d->noise_level + SCHMITT_HI * span;
		float lo = d->noise_level + SCHMITT_LO * span;
		if (!d->key_down && env >= hi)
			d->key_down = true;
		else if (d->key_down && env <= lo)
			d->key_down = false;
	}
	bool now_mark = d->key_down;

	// --- run-length state machine with debounce ---
	if (d->run_len == 0) {
		d->run_is_mark = now_mark;
		d->run_len = 1;
		d->pending = 0;
		return 0;
	}

	if (now_mark == d->run_is_mark) {
		// Same state: grow the run, cancel any half-formed pending flip.
		d->pending = 0;
		d->run_len++;
		return 0;
	}

	// Candidate flip: only accept once the new state persists `debounce`
	// samples. Rejects Schmitt chatter / spikes shorter than a fraction of a
	// dot, without retroactively merging runs.
	if (++d->pending < d->debounce)
		return 0;

	// Confirmed: the prior run ended. Record it.
	if (d->run_is_mark)
		end_mark(d, d->run_len);
	else
		end_space(d, d->run_len);

	if ((d->hist_count & 0x07) == 0)
		relearn(d);

	d->run_is_mark = now_mark;
	d->run_len = d->pending;     // carry the confirmed samples into the new run
	d->pending = 0;

	return outq_get(d);
}

char cw_decode_flush(cw_decoder *d)
{
	char q = outq_get(d);
	if (q)
		return q;
	// If a mark run is in progress at flush time, close it as an element.
	if (d->run_is_mark && d->run_len > 0)
		end_mark(d, d->run_len);
	d->run_len = 0;
	char c = flush_char(d);
	return c;
}
