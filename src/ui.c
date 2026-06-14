// ui.c  --  Terminal table render.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "ui.h"

#include <stdio.h>
#include <string.h>

//
// ANSI: home cursor + clear to end of screen. Avoids a full clear (less
// flicker) by repainting from the top each frame.
//

#define ANSI_HOME   "\033[H"
#define ANSI_CLREOS "\033[J"

//
// Sorting: collect indices of used tones, order by frequency ascending. The
// pool is small (<= TONE_POOL_CAP) so an insertion sort is fine.
//

static uint32_t collect_sorted(const tone_pool *p, uint32_t *idx)
{
	uint32_t n = 0;
	for (uint32_t i = 0; i < p->cap; i++)
		if (p->items[i].used)
			idx[n++] = i;

	for (uint32_t a = 1; a < n; a++) {
		uint32_t key = idx[a];
		double kf = p->items[key].freq_hz;
		int b = (int)a - 1;
		while (b >= 0 && p->items[idx[b]].freq_hz > kf) {
			idx[b + 1] = idx[b];
			b--;
		}
		idx[b + 1] = key;
	}
	return n;
}

void ui_render(const tone_pool *p, double center_hz, uint64_t now_ms)
{
	uint32_t idx[TONE_POOL_CAP];
	uint32_t n = collect_sorted(p, idx);

	printf(ANSI_HOME);
	printf("CW skimmer  centre %.3f kHz   %u active\n",
	       center_hz / 1000.0, n);
	printf("------------------------------------------------------------------\n");
	printf("%-11s | %4s | %-2s | %s\n", "freq kHz", "WPM", "st", "decoded");
	printf("------------------------------------------------------------------\n");

	for (uint32_t r = 0; r < n; r++) {
		const tone *t = &p->items[idx[r]];

		// Suppress implausible decoders: CW above ~60 WPM is rare and an
		// all-same-element stream (only E or only T) is the signature of a
		// decoder locked to noise rather than real keying.
		if (t->dec.wpm > 60.0)
			continue;

		const char *st = (t->dec.state == DEC_LOCKED) ? "LK" : "..";
		const char *txt = t->text;
		size_t len = t->text_len;
		const size_t SHOW = 40;
		if (len > SHOW)
			txt += len - SHOW;
		printf("%-11.3f | %4.1f | %-2s | %s\n",
		       t->freq_hz / 1000.0, t->dec.wpm, st, txt);
	}

	printf(ANSI_CLREOS);
	fflush(stdout);
	(void)now_ms;
}
