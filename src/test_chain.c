// test_chain.c  --  End-to-end integration test: keyed CW I/Q through the full
// tones -> Goertzel -> decoder path, no Soapy/FFTW, no hardware.
//
// Catches integration bugs that module-level tests miss (e.g. premature tone
// eviction). Generates a clean keyed "CQ" at a known offset, pushes it through
// tones_push exactly as main.c does, and checks the decode.
//
// Build:  cc -O2 -Wall -Iinclude -o test_chain src/test_chain.c
//             src/tones.c src/decode.c src/morse.c -lm
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "tones.h"
#include "decode.h"

#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
	double work_rate = 10000.0, freq = 14035000.0, span = 10000.0;
	double f_off = 430.0;          // tone offset within the slice

	tone_pool pool;
	tones_init(&pool, freq, work_rate, span);
	tone *t = tones_observe_peak(&pool, freq + f_off, 44, 1, 0);
	if (!t) {
		printf("FAIL: spawn returned null\n");
		return 1;
	}

	double sr = work_rate;
	int dot = (int)(55.0 * sr / 1000.0);   // 55 ms dot in input samples
	long smp = 0;
	const char *cq = "-.-.|--.-|";         // C Q with char gaps

	for (int rep = 0; rep < 6; rep++) {
		for (const char *e = cq; *e; e++) {
			int on, dur;
			if (*e == '-')      { on = 1; dur = 3 * dot; }
			else if (*e == '.') { on = 1; dur = dot;     }
			else                { on = 0; dur = 3 * dot; }
			for (int k = 0; k < dur; k++) {
				double ph = 2.0 * M_PI * f_off * smp / sr;
				float complex s = on ? (cosf(ph) + sinf(ph) * I) : 0;
				tones_push(&pool, s, (uint64_t)(smp * 1000 / sr));
				smp++;
			}
			if (*e == '-' || *e == '.')    // element gap after each element
				for (int k = 0; k < dot; k++) {
					tones_push(&pool, 0, (uint64_t)(smp * 1000 / sr));
					smp++;
				}
		}
	}

	printf("used=%d text='%s' state=%s wpm=%.1f dot_ms=%.1f\n",
	       t->used, t->text,
	       t->dec.state == DEC_LOCKED ? "LOCKED" : "ACQUIRING",
	       t->dec.wpm, t->dec.dot_ms);

	bool ok = t->used && strstr(t->text, "CQCQ") && t->dec.state == DEC_LOCKED;
	printf("%s\n", ok ? "PASS" : "FAIL");
	return ok ? 0 : 1;
}
