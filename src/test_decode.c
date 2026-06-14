// test_decode.c  --  Standalone decoder verification.
//
// Synthesises a keying envelope for a known message at a known WPM, with
// standard Morse timing, optional jitter and noise, feeds it through the
// decoder, and prints the decoded text. No Soapy, no FFT, no hardware.
//
// Build:  cc -O2 -Wall -o test_decode test_decode.c decode.c morse.c -lm
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include "decode.h"
#include "morse.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

//
// Morse table for the *encoder* side of the test (separate from the decode
// tree so the test is independent of the code under test).
//

typedef struct { char c; const char *code; } morse_row;

static const morse_row ENC[] = {
	{'A',".-"},   {'B',"-..."}, {'C',"-.-."}, {'D',"-.."},  {'E',"."},
	{'F',"..-."}, {'G',"--."},  {'H',"...."}, {'I',".."},   {'J',".---"},
	{'K',"-.-"},  {'L',".-.."}, {'M',"--"},   {'N',"-."},   {'O',"---"},
	{'P',".--."}, {'Q',"--.-"}, {'R',".-."},  {'S',"..."},  {'T',"-"},
	{'U',"..-"},  {'V',"...-"}, {'W',".--"},  {'X',"-..-"}, {'Y',"-.--"},
	{'Z',"--.."}, {'0',"-----"},{'1',".----"},{'2',"..---"},{'3',"...--"},
	{'4',"....-"},{'5',"....."},{'6',"-...."},{'7',"--..."},{'8',"---.."},
	{'9',"----."},{'/',"-..-."},{'=',"-...-"},{0,NULL}
};

static const char *enc_lookup(char c)
{
	for (int i = 0; ENC[i].code; i++)
		if (ENC[i].c == c)
			return ENC[i].code;
	return NULL;
}

//
// Envelope synthesis. env_rate samples/sec; dot length from WPM (1200/WPM ms).
// Mark level is 1.0, space level is 0. Noise is additive, positive (rectified)
// as a real magnitude envelope would be: |gaussian| * sigma added per sample,
// sigma set from the requested SNR in dB.
//

static float *g_env;
static size_t g_len, g_cap;

static double frand(void) { return (double)rand() / RAND_MAX; }

static double grand(void)               // ~N(0,1) via central limit
{
	double s = 0;
	for (int i = 0; i < 12; i++)
		s += frand();
	return s - 6.0;
}

static double g_noise_sigma;            // set from SNR in main
static float  g_last = 0.0f;            // running envelope value for slew
static double g_slew_a = 0.3;           // per-sample RC coefficient toward target

static void emit(double ms, double env_rate, float level)
{
	long n = (long)lround(ms * env_rate / 1000.0);
	for (long i = 0; i < n; i++) {
		if (g_len >= g_cap) {
			g_cap = g_cap ? g_cap * 2 : 4096;
			g_env = realloc(g_env, g_cap * sizeof(*g_env));
		}
		// RC slew toward the target level: models a band-limited (Goertzel)
		// envelope with finite rise/fall, not an ideal rectangular key.
		g_last += (float)((level - g_last) * g_slew_a);
		double v = g_last + fabs(grand()) * g_noise_sigma;
		if (v < 0) v = 0;
		g_env[g_len++] = (float)v;
	}
}

int main(int argc, char **argv)
{
	double wpm      = (argc > 1) ? atof(argv[1]) : 22.0;
	double snr_db   = (argc > 2) ? atof(argv[2]) : 99.0;  // high = clean
	double jitter   = (argc > 3) ? atof(argv[3]) : 0.0;  // fraction of dot
	const char *msg = (argc > 4) ? argv[4] : "PARIS CQ DE PA3MET";

	double env_rate = 1000.0;            // 1 kHz envelope -> 1 ms resolution
	double dot      = 1200.0 / wpm;      // ms
	srand(12345);

	// SNR(dB) = 20*log10(mark / noise_sigma), mark = 1.0
	g_noise_sigma = pow(10.0, -snr_db / 20.0);

	printf("message : \"%s\"\n", msg);
	printf("wpm     : %.1f  (dot %.1f ms)\n", wpm, dot);
	printf("snr     : %.1f dB   jitter : %.2f dot\n", snr_db, jitter);
	printf("env rate: %.0f Hz\n\n", env_rate);

	// Lead-in silence so the trackers settle.
	emit(500, env_rate, 0.0f);

	for (const char *p = msg; *p; p++) {
		char c = *p;
		if (c == ' ') {
			emit(7 * dot, env_rate, 0.0f);          // word gap
			continue;
		}
		const char *code = enc_lookup(c);
		if (!code)
			continue;
		for (const char *e = code; *e; e++) {
			double j = 1.0 + jitter * (frand() - 0.5);
			emit((*e == '-' ? 3 * dot : dot) * j, env_rate, 1.0f);
			if (e[1])
				emit(dot, env_rate, 0.0f);          // intra-char element gap
		}
		emit(3 * dot, env_rate, 0.0f);              // inter-char gap
	}
	emit(7 * dot, env_rate, 0.0f);                  // trailing word gap to flush

	// --- run through the decoder ---
	cw_decoder d;
	cw_decode_init(&d, env_rate);

	char out[512];
	size_t olen = 0;
	for (size_t i = 0; i < g_len; i++) {
		char c = cw_decode_push(&d, g_env[i]);
		if (c && olen < sizeof(out) - 1)
			out[olen++] = c;
	}
	// Drain decoder: flush trailing char, then any queued output.
	for (char c = cw_decode_flush(&d); c && olen < sizeof(out) - 1;
	     c = cw_decode_push(&d, 0.0f))
		out[olen++] = c;
	out[olen] = '\0';

	printf("decoded : \"%s\"\n", out);
	printf("final   : %s, %.1f WPM (dot %.1f ms, dash>=%.1f ms)\n",
	       d.state == DEC_LOCKED ? "LOCKED" : "ACQUIRING",
	       d.wpm, d.dot_ms, d.dash_thresh_ms);

	free(g_env);
	return 0;
}
