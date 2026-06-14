// decode.h  --  Per-tone CW decoder.
//
// Pure function of an envelope time-series: it is fed magnitude samples at a
// fixed envelope rate and emits decoded characters. No Soapy, no FFT, no
// hardware -- so it is unit-testable against synthetic envelopes (e.g. a
// generated "PARIS" at a known WPM).
//
// The decoder learns each operator's fist from their own stream:
//   * a dual-level tracker (noise floor + mark level) sets an adaptive
//     threshold that rides QSB;
//   * mark durations are histogrammed and split bimodally into dot/dash;
//   * space durations are split trimodally into element/char/word gaps;
//   * no fixed WPM and no assumed 3:1 ratio.
//
// Early on a fresh tone the histograms are sparse, so output is gated: the
// decoder reports ACQUIRING until the dot/dash split is confident, then LOCKED.
//
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef DECODE_H
#define DECODE_H

#include <stdbool.h>
#include <stdint.h>

//
// Tunables / limits
//

#define DEC_MAX_ELEMENTS   8       // longest element string before forced flush
#define DEC_HIST_BINS      64      // duration histogram resolution
#define DEC_HIST_MAX_MS    400     // longest duration tracked (ms)

//
// Lock state for UI reporting
//

typedef enum {
	DEC_ACQUIRING = 0,   // not enough element history to trust the split
	DEC_LOCKED    = 1    // dot/dash boundary is confident
} dec_state;

//
// Decoder state for one tone. Fed envelope samples at env_rate_hz.
//

typedef struct {
	//
	// Configuration
	//

	double   env_rate_hz;          // envelope sample rate (samples/sec)

	//
	// Adaptive amplitude threshold (dual tracker + Schmitt hysteresis)
	//

	float    noise_level;          // slow min-tracker of envelope
	float    mark_level;           // slow peak-tracker of envelope
	bool     key_down;             // current keyed state after threshold (Schmitt)

	//
	// Small output queue: one push may need to emit a char AND a space.
	//

	char     outq[4];
	uint8_t  outq_head;
	uint8_t  outq_tail;

	//
	// Current mark/space run length, in envelope samples
	//

	uint32_t run_len;              // length of the current run
	bool     run_is_mark;          // true: current run is a mark (key down)
	uint32_t pending;              // samples seen in a candidate flipped state
	uint32_t debounce;             // samples required to confirm a flip

	//
	// Duration histograms (separate for marks and spaces)
	//

	uint32_t mark_hist[DEC_HIST_BINS];
	uint32_t space_hist[DEC_HIST_BINS];
	uint32_t hist_count;           // total runs recorded (acquisition gauge)

	//
	// Learned timing (ms); recomputed periodically from the histograms
	//

	double   dot_ms;               // learned dot length
	double   dash_thresh_ms;       // mark >= this is a dash
	double   char_gap_ms;          // space >= this ends a character
	double   word_gap_ms;          // space >= this ends a word
	dec_state state;

	//
	// Element assembly
	//

	char     elements[DEC_MAX_ELEMENTS + 1];
	uint8_t  n_elements;

	//
	// Output: decoded characters are appended to text by the caller-visible
	// callback. The most recent WPM estimate is exposed for the UI.
	//

	double   wpm;                  // derived from dot_ms (1200/dot_ms)
} cw_decoder;

//
// Reset a decoder for a fresh tone at a given envelope rate.
//

void cw_decode_init(cw_decoder *d, double env_rate_hz);

//
// Feed one envelope magnitude sample. When a character completes, it is
// returned (non-zero); otherwise 0 is returned. A returned ' ' denotes a
// word gap.
//

char cw_decode_push(cw_decoder *d, float env);

//
// Flush any pending element string as a final character (call at end of
// stream, or after a tone goes silent past the word gap). Returns the char,
// or 0 if nothing was pending.
//

char cw_decode_flush(cw_decoder *d);

#endif // DECODE_H
