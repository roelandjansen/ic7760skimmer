// skimmer.c  --  CW skimmer, Part 1: Soapy ingest -> decimate -> FFT -> screen
//
// Eats a SoapySDR source (intended: driver=ic7760iq, but any Soapy CS16/CF32
// source works). Pulls complex samples at the device rate, decimates a narrow
// slice down to a working baseband, FFTs it, and draws an absolute-Hz-labelled
// magnitude/waterfall view in the terminal. NO CW decode yet -- this part
// exists only to prove RF -> on-screen bins is correct against GQRX.
//
// Design invariants (locked in design discussion):
//   * --span drives everything; FFT size is DERIVED to hold a target Hz/bin,
//     not a fixed literal. Resolution is the real invariant.
//   * Per-tone work is indexed by ABSOLUTE Hz, never "the one signal", so
//     widening 10 kHz -> 96 kHz is a flag, not a rewrite.
//   * No polyphase channelizer. Single FFT, peak-pick later. The driver is
//     single-band by construction; CW per band is <=70 kHz; 96 kHz ceiling
//     covers every segment with margin. 192 kHz would decode empty spectrum.
//
// Build:  cc -O2 -Wall -o skimmer skimmer.c -lSoapySDR -lfftw3f -lm
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include <SoapySDR/Device.h>
#include <SoapySDR/Formats.h>
#include <SoapySDR/Logger.h>

#include <fftw3.h>

#include <complex.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

//
// Defaults / limits
//

#define DEFAULT_DRIVER       "ic7760iq"
#define DEFAULT_FREQ_HZ      14025000.0   // 20m CW
#define DEFAULT_SPAN_HZ      10000.0      // Part 1 validation slice
#define MAX_SPAN_HZ          96000.0      // ceiling: 1.92e6/20, covers all CW
#define TARGET_HZ_PER_BIN    10.0         // resolution invariant (<=25 for CW)
#define READ_CHUNK           16384        // complex samples per Soapy read
#define DISPLAY_INTERVAL_S   0.1          // screen refresh cadence

//
// Globals (signal-driven stop only)
//

static volatile sig_atomic_t RUN = 1;

static void on_sigint(int sig)
{
	(void)sig;
	RUN = 0;
}

//
// Decimator state. Simple cascaded box-average per stage -- cheap anti-alias
// for a first cut. Refined to a proper FIR later; structure stays the same.
//

typedef struct {
	uint32_t factor;        // total integer decimation
	uint32_t phase;         // samples accumulated in current output sample
	float complex acc;      // running sum for the current output sample
} decimator;

static void decim_init(decimator *d, uint32_t factor)
{
	d->factor = factor ? factor : 1;
	d->phase  = 0;
	d->acc    = 0.0f + 0.0f * I;
}

//
// Feed one input sample. Returns true and writes *out when an output sample
// is ready (every `factor` inputs).
//

static bool decim_push(decimator *d, float complex in, float complex *out)
{
	d->acc += in;
	if (++d->phase >= d->factor) {
		*out     = d->acc / (float)d->factor;
		d->acc   = 0.0f + 0.0f * I;
		d->phase = 0;
		return true;
	}
	return false;
}

//
// Pick integer decimation so the working rate is an exact divisor of the
// device rate AND the resulting span is >= requested. Returns chosen factor;
// writes the actual achieved span via *work_rate.
//

static uint32_t pick_decimation(double dev_rate, double span_req, double *work_rate)
{
	// Largest factor whose resulting rate still covers the requested span.
	uint32_t best = 1;
	for (uint32_t f = 1; f <= 4096; f++) {
		double rate = dev_rate / (double)f;
		if (rate < span_req)
			break;                 // any larger f only narrows further
		if (((uint64_t)dev_rate % f) == 0)
			best = f;              // prefer exact integer divisors
	}
	*work_rate = dev_rate / (double)best;
	return best;
}

//
// FFT size from span + target resolution, rounded UP to a power of two so the
// achieved Hz/bin is at least as fine as requested.
//

static uint32_t fft_size_for(double work_rate, double target_hz_bin)
{
	double want = work_rate / target_hz_bin;
	uint32_t n = 256;
	while ((double)n < want && n < 65536)
		n <<= 1;
	return n;
}

//
// Hann window, precomputed.
//

static float *make_hann(uint32_t n)
{
	float *w = malloc(n * sizeof(*w));
	if (!w)
		return NULL;
	for (uint32_t i = 0; i < n; i++)
		w[i] = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * (float)i / (float)(n - 1)));
	return w;
}

//
// Terminal waterfall: map a magnitude (dB) row to a single line of glyphs,
// labelled with absolute Hz at left/centre/right. Redrawn in place.
//

static void draw_row(const float *mag_db, uint32_t n, double center_hz,
                     double work_rate, double floor_db, double span_db)
{
	static const char ramp[] = " .:-=+*#%@";
	const int levels = (int)sizeof(ramp) - 2;

	// FFT bin order is 0..N-1 = DC..+,then-..DC; remap to -N/2..+N/2 for display.
	putchar('\r');
	for (uint32_t col = 0; col < n; col++) {
		uint32_t bin = (col + n / 2) % n;     // shift so centre is mid-screen
		double v = (mag_db[bin] - floor_db) / span_db;
		int idx = (int)(v * levels + 0.5);
		if (idx < 0) idx = 0;
		if (idx > levels) idx = levels;
		putchar(ramp[idx]);
	}

	double lo = center_hz - work_rate / 2.0;
	double hi = center_hz + work_rate / 2.0;
	printf("  [%.3f | %.3f | %.3f kHz]",
	       lo / 1000.0, center_hz / 1000.0, hi / 1000.0);
	fflush(stdout);
}

//
// Usage
//

static void usage(const char *me)
{
	printf("usage: %s [opts]\n", me);
	printf("  -d DRIVER   Soapy driver (default: %s)\n", DEFAULT_DRIVER);
	printf("  -f HZ       centre frequency (default: %.0f)\n", DEFAULT_FREQ_HZ);
	printf("  -s HZ       span / decode width (default: %.0f, max %.0f)\n",
	       DEFAULT_SPAN_HZ, MAX_SPAN_HZ);
	printf("  -a ARGS     extra Soapy device args, e.g. band=sub\n");
	printf("  -h          this help\n");
}

int main(int argc, char **argv)
{
	const char *driver = DEFAULT_DRIVER;
	const char *extra  = NULL;
	double freq_hz     = DEFAULT_FREQ_HZ;
	double span_hz     = DEFAULT_SPAN_HZ;

	int opt;
	while ((opt = getopt(argc, argv, "d:f:s:a:h")) != -1) {
		switch (opt) {
		case 'd': driver  = optarg;            break;
		case 'f': freq_hz = atof(optarg);      break;
		case 's': span_hz = atof(optarg);      break;
		case 'a': extra   = optarg;            break;
		case 'h': usage(argv[0]); return 0;
		default:  usage(argv[0]); return 2;
		}
	}

	if (span_hz > MAX_SPAN_HZ) {
		fprintf(stderr, "span %.0f exceeds ceiling %.0f; clamping\n",
		        span_hz, MAX_SPAN_HZ);
		span_hz = MAX_SPAN_HZ;
	}

	signal(SIGINT, on_sigint);

	//
	// Open Soapy device by driver string. Build the args kwargs.
	//

	SoapySDRKwargs args = {0};
	SoapySDRKwargs_set(&args, "driver", driver);
	if (extra) {
		// extra is a single key=val for now (e.g. band=sub); split on '='.
		char buf[128];
		strncpy(buf, extra, sizeof(buf) - 1);
		buf[sizeof(buf) - 1] = '\0';
		char *eq = strchr(buf, '=');
		if (eq) {
			*eq = '\0';
			SoapySDRKwargs_set(&args, buf, eq + 1);
		}
	}

	SoapySDRDevice *sdr = SoapySDRDevice_make(&args);
	SoapySDRKwargs_clear(&args);
	if (!sdr) {
		fprintf(stderr, "SoapySDRDevice_make: %s\n", SoapySDRDevice_lastError());
		return 1;
	}

	double dev_rate = SoapySDRDevice_getSampleRate(sdr, SOAPY_SDR_RX, 0);
	if (dev_rate <= 0.0) {
		// Driver may report 0 before stream activation; use its first listed rate.
		size_t nrates = 0;
		double *rates = SoapySDRDevice_listSampleRates(sdr, SOAPY_SDR_RX, 0, &nrates);
		if (rates && nrates > 0)
			dev_rate = rates[0];
		free(rates);
	}
	if (dev_rate <= 0.0)
		dev_rate = 1920000.0;          // ic7760iq native fallback

	if (SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_RX, 0, freq_hz, NULL) != 0)
		fprintf(stderr, "setFrequency: %s\n", SoapySDRDevice_lastError());

	//
	// Derive the pipeline from span + resolution invariant.
	//

	double   work_rate;
	uint32_t decim   = pick_decimation(dev_rate, span_hz, &work_rate);
	uint32_t fftn    = fft_size_for(work_rate, TARGET_HZ_PER_BIN);
	double   hz_bin  = work_rate / (double)fftn;

	printf("device rate : %.0f Hz\n", dev_rate);
	printf("centre      : %.3f kHz\n", freq_hz / 1000.0);
	printf("span req    : %.0f Hz\n", span_hz);
	printf("decimation  : /%u  -> work rate %.1f Hz (achieved span)\n", decim, work_rate);
	printf("fft size    : %u  -> %.2f Hz/bin\n", fftn, hz_bin);
	printf("ctrl-c to stop.\n\n");

	//
	// FFT + window + buffers
	//

	float          *win   = make_hann(fftn);
	fftwf_complex  *fin    = fftwf_malloc(sizeof(fftwf_complex) * fftn);
	fftwf_complex  *fout   = fftwf_malloc(sizeof(fftwf_complex) * fftn);
	float          *magdb  = malloc(fftn * sizeof(*magdb));
	if (!win || !fin || !fout || !magdb) {
		fprintf(stderr, "alloc failed\n");
		return 1;
	}
	fftwf_plan plan = fftwf_plan_dft_1d((int)fftn, fin, fout, FFTW_FORWARD, FFTW_MEASURE);

	decimator dec;
	decim_init(&dec, decim);

	//
	// Soapy stream. Request CF32 from the API; the driver converts from its
	// native CS16 for us. Keeps the read loop in floats.
	//

	SoapySDRStream *st = SoapySDRDevice_setupStream(
	        sdr, SOAPY_SDR_RX, SOAPY_SDR_CF32, NULL, 0, NULL);
	if (!st) {
		fprintf(stderr, "setupStream: %s\n", SoapySDRDevice_lastError());
		return 1;
	}
	SoapySDRDevice_activateStream(sdr, st, 0, 0, 0);

	float complex *rxbuf = malloc(READ_CHUNK * sizeof(*rxbuf));
	uint32_t       filled = 0;          // decimated samples gathered into fin

	// Crude dynamic range for the display ramp; adapts slowly.
	double floor_db = -60.0, span_db = 60.0;

	while (RUN) {
		void   *bufs[1] = { rxbuf };
		int     flags   = 0;
		long long timens = 0;
		int n = SoapySDRDevice_readStream(sdr, st, bufs, READ_CHUNK,
		                                  &flags, &timens, 200000);
		if (n <= 0)
			continue;

		for (int i = 0; i < n; i++) {
			float complex dout;
			if (!decim_push(&dec, rxbuf[i], &dout))
				continue;

			fin[filled][0] = crealf(dout) * win[filled];
			fin[filled][1] = cimagf(dout) * win[filled];
			if (++filled < fftn)
				continue;

			// Full frame -> FFT -> magnitude dB
			fftwf_execute(plan);
			double fmin = 1e9, fmax = -1e9;
			for (uint32_t k = 0; k < fftn; k++) {
				float re = fout[k][0], im = fout[k][1];
				float p  = re * re + im * im;
				float db = 10.0f * log10f(p + 1e-12f);
				magdb[k] = db;
				if (db < fmin) fmin = db;
				if (db > fmax) fmax = db;
			}
			// Ease the display range toward the frame's actual range.
			floor_db = floor_db * 0.9 + fmin * 0.1;
			span_db  = span_db  * 0.9 + (fmax - fmin + 1.0) * 0.1;

			draw_row(magdb, fftn, freq_hz, work_rate, floor_db, span_db);
			filled = 0;
		}
	}

	printf("\nstopping.\n");

	SoapySDRDevice_deactivateStream(sdr, st, 0, 0);
	SoapySDRDevice_closeStream(sdr, st);
	SoapySDRDevice_unmake(sdr);

	fftwf_destroy_plan(plan);
	fftwf_free(fin);
	fftwf_free(fout);
	free(magdb);
	free(win);
	free(rxbuf);

	return 0;
}
