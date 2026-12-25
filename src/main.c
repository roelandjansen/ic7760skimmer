// main.c  --  CW skimmer, Part 2: live local decode with frequencies.
//
// Pipeline:
//   Soapy CF32 @ dev_rate
//     -> FIR decimate to work_rate (narrow slice, centred on tuned freq)
//        -> per decimated sample:
//           (a) accumulate into an FFT frame; on a full frame, run detect()
//               to spawn/retire tones by absolute Hz (hysteresis);
//           (b) push the sample to the tone pool, whose per-tone complex
//               Goertzels extract keying envelopes that drive the CW decoders.
//     -> periodically render the active-tone table.
//
// Eats SoapySDR only (driver=ic7760iq by default). No driver headers.
//
// Build:  see Makefile  (cc ... -lSoapySDR -lfftw3f -lm)
//
// SPDX-License-Identifier: GPL-3.0-or-later

#include <SoapySDR/Device.h>
#include <SoapySDR/Errors.h>
#include <SoapySDR/Formats.h>

#include <fftw3.h>

#include <complex.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "fir.h"
#include "detect.h"
#include "tones.h"
#include "ui.h"

//
// Defaults / limits
//

#define DEFAULT_DRIVER       "ic7760iq"
#define DEFAULT_FREQ_HZ      14025000.0
#define DEFAULT_SPAN_HZ      10000.0
#define MIN_SPAN_HZ          100.0
#define MAX_SPAN_HZ          96000.0
#define MAX_FREQ_HZ          1e11
#define TARGET_HZ_PER_BIN    10.0
#define READ_CHUNK           16384
#define FIR_TAPS             127
#define DET_MAX_EVENTS       64
#define DET_UNSEEN_FRAMES    12     // retire a tone unseen by peaks this long
#define UI_INTERVAL_MS       150

static volatile sig_atomic_t RUN = 1;
static void on_stop(int s) { (void)s; RUN = 0; }

//
// Monotonic milliseconds for age/eviction/UI cadence.
//

static uint64_t now_ms(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

//
// Pick integer decimation: largest exact divisor of dev_rate whose resulting
// rate still covers the requested span.
//

static uint32_t pick_decimation(double dev_rate, double span_req, double *work_rate)
{
	uint32_t best = 1;
	for (uint32_t f = 1; f <= 4096; f++) {
		double rate = dev_rate / (double)f;
		if (rate < span_req)
			break;
		if (((uint64_t)dev_rate % f) == 0)
			best = f;
	}
	*work_rate = dev_rate / (double)best;
	return best;
}

static uint32_t fft_size_for(double work_rate, double target_hz_bin)
{
	double want = work_rate / target_hz_bin;
	uint32_t n = 256;
	while ((double)n < want && n < 65536)
		n <<= 1;
	return n;
}

static void usage(const char *me)
{
	printf("usage: %s [opts]\n", me);
	printf("  -d DRIVER   Soapy driver (default: %s)\n", DEFAULT_DRIVER);
	printf("  -f HZ       centre frequency (default: %.0f)\n", DEFAULT_FREQ_HZ);
	printf("  -s HZ       span / decode width (default: %.0f, %.0f to %.0f)\n",
	       DEFAULT_SPAN_HZ, MIN_SPAN_HZ, MAX_SPAN_HZ);
	printf("  -a K=V      extra Soapy device arg (e.g. band=sub)\n");
	printf("  -v          verbose diagnostics to stderr (no table)\n");
	printf("  -h          this help\n");
}

int main(int argc, char **argv)
{
	const char *driver = DEFAULT_DRIVER;
	const char *extra  = NULL;
	double freq_hz     = DEFAULT_FREQ_HZ;
	double span_hz     = DEFAULT_SPAN_HZ;
	bool   verbose     = false;

	int opt;
	while ((opt = getopt(argc, argv, "d:f:s:a:vh")) != -1) {
		switch (opt) {
		case 'd': driver  = optarg;       break;
		case 'f': freq_hz = atof(optarg); break;
		case 's': span_hz = atof(optarg); break;
		case 'a': extra   = optarg;       break;
		case 'v': verbose = true;         break;
		case 'h': usage(argv[0]); return 0;
		default:  usage(argv[0]); return 2;
		}
	}
	// Written so that a NaN fails too.
	if (!(span_hz >= MIN_SPAN_HZ)) {
		fprintf(stderr, "-s: span must be at least %.0f Hz\n", MIN_SPAN_HZ);
		return 2;
	}
	if (span_hz > MAX_SPAN_HZ)
		span_hz = MAX_SPAN_HZ;
	if (!(freq_hz > 0.0 && freq_hz <= MAX_FREQ_HZ)) {
		fprintf(stderr, "-f: not a usable frequency\n");
		return 2;
	}

	signal(SIGINT, on_stop);
	signal(SIGTERM, on_stop);

	//
	// Open Soapy device by string.
	//

	SoapySDRKwargs args = {0};
	SoapySDRKwargs_set(&args, "driver", driver);
	if (extra) {
		char buf[128];
		strncpy(buf, extra, sizeof(buf) - 1);
		buf[sizeof(buf) - 1] = '\0';
		char *eq = strchr(buf, '=');
		if (eq) { *eq = '\0'; SoapySDRKwargs_set(&args, buf, eq + 1); }
	}
	SoapySDRDevice *sdr = SoapySDRDevice_make(&args);
	SoapySDRKwargs_clear(&args);
	if (!sdr) {
		fprintf(stderr, "SoapySDRDevice_make: %s\n", SoapySDRDevice_lastError());
		return 1;
	}

	double dev_rate = SoapySDRDevice_getSampleRate(sdr, SOAPY_SDR_RX, 0);
	if (dev_rate <= 0.0) {
		size_t nr = 0;
		double *r = SoapySDRDevice_listSampleRates(sdr, SOAPY_SDR_RX, 0, &nr);
		if (r && nr > 0) dev_rate = r[0];
		free(r);
	}
	if (dev_rate <= 0.0)
		dev_rate = 1920000.0;

	if (SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_RX, 0, freq_hz, NULL) != 0)
		fprintf(stderr, "setFrequency: %s\n", SoapySDRDevice_lastError());

	//
	// Derive the pipeline from span + resolution.
	//

	double   work_rate;
	uint32_t decim  = pick_decimation(dev_rate, span_hz, &work_rate);
	uint32_t fftn   = fft_size_for(work_rate, TARGET_HZ_PER_BIN);

	fprintf(stderr, "dev %.0f Hz  centre %.3f kHz  span %.0f  /%u -> %.0f Hz  fft %u (%.2f Hz/bin)\n",
	        dev_rate, freq_hz / 1000.0, span_hz, decim, work_rate, fftn,
	        work_rate / fftn);

	//
	// DSP state.
	//

	fir_decimator fir;
	if (fir_init(&fir, decim, FIR_TAPS) != 0) {
		fprintf(stderr, "fir_init failed\n");
		return 1;
	}

	detector det;
	if (detect_init(&det, fftn, freq_hz, work_rate) != 0) {
		fprintf(stderr, "detect_init failed\n");
		return 1;
	}

	tone_pool pool;
	tones_init(&pool, freq_hz, work_rate, span_hz);

	//
	// FFT over the decimated stream (detection only).
	//

	float          *win   = malloc(fftn * sizeof(*win));
	fftwf_complex  *fin    = fftwf_malloc(sizeof(fftwf_complex) * fftn);
	fftwf_complex  *fout   = fftwf_malloc(sizeof(fftwf_complex) * fftn);
	float          *magdb  = malloc(fftn * sizeof(*magdb));
	det_peak        peaks[DET_MAX_EVENTS];
	uint64_t        frame_no = 0;
	if (!win || !fin || !fout || !magdb) {
		fprintf(stderr, "alloc failed\n");
		return 1;
	}
	// 4-term Blackman-Harris window. Its ~-92 dB sidelobes (vs Hann's ~-31 dB)
	// confine a strong carrier to a few bins instead of letting its spectral
	// leakage ring across the whole slice above the detection threshold, which
	// was spawning many junk tones on one strong signal's sidelobes.
	for (uint32_t i = 0; i < fftn; i++) {
		double x = 2.0 * M_PI * i / (fftn - 1);
		win[i] = (float)(0.35875
		               - 0.48829 * cos(x)
		               + 0.14128 * cos(2.0 * x)
		               - 0.01168 * cos(3.0 * x));
	}
	fftwf_plan plan = fftwf_plan_dft_1d((int)fftn, fin, fout, FFTW_FORWARD, FFTW_MEASURE);
	if (!plan) {
		fprintf(stderr, "fftwf_plan_dft_1d failed\n");
		return 1;
	}

	//
	// Soapy stream (CF32; driver converts from native CS16).
	//

	SoapySDRStream *st = SoapySDRDevice_setupStream(
	        sdr, SOAPY_SDR_RX, SOAPY_SDR_CF32, NULL, 0, NULL);
	if (!st) {
		fprintf(stderr, "setupStream: %s\n", SoapySDRDevice_lastError());
		return 1;
	}

	float complex *rxbuf = malloc(READ_CHUNK * sizeof(*rxbuf));
	if (!rxbuf) {
		fprintf(stderr, "alloc failed\n");
		return 1;
	}
	int rc = SoapySDRDevice_activateStream(sdr, st, 0, 0, 0);
	if (rc != 0) {
		fprintf(stderr, "activateStream: %s\n", SoapySDR_errToStr(rc));
		return 1;
	}

	uint32_t fftfill = 0;
	uint64_t last_ui = 0;
	int      status  = 0;

	printf("\033[2J");   // clear once at start

	while (RUN) {
		void *bufs[1] = { rxbuf };
		int flags = 0; long long tns = 0;
		int n = SoapySDRDevice_readStream(sdr, st, bufs, READ_CHUNK,
		                                  &flags, &tns, 200000);
		// A timeout, a gap or a damaged packet passes; any other error (the
		// device is gone, the stream has ended) stays, so going on would spin.
		if (n < 0 && n != SOAPY_SDR_TIMEOUT && n != SOAPY_SDR_OVERFLOW
		    && n != SOAPY_SDR_CORRUPTION) {
			fprintf(stderr, "\nreadStream: %s\n", SoapySDR_errToStr(n));
			status = 1;
			break;
		}
		if (n <= 0)
			continue;

		uint64_t t = now_ms();

		for (int i = 0; i < n; i++) {
			float complex dout;
			if (!fir_push(&fir, rxbuf[i], &dout))
				continue;

			// (b) drive the tone pool / decoders every decimated sample.
			tones_push(&pool, dout, t);

			// (a) accumulate an FFT frame for detection.
			fin[fftfill][0] = crealf(dout) * win[fftfill];
			fin[fftfill][1] = cimagf(dout) * win[fftfill];
			if (++fftfill < fftn)
				continue;
			fftfill = 0;

			fftwf_execute(plan);
			for (uint32_t k = 0; k < fftn; k++) {
				float re = fout[k][0], im = fout[k][1];
				magdb[k] = 10.0f * log10f(re * re + im * im + 1e-12f);
			}

			// Stateless reconciliation: the detector reports the current signal
			// peaks; the pool (single source of truth) is updated against them.
			frame_no++;
			uint32_t np = detect_frame(&det, magdb, peaks, DET_MAX_EVENTS);
			for (uint32_t pk = 0; pk < np; pk++)
				tones_observe_peak(&pool, peaks[pk].freq_hz, peaks[pk].bin,
				                   frame_no, t);
			// Retire tones not backed by a peak for a short while (signal gone).
			tones_retire_unseen(&pool, frame_no, DET_UNSEEN_FRAMES);
		}

		if (t - last_ui >= UI_INTERVAL_MS) {
			// Cull false spawns (noise/birdies that never became real CW).
			uint32_t culled[DET_MAX_EVENTS];
			uint32_t nc = tones_cull(&pool, t, culled, DET_MAX_EVENTS);
			if (verbose)
				for (uint32_t c = 0; c < nc; c++)
					fprintf(stderr, "[CULL] bin %u (never locked)\n", culled[c]);

			if (verbose) {
				uint32_t live = 0;
				for (uint32_t i = 0; i < pool.cap; i++)
					if (pool.items[i].used) live++;

				// Print only when the tone count changes, so the log shows
				// transitions (spawn/retire/clear) instead of a flood.
				static uint32_t prev_live = 0xffffffff;
				if (live != prev_live) {
					fprintf(stderr, "[%llus] tones=%u\n",
					        (unsigned long long)(t / 1000), live);
					for (uint32_t i = 0; i < pool.cap; i++) {
						tone *tt = &pool.items[i];
						if (!tt->used)
							continue;
						fprintf(stderr,
						    "    tone bin=%u %.3fkHz st=%s wpm=%.1f chars=%u txt='%s'\n",
						    tt->bin, tt->freq_hz / 1000.0,
						    tt->dec.state == DEC_LOCKED ? "LK" : "..",
						    tt->dec.wpm, tt->decoded_chars, tt->text);
					}
					prev_live = live;
				}
			} else {
				ui_render(&pool, freq_hz, t);
			}
			last_ui = t;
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
	fir_free(&fir);
	detect_free(&det);

	return status;
}
