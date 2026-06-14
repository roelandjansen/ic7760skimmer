# cwskimmer

A CW skimmer that consumes a **SoapySDR** source, decodes Morse, shows decodes
locally, and (later) feeds an RBN-style aggregator.

## Dependency model

This program depends on **SoapySDR only** (`-lSoapySDR`). It does not build or
link against any specific radio driver. It opens a source by device string —
intended `driver=ic7760iq`, but any Soapy CS16/CF32 source works (an RTL-SDR or
a file source will do for testing). The coupling to the IC-7760 driver is
**runtime, by string**, exactly like GQRX's — install the driver as a Soapy
module, and the skimmer finds it via Soapy's device factory. No source-level
dependency between the two repos exists or should be created.

## Build

    make

Requires SoapySDR and FFTW (single precision) development packages:

    # openSUSE / SLES
    zypper in soapy-sdr-devel fftw3-devel

## Part 1 scope (this revision)

Ingest and visualisation only — **no CW decode yet**. Proves the
RF -> decimate -> FFT -> screen path is correct against GQRX before any Morse
logic is written.

    ./skimmer -f 14025000 -s 10000

`-s/--span` drives the pipeline: decimation and FFT size are derived to hold a
target Hz/bin (resolution is the invariant, not FFT size). Span ceiling is
96 kHz — covers every amateur CW segment (widest is ~70 kHz on 20/15/10m) with
margin. There is deliberately no wider/multiband mode: the IC-7760 I/Q is
single-band by construction, so a 192 kHz channelizer would only decode empty
spectrum.

Validate by tuning to a known carrier and confirming the peak lands at the
correct absolute Hz, cross-checked against GQRX on the same rig.

## Roadmap

- **Part 1** — Soapy ingest, decimate, FFT, on-screen Hz-labelled bins. *(here)*
- **Part 2** — CW decode (adaptive threshold + WPM), per-tone, local table.
- **Part 3** — RBN-style spot line formatting + local cluster listener.
- **Part 4** — outbound upload to aggregator (opt-in, off by default).

## Clean-room note

DSP and the spot/aggregator protocol are implemented from public specifications
and standard signal-processing technique, not from disassembly of any existing
skimmer product. See CLEANROOM.md.
