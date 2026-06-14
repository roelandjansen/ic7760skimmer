# Build / install dependencies

The skimmer needs **SoapySDR** and **FFTW (single precision)** development
packages, plus a C compiler and make. It links `-lSoapySDR -lfftw3f -lm`.

The IC-7760 driver (`ic7760iq`) is a separate, runtime dependency: install it
as a SoapySDR module so the skimmer can find it by string. It is NOT a build
dependency of the skimmer — any Soapy source (RTL-SDR, file) builds and runs
the skimmer without it.

## openSUSE Tumbleweed / SLES 15

    zypper in gcc make soapy-sdr-devel fftw3-devel

> SLES 15: SoapySDR lives in the openSUSE hardware / SDR repos, not the base
> product. If `soapy-sdr-devel` is not found, add the relevant openSUSE repo or
> build SoapySDR from source first.

## RHEL 8 (EPEL)

    dnf install -y epel-release
    dnf install -y gcc make SoapySDR-devel fftw-devel

> RHEL package is `fftw-devel` (provides the float variant `libfftw3f`), not
> `fftw3-devel`. SoapySDR is in EPEL.

## Ubuntu 22.04 / 24.x

    apt update
    apt install -y build-essential libsoapysdr-dev libfftw3-dev

## Verify the headers resolved

    pkg-config --exists SoapySDR && echo "soapy: ok"
    pkg-config --cflags fftw3f   && echo "fftw3f: ok"

## Build

    make

## Verify the driver is visible at runtime (optional, needs ic7760iq installed)

    SoapySDRUtil --find="driver=ic7760iq"

If that lists the device, the skimmer's `-d ic7760iq` (default) will find it.
