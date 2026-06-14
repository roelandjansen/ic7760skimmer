#
# cwskimmer
#

CC      = cc
CFLAGS  = -O2 -Wall -Wextra -MMD -MP -Iinclude
LDLIBS  = -lSoapySDR -lfftw3f -lm

#
# Default target: build the skimmer.
#

all: skimmer

#
# Decoder regression test -- no Soapy/FFTW, no hardware. Self-contained so it
# builds and runs without the skimmer sources present.
#

TEST_SRC = src/test_decode.c src/decode.c src/morse.c

test_decode: $(TEST_SRC)
	$(CC) $(CFLAGS) -o $@ $(TEST_SRC) -lm

test_chain: src/test_chain.c src/tones.c src/decode.c src/morse.c
	$(CC) $(CFLAGS) -o $@ src/test_chain.c src/tones.c src/decode.c src/morse.c -lm

check: test_decode test_chain
	./test_decode 22 99 0 "PARIS CQ DE PA3MET"
	./test_decode 30 20 0.15 "CQ TEST DE PA3MET K"
	./test_chain

#
# Full skimmer -- only builds once all module sources exist. Add sources to
# SKIMMER_SRC as they are written (fir, detect, tones, ui, main).
#

SKIMMER_SRC = $(wildcard src/main.c src/fir.c src/detect.c \
                         src/tones.c src/ui.c src/decode.c src/morse.c)
SKIMMER_OBJ = $(SKIMMER_SRC:.c=.o)
SKIMMER_DEP = $(SKIMMER_OBJ:.o=.d)

skimmer: $(SKIMMER_OBJ)
	$(CC) $(CFLAGS) -o $@ $(SKIMMER_OBJ) $(LDLIBS)

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

clean:
	rm -f skimmer test_decode test_chain src/*.o src/*.d

-include $(SKIMMER_DEP)

.PHONY: all clean check
