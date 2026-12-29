# Host test of the FT8 chain: make wav (once: fetches the ft8_lib test recordings); make run [IMAGE=20] [NOISE=-200]
# V=1 prints every decode (* = not in the WSJT-X reference list)
L = ../../lib/ft8lib/src
CSRC = $(wildcard $(L)/ft8/*.c) $(L)/fft/kiss_fft.c
WAV ?= $(wildcard wav/*.wav wav/*/*.wav)
IMAGE ?= 20
NOISE ?= -200
out/ft8test: test.cpp ../../src/ft8_rx.cpp ../../src/ft8_rx.h $(CSRC)
	@mkdir -p out
	gcc -O2 -c -I$(L) $(CSRC)
	g++ -O2 -std=gnu++17 -I../../src -I$(L) test.cpp ../../src/ft8_rx.cpp *.o -lm -o $@
	@rm -f *.o
run: out/ft8test
	@for w in $(WAV); do ./out/ft8test $$w $(IMAGE) $(NOISE); done
wav:
	rm -rf out/ft8_lib && git clone -q --depth 1 https://github.com/kgoba/ft8_lib.git out/ft8_lib
	mkdir -p wav && cp -r out/ft8_lib/test/wav/* wav/ && rm -rf out/ft8_lib
.PHONY: run wav
