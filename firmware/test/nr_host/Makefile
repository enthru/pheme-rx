SRC = ../../src
all:
	mkdir -p out
	g++ -O2 -std=gnu++17 -I$(SRC) test.cpp $(SRC)/nr.cpp $(SRC)/notch.cpp $(SRC)/dsp.cpp -o out/nrtest
	cd out && ./nrtest $(ARGS)
