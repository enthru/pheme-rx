SRC = ../../src
all:
	mkdir -p out
	g++ -O2 -std=gnu++17 -I$(SRC) test.cpp $(SRC)/rds.cpp -o out/rdstest
	cd out && ./rdstest
