SRC = ../../src
FS ?= ../../../fpga/build/sdr_top.fs
all:
	mkdir -p out
	g++ -O2 -std=gnu++17 -I$(SRC) main.cpp $(SRC)/fs_image.cpp -o out/fs_image
	out/fs_image $(FS) out/img.bin
	python3 ref.py $(FS) out/ref.bin
	cmp out/img.bin out/ref.bin && echo "fs_image: matches the reference"
	head -c 100 $(FS) > out/short.fs; ! out/fs_image out/short.fs out/x.bin
	printf '11111111\n0101x101\n' > out/bad.fs; ! out/fs_image out/bad.fs out/x.bin
	sed 's/^0000011000000000000000000000000000000000000000000000100000011011$$/0000011000000000000000000000000000000000000000000100100000011011/' $(FS) > out/wrongid.fs; ! out/fs_image out/wrongid.fs out/x.bin
