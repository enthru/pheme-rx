SRC = ../../src
all:
	mkdir -p out
	g++ -O1 -std=gnu++17 -Istubs -I$(SRC) preview.cpp $(SRC)/ui.cpp $(SRC)/canvas.cpp $(SRC)/dsp.cpp $(SRC)/nr.cpp $(SRC)/notch.cpp $(SRC)/selftest.cpp $(SRC)/rds.cpp -o out/preview
	cd . && out/preview
	python3 -c "import glob; from PIL import Image; [Image.open(p).resize((960,544), Image.NEAREST).save(p[:-4]+'.png') for p in glob.glob('out/*.ppm')]"
