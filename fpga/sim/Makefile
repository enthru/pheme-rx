# Runs with a local iverilog, or inside docker:  make DOCKER=1
SRC = ../src/sdr_top.v ../src/ddc.v ../src/cic_decim.v ../src/cic_decim_var.v ../src/cfir_dec2.v ../src/ch_fir.v ../src/fm_demod.v ../src/nb_wide.v ../src/sine_rom.v \
      ../src/async_fifo.v ../src/spi_quad_slave.v ../src/i2c_master.v gowin_stubs.v tb_sdr.v
ifeq ($(DOCKER),1)
RUN = docker run --rm --network none -u $(shell id -u):$(shell id -g) -v $(abspath ..):/w -w /w/sim pheme-rx-sim
endif

all:
	$(RUN) iverilog -g2012 -o tb_i2c.vvp ../src/i2c_master.v tb_i2c.v
	$(RUN) vvp -n tb_i2c.vvp | tee i2c_out.txt
	grep -q 'i2c: OK' i2c_out.txt
	$(RUN) iverilog -g2012 -I../src -o tb_flash.vvp $(filter-out tb_sdr.v,$(SRC)) tb_flash.v
	$(RUN) vvp -n tb_flash.vvp | tee flash_out.txt
	grep -q 'flash bridge: OK' flash_out.txt
	$(RUN) iverilog -g2012 -I../src -o tb_sdr.vvp $(SRC)
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7112000 | tee sdr_out.txt
	grep -q 'levels: OK' sdr_out.txt
	python3 check_iq.py iq_out.txt 12000
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7112000 +amp=2100 | tee sdr_out.txt
	grep -q 'levels: OK' sdr_out.txt
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7045000
	python3 check_iq.py iq_out.txt -55000
	$(RUN) vvp -n tb_sdr.vvp +test_hz=7130000
	python3 check_iq.py iq_out.txt 30000
	python3 gen_taps.py 200 2600
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7112000 +ch_hz=7110000 +fir_sh=$$(cat shift.txt)
	python3 check_iq.py iq_out.txt 2000 48000
	python3 check_ch.py iq_out.txt 2000 pass
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7108000 +ch_hz=7110000 +fir_sh=$$(cat shift.txt)
	python3 check_ch.py iq_out.txt -2000 reject
	python3 gen_taps.py 450 950
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7110700 +ch_hz=7110000 +fir_sh=$$(cat shift.txt)
	python3 check_ch.py iq_out.txt 700 pass
	python3 gen_taps.py -3000 3000
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7111000 +ch_hz=7110000 +amp=20 +imp=1 +fir_sh=$$(cat shift.txt) | tee sdr_out.txt
	grep -q 'levels: OK' sdr_out.txt
	python3 check_iq.py iq_out.txt 1000 48000 resid 0
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7111000 +ch_hz=7110000 +amp=20 +imp=1 +nb=8 +hold=16 +fir_sh=$$(cat shift.txt)
	python3 check_iq.py iq_out.txt 1000 48000 resid -46
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7111000 +ch_hz=7110000 +amp=20 +step=1 +nb=8 +hold=16 +fir_sh=$$(cat shift.txt)
	python3 check_iq.py iq_out.txt 1000 48000
	python3 gen_taps.py -90000 90000 240000
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7120000 +ch_hz=7110000 +wfm=1 +fm_dev=75000 +fm_hz=1000 +fir_sh=$$(cat shift.txt)
	python3 check_fm.py iq_out.txt 1000 75000 10000
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7110000 +ch_hz=7110000 +amp=10 +wfm=1 +fm_dev=40000 +fm_hz=3000 +fir_sh=$$(cat shift.txt)
	python3 check_fm.py iq_out.txt 3000 40000 0
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7110000 +ch_hz=7110000 +wfm=1 +fm_dev=3000 +fm_hz=58000 +fir_sh=$$(cat shift.txt)
	python3 check_rds.py iq_out.txt 1000 3000
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7250000
	python3 check_iq.py iq_out.txt -90000 240000 absent
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7250000 +zoom=0
	python3 check_iq.py iq_out.txt 150000 480000
	$(RUN) vvp -n tb_sdr.vvp +tone_hz=7105000 +zoom=4
	python3 check_iq.py iq_out.txt 5000 30000

clean:
	rm -f tb_sdr.vvp iq_out.txt taps.hex shift.txt
