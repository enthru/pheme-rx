# Gowin EDA build:  cd fpga && gw_sh gowin_build.tcl
# Output: fpga/impl/pnr/pheme_rx.fs
set_device GW2AR-LV18QN88C8/I7 -device_version C
add_file -type verilog src/sdr_top.v
add_file -type verilog src/ddc.v
add_file -type verilog src/cic_decim.v
add_file -type verilog src/sine_rom.v
add_file -type verilog src/async_fifo.v
add_file -type verilog src/spi_quad_slave.v
add_file -type verilog src/i2c_master.v
add_file -type cst tangnano20k.cst
add_file -type sdc sdr.sdc
set_option -top_module sdr_top
set_option -include_path {src}
set_option -output_base_name pheme_rx
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1
set_option -rw_check_on_ram 0
run all
