// Timing constraints for Gowin EDA
create_clock -name clk27 -period 37.037 -waveform {0 18.518} [get_ports {clk27}]
create_clock -name clk -period 16.276 -waveform {0 8.138} [get_ports {clk_ext}]
create_clock -name spi_sck -period 50 -waveform {0 25} [get_ports {spi_sck}]
set_clock_groups -asynchronous -group [get_clocks {clk27}] -group [get_clocks {clk}] -group [get_clocks {spi_sck}]
