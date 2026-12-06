# Initial engineering target: 10 MHz, synchronous external byte interface.
create_clock -name clk -period 100 [get_ports clk]
set_clock_uncertainty 0.25 [get_clocks clk]
set_clock_transition 0.15 [get_clocks clk]
set_input_delay 20 -clock clk [get_ports {ena ui_in[*] uio_in[*]}]
set_output_delay 20 -clock clk [all_outputs]
set_driving_cell -lib_cell gf180mcu_fd_sc_mcu7t5v0__inv_1 -pin ZN [get_ports {ena ui_in[*] uio_in[*]}]
set_driving_cell -lib_cell gf180mcu_fd_sc_mcu7t5v0__inv_4 -pin ZN [get_ports clk]
set_load 0.07291 [all_outputs]
set_max_fanout 10 [current_design]
# rst_n only drives the asynchronous pins of the two release synchronizer flops.
# Recovery/removal from the synchronized internal reset remains timed.
set_false_path -from [get_ports rst_n]
