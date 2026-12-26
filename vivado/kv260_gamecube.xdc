# AMD Kria KV260 Timing Constraints for GameCube_KriSTer (100% PL)
set_clock_groups -asynchronous \
  -group [get_clocks -quiet -include_generated_clocks -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_gc/CLKOUT0}]] \
  -group [get_clocks -quiet -include_generated_clocks -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_gc/CLKOUT1}]] \
  -group [get_clocks -quiet -include_generated_clocks -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_dp/CLKOUT0}]] \
  -group [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *zynq_ps*/pl_clk0}]]
