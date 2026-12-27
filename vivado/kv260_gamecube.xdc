# AMD Kria KV260 Timing Constraints for GameCube_KriSTer (100% PL)
# Wave 1 S1b: Asynchronous groups ONLY between genuinely async clock domains:
#   - clk_gc  (u_mmcm_gc/CLKOUT0, 81 MHz: CPU/GX/MI/HP0/HP2/HP3)
#   - clk_aud (u_mmcm_gc/CLKOUT1, 24.545 MHz: DP Live Audio, 10:33 non-integer ratio -> toggle CDC)
#   - clk_dp  (u_mmcm_dp/CLKOUT0, 148.5 MHz: DP 1080p60 Scaler/HP1, separate MMCM -> handshake CDC)
#   - pl_clk0 (100 MHz: PS M_AXI_HPM0_LPD -> sc_ctrl)
# No blanket -include_generated_clocks so synchronous derived MMCM clocks remain strictly timed!
set_clock_groups -asynchronous \
  -group [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_gc/CLKOUT0}]] \
  -group [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_gc/CLKOUT1}]] \
  -group [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_dp/CLKOUT0}]] \
  -group [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *zynq_ps*/pl_clk0}]]
