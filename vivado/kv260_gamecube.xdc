# AMD Kria KV260 Timing & Soft Floorplanning Constraints for GameCube_KriSTer (100% PL)
# Wave 3 B.4:
#   - Do NOT put pl_clk0 in set_clock_groups -asynchronous: sc_ctrl carries its own Xilinx XPM CDC
#     set_max_delay -datapath_only and set_bus_skew constraints between clk_pl_0 and gc_mmcm.
#     Removing pl_clk0 eliminates all 5x TIMING-24 and 2x TIMING-47 overrides!
#   - Do NOT put gc_mmcm and aud_mmcm (both from u_mmcm_gc) in set_clock_groups -asynchronous
#     (avoids TIMING-47); instead apply point-to-point set_max_delay -datapath_only ONLY on the
#     verified audio toggle-CDC registers inside u_dp_scaler.
#   - Between genuinely async gc_mmcm (pl_clk0 -> u_mmcm_gc) and dp_mmcm (pl_clk1 -> u_mmcm_dp),
#     bound CDC datapath delay to 1 clk_dp period (6.734 ns) so multi-bit XFB descriptor & CRC
#     payloads settle well before their 2-FF toggle synchronizers capture them.
#   - ZERO false paths or multicycle paths on any core (CPU/GX/DSP/MI/EXI/DP) datapath!

# 1. clk_gc -> clk_aud verified toggle CDC in u_dp_scaler (135 MHz -> 24.545 MHz)
set_max_delay -datapath_only 7.407 \
  -from [get_cells -quiet -hier -filter {NAME =~ *u_dp_scaler/aud_tgl_reg* || NAME =~ *u_dp_scaler/hold_l_reg* || NAME =~ *u_dp_scaler/hold_r_reg*}] \
  -to   [get_cells -quiet -hier -filter {NAME =~ *u_dp_scaler/tgl_a_reg* || NAME =~ *u_dp_scaler/a_l_reg* || NAME =~ *u_dp_scaler/a_r_reg*}]

# 2. clk_gc <-> clk_dp genuinely asynchronous domains (separate MMCMs on pl_clk0 vs pl_clk1)
set_max_delay -datapath_only 6.734 \
  -from [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_gc/CLKOUT0}]] \
  -to   [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_dp/CLKOUT0}]]
set_max_delay -datapath_only 6.734 \
  -from [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_dp/CLKOUT0}]] \
  -to   [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_mmcm_gc/CLKOUT0}]]

# 3. Soft XCK26 floorplanning pblocks (IS_SOFT TRUE allows placer spillover safely; zero hard-box congestion)
# XCK26 die topology:
#   Col X0: PS8 (X0Y1..Y3), 576 DSP48E2, 0 BRAM, 0 URAM
#   Col X1: 48 RAMB36, 576 DSP48E2, 0 URAM, u_mmcm_gc (X1Y3) & u_mmcm_dp (X1Y1)
#   Col X2: ALL 64 URAM288 (16/row in X2Y0..X2Y3), 96 RAMB36, 96 DSP48E2

# EFB (56 URAM288 + DSPs): span X1Y0..X2Y3 so all 56 URAMs fit without overutilization and DSPs stay out of X0
create_pblock pblock_efb
resize_pblock pblock_efb -add {CLOCKREGION_X1Y0:CLOCKREGION_X2Y3}
set_property IS_SOFT TRUE [get_pblocks pblock_efb]
add_cells_to_pblock pblock_efb [get_cells -quiet -hier -filter {NAME =~ *u_gamecube/u_gx_efb}]

# L2 cache (8 URAM288 + 3.5 BRAM36): anchor near top URAM column X1Y3..X2Y3
create_pblock pblock_l2
resize_pblock pblock_l2 -add {CLOCKREGION_X1Y3:CLOCKREGION_X2Y3}
set_property IS_SOFT TRUE [get_pblocks pblock_l2]
add_cells_to_pblock pblock_l2 [get_cells -quiet -hier -filter {NAME =~ *u_gamecube/u_l2_cache}]

# PS8 HP0/HP2/HP3 fabric masters (u_mi, u_wgp: 0 BRAM/URAM): keep adjacent to PS8 in X0Y1..X0Y3
create_pblock pblock_ps_io
resize_pblock pblock_ps_io -add {CLOCKREGION_X0Y1:CLOCKREGION_X0Y3}
set_property IS_SOFT TRUE [get_pblocks pblock_ps_io]
add_cells_to_pblock pblock_ps_io [get_cells -quiet -hier -filter {NAME =~ *u_gamecube/u_mi || NAME =~ *u_gamecube/u_wgp}]

# DP scaler (2 RAMB36E2 + 6 DSP48E2, HP1 master): span X0Y1..X1Y3 for BRAM column X1 + PS8 HP1 proximity
create_pblock pblock_dp_scaler
resize_pblock pblock_dp_scaler -add {CLOCKREGION_X0Y1:CLOCKREGION_X1Y3}
set_property IS_SOFT TRUE [get_pblocks pblock_dp_scaler]
add_cells_to_pblock pblock_dp_scaler [get_cells -quiet -hier -filter {NAME =~ *u_top/u_dp_scaler}]

# Gekko CPU + FPU + L1 caches: anchor in X0Y0..X1Y2 adjacent to u_mi/HP0 and RAMB36_X0
create_pblock pblock_gekko
resize_pblock pblock_gekko -add {CLOCKREGION_X0Y0:CLOCKREGION_X1Y2}
set_property IS_SOFT TRUE [get_pblocks pblock_gekko]
add_cells_to_pblock pblock_gekko [get_cells -quiet -hier -filter {NAME =~ *u_gamecube/u_gekko}]
