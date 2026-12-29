# Vivado 2024.1 Full KV260 Bitstream Build for GameCube_KriSTer (100% PL DOL-001)
set script_dir [file dirname [file normalize [info script]]]
set repo_dir   [file normalize "$script_dir/.."]
set build_dir  [expr {[info exists ::env(GC_BUILD_DIR)] ? $::env(GC_BUILD_DIR) : "$repo_dir/build_kv260"}]
set proj_name "gamecube_kv260"
set part_name "xck26-sfvc784-2LV-c"
set jobs      [expr {[info exists ::env(GC_JOBS)] ? $::env(GC_JOBS) : 4}]
set impl_strat     [expr {[info exists ::env(GC_IMPL_STRATEGY)] ? $::env(GC_IMPL_STRATEGY) : "Performance_Explore"}]
set post_route_po  [expr {[info exists ::env(GC_POST_ROUTE_PHYS_OPT)] ? $::env(GC_POST_ROUTE_PHYS_OPT) : 0}]
set opt_directive  [expr {[info exists ::env(GC_OPT_DIRECTIVE)] ? $::env(GC_OPT_DIRECTIVE) : "ExploreWithRemap"}]
set synth_retiming [expr {[info exists ::env(GC_SYNTH_RETIMING)] ? $::env(GC_SYNTH_RETIMING) : 0}]
# Wave 3 full-chip 135 MHz build: kv260_gamecube_bd_wrapper.v instantiates GC_CLK_DIV=6 (810/6 = 135.000 MHz,
# FREQ_HZ 135000000); 108 MHz (GC_CLK_DIV=7) and 81 MHz (GC_CLK_DIV=10) presets remain intact in bd_top.
# Set GC_SYNTH_RETIMING=1 to enable synth_design -retiming once all lanes verify async-reset-free datapaths.

file mkdir $build_dir
create_project -force $proj_name $build_dir -part $part_name
catch { set_property board_part xilinx.com:kv260_som:part0:1.4 [current_project] }
set_param general.maxThreads $jobs

set rtl_files [list \
  "$repo_dir/rtl/common/gc_types_pkg.sv" \
  "$repo_dir/rtl/gekko/gekko_fpu_ps.sv" \
  "$repo_dir/rtl/gekko/gekko_wgp.sv" \
  "$repo_dir/rtl/gekko/gekko_l1_brams.sv" \
  "$repo_dir/rtl/gekko/gekko_l2_cache.sv" \
  "$repo_dir/rtl/gekko/gekko_cpu.sv" \
  "$repo_dir/rtl/flipper/ps_gekko_bridge.sv" \
  "$repo_dir/rtl/flipper/flipper_pi.sv" \
  "$repo_dir/rtl/flipper/flipper_mi.sv" \
  "$repo_dir/rtl/flipper/flipper_vi.sv" \
  "$repo_dir/rtl/flipper/flipper_si.sv" \
  "$repo_dir/rtl/flipper/flipper_ai.sv" \
  "$repo_dir/rtl/flipper/flipper_dsp_core.sv" \
  "$repo_dir/rtl/flipper/flipper_dsp.sv" \
  "$repo_dir/rtl/flipper/flipper_exi_dma.sv" \
  "$repo_dir/rtl/flipper/flipper_di_dma.sv" \
  "$repo_dir/rtl/flipper/flipper_gx_efb.sv" \
  "$repo_dir/rtl/flipper/flipper_gx_xf.sv" \
  "$repo_dir/rtl/flipper/flipper_gx_tex.sv" \
  "$repo_dir/rtl/flipper/flipper_gx_tev.sv" \
  "$repo_dir/rtl/flipper/flipper_gx_cp.sv" \
  "$repo_dir/rtl/top/gamecube_top.sv" \
  "$repo_dir/rtl/top/kv260_gc_dp_scaler.sv" \
  "$repo_dir/rtl/top/kv260_gamecube_bd_top.sv" \
  "$repo_dir/rtl/top/kv260_gamecube_bd_wrapper.v" \
]
add_files -norecurse $rtl_files
add_files -fileset constrs_1 -norecurse "$repo_dir/vivado/kv260_gamecube.xdc"
# Apply CDC + soft pblock constraints in implementation (gc_0 is an OOC blackbox stub during top synth_1)
set_property USED_IN implementation [get_files "$repo_dir/vivado/kv260_gamecube.xdc"]
update_compile_order -fileset sources_1

create_bd_design "${proj_name}_bd"
set ps [create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e:* zynq_ps]
catch { apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e -config {apply_board_preset "1"} $ps }
set_property -dict [list \
  CONFIG.PSU__DDRC__CWL {12} \
  CONFIG.PSU__FPGA_PL0_ENABLE {1} CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {100} \
  CONFIG.PSU__FPGA_PL1_ENABLE {1} CONFIG.PSU__CRL_APB__PL1_REF_CTRL__FREQMHZ {100} \
  CONFIG.PSU__USE__M_AXI_GP0 {0} CONFIG.PSU__USE__M_AXI_GP1 {0} CONFIG.PSU__USE__M_AXI_GP2 {1} \
  CONFIG.PSU__USE__S_AXI_GP2 {1} CONFIG.PSU__USE__S_AXI_GP3 {1} CONFIG.PSU__USE__S_AXI_GP4 {1} CONFIG.PSU__USE__S_AXI_GP5 {1} \
  CONFIG.PSU__SAXIGP2__DATA_WIDTH {64} CONFIG.PSU__SAXIGP3__DATA_WIDTH {64} CONFIG.PSU__SAXIGP4__DATA_WIDTH {64} CONFIG.PSU__SAXIGP5__DATA_WIDTH {64} \
  CONFIG.PSU__DISPLAYPORT__PERIPHERAL__ENABLE {1} CONFIG.PSU__USE__VIDEO {1} CONFIG.PSU__USE__AUDIO {1} \
] $ps

set gc_blk [create_bd_cell -type module -reference kv260_gamecube_bd_wrapper gc_0]
set rst_ps [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:* rst_ps_100m]

connect_bd_net [get_bd_pins zynq_ps/pl_clk0] [get_bd_pins rst_ps_100m/slowest_sync_clk]
connect_bd_net [get_bd_pins zynq_ps/pl_resetn0] [get_bd_pins rst_ps_100m/ext_reset_in]
connect_bd_net [get_bd_pins zynq_ps/pl_clk0] [get_bd_pins gc_0/pl_clk0] [get_bd_pins zynq_ps/maxihpm0_lpd_aclk]
connect_bd_net [get_bd_pins zynq_ps/pl_clk1] [get_bd_pins gc_0/pl_clk1]
connect_bd_net [get_bd_pins zynq_ps/pl_resetn0] [get_bd_pins gc_0/pl_resetn]

# Direct synchronous HP clocks (Wave 1 S1b: eliminates 4x Async SmartConnects -> ~-18K LUTs, -22K FFs, -14 cyc!)
connect_bd_net [get_bd_pins gc_0/clk_gc_out] [get_bd_pins zynq_ps/saxihp0_fpd_aclk] [get_bd_pins zynq_ps/saxihp2_fpd_aclk] [get_bd_pins zynq_ps/saxihp3_fpd_aclk]
connect_bd_net [get_bd_pins gc_0/clk_dp_out] [get_bd_pins zynq_ps/saxihp1_fpd_aclk] [get_bd_pins zynq_ps/dp_video_in_clk]
connect_bd_net [get_bd_pins gc_0/dp_live_video_in_pixel1] [get_bd_pins zynq_ps/dp_live_video_in_pixel1]
connect_bd_net [get_bd_pins gc_0/dp_live_video_in_hsync] [get_bd_pins zynq_ps/dp_live_video_in_hsync]
connect_bd_net [get_bd_pins gc_0/dp_live_video_in_vsync] [get_bd_pins zynq_ps/dp_live_video_in_vsync]
connect_bd_net [get_bd_pins gc_0/dp_live_video_in_de] [get_bd_pins zynq_ps/dp_live_video_in_de]
connect_bd_net [get_bd_pins gc_0/clk_aud_out] [get_bd_pins zynq_ps/dp_s_axis_audio_clk]
connect_bd_intf_net [get_bd_intf_pins gc_0/dp_audio] [get_bd_intf_pins zynq_ps/S_AXIS_AUDIO]

# Keep sc_ctrl ONLY for 32-bit AXI4-Lite control registers (pl_clk0 100 MHz -> clk_gc_out 135 MHz)
set sc_ctrl [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:* sc_ctrl]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1} CONFIG.NUM_CLKS {2}] $sc_ctrl
connect_bd_net [get_bd_pins zynq_ps/pl_clk0] [get_bd_pins sc_ctrl/aclk]
connect_bd_net [get_bd_pins gc_0/clk_gc_out] [get_bd_pins sc_ctrl/aclk1]
connect_bd_net [get_bd_pins rst_ps_100m/peripheral_aresetn] [get_bd_pins sc_ctrl/aresetn]
connect_bd_intf_net [get_bd_intf_pins zynq_ps/M_AXI_HPM0_LPD] [get_bd_intf_pins sc_ctrl/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins sc_ctrl/M00_AXI] [get_bd_intf_pins gc_0/s_axi]

# Direct synchronous 64-bit AXI4 connections to ZynqMP S_AXI_HP0..HP3_FPD (0 SmartConnects!)
# Hardware aperture clamp in kv260_gamecube_bd_top keeps all addresses strictly in 0x40000000..0x43FFFFFF
connect_bd_intf_net [get_bd_intf_pins gc_0/m_axi_mem] [get_bd_intf_pins zynq_ps/S_AXI_HP0_FPD]
connect_bd_intf_net [get_bd_intf_pins gc_0/m_axi_dp]  [get_bd_intf_pins zynq_ps/S_AXI_HP1_FPD]
connect_bd_intf_net [get_bd_intf_pins gc_0/m_axi_gx]  [get_bd_intf_pins zynq_ps/S_AXI_HP2_FPD]
connect_bd_intf_net [get_bd_intf_pins gc_0/m_axi_dma] [get_bd_intf_pins zynq_ps/S_AXI_HP3_FPD]

assign_bd_address
set ctrl_seg [get_bd_addr_segs -of_objects [get_bd_addr_spaces zynq_ps/Data] -filter {NAME =~ *gc_0*}]
if { [llength $ctrl_seg] > 0 } { set_property offset 0x80000000 $ctrl_seg; set_property range 16K $ctrl_seg }
validate_bd_design
save_bd_design

set bd_file [get_files $build_dir/$proj_name.srcs/sources_1/bd/${proj_name}_bd/${proj_name}_bd.bd]
generate_target all $bd_file
create_ip_run $bd_file

make_wrapper -files $bd_file -top
add_files -norecurse $build_dir/$proj_name.gen/sources_1/bd/${proj_name}_bd/hdl/${proj_name}_bd_wrapper.v
set_property top ${proj_name}_bd_wrapper [current_fileset]

# Wave 3 B.4: apply synthesis directives to BOTH top synth_1 and the gc_0 OOC synth run
# (-control_set_opt_threshold 16 collapses <16-fanout control sets; -shreg_min_size 5 preserves 2-4 stage pipelines)
foreach rname [list synth_1 "${proj_name}_bd_gc_0_0_synth_1"] {
    set r [get_runs -quiet $rname]
    if { [llength $r] > 0 } {
        set_property STEPS.SYNTH_DESIGN.ARGS.CONTROL_SET_OPT_THRESHOLD 16 $r
        set_property STEPS.SYNTH_DESIGN.ARGS.SHREG_MIN_SIZE 5 $r
        if { $synth_retiming } {
            if { [catch { set_property STEPS.SYNTH_DESIGN.ARGS.RETIMING true $r }] } {
                set_property {STEPS.SYNTH_DESIGN.ARGS.MORE OPTIONS} {-retiming} $r
            }
        }
    }
}

launch_runs synth_1 -jobs $jobs
wait_on_run synth_1
if { [get_property PROGRESS [get_runs synth_1]] != "100%" } { error "synth_1 failed for gamecube_kv260" }

set dcp_src "$build_dir/$proj_name.runs/${proj_name}_bd_gc_0_0_synth_1/${proj_name}_bd_gc_0_0.dcp"
set dcp_dst "$build_dir/$proj_name.gen/sources_1/bd/${proj_name}_bd/ip/${proj_name}_bd_gc_0_0/${proj_name}_bd_gc_0_0.dcp"
if { [file exists $dcp_src] && ![file exists $dcp_dst] } { file copy -force $dcp_src $dcp_dst; add_files -norecurse $dcp_src }

# Wave 3: Performance_Explore + opt_design ExploreWithRemap (post_route_phys_opt off by default to avoid Vivado 2024.1 librdi_route.so sniffXiPhyToFabric segfault; set GC_POST_ROUTE_PHYS_OPT=1 to enable)
set_property strategy $impl_strat [get_runs impl_1]
set_property STEPS.OPT_DESIGN.ARGS.DIRECTIVE $opt_directive [get_runs impl_1]
set_property STEPS.POST_ROUTE_PHYS_OPT_DESIGN.IS_ENABLED [expr {$post_route_po ? true : false}] [get_runs impl_1]
set_property STEPS.WRITE_BITSTREAM.ARGS.BIN_FILE true [get_runs impl_1]
launch_runs impl_1 -to_step write_bitstream -jobs $jobs
wait_on_run impl_1
if { [get_property PROGRESS [get_runs impl_1]] != "100%" } { error "impl_1 failed for gamecube_kv260" }

open_run impl_1
report_utilization -file $build_dir/utilization_summary.rpt
report_utilization -hierarchical -hierarchical_depth 4 -file $build_dir/utilization_hier.rpt
report_timing_summary -file $build_dir/timing_summary.rpt
report_timing -delay_type max -max_paths 25 -nworst 1 -sort_by slack -file $build_dir/top_paths.rpt
set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "GAMECUBE_KV260_BUILD_OK STRATEGY=${impl_strat} WNS=${wns} WHS=${whs}"
