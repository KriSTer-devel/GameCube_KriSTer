# synth_gamecube_ooc.tcl — Shift-Left Vivado 2024.1 OOC Synthesis Check on AMD Kria KV260
# Target: xck26-sfvc784-2LV-c (117,120 LUTs, 234,240 FFs, 144 RAMB36E2, 64 URAM288, 1,248 DSP48E2)
set repo_dir  "/home/flynnsbit/GameCube_KriSTer"
set out_dir   "/data/misterplex/kv260-cores/builds-gc/vivado"
if {[llength $argv] > 0} { set out_dir [lindex $argv 0] }
file mkdir $out_dir

set_param general.maxThreads 4
create_project -in_memory -part xck26-sfvc784-2LV-c

read_verilog -sv [list \
    "${repo_dir}/rtl/common/gc_types_pkg.sv" \
    "${repo_dir}/rtl/gekko/gekko_fpu_ps.sv" \
    "${repo_dir}/rtl/gekko/gekko_wgp.sv" \
    "${repo_dir}/rtl/gekko/gekko_l1_brams.sv" \
    "${repo_dir}/rtl/gekko/gekko_l2_cache.sv" \
    "${repo_dir}/rtl/gekko/gekko_cpu.sv" \
    "${repo_dir}/rtl/flipper/flipper_pi.sv" \
    "${repo_dir}/rtl/flipper/flipper_mi.sv" \
    "${repo_dir}/rtl/flipper/flipper_vi.sv" \
    "${repo_dir}/rtl/flipper/flipper_exi_dma.sv" \
    "${repo_dir}/rtl/flipper/flipper_si.sv" \
    "${repo_dir}/rtl/flipper/flipper_di_dma.sv" \
    "${repo_dir}/rtl/flipper/flipper_ai.sv" \
    "${repo_dir}/rtl/flipper/flipper_dsp_core.sv" \
    "${repo_dir}/rtl/flipper/flipper_dsp.sv" \
    "${repo_dir}/rtl/flipper/flipper_gx_xf.sv" \
    "${repo_dir}/rtl/flipper/flipper_gx_tex.sv" \
    "${repo_dir}/rtl/flipper/flipper_gx_tev.sv" \
    "${repo_dir}/rtl/flipper/flipper_gx_efb.sv" \
    "${repo_dir}/rtl/flipper/flipper_gx_cp.sv" \
    "${repo_dir}/rtl/top/gamecube_top.sv" \
]

read_xdc "${repo_dir}/vivado/gamecube_ooc.xdc"

synth_design -top gamecube_top -part xck26-sfvc784-2LV-c -mode out_of_context -flatten_hierarchy rebuilt

report_utilization -file "${out_dir}/utilization_ooc.rpt"
report_utilization -hierarchical -hierarchical_depth 3 -file "${out_dir}/utilization_hier.rpt"
report_timing_summary -max_paths 10 -file "${out_dir}/timing_ooc.rpt"
report_ram_utilization -detail -file "${out_dir}/ram_ooc.rpt"

puts "=== GAMECUBE_KRISTER VIVADO OOC SYNTHESIS COMPLETE ==="
exit 0
