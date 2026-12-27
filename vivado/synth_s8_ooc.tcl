# synth_s8_ooc.tcl — Wave 2 S8 Out-of-Context Synthesis, Timing & DSP/BRAM/URAM DRC Check
# Usage (via vivado -mode batch -source synth_s8_ooc.tcl -tclargs <top_mod> <target_mhz> [out_dir]):
#   top_mod    : flipper_gx_tev | kv260_gc_dp_scaler | flipper_mi | gamecube_top | kv260_gamecube_bd_top
#   target_mhz : 81 | 108 | 135 | 162  (for kv260_gc_dp_scaler, clk_dp is always 148.5 MHz = 6.734 ns)
#   out_dir    : output report directory (defaults to <repo_dir>/ooc_reports_<top_mod>_<target_mhz>mhz)

set script_dir [file dirname [file normalize [info script]]]
set repo_dir   [file normalize "$script_dir/.."]

set top_mod    [expr {[llength $argv] > 0 ? [lindex $argv 0] : "flipper_gx_tev"}]
set target_mhz [expr {[llength $argv] > 1 ? [lindex $argv 1] : "162"}]
set out_dir    [expr {[llength $argv] > 2 ? [lindex $argv 2] : "$repo_dir/ooc_reports_${top_mod}_${target_mhz}mhz"}]
set jobs       [expr {[info exists ::env(GC_JOBS)] ? $::env(GC_JOBS) : 4}]

file mkdir $out_dir
set_param general.maxThreads $jobs
create_project -in_memory -part xck26-sfvc784-2LV-c

# Period lookup for VCO = 810.000 MHz divisors
if {$target_mhz eq "162"} {
    set clk_period 6.173
    set gc_clk_div 5
} elseif {$target_mhz eq "135"} {
    set clk_period 7.407
    set gc_clk_div 6
} elseif {$target_mhz eq "108"} {
    set clk_period 9.259
    set gc_clk_div 10
} else {
    set clk_period 12.346
    set gc_clk_div 10
}

# Minimal source lists per module for fast targeted OOC checks
if {$top_mod eq "flipper_gx_tev"} {
    read_verilog -sv [list "$repo_dir/rtl/flipper/flipper_gx_tev.sv"]
} elseif {$top_mod eq "kv260_gc_dp_scaler"} {
    read_verilog -sv [list "$repo_dir/rtl/top/kv260_gc_dp_scaler.sv"]
} elseif {$top_mod eq "flipper_mi"} {
    read_verilog -sv [list "$repo_dir/rtl/flipper/flipper_mi.sv"]
} else {
    set full_rtl [list \
        "$repo_dir/rtl/common/gc_types_pkg.sv" \
        "$repo_dir/rtl/gekko/gekko_fpu_ps.sv" \
        "$repo_dir/rtl/gekko/gekko_wgp.sv" \
        "$repo_dir/rtl/gekko/gekko_l1_brams.sv" \
        "$repo_dir/rtl/gekko/gekko_l2_cache.sv" \
        "$repo_dir/rtl/gekko/gekko_cpu.sv" \
        "$repo_dir/rtl/flipper/flipper_pi.sv" \
        "$repo_dir/rtl/flipper/flipper_mi.sv" \
        "$repo_dir/rtl/flipper/flipper_vi.sv" \
        "$repo_dir/rtl/flipper/flipper_exi_dma.sv" \
        "$repo_dir/rtl/flipper/flipper_si.sv" \
        "$repo_dir/rtl/flipper/flipper_di_dma.sv" \
        "$repo_dir/rtl/flipper/flipper_ai.sv" \
        "$repo_dir/rtl/flipper/flipper_dsp_core.sv" \
        "$repo_dir/rtl/flipper/flipper_dsp.sv" \
        "$repo_dir/rtl/flipper/flipper_gx_xf.sv" \
        "$repo_dir/rtl/flipper/flipper_gx_tex.sv" \
        "$repo_dir/rtl/flipper/flipper_gx_tev.sv" \
        "$repo_dir/rtl/flipper/flipper_gx_efb.sv" \
        "$repo_dir/rtl/flipper/flipper_gx_cp.sv" \
        "$repo_dir/rtl/top/gamecube_top.sv" \
    ]
    if {$top_mod eq "kv260_gamecube_bd_top"} {
        lappend full_rtl "$repo_dir/rtl/top/kv260_gc_dp_scaler.sv"
        lappend full_rtl "$repo_dir/rtl/top/kv260_gamecube_bd_top.sv"
    }
    read_verilog -sv $full_rtl
}

# Build dynamic OOC constraint file
set xdc_file "$out_dir/ooc_${top_mod}_${target_mhz}mhz.xdc"
set fh [open $xdc_file w]
if {$top_mod eq "kv260_gc_dp_scaler"} {
    puts $fh "create_clock -name clk_gc  -period $clk_period \[get_ports clk_gc\]"
    puts $fh "create_clock -name clk_dp  -period 6.734 \[get_ports clk_dp\]"
    puts $fh "create_clock -name clk_aud -period 40.741 \[get_ports clk_aud\]"
    puts $fh "set_clock_groups -asynchronous -group \[get_clocks clk_gc\] -group \[get_clocks clk_dp\] -group \[get_clocks clk_aud\]"
} elseif {$top_mod eq "kv260_gamecube_bd_top"} {
    puts $fh "create_clock -name pl_clk0 -period 10.000 \[get_ports pl_clk0\]"
    puts $fh "create_clock -name pl_clk1 -period 10.000 \[get_ports pl_clk1\]"
    puts $fh "set_clock_groups -asynchronous \\"
    puts $fh "  -group \[get_clocks -quiet -of_objects \[get_pins -quiet -hier -filter {NAME =~ *u_mmcm_gc/CLKOUT0}\]\] \\"
    puts $fh "  -group \[get_clocks -quiet -of_objects \[get_pins -quiet -hier -filter {NAME =~ *u_mmcm_gc/CLKOUT1}\]\] \\"
    puts $fh "  -group \[get_clocks -quiet -of_objects \[get_pins -quiet -hier -filter {NAME =~ *u_mmcm_dp/CLKOUT0}\]\] \\"
    puts $fh "  -group \[get_clocks pl_clk0\]"
} else {
    puts $fh "create_clock -name clk_core -period $clk_period \[get_ports clk\]"
}
close $fh
read_xdc $xdc_file

if {$top_mod eq "kv260_gamecube_bd_top"} {
    synth_design -top $top_mod -part xck26-sfvc784-2LV-c -mode out_of_context -flatten_hierarchy rebuilt \
        -generic GC_CLK_DIV=$gc_clk_div
} else {
    synth_design -top $top_mod -part xck26-sfvc784-2LV-c -mode out_of_context -flatten_hierarchy rebuilt
}

report_utilization -file "$out_dir/utilization_ooc.rpt"
report_utilization -hierarchical -hierarchical_depth 3 -file "$out_dir/utilization_hier.rpt"
report_ram_utilization -detail -file "$out_dir/ram_ooc.rpt"
report_timing_summary -max_paths 10 -file "$out_dir/timing_ooc.rpt"
report_timing -delay_type max -max_paths 25 -nworst 1 -sort_by slack -file "$out_dir/top_paths_ooc.rpt"
report_drc -checks {DPIP-2 DPOP-3 DPOP-4} -file "$out_dir/drc_dsp_ooc.rpt"

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
puts "=== S8_OOC_COMPLETE TOP=${top_mod} MHZ=${target_mhz} PERIOD=${clk_period}ns WNS=${wns}ns ==="
exit 0
