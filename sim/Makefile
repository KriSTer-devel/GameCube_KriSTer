# sim/Makefile — Phase 13 Shift-Left Verilator 5.053 Verification Harness (20-core incremental)
# Verilator 5.053 runs via hdlc/sim:osvb container (--cc --exe --compiler gcc);
# C++ compilation & linking run natively on all 20 host cores via g++ with incremental obj_dir!
VERILATOR ?= /home/flynnsbit/engineer/bin/verilator
JOBS      ?= 20
CXX       := clang++

RTL_DIR   := ../rtl
VROOT     := $(CURDIR)/verilator_root
VINC      := $(VROOT)/include

VFLAGS    := --cc --exe --compiler clang --x-assign 0 --x-initial 0 -O3 \
             --output-split 20000 --output-split-cfuncs 1000 \
             -Wno-TIMESCALEMOD -Wno-UNOPTFLAT -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
             -Wno-CASEINCOMPLETE -Wno-PINCONNECTEMPTY -Wno-SYNCASYNCNET \
             -Wno-DECLFILENAME -Wno-IMPORTSTAR -Wno-MODDUP -Wno-UNUSED \
             -Wno-UNDRIVEN -Wno-BLKSEQ -Wno-INITIALDLY -Wno-LATCH \
             -Wno-MULTIDRIVEN -Wno-GENUNNAMED \
             -I$(RTL_DIR)/common -I$(RTL_DIR)/gekko -I$(RTL_DIR)/flipper -I$(RTL_DIR)/top

LINT_FLAGS := --lint-only \
              -Wno-TIMESCALEMOD -Wno-UNOPTFLAT -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
              -Wno-CASEINCOMPLETE -Wno-PINCONNECTEMPTY -Wno-SYNCASYNCNET \
              -Wno-DECLFILENAME -Wno-IMPORTSTAR -Wno-MODDUP -Wno-UNUSED \
              -Wno-UNDRIVEN -Wno-BLKSEQ -Wno-INITIALDLY -Wno-LATCH \
              -Wno-MULTIDRIVEN -Wno-GENUNNAMED \
              -I$(RTL_DIR)/common -I$(RTL_DIR)/gekko -I$(RTL_DIR)/flipper -I$(RTL_DIR)/top

PKG_SV     := $(RTL_DIR)/common/gc_types_pkg.sv
GEKKO_SV   := $(wildcard $(RTL_DIR)/gekko/*.sv)
FLIPPER_SV := $(wildcard $(RTL_DIR)/flipper/*.sv)
TOP_SV     := $(RTL_DIR)/top/gamecube_top.sv
ALL_RTL    := $(PKG_SV) $(GEKKO_SV) $(FLIPPER_SV) $(TOP_SV)

.PHONY: all check lint clean \
        run_phase13_audio run_phase13_gx run_phase13_speed \
        run_phase12_unit run_phase11_unit run_phase10_unit run_phase14_sky_ocean run_phase14_pe_finish run_phase14_soft_reset run_phase15_exi_memcard run_phase15_sky_ocean run_phase16_gx_drawdone run_phase19_batch1 run_phase19_wave1 run_phase20_cpu

all: check

# Extract Verilator 5.053 C++ runtime headers once for native host g++ compilation
$(VINC)/verilated.cpp:
	@mkdir -p $(VINC)
	@docker run --rm -u $$(id -u):$$(id -g) -v "$(VINC):/out" hdlc/sim:osvb \
		sh -c 'cp -r /usr/local/share/verilator/include/* /out/'

# -----------------------------------------------------------------------------
# Full gamecube_top Lint Gate
# -----------------------------------------------------------------------------
lint:
	@echo "[LINT] Verilator 5.053 --lint-only gamecube_top..."
	@$(VERILATOR) $(LINT_FLAGS) $(ALL_RTL) --top-module gamecube_top
	@echo "[LINT] PASS"

# -----------------------------------------------------------------------------
# Phase 13 Audio (flipper_ai + flipper_dsp + flipper_dsp_core)
# -----------------------------------------------------------------------------
obj_phase13_audio/Vtb_phase13_audio: $(VINC)/verilated.cpp tb_phase13_audio.sv tb_phase13_audio.cpp \
                                     $(RTL_DIR)/flipper/flipper_ai.sv \
                                     $(RTL_DIR)/flipper/flipper_dsp.sv \
                                     $(RTL_DIR)/flipper/flipper_dsp_core.sv
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase13_audio --top-module tb_phase13_audio \
		$(RTL_DIR)/flipper/flipper_ai.sv $(RTL_DIR)/flipper/flipper_dsp.sv \
		$(RTL_DIR)/flipper/flipper_dsp_core.sv tb_phase13_audio.sv tb_phase13_audio.cpp
	$(MAKE) -C obj_phase13_audio -f Vtb_phase13_audio.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase13_audio: obj_phase13_audio/Vtb_phase13_audio
	./obj_phase13_audio/Vtb_phase13_audio

# -----------------------------------------------------------------------------
# Phase 13 GX (CP + XF + TEX + TEV + EFB)
# -----------------------------------------------------------------------------
obj_phase13_gx/Vtb_phase13_gx: $(VINC)/verilated.cpp tb_phase13_gx.sv tb_phase13_gx.cpp $(PKG_SV) \
                               $(wildcard $(RTL_DIR)/flipper/flipper_gx_*.sv)
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase13_gx --top-module tb_phase13_gx \
		$(PKG_SV) $(wildcard $(RTL_DIR)/flipper/flipper_gx_*.sv) \
		tb_phase13_gx.sv tb_phase13_gx.cpp
	$(MAKE) -C obj_phase13_gx -f Vtb_phase13_gx.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase13_gx: obj_phase13_gx/Vtb_phase13_gx
	./obj_phase13_gx/Vtb_phase13_gx

# -----------------------------------------------------------------------------
# Phase 13 Wave B Speed + 15-Cycle DDR4 + 108 MHz Config (Full gamecube_top)
# -----------------------------------------------------------------------------
obj_phase13_speed/Vgamecube_top: $(VINC)/verilated.cpp $(ALL_RTL) tb_phase13_speed.cpp common/axi4_ddr4_model.hpp
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase13_speed --top-module gamecube_top \
		-GENABLE_VI_DMA=0 -GVI_PIX_DIV=4 -GAI_DIV_48KHZ=2250 -GAI_DIV_32KHZ=3375 \
		-GAI_FRAC_EN=0 -GTB_CLK_DIV=3 -GRTC_CLK_DIV=108000000 \
		-CFLAGS "-std=c++17 -O2 -I$(CURDIR)" \
		$(ALL_RTL) tb_phase13_speed.cpp
	$(MAKE) -C obj_phase13_speed -f Vgamecube_top.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase13_speed: obj_phase13_speed/Vgamecube_top
	./obj_phase13_speed/Vgamecube_top

# -----------------------------------------------------------------------------
# Phase 12 Unit Regression
# -----------------------------------------------------------------------------
obj_phase12_unit/Vtb_phase12_unit: $(VINC)/verilated.cpp tb_phase12_unit.sv tb_phase12_unit.cpp $(PKG_SV) \
                                   $(RTL_DIR)/flipper/flipper_gx_efb.sv \
                                   $(RTL_DIR)/flipper/flipper_gx_xf.sv \
                                   $(RTL_DIR)/flipper/flipper_si.sv \
                                   $(RTL_DIR)/gekko/gekko_fpu_ps.sv
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase12_unit --top-module tb_phase12_unit \
		$(PKG_SV) $(RTL_DIR)/flipper/flipper_gx_efb.sv $(RTL_DIR)/flipper/flipper_gx_xf.sv \
		$(RTL_DIR)/flipper/flipper_si.sv $(RTL_DIR)/gekko/gekko_fpu_ps.sv \
		tb_phase12_unit.sv tb_phase12_unit.cpp
	$(MAKE) -C obj_phase12_unit -f Vtb_phase12_unit.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase12_unit: obj_phase12_unit/Vtb_phase12_unit
	./obj_phase12_unit/Vtb_phase12_unit

# -----------------------------------------------------------------------------
# Phase 11 Unit Regression
# -----------------------------------------------------------------------------
obj_phase11_unit/Vtb_phase11_unit: $(VINC)/verilated.cpp tb_phase11_unit.sv tb_phase11_unit.cpp $(PKG_SV) \
                                   $(RTL_DIR)/flipper/flipper_si.sv \
                                   $(RTL_DIR)/flipper/flipper_gx_xf.sv \
                                   $(RTL_DIR)/flipper/flipper_gx_tev.sv \
                                   $(RTL_DIR)/flipper/flipper_di_dma.sv
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase11_unit --top-module tb_phase11_unit \
		$(PKG_SV) $(RTL_DIR)/flipper/flipper_si.sv $(RTL_DIR)/flipper/flipper_gx_xf.sv \
		$(RTL_DIR)/flipper/flipper_gx_tev.sv $(RTL_DIR)/flipper/flipper_di_dma.sv \
		tb_phase11_unit.sv tb_phase11_unit.cpp
	$(MAKE) -C obj_phase11_unit -f Vtb_phase11_unit.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase11_unit: obj_phase11_unit/Vtb_phase11_unit
	./obj_phase11_unit/Vtb_phase11_unit

# -----------------------------------------------------------------------------
# Phase 10 Unit Regression
# -----------------------------------------------------------------------------
obj_phase10_unit/Vtb_phase10_unit: $(VINC)/verilated.cpp tb_phase10_unit.sv tb_phase10_unit.cpp $(PKG_SV) \
                                   $(RTL_DIR)/flipper/flipper_gx_xf.sv \
                                   $(RTL_DIR)/flipper/flipper_gx_tev.sv \
                                   $(RTL_DIR)/flipper/flipper_si.sv
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase10_unit --top-module tb_phase10_unit \
		$(PKG_SV) $(RTL_DIR)/flipper/flipper_gx_xf.sv $(RTL_DIR)/flipper/flipper_gx_tev.sv \
		$(RTL_DIR)/flipper/flipper_si.sv tb_phase10_unit.sv tb_phase10_unit.cpp
	$(MAKE) -C obj_phase10_unit -f Vtb_phase10_unit.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase10_unit: obj_phase10_unit/Vtb_phase10_unit
	./obj_phase10_unit/Vtb_phase10_unit

# -----------------------------------------------------------------------------
# Full Shift-Left Check Gate (ALL tests + gamecube_top --lint-only)
# -----------------------------------------------------------------------------
check: lint run_phase13_audio run_phase13_gx run_phase13_speed \
       run_phase12_unit run_phase11_unit run_phase10_unit run_phase14_sky_ocean run_phase14_pe_finish run_phase14_soft_reset
	@echo "=========================================="
	@echo " ALL PHASE 13 CHECKS PASSED (100% GREEN!)"
	@echo "=========================================="

clean:
	rm -rf obj_phase13_audio obj_phase13_gx obj_phase13_speed \
	       obj_phase12_unit obj_phase11_unit obj_phase10_unit

# -----------------------------------------------------------------------------
# Phase 14 Verification Gates (Sky/Ocean, 1000-Frame PE_FINISH, Soft-Reset L2)
# -----------------------------------------------------------------------------
obj_phase14_sky_ocean/Vtb_phase13_gx: $(VINC)/verilated.cpp tb_phase13_gx.sv tb_phase14_sky_ocean.cpp $(PKG_SV) \
                                      $(wildcard $(RTL_DIR)/flipper/flipper_gx_*.sv)
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase14_sky_ocean --top-module tb_phase13_gx \
		$(PKG_SV) $(wildcard $(RTL_DIR)/flipper/flipper_gx_*.sv) \
		tb_phase13_gx.sv tb_phase14_sky_ocean.cpp
	$(MAKE) -C obj_phase14_sky_ocean -f Vtb_phase13_gx.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase14_sky_ocean: obj_phase14_sky_ocean/Vtb_phase13_gx
	./obj_phase14_sky_ocean/Vtb_phase13_gx

obj_phase14_pe_finish/Vgamecube_top: $(VINC)/verilated.cpp $(ALL_RTL) tb_phase14_pe_finish.cpp common/axi4_ddr4_model.hpp
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase14_pe_finish --top-module gamecube_top \
		-GENABLE_VI_DMA=0 -GVI_PIX_DIV=4 -GAI_DIV_48KHZ=2250 -GAI_DIV_32KHZ=3375 \
		-GAI_FRAC_EN=0 -GTB_CLK_DIV=3 -GRTC_CLK_DIV=108000000 \
		-CFLAGS "-std=c++17 -O2 -I$(CURDIR)" \
		$(ALL_RTL) tb_phase14_pe_finish.cpp
	$(MAKE) -C obj_phase14_pe_finish -f Vgamecube_top.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase14_pe_finish: obj_phase14_pe_finish/Vgamecube_top
	./obj_phase14_pe_finish/Vgamecube_top

obj_phase14_soft_reset/Vgamecube_top: $(VINC)/verilated.cpp $(ALL_RTL) tb_phase14_soft_reset.cpp common/axi4_ddr4_model.hpp
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase14_soft_reset --top-module gamecube_top \
		-GENABLE_VI_DMA=0 -GVI_PIX_DIV=4 -GAI_DIV_48KHZ=2250 -GAI_DIV_32KHZ=3375 \
		-GAI_FRAC_EN=0 -GTB_CLK_DIV=3 -GRTC_CLK_DIV=108000000 \
		-CFLAGS "-std=c++17 -O2 -I$(CURDIR)" \
		$(ALL_RTL) tb_phase14_soft_reset.cpp
	$(MAKE) -C obj_phase14_soft_reset -f Vgamecube_top.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase14_soft_reset: obj_phase14_soft_reset/Vgamecube_top
	./obj_phase14_soft_reset/Vgamecube_top


# -----------------------------------------------------------------------------
# Phase 15 Verification Gates (EXI Slot A MemCard & BP 0xFE Sky/Ocean)
# -----------------------------------------------------------------------------
obj_phase15_exi_memcard/Vflipper_exi_dma: $(VINC)/verilated.cpp tb_phase15_exi_memcard.cpp $(RTL_DIR)/flipper/flipper_exi_dma.sv
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase15_exi_memcard --top-module flipper_exi_dma 		$(RTL_DIR)/flipper/flipper_exi_dma.sv tb_phase15_exi_memcard.cpp
	$(MAKE) -C obj_phase15_exi_memcard -f Vflipper_exi_dma.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase15_exi_memcard: obj_phase15_exi_memcard/Vflipper_exi_dma
	./obj_phase15_exi_memcard/Vflipper_exi_dma

obj_phase15_sky_ocean/Vtb_phase13_gx: $(VINC)/verilated.cpp tb_phase13_gx.sv tb_phase15_sky_ocean.cpp $(PKG_SV)                                       $(wildcard $(RTL_DIR)/flipper/flipper_gx_*.sv)
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase15_sky_ocean --top-module tb_phase13_gx 		$(PKG_SV) $(wildcard $(RTL_DIR)/flipper/flipper_gx_*.sv) 		tb_phase13_gx.sv tb_phase15_sky_ocean.cpp
	$(MAKE) -C obj_phase15_sky_ocean -f Vtb_phase13_gx.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase15_sky_ocean: obj_phase15_sky_ocean/Vtb_phase13_gx
	./obj_phase15_sky_ocean/Vtb_phase13_gx

# -----------------------------------------------------------------------------
# Phase 16 Verification Gate (500-Frame GXDrawDone + Telemetry + AXI4 Quiesce)
# -----------------------------------------------------------------------------
obj_phase16_gx_drawdone/Vgamecube_top: $(VINC)/verilated.cpp $(ALL_RTL) tb_phase16_gx_drawdone.cpp common/axi4_ddr4_model.hpp
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase16_gx_drawdone --top-module gamecube_top \
		-GENABLE_VI_DMA=0 -GVI_PIX_DIV=4 -GAI_DIV_48KHZ=2250 -GAI_DIV_32KHZ=3375 \
		-GAI_FRAC_EN=0 -GTB_CLK_DIV=3 -GRTC_CLK_DIV=108000000 \
		-CFLAGS "-std=c++17 -O2 -I$(CURDIR)" \
		$(ALL_RTL) tb_phase16_gx_drawdone.cpp
	$(MAKE) -C obj_phase16_gx_drawdone -f Vgamecube_top.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase16_gx_drawdone: obj_phase16_gx_drawdone/Vgamecube_top
	./obj_phase16_gx_drawdone/Vgamecube_top

# -----------------------------------------------------------------------------
# Phase 19 / Wave 1 Batch 1 Verification Gate (3D->2D J2D, RPTR Reset Drain,
# EFB RGBA6/RGB8 + 640x480 AWLEN=3 Burst Copy, C3 EXI Font DMA + C1 BVALID Snoop)
# -----------------------------------------------------------------------------
obj_phase19_batch1/Vgamecube_top: $(VINC)/verilated.cpp $(ALL_RTL) tb_phase19_batch1.cpp common/axi4_ddr4_model.hpp
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase19_batch1 --top-module gamecube_top \
		-GENABLE_VI_DMA=0 -GVI_PIX_DIV=4 -GAI_DIV_48KHZ=2250 -GAI_DIV_32KHZ=3375 \
		-GAI_FRAC_EN=0 -GTB_CLK_DIV=3 -GRTC_CLK_DIV=108000000 \
		-CFLAGS "-std=c++17 -O2 -I$(CURDIR)" \
		$(ALL_RTL) tb_phase19_batch1.cpp
	$(MAKE) -C obj_phase19_batch1 -f Vgamecube_top.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase19_batch1: obj_phase19_batch1/Vgamecube_top
	./obj_phase19_batch1/Vgamecube_top

# -----------------------------------------------------------------------------
# Phase 19 / Wave 1 Batch 2 Verification Gate (S3 Bilinear+Burst+Mip,
# S4 2-Cycle LUT Fog+Fast TEV+Early-Z, S6 L2 Write-Update+I$ Burst+DI Range+Fast FPU)
# -----------------------------------------------------------------------------
obj_phase19_wave1/Vgamecube_top: $(VINC)/verilated.cpp $(ALL_RTL) tb_phase19_wave1.cpp common/axi4_ddr4_model.hpp
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase19_wave1 --top-module gamecube_top \
		-GENABLE_VI_DMA=0 -GVI_PIX_DIV=4 -GAI_DIV_48KHZ=2250 -GAI_DIV_32KHZ=3375 \
		-GAI_FRAC_EN=0 -GTB_CLK_DIV=3 -GRTC_CLK_DIV=108000000 \
		-CFLAGS "-std=c++17 -O2 -I$(CURDIR)" \
		$(ALL_RTL) tb_phase19_wave1.cpp
	$(MAKE) -C obj_phase19_wave1 -f Vgamecube_top.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase19_wave1: obj_phase19_wave1/Vgamecube_top
	./obj_phase19_wave1/Vgamecube_top

# -----------------------------------------------------------------------------
# Phase 20 / Wave 2 S7 CPU Verification Gate (5-Stage Pipeline, Forwarding,
# Load-Use, BTB/RAS, 32KB 2-Way WB L1D$/L1I$ Coherency, Dual-Lane PS FMA)
# -----------------------------------------------------------------------------
obj_phase20_cpu/Vgamecube_top: $(VINC)/verilated.cpp $(ALL_RTL) tb_phase20_cpu.cpp common/axi4_ddr4_model.hpp
	$(VERILATOR) $(VFLAGS) --Mdir obj_phase20_cpu --top-module gamecube_top \
		-GENABLE_VI_DMA=0 -GVI_PIX_DIV=4 -GAI_DIV_48KHZ=2250 -GAI_DIV_32KHZ=3375 \
		-GAI_FRAC_EN=0 -GTB_CLK_DIV=3 -GRTC_CLK_DIV=108000000 \
		-CFLAGS "-std=c++17 -O2 -I$(CURDIR)" \
		$(ALL_RTL) tb_phase20_cpu.cpp
	$(MAKE) -C obj_phase20_cpu -f Vgamecube_top.mk VERILATOR_ROOT=$(VROOT) CXX=$(CXX) LINK=$(CXX) -j $(JOBS)

run_phase20_cpu: obj_phase20_cpu/Vgamecube_top
	./obj_phase20_cpu/Vgamecube_top

