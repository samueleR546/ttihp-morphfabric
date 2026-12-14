![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# MorphFabric — 1-Cycle Phase-Morphing eFPGA & PRET Protocol Emulator

**MorphFabric** is an open-source programmable protocol emulator ASIC built for the **Jane Street Protocol Emulator ASIC Competition** on the **IHP 130nm SG13CMOS5L** process via Tiny Tapeout (`8x4` tiles, `50–60 MHz` target clock, `50 MHz` conservative CI timing closure, `< 18,000` standard cells + `1` SRAM macro at `< 60%` utilization).

## Architectural Highlights

- **24-LUT4 Full-Crossbar Stratified Micro-eFPGA:** Strictly acyclic 2-level DAG (`12 × L0 LUT4` + `12 × L1 LUT4/XOR/FF`) with zero combinational feedback loops possible.
- **1-Cycle SRAM-Backed Ping-Pong Phase-Morphing:** 1× IHP `RM_IHPSG13_1P_256x16_c2_bm_bist` macro (`4,096` bits = `4 × 1,024-bit` hardware contexts) feeding dual shadow banks (`bank_a` / `bank_b`, reset to `1024'd0` via `rst_n`) with background DMA prefetch and glitch-free 1-cycle context switching (`bank_sel <= ~bank_sel`).
- **Hard Protocol Perimeter:** Dual 24-bit-range PRET deadline/period units with 1-cycle hardware safety watchdog (`uio_oe` tri-state), dual 1–16 bit serial TX/RX shifters with 8-deep FIFOs & consecutive-1 bit-stuffer, programmable 1–32 bit CRC/LFSR engine (`crc_width == 5'd31` enables the hardwired IEEE 802.3 CRC-32 `32'h04C11DB7` preset), and RP2350-compatible Host SPI Slave loader (`uio[7:4]`).

## Repository Layout

- [SPEC.md](SPEC.md) — Frozen bit-exact Gate 0 architecture specification (1,024-bit context map, bus equations, SPI protocol, SRAM PDN contract).
- [info.yaml](info.yaml) — Tiny Tapeout `8x4` CMOS5L project manifest and pinout (`50 MHz`, `tt_um_morphfabric`).
- [src/](src/) — RTL sources (`tt_um_morphfabric.v`, `sram_bb.v`), `config.json`, and `pdn_cfg.tcl` (`ExtendPowerStripes` SRAM PDN integration).
- [compiler/](compiler/) — `morph_pack.py` Yosys JSON → 64-word context packer, equivalence checker, and protocol Verilog examples + `pytest` suite.
- [test/](test/) — `cocotb` testbench (`tb.v`, `test.py`, `Makefile`) and IHP SRAM behavioral models (`test/sram_model/`).
- [scripts/gate_check.sh](scripts/gate_check.sh) — Automated Gate 0 & full verification script (hygiene, Verilator strict lint, Yosys SCC/latch check, Tiny Tapeout docs check, `cocotb`, and compiler `pytest`).
- [docs/](docs/) — Tiny Tapeout datasheet (`docs/info.md`).
- [reports/GATE_0_REPORT.md](reports/GATE_0_REPORT.md) — Gate 0 verification and sizing sign-off report.

## Quick Verification

```bash
# Run complete Gate 0 local check suite (hygiene, verilator, yosys, cocotb, pytest)
bash scripts/gate_check.sh --gate0

# Or run cocotb RTL simulation directly
make -C test clean && make -C test
```

## Current Status

- **Milestone 0 (Gate 0):** Frozen specification (`SPEC.md`), synthesizable Gate 0 SRAM smoke-test RTL (`src/tt_um_morphfabric.v`), `compiler/morph_pack.py` (24/24 unit tests passing), automated gate verifier (`scripts/gate_check.sh`), and `GATE_0_REPORT.md`. Full production MorphFabric RTL, golden model, multi-phase protocols, and formal verification follow in Milestones 1–4.
