# MorphFabric — Gate 1 Verification Report (Milestone 1)

**Date:** 2026-12-20  
**Repository:** `https://github.com/samueleR546/ttihp-morphfabric` (branch `main`)  
**Scope:** Milestone 1 (Gate 1) — Cycle-accurate Golden Model (`sim/golden_model.py`), extended compiler (`compiler/morph_pack.py`), 4 compiled reference protocol suites (`examples/`), immutable pin-only `cocotb` test suite (`test/test.py`), Verilator `5.036` integration (`+verilator+rand+reset+2`), and SHA-256 test lock (`test/LOCKED_TESTS.sha256`).  
**Untouched Guardrails:** `src/` (`tt_um_morphfabric.v`, `sram_bb.v`, `config.json`, `pdn_cfg.tcl`) and `.github/workflows/` have **zero diff** vs Gate 0 commit `1d8a926`.

---

## 1. Summary Table (PASS / FAIL)

| Check | Description | Result | Details |
| :--- | :--- | :--- | :--- |
| Check 1 | File Structure & Zero-Trust Hygiene (`src/` no TODO/FIXME/initial/#delay, zero `32 LUT4`) | **PASS** | All required Gate 0 + Gate 1 deliverables present |
| Check 2 | Verilator Strict Lint (`-Wall`) on untouched `src/` | **PASS** | `Verilator 5.036 2025-04-27 rev v5.036` |
| Check 3 | Yosys Zero-Latch, Zero-Loop & Synthesis Check on untouched `src/` | **PASS** | `0 SCCs, 0 latches` |
| Check 4 | Tiny Tapeout Docs & Manifest Check (`tt_tool.py --check-docs` + `info.yaml`) | **PASS** | `tiles: "8x4"`, `top_module: "tt_um_morphfabric"` |
| Check 5 | Local `cocotb` RTL Simulation (`--gate1` skips against Gate 0 skeleton; `--full` runs Icarus + Verilator) | **INFO (skipped in `--gate1`)** | `SIM=verilator` smoke-tested `2/2 PASS` on Gate 0 `src/` with `+verilator+rand+reset+2` |
| Check 6a | Compiler Regression Tests (`pytest compiler/tests -v`) | **PASS** | `26 passed` (includes new SPI `0x01` builder & `W[51..56]` / `obus_selectors` tests) |
| Check 6b | Golden Model Protocol Tests (`pytest sim/test_golden_protocols.py -v`) | **PASS** | `26 passed` (Host SPI, Ping-Pong/TM, PRET/Watchdog, CRC-32/Stuffing, UART, SPI, I2C) |
| Check 7 | Examples Bitstream Integrity (`examples/`) | **PASS** | 7× 64-word contexts, 4× 256-word merged SRAM images, 4× SPI `0x01` bundles verified |
| Check 8 | Test-Lock Integrity (`sha256sum -c test/LOCKED_TESTS.sha256`) | **PASS** | 10/10 files verified & complete file list match |
| Pre-Lock | Direct execution of all 6 `@cocotb.test()` coroutines in `test/test.py` vs `MorphFabricGoldenModel` | **PASS** | 6/6 PASS (306,358 simulated clock cycles) |
| Overall | `bash scripts/gate_check.sh --gate1` | **PASS** | Exit code `0` |

> **Note on CI after Gate 1 push:** Per Milestone 1 Anti-Cheat TDD rules, `src/tt_um_morphfabric.v` intentionally retains the Gate 0 SRAM smoke-test skeleton while `test/test.py` is locked for the full MorphFabric architecture. Therefore, GitHub Actions `test` and `gl_test` are expected to stay in TDD-Red until Milestone 2 implements the RTL in `src/`.

---

## 2. Compiled Reference Protocol Bitstreams (`examples/`)

| Suite | Context | Module | Words | L0 Usage | L1 Usage | Equiv. Verification | Notable Hardware Features |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :--- |
| `examples/uart/` | 0 | `uart_tx.v` | 64 | `11/12` | `7/12` | `1,000/1,000` vecs | `8N1`/`8E1`/`8O1`, runtime baud (`W[58]`), `tx_auto=1` + `tx_req` FF (zero RX FIFO pollution), idle RX shifter as 0-FF bit counter |
| `examples/uart/` | 1 | `uart_rx.v` | 64 | `12/12` | `10/12` | `1,000/1,000` vecs | Dual-PRET (`PRET1` half-bit + `PRET0` full-bit), `rx_word_done`, hard **CRC-1 engine** for running parity, framing/parity rejection |
| `examples/spi/` | 0 | `spi_master.v` | 64 | `12/12` | `9/12` | `1,000/1,000` vecs | Runtime Modes `0–3` (`CPOL`/`CPHA`), shared `phase_flag` for full half-SCK `CPHA=1` MOSI hold |
| `examples/spi/` | 1 | `spi_slave.v` | 64 | `5/12` | `6/12` | `1,000/1,000` vecs | Runtime Modes `0–3`, true tri-state `MISO` (`uio_oe[2] = ~CS_n`) |
| `examples/i2c/` | 0 | `i2c_master.v` | 64 | `8/12` | `9/12` | `1,000/1,000` vecs | Strict open-drain (`uio_out[1:0] == 0`), START/STOP, 9-bit ACK/NACK capture, multi-byte burst, slave clock stretching (`pret0_sync`) |
| `examples/morph_demo/` | 0 | `phase0_preamble.v` | 64 | `4/12` | `4/12` | `1,000/1,000` vecs | `auto_prefetch=1, next_ctx=1, morph_cond=1, preserve_state=1`, continuous `uio_oe[1:0]=2'b11` |
| `examples/morph_demo/` | 1 | `phase1_payload.v` | 64 | `1/12` | `2/12` | `1,000/1,000` vecs | 1-cycle zero-glitch takeover, preserved `l1_q[0]`, direct `OBUS[14]` payload stream + CRC-16 step |

Merged 256-word images & standalone SPI `0x01` bundles:
- `examples/uart/uart_sram.{hex,json}` + `examples/uart/uart_spi_cmds.json`
- `examples/spi/spi_sram.{hex,json}` + `examples/spi/spi_spi_cmds.json`
- `examples/i2c/i2c_sram.{hex,json}` + `examples/i2c/i2c_spi_cmds.json`
- `examples/morph_demo/morph_demo_sram.{hex,json}` + `examples/morph_demo/morph_demo_spi_cmds.json`

---

## 3. Raw Command Outputs (Unedited Last 20 Lines)

### 3.1 `python3 -m pytest compiler/tests -v`
```text
compiler/tests/test_morph_pack.py::test_protocol_examples_compile_and_verify_1000_vectors[spi_master_phase.v-spi_master_phase.cfg.json] PASSED [ 34%]
compiler/tests/test_morph_pack.py::test_external_yosys_synth_lut4_json_flow PASSED [ 38%]
compiler/tests/test_morph_pack.py::test_explicit_l1_q_l1_d_ports_and_gate_variants PASSED [ 42%]
compiler/tests/test_morph_pack.py::test_corrupted_bitstream_fails_verify_equivalence PASSED [ 46%]
compiler/tests/test_morph_pack.py::test_reject_combinational_depth_gt_2_json PASSED [ 50%]
compiler/tests/test_morph_pack.py::test_reject_combinational_depth_gt_2_verilog PASSED [ 53%]
compiler/tests/test_morph_pack.py::test_reject_combinational_cycles PASSED [ 57%]
compiler/tests/test_morph_pack.py::test_reject_l0_overflow_gt_12 PASSED  [ 61%]
compiler/tests/test_morph_pack.py::test_reject_l1_overflow_gt_12 PASSED  [ 65%]
compiler/tests/test_morph_pack.py::test_reject_latch_and_bad_async_reset PASSED [ 69%]
compiler/tests/test_morph_pack.py::test_cli_compile_and_merge_256_word_sram PASSED [ 73%]
compiler/tests/test_morph_pack.py::test_cli_returns_nonzero_on_invalid_json PASSED [ 76%]
compiler/tests/test_morph_pack.py::test_peripheral_words_57_to_63_bit_exact PASSED [ 80%]
compiler/tests/test_morph_pack.py::test_all_gbus_and_obus_port_names PASSED [ 84%]
compiler/tests/test_morph_pack.py::test_word_level_dff_variants PASSED   [ 88%]
compiler/tests/test_morph_pack.py::test_reject_unknown_ports_and_comb_rst_n PASSED [ 92%]
compiler/tests/test_morph_pack.py::test_spi_write_transactions_and_cli_spi_out PASSED [ 96%]
compiler/tests/test_morph_pack.py::test_config_overrides_w51_to_w56_and_obus_selectors PASSED [100%]

============================== 26 passed in 4.36s ==============================
```

### 3.2 `python3 -m pytest sim/test_golden_protocols.py -v`
```text
sim/test_golden_protocols.py::test_compiled_uart_tx_multibaud_and_parity[1-0-15] PASSED [ 34%]
sim/test_golden_protocols.py::test_compiled_uart_tx_multibaud_and_parity[1-1-7] PASSED [ 38%]
sim/test_golden_protocols.py::test_compiled_uart_tx_multibaud_and_parity[1-1-15] PASSED [ 42%]
sim/test_golden_protocols.py::test_compiled_uart_rx_multibaud_parity_and_errors[0-0-7-3] PASSED [ 46%]
sim/test_golden_protocols.py::test_compiled_uart_rx_multibaud_parity_and_errors[0-0-15-7] PASSED [ 50%]
sim/test_golden_protocols.py::test_compiled_uart_rx_multibaud_parity_and_errors[1-0-7-3] PASSED [ 53%]
sim/test_golden_protocols.py::test_compiled_uart_rx_multibaud_parity_and_errors[1-0-15-7] PASSED [ 57%]
sim/test_golden_protocols.py::test_compiled_uart_rx_multibaud_parity_and_errors[1-1-7-3] PASSED [ 61%]
sim/test_golden_protocols.py::test_compiled_uart_rx_multibaud_parity_and_errors[1-1-15-7] PASSED [ 65%]
sim/test_golden_protocols.py::test_compiled_spi_master_all_modes[0-0] PASSED [ 69%]
sim/test_golden_protocols.py::test_compiled_spi_master_all_modes[0-1] PASSED [ 73%]
sim/test_golden_protocols.py::test_compiled_spi_master_all_modes[1-0] PASSED [ 76%]
sim/test_golden_protocols.py::test_compiled_spi_master_all_modes[1-1] PASSED [ 80%]
sim/test_golden_protocols.py::test_compiled_spi_slave_all_modes_and_tristate[0-0] PASSED [ 84%]
sim/test_golden_protocols.py::test_compiled_spi_slave_all_modes_and_tristate[0-1] PASSED [ 88%]
sim/test_golden_protocols.py::test_compiled_spi_slave_all_modes_and_tristate[1-0] PASSED [ 92%]
sim/test_golden_protocols.py::test_compiled_spi_slave_all_modes_and_tristate[1-1] PASSED [ 96%]
sim/test_golden_protocols.py::test_compiled_i2c_open_drain_ack_nack_and_clock_stretching PASSED [100%]

============================= 26 passed in 11.10s ==============================
```

### 3.3 `sha256sum -c test/LOCKED_TESTS.sha256`
```text
sim/golden_model.py: OK
test/Makefile: OK
test/README.md: OK
test/requirements.txt: OK
test/sram_model/README.md: OK
test/sram_model/RM_IHPSG13_1P_256x16_c2_bm_bist.v: OK
test/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v: OK
test/tb.gtkw: OK
test/tb.v: OK
test/test.py: OK
```

### 3.4 `bash scripts/gate_check.sh --gate1`
```text
=== MorphFabric Verification (mode: --gate1, root: /mnt/c/Users/user/Desktop/janestreetcontest) ===
[PASS] Check 1 — File Structure & Zero-Trust Hygiene
[PASS] Check 2 — Verilator Strict Lint (-Wall, Verilator 5.036 2025-04-27 rev v5.036)
[PASS] Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (0 SCCs, 0 latches)
[PASS] Check 4 — Tiny Tapeout Docs & Manifest Check
[INFO] Check 5 — cocotb RTL Simulation skipped (--gate1 mode: src/ retains Gate 0 SRAM skeleton until Milestone 2)
[PASS] Check 6a — Compiler Regression Tests (============================== 26 passed in 4.58s ==============================)
[PASS] Check 6b — Golden Model Protocol Tests (============================= 26 passed in 10.74s ==============================)
[PASS] Check 7 — Examples Bitstream Integrity (Verified 7x 64-word contexts, 4x 256-word SRAM images, and 4x SPI 0x01 bundles.)
[PASS] Check 8 — Test-Lock Integrity (10 files verified)
================================================================================
[PASS] MorphFabric verification succeeded (--gate1)
```

### 3.5 Pre-Lock Validation of `test/test.py` vs `MorphFabricGoldenModel`
```text
[PASS] cocotb:test_spi_host_loader_sram_256w_fifos_status_soft_reset matched MorphFabricGoldenModel (cycles=97416)
[PASS] cocotb:test_ping_pong_phase_morphing_1cycle_zero_glitch matched MorphFabricGoldenModel (cycles=50532)
[PASS] cocotb:test_pret_timers_cycle_exact_and_watchdog_1cycle_clamp matched MorphFabricGoldenModel (cycles=9175)
[PASS] cocotb:test_compiled_uart_tx_rx_multibaud_and_parity matched MorphFabricGoldenModel (cycles=114288)
[PASS] cocotb:test_compiled_spi_master_and_slave_all_modes matched MorphFabricGoldenModel (cycles=24718)
[PASS] cocotb:test_compiled_i2c_open_drain_ack_nack_and_clock_stretching matched MorphFabricGoldenModel (cycles=10229)
ALL 6/6 COCOTB TESTS PRE-LOCK VALIDATED AGAINST GOLDEN MODEL!
```

### 3.6 `Verilator 5.036` + `cocotb 2.0.1` Smoke Test (`SIM=verilator`, `+verilator+rand+reset+2`)
```text
     0.00ns INFO     cocotb                             Running on Verilator version 5.036 2025-04-27
     0.00ns INFO     cocotb                             Initialized cocotb v2.0.1 from /root/tt-venv/lib/python3.12/site-packages/cocotb
     0.00ns INFO     cocotb                             Running tests
     0.00ns INFO     cocotb.regression                  running test.test_reset_defaults (1/2)
   240.00ns INFO     cocotb.regression                  test.test_reset_defaults passed
     0.00ns INFO     cocotb.regression                  running test.test_sram_context_read_write (2/2)
  2700.00ns INFO     cocotb.regression                  test.test_sram_context_read_write passed
** TESTS=2 PASS=2 FAIL=0 SKIP=0                    2700.00           0.00     655891.64  **
```
