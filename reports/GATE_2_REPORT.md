# MorphFabric — Report di Verifica GATE 2 (Milestone 2: RTL Completo)

Data: 2026-12-20
Repository: `https://github.com/samueleR546/ttihp-morphfabric.git` (branch `main`)
Target: `ihp-sg13cmos5l`, `tiles: "8x4"`, `top_module: "tt_um_morphfabric"`

---

## 1. Tabella Riepilogativa GATE 2

| Verifica | Esito | Metriche / Dettagli |
| :--- | :---: | :--- |
| **Hash Test Immutati (`sha256sum -c test/LOCKED_TESTS.sha256`)** | **PASS** | `10/10` file bloccati verificati intatti (`sim/golden_model.py`, `test/*`). Zero modifiche ai test. |
| **File Structure & Zero-Trust Hygiene (`src/`)** | **PASS** | Zero `TODO`, `FIXME`, `initial`, `#delay`, `$display`; zero riferimenti obsoleti `32 LUT4`; istanza reale `RM_IHPSG13_1P_256x16_c2_bm_bist` (`sram`) al top-level con `.A_DLY(1'b1)` e `A_BIST_* = 0`. |
| **Lint Verilator (`--lint-only -Wall`)** | **PASS** | `Verilator 5.036` — `0` errori, `0` warning su tutti i 6 file in `src/`. |
| **Yosys Zero-Latch & Zero-Loop (`ihp-sg13cmos5l`)** | **PASS** | `Found and expected 0 SCCs`, `0` latch (`$dlatch`/`$adlatch`/`$_DLATCH_`/`sg13cmos5l_dl*`). |
| **Stima Celle Standard e Area Yosys (`slow_1p08V_125C`, `-D 16670`)** | **PASS** | **`11.760` celle standard** (`< 18.000` max, `< 14.500` target ideale) + **`1` macro SRAM** `RM_IHPSG13_1P_256x16_c2_bm_bist`; `2.691` FF `sg13cmos5l_dfrbpq_1` (100% reset `rst_n`); area logica **`264.786,69 µm²`**. |
| **Test Protocolli RTL `cocotb` (Icarus Verilog)** | **PASS** | `6/6` PASS (`6.127.152 ns` sim, `20,24 s`): SPI Loader 256w/FIFO/Status/Soft-Reset, Ping-Pong 1-ciclo glitch-free, PRET + Watchdog 1-ciclo, UART 8N1/8E1/8O1, SPI M/S Modi 0–3, I2C Open-Drain/ACK/Clock-Stretching. |
| **Test Protocolli RTL `cocotb` (Verilator `+verilator+rand+reset+2`)** | **PASS** | `6/6` PASS (`6.127.152 ns` sim, `9,44 s`) con inizializzazione casuale dei flip-flop pre-reset. |
| **Coerenza Bit-a-Bit RTL vs Golden Model (`sim/rtl_lockstep_cocotb.py`)** | **PASS** | `4/4` PASS — **`88.900` cicli di clock, `0` mismatch** su `(uo_out, uio_out, uio_oe)` (`uart`: 26.626, `spi`: 18.592, `i2c`: 9.738, `morph_demo`: 33.944). |
| **Regressione Compilatore & Golden Model (`pytest`)** | **PASS** | `compiler/tests`: `26 passed in 3.56s`; `sim/test_golden_protocols.py`: `26 passed in 11.18s`. |
| **Stato `info.yaml` e `docs/info.md`** | **PASS** | `source_files` aggiornato a tutti i 6 file (`tt_um_morphfabric.v`, `morph_spi_host.v`, `morph_dma_pingpong.v`, `morph_fabric.v`, `morph_periph.v`, `sram_bb.v`); `tt_tool.py --pdk ihp-sg13cmos5l --check-docs` exit `0`. |
| **Integrità File SRAM/PDN & Workflow CI** | **PASS** | Invariati `librelane_plugin_sram_pdn.py`, `odb_stripes.py`, `trim_sram_lef.py`, `src/pdn_cfg.tcl`, `src/sram_bb.v`, `src/config.json`, `.github/workflows/*`. |

---

## 2. Architettura RTL Implementata in `src/`

- `src/morph_spi_host.v`: Host SPI Slave Mode 0 (`uio[7:4]`), sincronizzatori CDC 2-FF sul dominio `clk`, FSM byte-phase non-wrapping a 22 stati, comandi `0x01..0x08`.
- `src/morph_dma_pingpong.v`: arbitro SRAM con priorità Host SPI, interfacce `sram_*_q` registrate, doppi banchi `bank_a`/`bank_b` da 1.024 bit con reset `rst_n`, pipeline DMA 66 cicli, switch atomico `bank_sel` in 1 ciclo (bloccato se `dma_busy == 1`), modalità static/phase-morphing e time-multiplexed (`tm_mode_en`, `tm_period`).
- `src/morph_fabric.v`: Micro-eFPGA DAG a 2 livelli (12 LUT4 L0 su crossbar 32:1 `GBUS`, 12 LUT4 L1 su crossbar 16:1 `MBUS`, XOR programmabile, FF `l1_q`, feedback `GBUS[23:12]` strettamente registrato da `l1_q`), crossbar uscite/trigger `OBUS`.
- `src/morph_periph.v`: sincronizzatori 2-FF (`sync_bypass`), 2× timer PRET con DPLL e watchdog 1-ciclo (`uio_oe[3:0] = 4'b0000`), 2× shifter 1–16 bit + FIFO 8×16 + `rx_hold_word` + bit-stuffer/destuffer, motore CRC/LFSR 1–32 bit (preset IEEE 802.3 CRC-32 `32'h04C11DB7` e CRC-32C `32'h1EDC6F41`).
- `src/tt_um_morphfabric.v`: top-level Tiny Tapeout con istanza `RM_IHPSG13_1P_256x16_c2_bm_bist sram` al livello superiore (compatibile col contratto `src/config.json` per placement e PDN straps), include protetti da `` `ifdef SIM `` (compatibilità trasparente col `test/Makefile` bloccato), `debug_mux` su `uo_out[7:4]`.

---

## 3. Ultime 20 Righe Grezze dei Comandi Eseguiti

### `bash scripts/gate_check.sh --full`
```text
=== MorphFabric Verification (mode: --full, root: /mnt/c/Users/user/Desktop/janestreetcontest) ===
[PASS] Check 1 — File Structure & Zero-Trust Hygiene
[PASS] Check 2 — Verilator Strict Lint (-Wall, 0 warnings, Verilator 5.036 2025-04-27 rev v5.036)
[PASS] Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (0 SCCs, 0 latches, 11760 std cells + 1 SRAM macro, area=264786.7 um^2 (ihp-sg13cmos5l))
[PASS] Check 4 — Tiny Tapeout Docs & Manifest Check
[PASS] Check 5 — Local cocotb RTL Simulation (icarus + verilator +verilator+rand+reset+2)
[PASS] Check 6a — Compiler Regression Tests (============================== 26 passed in 3.81s ==============================)
[PASS] Check 6b — Golden Model Protocol Tests (============================= 26 passed in 11.01s ==============================)
[PASS] Check 7 — Examples Bitstream Integrity (Verified 7x 64-word contexts, 4x 256-word SRAM images, and 4x SPI 0x01 bundles.)
[PASS] Check 8 — Test-Lock Integrity (10 files verified)
[PASS] Check 9 — Bit-Exact RTL vs Golden Model Lockstep (uart, spi, i2c, morph_demo)
================================================================================
[PASS] MorphFabric verification succeeded (--full)
```

### `sha256sum -c test/LOCKED_TESTS.sha256`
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

### `verilator --lint-only -Wall --top-module tt_um_morphfabric ...`
```text
- V e r i l a t i o n   R e p o r t: Verilator 5.036 2025-04-27 rev v5.036
- Verilator: Built from 0.306 MB sources in 7 modules, into 0.514 MB in 5 C++ files needing 0.000 MB
- Verilator: Walltime 0.123 s (elab=0.005, cvt=0.029, bld=0.000); cpu 0.053 s on 1 threads; alloced 25.148 MB
verilator exit=0 (0 errors, 0 warnings)
```

### `yosys` (`ihp-sg13cmos5l`, `sg13cmos5l_stdcell_slow_1p08V_125C.lib`, `abc -D 16670`)
```text
     sg13cmos5l_nand4_1            121
     sg13cmos5l_nor2_1             540
     sg13cmos5l_nor2b_1            330
     sg13cmos5l_nor3_1             205
     sg13cmos5l_nor4_1             100
     sg13cmos5l_o21ai_1            775
     sg13cmos5l_or2_1              296
     sg13cmos5l_or3_1               15
     sg13cmos5l_or4_1                4
     sg13cmos5l_xnor2_1            131
     sg13cmos5l_xor2_1              65

   Area for cell type \RM_IHPSG13_1P_256x16_c2_bm_bist is unknown!

   Chip area for module '\tt_um_morphfabric': 264786.694200

Warnings: 6 unique messages, 38 total
End of script. Logfile hash: 376d331f3e, CPU: user 5.23s system 0.10s, MEM: 136.05 MB peak
Yosys 0.33 (git sha1 2584903a060)
Time spent: 35% 2x abc (2 sec), 18% 53x opt_expr (1 sec), ...
```

### `make -C test SIM=icarus`
```text
                                                             Verify compiled examples/spi/ Master and Slave across all 4 CPOL/CPHA modes.
5922570.00ns INFO     cocotb.regression                  test.test_compiled_spi_master_and_slave_all_modes passed
5922570.00ns INFO     cocotb.regression                  running test.test_compiled_i2c_open_drain_ack_nack_and_clock_stretching (6/6)
                                                             Verify compiled examples/i2c/ open-drain invariant, START/STOP, ACK/NACK, and clock stretching.
6127152.00ns INFO     cocotb.regression                  test.test_compiled_i2c_open_drain_ack_nack_and_clock_stretching passed
6127152.00ns INFO     cocotb.regression                  *************************************************************************************************************************
                                                         ** TEST                                                             STATUS  SIM TIME (ns)  REAL TIME (s)  RATIO (ns/s) **
                                                         *************************************************************************************************************************
                                                         ** test.test_spi_host_loader_sram_256w_fifos_status_soft_reset       PASS     1948302.00           6.79     286800.96  **
                                                         ** test.test_ping_pong_phase_morphing_1cycle_zero_glitch             PASS     1010642.00           3.32     304295.83  **
                                                         ** test.test_pret_timers_cycle_exact_and_watchdog_1cycle_clamp       PASS      183502.00           0.58     318517.65  **
                                                         ** test.test_compiled_uart_tx_rx_multibaud_and_parity                PASS     2285762.00           7.28     314002.37  **
                                                         ** test.test_compiled_spi_master_and_slave_all_modes                 PASS      494362.00           1.57     313932.61  **
                                                         ** test.test_compiled_i2c_open_drain_ack_nack_and_clock_stretching   PASS      204582.00           0.67     307526.80  **
                                                         *************************************************************************************************************************
                                                         ** TESTS=6 PASS=6 FAIL=0 SKIP=0                                               6127152.00          20.24     302752.15  **
                                                         *************************************************************************************************************************
FST info: dumpfile tb.fst opened for output.
make[1]: Leaving directory '/mnt/c/Users/user/Desktop/janestreetcontest/test'
make: Leaving directory '/mnt/c/Users/user/Desktop/janestreetcontest/test'
```

### `make -C test SIM=verilator` (`+verilator+rand+reset+2`)
```text
                                                             Verify compiled examples/spi/ Master and Slave across all 4 CPOL/CPHA modes.
5922570.00ns INFO     cocotb.regression                  test.test_compiled_spi_master_and_slave_all_modes passed
5922570.00ns INFO     cocotb.regression                  running test.test_compiled_i2c_open_drain_ack_nack_and_clock_stretching (6/6)
                                                             Verify compiled examples/i2c/ open-drain invariant, START/STOP, ACK/NACK, and clock stretching.
6127152.00ns INFO     cocotb.regression                  test.test_compiled_i2c_open_drain_ack_nack_and_clock_stretching passed
6127152.00ns INFO     cocotb.regression                  *************************************************************************************************************************
                                                         ** TEST                                                             STATUS  SIM TIME (ns)  REAL TIME (s)  RATIO (ns/s) **
                                                         *************************************************************************************************************************
                                                         ** test.test_spi_host_loader_sram_256w_fifos_status_soft_reset       PASS     1948302.00           3.03     643749.70  **
                                                         ** test.test_ping_pong_phase_morphing_1cycle_zero_glitch             PASS     1010642.00           1.55     652412.37  **
                                                         ** test.test_pret_timers_cycle_exact_and_watchdog_1cycle_clamp       PASS      183502.00           0.28     652784.13  **
                                                         ** test.test_compiled_uart_tx_rx_multibaud_and_parity                PASS     2285762.00           3.47     659641.86  **
                                                         ** test.test_compiled_spi_master_and_slave_all_modes                 PASS      494362.00           0.78     633236.91  **
                                                         ** test.test_compiled_i2c_open_drain_ack_nack_and_clock_stretching   PASS      204582.00           0.32     642712.07  **
                                                         *************************************************************************************************************************
                                                         ** TESTS=6 PASS=6 FAIL=0 SKIP=0                                               6127152.00           9.44     648831.34  **
                                                         *************************************************************************************************************************
- :0: Verilog $finish
make[1]: Leaving directory '/mnt/c/Users/user/Desktop/janestreetcontest/test'
make: Leaving directory '/mnt/c/Users/user/Desktop/janestreetcontest/test'
```

### `make -C test SIM=icarus COCOTB_TEST_MODULES=sim.rtl_lockstep_cocotb`
```text
                                                            Exact cycle-by-cycle lockstep on compiled examples/i2c/ (open-drain + clock stretching).
1099106.00ns INFO     cocotb.tb                          PASS lockstep_i2c: 9738 cycles, 0 mismatches
1099106.00ns INFO     cocotb.regression                  sim.rtl_lockstep_cocotb.test_lockstep_i2c passed
1099106.00ns INFO     cocotb.regression                  running sim.rtl_lockstep_cocotb.test_lockstep_morph_demo (4/4)
                                                             Exact cycle-by-cycle lockstep on compiled examples/morph_demo/ (DMA + 1-cycle morph).
1777988.00ns INFO     cocotb.tb                          PASS lockstep_morph_demo: 33944 cycles, 0 mismatches
1777988.00ns INFO     cocotb.regression                  sim.rtl_lockstep_cocotb.test_lockstep_morph_demo passed
1777988.00ns INFO     cocotb.regression                  **********************************************************************************************************
                                                         ** TEST                                              STATUS  SIM TIME (ns)  REAL TIME (s)  RATIO (ns/s) **
                                                         **********************************************************************************************************
                                                         ** sim.rtl_lockstep_cocotb.test_lockstep_uart         PASS      532502.00           2.96     179675.18  **
                                                         ** sim.rtl_lockstep_cocotb.test_lockstep_spi          PASS      371842.00           2.04     182642.47  **
                                                         ** sim.rtl_lockstep_cocotb.test_lockstep_i2c          PASS      194762.00           1.07     182551.52  **
                                                         ** sim.rtl_lockstep_cocotb.test_lockstep_morph_demo   PASS      678882.00           3.62     187581.55  **
                                                         **********************************************************************************************************
                                                         ** TESTS=4 PASS=4 FAIL=0 SKIP=0                                1777988.00           9.70     183257.19  **
                                                         **********************************************************************************************************
FST info: dumpfile tb.fst opened for output.
make[1]: Leaving directory '/mnt/c/Users/user/Desktop/janestreetcontest/test'
make: Leaving directory '/mnt/c/Users/user/Desktop/janestreetcontest/test'
```

### `python3 /root/tt-support-tools/tt_tool.py --pdk ihp-sg13cmos5l --check-docs`
```text
Documentation check passed successfully.
tt_tool.py --check-docs exit=0
```

### `python3 -m pytest compiler/tests -v`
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

============================== 26 passed in 3.56s ==============================
```

### `python3 -m pytest sim/test_golden_protocols.py -v`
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

============================= 26 passed in 11.18s ==============================
```

---

## 4. Revisione Timing-Closure Slow-Corner (`nom_slow_1p08V_125C`, `CLOCK_PERIOD: 20` ns)

Dopo il primo run CI `gds` (`50685473329` su commit `56abf56`):
- **`docs`**, **`test`**, **`LVS`**, **`Antenna`**, **`TrDRC`**, **`IllegalOverlap`**, **`IRDropReport`** (`0.212 mV` VPWR / `0.197 mV` VGND, `0.02%`), **`Hold`** (tutti i 3 corner), **`nom_fast`** (`98.23 MHz`) e **`nom_typ`** (`64.95 MHz`) sono risultati **TUTTI VERDI**.
- Solo `Checker.SetupViolations` su `nom_slow_1p08V_125C` ha fallito (`829/829` path violati con **unico startpoint** `u_dma_pingpong.bank_sel` `_28512_/Q`, fanout `1.693` → catena lineare di 20 buffer da `8.603 ns`, `Setup WS = -6.730 ns` su `uo_out[7]`, `Reg-to-Reg WS = -4.248 ns` su `crc_reg[2]`).

### Fix Applicati (100% bit-esatti e cycle-exact, `CLOCK_PERIOD: 20` invariato)
1. **`src/morph_dma_pingpong.v`:** replicazione fisica `(* keep = "true" *) reg [63:0] bank_sel_cfg` + `reg [3:0] bank_sel_wr` con self-toggle (`~bank_sel_cfg`, `~bank_sel_wr`), preservando `64/64` + `4/4` FF distinti (`opt_merge` non li accorpa). Fanout max `bank_sel` ridotto da **`1.693` → `16..33`**.
2. **`src/morph_periph.v`:** funzioni costanti Verilog-2005 (`presc_mask15`, `len_mask16`, `len_onehot16`, `crc_mask32`, `shift_poly_rev`), comparatore singolo `pret0_half` (`{pret0_cnt, 1'b1} > {1'b0, pret0_period}`), e pre-calcolo `next_crc_d0`/`next_crc_d1` fattorizzato rispetto al bit dati tardivo `crc_data_bit`.
3. **`src/morph_fabric.v` & `src/tt_um_morphfabric.v`:** copie `dbg_uio_out`/`dbg_uio_oe` dedicate (nessun tap interno sulle porte `uio_out`/`uio_oe`) e pre-mux `dbg_early`/`dbg_late` su `uo_out[7:4]`.
4. **`src/config.json` (solo righe 4–19; blocco SRAM/PDN/DO-NOT-CHANGE intatto):** `PL_TARGET_DENSITY_PCT: 48`, `PL_TIMING_DRIVEN: true`, `GRT_ADJUSTMENT: 0.2`, `MAX_FANOUT_CONSTRAINT: 20`, `DESIGN_REPAIR_MAX_SLEW_PCT: 30`, `DESIGN_REPAIR_MAX_CAP_PCT: 30`, `PL_RESIZER_SETUP_SLACK_MARGIN: 0.6`.

### Ultime 20 Righe Grezze Verifica Locale Post-Fix

#### `bash scripts/gate_check.sh --full`
```text
=== MorphFabric Verification (mode: --full, root: /mnt/c/Users/user/Desktop/janestreetcontest) ===
[PASS] Check 1 — File Structure & Zero-Trust Hygiene
[PASS] Check 2 — Verilator Strict Lint (-Wall, 0 warnings, Verilator 5.036 2025-04-27 rev v5.036)
[PASS] Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (0 SCCs, 0 latches, 11831 std cells + 1 SRAM macro, area=271409.3 um^2 (ihp-sg13cmos5l))
[PASS] Check 4 — Tiny Tapeout Docs & Manifest Check
[PASS] Check 5 — Local cocotb RTL Simulation (icarus + verilator +verilator+rand+reset+2)
[PASS] Check 6a — Compiler Regression Tests (============================== 26 passed in 3.09s ==============================)
[PASS] Check 6b — Golden Model Protocol Tests (============================= 26 passed in 10.28s ==============================)
[PASS] Check 7 — Examples Bitstream Integrity (Verified 7x 64-word contexts, 4x 256-word SRAM images, and 4x SPI 0x01 bundles.)
[PASS] Check 8 — Test-Lock Integrity (10 files verified)
[PASS] Check 9 — Bit-Exact RTL vs Golden Model Lockstep (uart, spi, i2c, morph_demo)
================================================================================
[PASS] MorphFabric verification succeeded (--full)
```

#### Preservation & Max FF Fanout (`mf_opt_slow.json`)
```text
Total DFFs: 2759
Distinct bank_sel_cfg FFs preserved: 64 / 64
Distinct bank_sel_wr  FFs preserved: 4 / 4
Top FF Q fanout: 61 (u_dma_pingpong.dma_pipe_idx1[4]); bank_sel_cfg[*] <= 33 (was 1382 direct + 311 inv)
Buffered-cap slow-corner R2R (analyze_timing.py): 13.830 ns (46 lvl) -> 11.835 ns (35 lvl)
```

---

## 5. Revisione Timing-Closure 2 (`nom_slow_1p08V_125C`, Eliminazione Daisy-Chain `morph_fired`)

Dopo il secondo run CI `gds` (`50778914875` su commit `622986c`, durata 31 min):
- **`docs`**, **`test`**, **`LVS`** (`Circuits match uniquely`), **`TrDRC`** (`0` errori), **`IllegalOverlap`** (`0`), **`IRDropReport`** (`0.179 mV` VPWR / `0.164 mV` VGND, `0.01%`), **`Hold`** (`0` violazioni tutti i corner), **`MaxCap`** (`0` violazioni tutti i corner), **`nom_fast`** (`114.05 MHz`, `0` violazioni), **`nom_typ`** (`75.28 MHz`, `0` violazioni), **`nom_slow` Reg-to-Reg** (`+6.894 ns`, `0` violazioni) e **`nom_slow` Reg-to-Out** (`+1.117 ns`, `0` violazioni) sono risultati **TUTTI VERDI**.
- Solo **`29` violazioni `[setup in-reg]`** su `nom_slow_1p08V_125C` (`WNS = -1.771 ns`, `Fmax = 47.82 MHz`): il `100%` (`29/29`) era sul percorso `uio_in[0] -> trig_morph_req -> morph_fired -> u_dma_pingpong.bank_sel_cfg[*]/D`, dove un singolo net `morph_fired` pilotava `129` FF causando una catena lineare di 5 buffer `sg13cmos5l_buf_1` (`4.72 ns`), e `PL_RESIZER_SETUP_SLACK_MARGIN: 0.6` lasciava inattivo `ResizerTimingPostCTS` (`0` buffer di setup).

### Fix Applicati (Iterazione 2 di 5, `CLOCK_PERIOD: 20` invariato)
1. **`src/morph_dma_pingpong.v`:** aggiunte 12 repliche fisiche `(* keep = "true" *) reg [11:0] bank_sel_mfire`, doppio ingresso `trig_morph_req_a`/`trig_morph_req_b` (`cfg_mreq_sel_b` da `bank_sel_mfire[0]`), pre-fattorizzazione dei termini `morph_fire_base`/`morph_fire_req`, e **12 rami `morph_fired_grp[0..8]` + `morph_clr_fab`/`morph_clr_crc[1:0]`** non accorpabili:
   - `morph_fired_grp[0..7]` -> `bank_sel_cfg[8*g +: 8]` (`8` FF ciascuno)
   - `morph_fired_grp[8]` -> `bank_sel_wr[3:0]` + `bank_sel_mfire[11:0]` (`16` FF)
   - `morph_clr_fab` -> `u_fabric.l1_q[11:0]` (`12` FF, `~preserve_state` integrato prima del bit tardivo)
   - `morph_clr_crc[1:0]` -> `u_periph.crc_reg[31:16]` / `[15:0]` (`16` FF ciascuno)
2. **`src/morph_fabric.v` & `src/morph_periph.v` & `src/tt_um_morphfabric.v`:** cablaggio delle porte sdoppiate, split di `crc_reg` in due metà da 16 bit, e semplificazione `dbg_uio_out`/`dbg_uio_oe` direttamente da `uio_proto_out`/`uio_proto_oe` (eliminando 8 mux `obus` 16:1 duplicati e riducendo fanout `l1_out` sotto 20).
3. **`src/config.json` (solo riga 16):** `"PL_RESIZER_SETUP_SLACK_MARGIN": 1.5` (da `0.6`) per attivare `ResizerTimingPostCTS` prima del GRT (nessun'altra chiave aggiunta o modificata; blocco SRAM/PDN intatto).

### Ultime 20 Righe Grezze Verifica Locale Post-Fix 2

#### `bash scripts/gate_check.sh --full`
```text
=== MorphFabric Verification (mode: --full, root: /mnt/c/Users/user/Desktop/janestreetcontest) ===
[PASS] Check 1 — File Structure & Zero-Trust Hygiene
[PASS] Check 2 — Verilator Strict Lint (-Wall, 0 warnings, Verilator 5.036 2025-04-27 rev v5.036)
[PASS] Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (0 SCCs, 0 latches, 12091 std cells + 1 SRAM macro, area=273725.2 um^2 (ihp-sg13cmos5l))
[PASS] Check 4 — Tiny Tapeout Docs & Manifest Check
[PASS] Check 5 — Local cocotb RTL Simulation (icarus + verilator +verilator+rand+reset+2)
[PASS] Check 6a — Compiler Regression Tests (============================== 26 passed in 5.77s ==============================)
[PASS] Check 6b — Golden Model Protocol Tests (============================= 26 passed in 11.47s ==============================)
[PASS] Check 7 — Examples Bitstream Integrity (Verified 7x 64-word contexts, 4x 256-word SRAM images, and 4x SPI 0x01 bundles.)
[PASS] Check 8 — Test-Lock Integrity (10 files verified)
[PASS] Check 9 — Bit-Exact RTL vs Golden Model Lockstep (uart, spi, i2c, morph_demo)
================================================================================
[PASS] MorphFabric verification succeeded (--full)
```

#### Preservation & Post-ABC Fanout (`mf_opt2_slow.json` + `check_opt2_fanout.py`)
```text
Total cells: 12092
Total DFFs:  2771
Distinct bank_sel_cfg   FFs preserved: 64 / 64
Distinct bank_sel_wr    FFs preserved: 4 / 4
Distinct bank_sel_mfire FFs preserved: 12 / 12
bank_sel_cfg: 8 distinct en nets (sg13cmos5l_o21ai_1), TOTAL_fanout = 8 each (was 129)
bank_sel_wr+mfire: 1 distinct en net (sg13cmos5l_o21ai_1), TOTAL_fanout = 16 (was 129)
Shared 2-hop upstream (early FF-only): a21o_1 fo=11, nor2_1 fo=10
```

---

## 6. Revisione Timing-Closure 3 (`nom_slow_1p08V_125C`, Ultime 4 Violazioni `< 0.37 ns`)

Dopo il terzo run CI `gds` (`50891993102` su commit `04884e7`):
- **`docs`**, **`test`**, **`LVS`** (`0` errori), **`TrDRC`** (`0` errori), **`IllegalOverlap`** (`0`), **`IRDropReport`** (`0.220 mV` VPWR / `0.167 mV` VGND), **`Hold`** (`0` violazioni tutti i 3 corner), **`nom_fast`** (`121.36 MHz`, `0` violazioni), **`nom_typ`** (`80.13 MHz`, `0` violazioni), **`nom_slow` Reg-to-Reg** (`+4.701 ns`, `0` violazioni) e **tutte le `29` violazioni `bank_sel_cfg[*]`** (`29 -> 0`) sono **TUTTE VERDI**.
- Solo **`4` violazioni setup** residue su `nom_slow_1p08V_125C` (`WNS = -0.365 ns`, `TNS = -1.211 ns`, `Fmax = 50.72 MHz`):
  - `uio_in[0] -> u_periph.pret1_presc_cnt[11,3,14]/D` (`-0.365`, `-0.346`, `-0.338 ns`)
  - `uio_in[0] -> uo_out[5]` (`-0.162 ns`)

### Fix Applicati (Iterazione 3 di 5, `CLOCK_PERIOD: 20` invariato)
1. **`src/morph_dma_pingpong.v`:** espanso `bank_sel_mfire[12:0]` (`13` FF + `4` `bank_sel_wr` = `17` FF su `morph_fired_grp[8]`) e aggiunto `(* keep = "true" *) reg [7:0] bank_sel_aux` (aggiornato su `morph_fired_grp[9]`, `8` FF) per esportare copie non accorpabili di `cfg_sync_bypass_rep[4:0]`, `cfg_l1_ff_en_trig[11:0]`, `cfg_p1_sync_sel_a/b[3:0]` e `cfg_p0_sync_sel_a/b[3:0]`.
2. **`src/morph_fabric.v`:** diviso `GBUS` in `gbus_a` (`L0[0..5]`) e `gbus_b` (`L0[6..11]`) + `uio_in_sync_mb` per `MBUS[13:12]` (fanout `uio_in_sync[0]` sceso da `100` a `24/24/48`), separati `obus_io` e `obus_trig` (fanout `l1_out` `<= 11`), e sdoppiati `trig_pret0_sync_a/b` e `trig_pret1_sync_a/b`.
3. **`src/morph_periph.v`:** fattorizzazione late-clear di `PRET0` e `PRET1` con barriere `(* keep = "true" *)` (`p1_presc_notrig`, `p1_cnt_notrig`, `p0_presc_notrig`, `p0_cnt_notrig`) per isolare i buffer di hold dal percorso critico tardivo `p1_sync_clr_a` (`fo=16`) e `p1_sync_clr_b` (`fo=17`).
4. **`src/tt_um_morphfabric.v`:** cablaggio delle nuove porte e ristrutturazione del debug mux `uo_out[7:4]` con barriera `(* keep = "true" *) wire [3:0] dbg_base_nibble` (1 solo gate `nand2b_1` dopo `dbg_base_nibble[1..3]` verso `uo_out[5..7]`).
5. **`src/config.json` (solo righe 9–16):** `DESIGN_REPAIR_MAX_SLEW_PCT: 45`, `DESIGN_REPAIR_MAX_CAP_PCT: 45`, `PL_RESIZER_SETUP_SLACK_MARGIN: 2.5` (nessuna chiave nuova; `CLOCK_PERIOD: 20` e blocco SRAM/PDN intatti).

### Ultime 20 Righe Grezze Verifica Locale Post-Fix 3

#### `bash scripts/gate_check.sh --full`
```text
=== MorphFabric Verification (mode: --full, root: /mnt/c/Users/user/Desktop/janestreetcontest) ===
[PASS] Check 1 — File Structure & Zero-Trust Hygiene
[PASS] Check 2 — Verilator Strict Lint (-Wall, 0 warnings, Verilator 5.036 2025-04-27 rev v5.036)
[PASS] Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (0 SCCs, 0 latches, 12079 std cells + 1 SRAM macro, area=274872.8 um^2 (ihp-sg13cmos5l))
[PASS] Check 4 — Tiny Tapeout Docs & Manifest Check
[PASS] Check 5 — Local cocotb RTL Simulation (icarus + verilator +verilator+rand+reset+2)
[PASS] Check 6a — Compiler Regression Tests (============================== 26 passed in 3.45s ==============================)
[PASS] Check 6b — Golden Model Protocol Tests (============================= 26 passed in 10.69s ==============================)
[PASS] Check 7 — Examples Bitstream Integrity (Verified 7x 64-word contexts, 4x 256-word SRAM images, and 4x SPI 0x01 bundles.)
[PASS] Check 8 — Test-Lock Integrity (10 files verified)
[PASS] Check 9 — Bit-Exact RTL vs Golden Model Lockstep (uart, spi, i2c, morph_demo)
================================================================================
[PASS] MorphFabric verification succeeded (--full)
```

#### Preservation & Post-ABC Structural Check (`mf_opt3_slow.json`)
```text
Total cells: 12080 (stdcells approx 12079)
Total DFFs:  2780
bank_sel_cfg   FFs preserved: 64 / 64
bank_sel_wr    FFs preserved: 4 / 4
bank_sel_mfire FFs preserved: 13 / 13
bank_sel_aux   FFs preserved: 8 / 8
Keep barriers: p1_presc_notrig=15, p1_cnt_notrig=16, p0_presc_notrig=15, p0_cnt_notrig=16, dbg_base_nibble=4
uio_in[0] bypass mux fanouts: 24 (gbus_a), 24 (gbus_b), 48 (mbus), 4 (u_periph/dbg)
p1_sync_clr_a (bit=6540): fo=16 (< 20); p1_sync_clr_b (bit=6490): fo=17 (< 20)
bank_sel_aux[4..7] Q fanouts: 9, 7, 7, 7 (all unmerged)
uo_out[5..7]: 1x sg13cmos5l_nand2b_1 after dbg_base_nibble[1..3]
```
