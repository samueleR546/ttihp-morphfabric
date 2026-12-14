# MorphFabric — Gate 0 Zero-Trust Verification Report

**Data:** 2026-12-14  
**Repository:** `https://github.com/samueleR546/ttihp-morphfabric.git` (branch `main`)  
**Target PDK / Area:** `ihp-sg13cmos5l`, Tiny Tapeout `8x4`, `top_module: tt_um_morphfabric`, `RM_IHPSG13_1P_256x16_c2_bm_bist`  

---

## 1. Tabella Sintetica Controlli Locali (WSL `Ubuntu-24.04`)

| Controllo | Comando Eseguito | Exit Code | Esito |
| :--- | :--- | :---: | :---: |
| **Hygiene & SRAM Tie-Off** | `grep` `TODO/FIXME/initial/#[0-9]` in `src/`, scan `32 LUT4`, verifica `.A_DLY(1'b1)` e `.A_BIST_*` | `0` | **PASS** |
| **Verilator Strict Lint** | `verilator --lint-only -Wall --top-module tt_um_morphfabric -v src/sram_bb.v src/tt_um_morphfabric.v` (e `-Wno-DECLFILENAME`) | `0` | **PASS** |
| **Yosys Zero-Latch / Zero-Loop** | `yosys -p "read_verilog src/tt_um_morphfabric.v src/sram_bb.v; hierarchy -check -top tt_um_morphfabric; proc; opt; check -assert; scc -expect 0; synth -top tt_um_morphfabric; stat"` | `0` | **PASS** |
| **Tiny Tapeout Docs Check** | `python3 /root/tt-support-tools/tt_tool.py --pdk ihp-sg13cmos5l --check-docs` | `0` | **PASS** |
| **cocotb SRAM Smoke Sim** | `make -C test clean && make -C test && python3 -m cocotb_tools.check_results test/results.xml` | `0` | **PASS** |
| **Compiler Regression (`pytest`)** | `python3 -m pytest compiler/tests -v` | `0` | **PASS** |
| **Zero-Trust Gate Script** | `bash scripts/gate_check.sh --gate0` | `0` | **PASS** |
| **SRAM LEF Gap Trim (`SramClassic`)** | `trim_sram_lef.trim()` su `RM_IHPSG13_1P_256x16_c2_bm_bist.lef` (109 PIN invariati) | `0` | **PASS** |
| **Workflow Integrity Diff** | `git diff origin/main -- .github/workflows/` | `0` | **PASS** |

---

## 2. Ultime 20 Righe Grezze di Ogni Comando (`tail -n 20`)

### 2.1 Hygiene & Istanziazione Reale SRAM
```text
$ grep -rnE 'TODO|FIXME|\binitial\b|#[0-9]' src/
(0 forbidden pattern matches)
$ grep -rniE --exclude-dir=__pycache__ '32[[:space:]-]*LUT4?' SPEC.md docs src info.yaml README.md compiler
(0 obsolete 32-LUT4 matches)
$ grep -nE 'RM_IHPSG13_1P_256x16_c2_bm_bist|\.A_DLY|\.A_BIST_' src/tt_um_morphfabric.v
6: * Instantiates the hard IHP RM_IHPSG13_1P_256x16_c2_bm_bist macro with
45:  RM_IHPSG13_1P_256x16_c2_bm_bist sram (
52:      .A_DLY       (1'b1),
55:      .A_BIST_CLK  (1'b0),
56:      .A_BIST_EN   (1'b0),
57:      .A_BIST_MEN  (1'b0),
58:      .A_BIST_WEN  (1'b0),
59:      .A_BIST_REN  (1'b0),
60:      .A_BIST_ADDR (8'd0),
61:      .A_BIST_DIN  (16'd0),
62:      .A_BIST_BM   (16'd0)
```

### 2.2 Verilator Strict Lint (`-Wall`)
*(Exit code `0`, output vuoto: zero warning e zero errori sia con `-v src/sram_bb.v` sia con `-Wno-DECLFILENAME` in modalità LibreLane.)*
```text
```

### 2.3 Yosys Zero-Latch, Zero-Loop & Sintesi
```text
   Number of public wire bits:     156
   Number of memories:               0
   Number of memory bits:            0
   Number of processes:              0
   Number of cells:                118
     $_ANDNOT_                       3
     $_AND_                         18
     $_DFFE_PN0N_                   16
     $_DFFE_PN0P_                   40
     $_DFF_PN0_                     24
     $_MUX_                          9
     $_NOR_                          1
     $_ORNOT_                        2
     $_OR_                           3
     $_XOR_                          1
     RM_IHPSG13_1P_256x16_c2_bm_bist      1

End of script. Logfile hash: ce1839bc77, CPU: user 0.12s system 0.00s, MEM: 12.81 MB peak
Yosys 0.33 (git sha1 2584903a060)
Time spent: 38% 1x abc (0 sec), 16% 20x opt_expr (0 sec), ...
```

### 2.4 Tiny Tapeout Docs Check (`tt_tool.py --check-docs`)
```text
Documentation check passed successfully.
```

### 2.5 `cocotb` SRAM Smoke Test (`Icarus Verilog 12.0` + `cocotb 2.0.1`)
```text
     0.00ns INFO     cocotb                             Seeding Python random module with 1797239074
     0.00ns INFO     cocotb                             Initialized cocotb v2.0.1 from /root/tt-venv/lib/python3.12/site-packages/cocotb
     0.00ns INFO     cocotb                             Running tests
     0.00ns INFO     cocotb.regression                  running test.test_reset_defaults (1/2)
                                                            Verify deterministic zero outputs on uo_out, uio_out, and uio_oe after rst_n pulse.
   240.00ns INFO     cocotb.regression                  test.test_reset_defaults passed
   240.00ns INFO     cocotb.regression                  running test.test_sram_context_read_write (2/2)
                                                            Write and read back 16-bit words across all 4 SRAM context regions and verify reset clear.
  2700.00ns INFO     cocotb.regression                  test.test_sram_context_read_write passed
  2700.00ns INFO     cocotb.regression                  *******************************************************************************************
                                                        ** TEST                               STATUS  SIM TIME (ns)  REAL TIME (s)  RATIO (ns/s) **
                                                        *******************************************************************************************
                                                        ** test.test_reset_defaults            PASS         240.00           0.02       9715.22  **
                                                        ** test.test_sram_context_read_write   PASS        2460.00           0.01     295958.12  **
                                                        *******************************************************************************************
                                                        ** TESTS=2 PASS=2 FAIL=0 SKIP=0                    2700.00           0.04      61312.95  **
                                                        *******************************************************************************************
FST info: dumpfile tb.fst opened for output.
make[1]: Leaving directory '/mnt/c/Users/user/Desktop/janestreetcontest/test'
make: Leaving directory '/mnt/c/Users/user/Desktop/janestreetcontest/test'
```

### 2.6 Compiler Packer Regression (`pytest compiler/tests -v`)
```text
compiler/tests/test_morph_pack.py::test_protocol_examples_compile_and_verify_1000_vectors[usb_ls_preamble.v-usb_ls_preamble.cfg.json] PASSED [ 29%]
compiler/tests/test_morph_pack.py::test_protocol_examples_compile_and_verify_1000_vectors[usb_ls_payload.v-usb_ls_payload.cfg.json] PASSED [ 33%]
compiler/tests/test_morph_pack.py::test_protocol_examples_compile_and_verify_1000_vectors[spi_master_phase.v-spi_master_phase.cfg.json] PASSED [ 37%]
compiler/tests/test_morph_pack.py::test_external_yosys_synth_lut4_json_flow PASSED [ 41%]
compiler/tests/test_morph_pack.py::test_explicit_l1_q_l1_d_ports_and_gate_variants PASSED [ 45%]
compiler/tests/test_morph_pack.py::test_corrupted_bitstream_fails_verify_equivalence PASSED [ 50%]
compiler/tests/test_morph_pack.py::test_reject_combinational_depth_gt_2_json PASSED [ 54%]
compiler/tests/test_morph_pack.py::test_reject_combinational_depth_gt_2_verilog PASSED [ 58%]
compiler/tests/test_morph_pack.py::test_reject_combinational_cycles PASSED [ 62%]
compiler/tests/test_morph_pack.py::test_reject_l0_overflow_gt_12 PASSED  [ 66%]
compiler/tests/test_morph_pack.py::test_reject_l1_overflow_gt_12 PASSED  [ 70%]
compiler/tests/test_morph_pack.py::test_reject_latch_and_bad_async_reset PASSED [ 75%]
compiler/tests/test_morph_pack.py::test_cli_compile_and_merge_256_word_sram PASSED [ 79%]
compiler/tests/test_morph_pack.py::test_cli_returns_nonzero_on_invalid_json PASSED [ 83%]
compiler/tests/test_morph_pack.py::test_peripheral_words_57_to_63_bit_exact PASSED [ 87%]
compiler/tests/test_morph_pack.py::test_all_gbus_and_obus_port_names PASSED [ 91%]
compiler/tests/test_morph_pack.py::test_word_level_dff_variants PASSED   [ 95%]
compiler/tests/test_morph_pack.py::test_reject_unknown_ports_and_comb_rst_n PASSED [100%]

============================== 24 passed in 4.19s ==============================
```

### 2.7 Esecuzione Completa `bash scripts/gate_check.sh --gate0`
```text
=== MorphFabric Verification (mode: --gate0, root: /mnt/c/Users/user/Desktop/janestreetcontest) ===
[PASS] Check 1 — File Structure & Zero-Trust Hygiene
[PASS] Check 2 — Verilator Strict Lint (-Wall)
[PASS] Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (0 SCCs, 0 latches)
[PASS] Check 4 — Tiny Tapeout Docs & Manifest Check
[PASS] Check 5 — Local cocotb RTL Simulation
[PASS] Check 6 — Compiler Regression Tests (24 passed in 3.76s)
[INFO] Check 7 — Test-Lock Integrity skipped (--gate0 mode)
================================================================================
[PASS] MorphFabric verification succeeded (--gate0)
```

### 2.8 Fix PDN / `IRDropReport` OpenROAD 26Q4 (`SramClassic` + `trim_sram_lef.py`)
Per risolvere i falsi positivi `[PSM-0043]` / `[PSM-0069]` introdotti da OpenROAD 26Q4 (`LibreLane 3.1.0rc1` su `tt-gds-action@ttihp27a`) quando le stripe verticali `VPWR` di `Project.ExtendPowerStripes` attraversano il gap vuoto `Metal4 OBS` tra `VDD!` e `VDDARRAY!` (`y = 39.085..45.205`), `src/config.json` seleziona il flow `SramClassic` definito in `librelane_plugin_sram_pdn.py`: a runtime genera copie temporanee in `runs/wokwi/trimmed_lef/` lasciando tutti i `PIN` del PDK invariati al byte (zero file LEF modificati o committati nel repository) e applica la patch difensiva sugli escape `netgen` JSON.
```text
AST OK: trim_sram_lef.py
AST OK: librelane_plugin_sram_pdn.py
  Metal4 OBS 182.22 39.085 190.13 45.205: cut at 184.77..187.58 -> 2 piece(s)
  Metal4 OBS 193.46 39.085 201.37 45.205: cut at 196.01..198.82 -> 2 piece(s)
  Metal4 OBS 204.7 39.085 212.61 45.205: cut at 207.25..210.06 -> 2 piece(s)
  Metal4 OBS 215.94 39.085 223.85 45.205: cut at 218.49..221.3 -> 2 piece(s)
  Metal4 OBS 227.18 39.085 236.8 45.205: cut at 229.73..232.54 -> 2 piece(s)
Verified 109 PIN sections are byte-identical.
Verified x=71.7..74.51 gap is cleanly split (tile x=75.06..77.87).
```

### 2.9 Integrità Workflow GitHub Actions (`git diff origin/main -- .github/workflows/`)
*(Exit code `0`, output vuoto: nessuna modifica apportata a `.github/workflows/` rispetto al repository `samueleR546/ttihp-morphfabric`.)*
```text
```
