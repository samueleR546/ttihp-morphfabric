## How it works

**MorphFabric** (`tt_um_morphfabric`) is a 24-LUT4 DAG micro-eFPGA and hard-perimeter protocol emulator built on the **IHP 130 nm SG13CMOS5L** process in a **Tiny Tapeout `8x4`** tile footprint (`50–60 MHz` target clock, `50 MHz` conservative CI timing closure, `< 18,000` standard cells max + `1` hard SRAM macro at `< 60%` utilization). It combines a fast, glitch-free configurable fabric with deterministic hardware timing, serialization, and CRC/LFSR engines so that multi-phase protocols (such as UART, SPI, I2C, USB Low-Speed 1.5 Mbps, and 10BASE-T Ethernet) can execute autonomously without CPU bit-banging.

### Core Architecture
1. **Stratified 24-LUT4 Acyclic Fabric (Strict DAG):**
   - **Level 0 (`12 × L0_LUT4`):** Selects inputs from the 32-bit Global Bus (`GBUS[31:0]`, carrying synchronized pins `ui_in_sync[7:0]`, `uio_in_sync[3:0]`, registered L1 feedback `l1_q[11:0]`, timer events, shifter status, bit-stuffer hit, and `crc_match`) via a full `240`-bit `L0_XBAR`, outputting onto the 16-bit Middle Bus (`MBUS[15:0]`).
   - **Level 1 (`12 × L1` Macrocells):** Selects inputs from `MBUS[15:0]` via `L1_XBAR`, computes `L1_LUT4`, optionally XORs with `pret0_half` or adjacent `l0_out[k^1]` (single-cell Manchester/NRZI encoding), and drives either a resettable flip-flop `l1_q[k]` or combinational bypass onto `OBUS[15:0]`.
   - **Zero Combinational Loops:** Because only primary inputs and registered flip-flop states feed `GBUS`, combinational feedback loops are structurally impossible regardless of configuration bits.

2. **1-Cycle SRAM Ping-Pong Phase-Morphing Engine:**
   - A single `RM_IHPSG13_1P_256x16_c2_bm_bist` hard SRAM macro (`4,096` bits = `4 × 1,024-bit` contexts of `64 × 16-bit` words) stores up to four complete protocol phases (`ctx_id = 0..3`).
   - Two `1,024`-bit shadow register banks (`bank_a` and `bank_b`, deterministically reset to `1024'd0` via `rst_n`, while `running == 1'b0` forces `uo_out[1:0] = 0`, `uio_out[3:0] = 0`, `uio_oe[3:0] = 0`) alternate under `bank_sel`: while one bank actively drives the fabric, a 66-cycle background DMA controller prefetches the next context from SRAM into the standby bank (with strict Host SPI priority arbitration).
   - When a phase-morph condition triggers (`morph_req`, `pret0_hit`, `rx_word_done`, Trimberger cyclic `tm_mode_en` timer, or SPI `force_morph`) and `!dma_busy`, `bank_sel` flips in **1 clock cycle** for atomic, glitch-free protocol phase transitions.

3. **Hard Protocol Perimeter:**
   - **PRET0 & PRET1 Timers:** Two 16-bit timers with 4-bit power-of-2 prescalers (`24`-bit+ effective range), 50% duty-cycle `pret0_half` output, DPLL edge synchronization on `ui_in_sync[0]` / `uio_in_sync[0]`, and a **1-cycle hardware safety watchdog** on PRET1 that immediately tri-states `uio_oe[3:0] <= 4'b0000` and asserts `watchdog_fault` (`uo[3]`) upon a deadline miss.
   - **Dual Serial Shifters & `8 × 16` FIFOs:** Independent 1–16 bit TX/RX shifters (MSB/LSB-first, auto-FIFO pop/push), dual `8 × 16`-bit FIFOs, configurable consecutive-`1` bit-stuffer/destuffer (`stuff_en`, `stuff_thresh`), and bypassable 2-FF input synchronizers (`sync_bypass[1:0]`).
   - **Programmable 1–32 bit CRC/LFSR:** Supports arbitrary `<= 16`-bit polynomials plus the hardwired **IEEE 802.3 CRC-32** (`32'h04C11DB7`) preset enabled when `crc_width == 5'd31` (and **CRC-32C** `32'h1EDC6F41` for `16'h6F41`), with configurable reflection, seed, output inversion, and `crc_match` magic-residue detection.

### Pinout

| Pin | Direction | Signal | Description |
| :--- | :--- | :--- | :--- |
| `ui[7:0]` | Input | `proto_in[7:0]` | Dedicated protocol inputs (`ui[0]` = UART_RX / DPLL edge input 0, `ui[1]` = alt RX, `ui[7:2]` = general inputs) |
| `uo[1:0]` | Output | `proto_out[1:0]` | Dedicated crossbar-selected protocol outputs (`uo[0]` = UART_TX / out 0, `uo[1]` = out 1) |
| `uo[2]` | Output | `host_irq` | Host interrupt (`~rx_empty`, active high when RX FIFO contains data) |
| `uo[3]` | Output | `watchdog_fault` | Latched PRET1 deadline-miss safety fault indicator |
| `uo[7:4]` | Output | `debug_mux[3:0]` | Real-time diagnostic probe selected by `W[63][15:12]` (`bank_sel`, `active_ctx`, `dma_busy`, timer hits, `l1_q`, etc.) |
| `uio[3:0]` | Bidir | `proto_io[3:0]` | Protocol I/Os (`SPI CS/MOSI/MISO/SCK`, `I2C SCL/SDA`, `USB D+/D-`, `10BASE-T TX+/TX-/RX`) |
| `uio[4]` | Input | `host_spi_cs_n` | Host SPI Mode 0 Slave Chip Select (active low) |
| `uio[5]` | Input | `host_spi_mosi` | Host SPI Mode 0 Slave MOSI |
| `uio[6]` | Bidir | `host_spi_miso` | Host SPI Mode 0 Slave MISO (tri-stated when `CS_n = 1`) |
| `uio[7]` | Input | `host_spi_sclk` | Host SPI Mode 0 Slave Clock (`<= 5 MHz` recommended) |

## How to test

Because the on-chip `RM_IHPSG13_1P_256x16_c2_bm_bist` SRAM is volatile and clears upon power-down or Tiny Tapeout project-mux deselection, the host controller (such as the demo board's **RP2350**) initializes and operates MorphFabric via **SPI Mode 0 (`CPOL=0, CPHA=0`, MSB-first)** on `uio[7:4]`.

### Host SPI Initialization Sequence
1. **Reset & Safe Idle:** Supply a `50–60 MHz` `clk` with `ena = 1`, hold `CS_n` (`uio[4]`) high, and pulse `rst_n = 0` for `>= 10` clock cycles before releasing `rst_n = 1`. On reset release, `running = 0`, `uo_out[1:0] = 2'b00`, `uio_out[3:0] = 4'b0000`, and `uio_oe[3:0] = 4'b0000`.
2. **Load Context Bitstreams (`0x01` / `0x02`):** Generate 64-word (`1,024`-bit) context images using `compiler/morph_pack.py` (defaulting unused `OBUS` selectors to `4'd12 = 1'b0`) and burst-write them into SRAM (`addr = {ctx_id[1:0], word_idx[5:0]}`) using SPI command `0x01` (`[0x01] [ADDR] [DATA_H] [DATA_L] ...`). Verify contents with burst readback `0x02` (`[0x02] [ADDR] [DUMMY] [RDATA_H] [RDATA_L] ...`).
3. **Load & Start Context 0 (`0x03` or `0x07`, `0x06`):**
   - **One-shot boot (`0x03`):** Push initial TX payload words via `PUSH_TX_FIFO` (`[0x04] [TX_HI] [TX_LO]`), then send `LOAD_AND_RUN_CTX` (`[0x03] [0x00]`) to trigger the `66`-cycle DMA prefetch of Context 0, atomically flip `bank_sel`, and assert `running = 1`. Poll `READ_STATUS` (`[0x06] [0x00]`) until `dma_busy == 0 && running == 1` (`STATUS = {watchdog_fault, dma_busy, rx_empty, tx_full, bank_sel, active_ctx[1:0], running}`).
   - **Two-step staged boot (`0x07`):** Alternatively, send `WRITE_CTRL` (`[0x07] [0x20]`) for `prefetch_trig = 1, prefetch_ctx = 0`, poll `dma_busy == 0` via `0x06`, send `[0x07] [0x10]` (`force_morph = 1`), optionally prefetch Context 1 (`[0x07] [0x60]`), and start execution with `[0x07] [0x09]` (`wd_clr = 1, run_en = 1`).
4. **Exchange Protocol Data (`0x04`, `0x05`, `0x08`):**
   - Push TX payload words via `PUSH_TX_FIFO` (`[0x04] [TX_HI] [TX_LO]`).
   - Monitor `uo[2]` (`host_irq`) or `STATUS[5]` (`rx_empty == 0`), pop received words with `POP_RX_FIFO` (`[0x05] [0x00] [0x00] [0x00]`), and inspect the 32-bit CRC accumulator via diagnostic command `READ_CRC_32` (`[0x08] [0x00] [0x00]*4`).
   - Send `[0x07] [0x02]` (`soft_rst`) to halt and reset protocol state/FIFOs/watchdog while preserving all 256 words in SRAM.

### Local Verification Suite
- Run `bash scripts/gate_check.sh --full` to execute all Zero-Trust checks:
  - `sha256sum -c test/LOCKED_TESTS.sha256` (immutable test & golden model integrity)
  - `verilator --lint-only -Wall` across all `src/*.v` (zero errors, zero warnings)
  - Yosys zero-latch / zero-SCC check and `ihp-sg13cmos5l` standard-cell area mapping (`< 18,000` cells + `1` `RM_IHPSG13_1P_256x16_c2_bm_bist`)
  - Locked `cocotb` suite (`make -C test SIM=icarus` and `make -C test SIM=verilator` with `+verilator+rand+reset+2`) covering Host SPI Loader, 1-cycle glitch-free Ping-Pong Morphing, PRET & 1-cycle Watchdog clamp, UART TX/RX, SPI Master/Slave Modes 0–3, and I2C Master open-drain/clock-stretching
  - Cycle-by-cycle RTL vs. Python Golden Model lockstep check (`sim/rtl_lockstep_cocotb.py`) across all `examples/` protocols
  - Compiler and Golden Model `pytest` suites (`compiler/tests/` and `sim/test_golden_protocols.py`)

## External hardware

- **Host Controller:** Tiny Tapeout demo board with **RP2350** (providing the `50–60 MHz` clock and SPI Mode 0 master on `uio[7:4]`). The Host SPI slave pinout on `uio[7:4]` matches the bottom row of the standard Tiny Tapeout SPI Pmod (`tinytapeout.com/specs/pinouts/`), leaving the top row (`uio[3:0]`) and dedicated `ui`/`uo` pins available for external protocol hardware:
  - **UART:** Standard Tiny Tapeout UART Pmod on `uio[3:0]` (`CTS/TXD/RXD/RTS`) or dedicated USB-UART bridge on `ui[0]` / `uo[0]`.
  - **SPI:** Standard Tiny Tapeout / Digilent SPI Pmod on `uio[3:0]` (`CS/MOSI/MISO/SCK`).
  - **I2C:** Tiny Tapeout I2C Pmod on `uio[3:0]` (`uio[2]=SCL, uio[3]=SDA` or crossbar-mapped `uio[0]=SCL, uio[1]=SDA`) with external `2.2–4.7 kΩ` pull-up resistors (MorphFabric emulates open-drain driving via `uio_oe`).
  - **USB Low-Speed (1.5 Mbps):** Passive USB Type-A/Type-C Pmod on `uio[0]` (`D+`) and `uio[1]` (`D-`) with `22–33 Ω` series resistors and a `1.5 kΩ` pull-up resistor from `D-` to `3.3 V`.
  - **10BASE-T Ethernet:** Differential 10BASE-T Pmod with isolation magnetics and series termination resistors on `uio[0]`/`uio[1]` (`TX+`/`TX-`) and a differential comparator front-end feeding `uio[2]` (`RX_DATA`).
