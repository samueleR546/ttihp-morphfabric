#!/usr/bin/env python3
# SPDX-FileCopyrightText: (c) 2026 Samuele Ravetta
# SPDX-License-Identifier: Apache-2.0
"""MorphFabric Cycle-Accurate, Bit-Exact Golden Model (`SPEC.md` Gate 1).

Faithfully simulates the frozen 24-LUT4 (12 L0 + 12 L1), 1,024-bit context
(64 x 16-bit) MorphFabric ASIC architecture at the exact top-level pin
interface (`ui_in`, `uo_out`, `uio_in`, `uio_out`, `uio_oe`, `rst_n`, `ena`)
with non-blocking flip-flop (`<=`) semantics:

  - 2-level strictly acyclic DAG fabric (`GBUS[31:0]`, `MBUS[15:0]`, `OBUS[15:0]`)
    with feedback `GBUS[23:12]` taken strictly from registered `l1_q[11:0]`.
  - L1 macrocell with programmable XOR (`xor_src`) and selectable FF (`l1_ff_en`).
  - Behavioral `RM_IHPSG13_1P_256x16_c2_bm_bist` SRAM (256 x 16-bit = 4 contexts)
    behind registered `sram_*_q` inputs.
  - Dual 1,024-bit shadow banks (`bank_a`, `bank_b`), 66-cycle pipelined DMA
    prefetch with strict Host SPI arbitration priority, atomic 1-cycle `bank_sel`
    switch (blocked while `dma_busy == 1`), event-driven phase morphing, and
    Trimberger cyclic time-multiplexing.
  - Dual 24+-bit prescaled PRET timers with DPLL edge sync and 1-cycle hardware
    safety watchdog clamping `uio_oe[3:0] = 0` and raising `uo_out[3] = 1`.
  - Dual 1-16-bit TX/RX serial shifters (MSB/LSB, auto/manual FIFO), 8x16 TX/RX
    FIFOs, consecutive-1s bit stuffer/destuffer, and 2-FF input synchronizers.
  - 1-32-bit programmable CRC/LFSR engine (IEEE 802.3 CRC-32 & CRC-32C presets).
  - Host SPI Slave Mode 0 (`CPOL=0, CPHA=0`, MSB-first) on `uio[7:4]` implementing
    all commands `0x01..0x08` with a non-wrapping byte-phase FSM.
"""

from __future__ import annotations

from typing import Dict, List, Optional, Sequence, Tuple


def _bit_reverse(val: int, width: int) -> int:
    out = 0
    for i in range(width):
        if (val >> i) & 1:
            out |= 1 << (width - 1 - i)
    return out


class MorphFabricGoldenModel:
    """Bit-exact, cycle-accurate simulator for `tt_um_morphfabric`."""

    # Host SPI Slave byte-phase FSM states (non-wrapping)
    ST_CMD = 0
    ST_W_ADDR = 1
    ST_W_HI = 2
    ST_W_LO = 3
    ST_R_ADDR = 4
    ST_R_DUMMY = 5
    ST_R_HI = 6
    ST_R_LO = 7
    ST_LOAD_CTX = 8
    ST_TX_HI = 9
    ST_TX_LO = 10
    ST_RX_DUMMY = 11
    ST_RX_HI = 12
    ST_RX_LO = 13
    ST_STATUS = 14
    ST_CTRL = 15
    ST_CRC_DUMMY = 16
    ST_CRC3 = 17
    ST_CRC2 = 18
    ST_CRC1 = 19
    ST_CRC0 = 20
    ST_IDLE_WAIT = 21

    # Host SPI command opcodes
    CMD_WRITE_SRAM = 0x01
    CMD_READ_SRAM = 0x02
    CMD_LOAD_AND_RUN = 0x03
    CMD_PUSH_TX_FIFO = 0x04
    CMD_POP_RX_FIFO = 0x05
    CMD_READ_STATUS = 0x06
    CMD_WRITE_CTRL = 0x07
    CMD_READ_CRC32 = 0x08

    # Idle uio_in value for Host SPI (CS_n = uio_in[4] = 1, SCLK = 0, MOSI = 0)
    SPI_IDLE_UIO = 0x10

    def __init__(self, sram_init: Optional[Sequence[int]] = None) -> None:
        # Volatile foundry SRAM macro has no reset pin; initialized on power-up.
        self.sram_mem: List[int] = [0] * 256
        if sram_init is not None:
            self.preload_sram(sram_init)
        self.sram_dr_r: int = 0
        self.cycle_count: int = 0
        self._reset_registers()

    def preload_sram(self, words: Sequence[int], base_addr: int = 0) -> None:
        """Directly initialize SRAM contents (simulating prior SPI load)."""
        if base_addr < 0 or base_addr + len(words) > 256:
            raise ValueError(f"SRAM preload out of bounds: base={base_addr}, len={len(words)}")
        for idx, val in enumerate(words):
            self.sram_mem[base_addr + idx] = int(val) & 0xFFFF

    def _reset_registers(self) -> None:
        # Shadow configuration banks (SPEC 1.3: deterministic reset to 0)
        self.bank_a: List[int] = [0] * 64
        self.bank_b: List[int] = [0] * 64
        self.bank_sel: int = 0
        self.active_ctx: int = 0
        self.standby_ctx: int = 0
        self.running: int = 0
        self.dma_busy: int = 0
        self.morph_pending: int = 0
        self.watchdog_fault: int = 0
        self.just_morphed: int = 0

        # DMA pipeline registers (64 req + 2 pipeline = 66 cycles)
        self.dma_req_active: int = 0
        self.dma_target_ctx: int = 0
        self.dma_idx: int = 0
        self.dma_auto_run: int = 0
        self.dma_pipe_v0: int = 0
        self.dma_pipe_v1: int = 0
        self.dma_pipe_idx0: int = 0
        self.dma_pipe_idx1: int = 0

        # Registered SRAM macro inputs (SPEC 2.5)
        self.sram_men_q: int = 0
        self.sram_wen_q: int = 0
        self.sram_ren_q: int = 0
        self.sram_addr_q: int = 0
        self.sram_din_q: int = 0
        self.sram_bm_q: int = 0
        self.spi_rd_pipe0: int = 0
        self.spi_rd_pipe1: int = 0
        self.spi_sram_rd_buf: int = 0

        # Fabric & input synchronizers
        self.l1_q: int = 0
        self.tm_cnt: int = 0
        self.ui_ff1: int = 0
        self.ui_ff2: int = 0
        self.uio_ff1: int = 0
        self.uio_ff2: int = 0
        self.prev_ui0: int = 0
        self.prev_uio0: int = 0
        self.prev_morph_req: int = 0

        # PRET0 & PRET1 timers
        self.pret0_presc_cnt: int = 0
        self.pret0_cnt: int = 0
        self.pret0_armed: int = 0
        self.pret1_presc_cnt: int = 0
        self.pret1_cnt: int = 0
        self.pret1_armed: int = 0

        # 8 x 16-bit TX & RX FIFOs
        self.tx_fifo: List[int] = [0] * 8
        self.tx_wptr: int = 0
        self.tx_rptr: int = 0
        self.tx_cnt: int = 0
        self.rx_fifo: List[int] = [0] * 8
        self.rx_wptr: int = 0
        self.rx_rptr: int = 0
        self.rx_cnt: int = 0

        # Serial shifters & bit-stuffer
        self.tx_shifter: int = 0
        self.tx_bit_cnt: int = 0
        self.tx_loaded: int = 0
        self.tx_ones_cnt: int = 0
        self.rx_shifter: int = 0
        self.rx_bit_cnt: int = 0
        self.rx_word_done: int = 0
        self.rx_ones_cnt: int = 0
        self.rx_hold_word: int = 0
        self.rx_hold_valid: int = 0

        # CRC / LFSR engine
        self.crc_reg: int = 0

        # Host SPI Slave Mode 0 (`uio[7:4]`)
        self.spi_csn_ff1: int = 1
        self.spi_csn_ff2: int = 1
        self.spi_sclk_ff1: int = 0
        self.spi_sclk_ff2: int = 0
        self.spi_sclk_d: int = 0
        self.spi_mosi_ff1: int = 0
        self.spi_mosi_ff2: int = 0
        self.spi_state: int = self.ST_CMD
        self.spi_bit_cnt: int = 0
        self.spi_rx_shift: int = 0
        self.spi_tx_shift: int = 0
        self.spi_addr: int = 0
        self.spi_hi_byte: int = 0
        self.spi_lo_buf: int = 0
        self.spi_pop_valid: int = 0
        self.spi_crc_snap: int = 0

    @staticmethod
    def _crc_params(words: Sequence[int]) -> Tuple[int, int, int, int, int, int, int, int, int]:
        """Decode (width_m1, width_n, mask, poly_eff, init_1, xor_out, reflect, src_tx, lfsr_mode)."""
        w62 = words[62] & 0xFFFF
        w63 = words[63] & 0xFFFF
        width_m1 = w63 & 0x1F
        width_n = width_m1 + 1
        mask = (1 << width_n) - 1
        init_1 = (w63 >> 5) & 1
        xor_out = (w63 >> 6) & 1
        reflect = (w63 >> 7) & 1
        src_tx = (w63 >> 8) & 1
        lfsr_mode = (w63 >> 9) & 1

        if width_m1 <= 15:
            poly_eff = w62
        elif width_m1 == 31 and w62 in (0x1DB7, 0x0000):
            poly_eff = 0x04C11DB7
        elif width_m1 == 31 and w62 == 0x6F41:
            poly_eff = 0x1EDC6F41
        else:
            poly_eff = w62
        return width_m1, width_n, mask, poly_eff, init_1, xor_out, reflect, src_tx, lfsr_mode

    def _compute_crc_match(self, words: Sequence[int]) -> int:
        w62 = words[62] & 0xFFFF
        width_m1, _, mask, _, _, xor_out, reflect, _, _ = self._crc_params(words)
        masked_reg = self.crc_reg & mask
        if xor_out == 0:
            return int(masked_reg == 0)
        if reflect == 1:
            if width_m1 == 31 and w62 in (0x1DB7, 0x0000):
                return int(masked_reg == 0xDEBB20E3)
            if width_m1 == 31 and w62 == 0x6F41:
                return int(masked_reg == 0xB798B438)
            if width_m1 == 15 and w62 == 0x8005:
                return int(masked_reg == 0xB001)
            if width_m1 == 15 and w62 == 0x1021:
                return int(masked_reg == 0xF0B8)
            if width_m1 == 4 and w62 == 0x0005:
                return int(masked_reg == 0x06)
        return int(masked_reg == 0)

    def _status_byte(self) -> int:
        rx_empty = int(self.rx_cnt == 0)
        tx_full = int(self.tx_cnt == 8)
        return (
            ((self.watchdog_fault & 1) << 7)
            | ((self.dma_busy & 1) << 6)
            | ((rx_empty & 1) << 5)
            | ((tx_full & 1) << 4)
            | ((self.bank_sel & 1) << 3)
            | ((self.active_ctx & 3) << 1)
            | (self.running & 1)
        )

    def _eval_comb(self, ui_in: int, uio_in: int) -> Dict[str, int]:
        """Evaluate all purely combinational fabric, peripheral-flag, and pin nodes."""
        ui_in &= 0xFF
        uio_in &= 0xFF
        w = self.bank_b if self.bank_sel else self.bank_a

        # W[59]: PRET configs
        w59 = w[59]
        p0_prescale = w59 & 0xF
        p0_mode = (w59 >> 4) & 0x3
        p0_edge_src = (w59 >> 6) & 0x3
        p1_prescale = (w59 >> 8) & 0xF
        p1_mode = (w59 >> 12) & 0x3
        p1_wd_action = (w59 >> 14) & 0x3
        pret0_period = w[58]
        pret1_period = w[60]

        # W[61]: Serial & stuffer configs
        w61 = w[61]
        tx_len_m1 = w61 & 0xF
        rx_len_m1 = (w61 >> 4) & 0xF
        tx_lsb = (w61 >> 8) & 1
        rx_lsb = (w61 >> 9) & 1
        tx_auto = (w61 >> 10) & 1
        rx_auto = (w61 >> 11) & 1
        stuff_en = (w61 >> 12) & 1
        stuff_thresh = (w61 >> 13) & 0x7

        # W[63]: Sync bypass & debug mux
        w63 = w[63]
        sync_bypass = (w63 >> 10) & 0x3
        debug_mux = (w63 >> 12) & 0xF

        ui_in_sync = ui_in if (sync_bypass & 1) else self.ui_ff2
        uio_in_sync = (uio_in & 0x0F) if (sync_bypass & 2) else self.uio_ff2

        # PRET combinational flags (functions of FFs only)
        p0_presc_tick = int(self.pret0_presc_cnt == ((1 << p0_prescale) - 1))
        p0_run_gate = (self.running == 1) and (p0_mode != 0) and (p0_mode != 2 or self.pret0_armed == 1)
        pret0_hit = int(p0_run_gate and (p0_presc_tick == 1) and (self.pret0_cnt == pret0_period))
        pret0_half = int(
            (p0_mode != 0)
            and (p0_mode != 2 or self.pret0_armed == 1)
            and (self.pret0_cnt >= ((pret0_period + 1) >> 1))
        )

        p1_presc_tick = int(self.pret1_presc_cnt == ((1 << p1_prescale) - 1))
        p1_run_gate = (self.running == 1) and (p1_mode != 0) and (p1_mode != 2 or self.pret1_armed == 1)
        pret1_hit = int(p1_run_gate and (p1_presc_tick == 1) and (self.pret1_cnt == pret1_period))

        # Serial & stuffer flags (functions of FFs only)
        tx_fifo_empty = int(self.tx_cnt == 0)
        tx_full = int(self.tx_cnt == 8)
        rx_empty = int(self.rx_cnt == 0)
        if self.tx_loaded:
            tx_raw_bit = (self.tx_shifter & 1) if tx_lsb else ((self.tx_shifter >> tx_len_m1) & 1)
        else:
            tx_raw_bit = 0
        tx_stuff_now = int(bool(stuff_en and (self.tx_ones_cnt == stuff_thresh)))
        rx_stuff_now = int(bool(stuff_en and (self.rx_ones_cnt == stuff_thresh)))
        stuff_hit = int(bool(tx_stuff_now or rx_stuff_now))
        tx_bit_out = 0 if tx_stuff_now else tx_raw_bit

        crc_match = self._compute_crc_match(w)

        # GBUS[31:0] (SPEC 4.1 — feedback GBUS[23:12] strictly from l1_q FFs)
        gbus = (
            (ui_in_sync & 0xFF)
            | ((uio_in_sync & 0x0F) << 8)
            | ((self.l1_q & 0xFFF) << 12)
            | (pret0_hit << 24)
            | (pret1_hit << 25)
            | (pret0_half << 26)
            | (tx_bit_out << 27)
            | (tx_fifo_empty << 28)
            | ((self.rx_word_done & 1) << 29)
            | (stuff_hit << 30)
            | (crc_match << 31)
        )

        # L0_XBAR[239:0] -> L0_LUT[0..11]
        l0_xbar_bits = 0
        for m in range(15):
            l0_xbar_bits |= w[24 + m] << (16 * m)
        l0_out = [0] * 12
        for k in range(12):
            base = k * 20
            idx = (
                (((gbus >> ((l0_xbar_bits >> base) & 0x1F)) & 1) << 0)
                | (((gbus >> ((l0_xbar_bits >> (base + 5)) & 0x1F)) & 1) << 1)
                | (((gbus >> ((l0_xbar_bits >> (base + 10)) & 0x1F)) & 1) << 2)
                | (((gbus >> ((l0_xbar_bits >> (base + 15)) & 0x1F)) & 1) << 3)
            )
            l0_out[k] = (w[k] >> idx) & 1
        l0_out_bus = sum(b << k for k, b in enumerate(l0_out))

        # MBUS[15:0] = {tx_bit_out, pret0_hit, uio_in_sync[1:0], l0_out[11:0]}
        mbus = (
            l0_out_bus
            | ((uio_in_sync & 0x3) << 12)
            | (pret0_hit << 14)
            | (tx_bit_out << 15)
        )

        # L1 macrocells (W[51], W[52][7:0], W[57][7] xor_src)
        l1_ff_en = w[51] & 0xFFF
        l1_xor_en = ((w[52] & 0xFF) << 4) | ((w[51] >> 12) & 0xF)
        xor_src = (w[57] >> 7) & 1
        l1_post_xor_bus = 0
        l1_out_bus = 0
        for k in range(12):
            xbar_w = w[39 + k]
            idx = (
                (((mbus >> (xbar_w & 0xF)) & 1) << 0)
                | (((mbus >> ((xbar_w >> 4) & 0xF)) & 1) << 1)
                | (((mbus >> ((xbar_w >> 8) & 0xF)) & 1) << 2)
                | (((mbus >> ((xbar_w >> 12) & 0xF)) & 1) << 3)
            )
            lut_out = (w[12 + k] >> idx) & 1
            if (l1_xor_en >> k) & 1:
                xor_in = l0_out[k ^ 1] if xor_src else pret0_half
                post_xor = lut_out ^ xor_in
            else:
                post_xor = lut_out
            out_bit = ((self.l1_q >> k) & 1) if ((l1_ff_en >> k) & 1) else post_xor
            l1_post_xor_bus |= post_xor << k
            l1_out_bus |= out_bit << k

        # OBUS[15:0] = {pret0_half, tx_bit_out, 1'b1, 1'b0, l1_out[11:0]}
        obus = (
            l1_out_bus
            | (0 << 12)
            | (1 << 13)
            | (tx_bit_out << 14)
            | (pret0_half << 15)
        )

        # Output selectors & triggers (gated off when !running)
        if self.running:
            uo0 = (obus >> ((w[52] >> 8) & 0xF)) & 1
            uo1 = (obus >> ((w[52] >> 12) & 0xF)) & 1
            uio_out_lo = sum((((obus >> ((w[53] >> (4 * i)) & 0xF)) & 1) << i) for i in range(4))
            if self.watchdog_fault:
                uio_oe_lo = 0
            else:
                uio_oe_lo = sum((((obus >> ((w[54] >> (4 * i)) & 0xF)) & 1) << i) for i in range(4))
            trig_tx_shift_en = (obus >> ((w[55] >> 0) & 0xF)) & 1
            trig_rx_shift_en = (obus >> ((w[55] >> 4) & 0xF)) & 1
            trig_rx_sample_bit = (obus >> ((w[55] >> 8) & 0xF)) & 1
            trig_crc_step_en = (obus >> ((w[55] >> 12) & 0xF)) & 1
            trig_pret0_sync = (obus >> ((w[56] >> 0) & 0xF)) & 1
            trig_pret1_sync = (obus >> ((w[56] >> 4) & 0xF)) & 1
            trig_morph_req = (obus >> ((w[56] >> 8) & 0xF)) & 1
            trig_fifo_evt = (obus >> ((w[56] >> 12) & 0xF)) & 1
        else:
            uo0 = 0
            uo1 = 0
            uio_out_lo = 0
            uio_oe_lo = 0
            trig_tx_shift_en = 0
            trig_rx_shift_en = 0
            trig_rx_sample_bit = 0
            trig_crc_step_en = 0
            trig_pret0_sync = 0
            trig_pret1_sync = 0
            trig_morph_req = 0
            trig_fifo_evt = 0

        # Debug mux (SPEC 6.1 lines 328-335)
        if debug_mux == 0x0:
            dbg = ((self.bank_sel & 1) << 3) | ((self.active_ctx & 3) << 1) | (self.dma_busy & 1)
        elif debug_mux == 0x1:
            dbg = (pret1_hit << 3) | (pret0_hit << 2) | (pret0_half << 1) | (self.running & 1)
        elif debug_mux == 0x2:
            dbg = (tx_fifo_empty << 3) | (tx_full << 2) | (rx_empty << 1) | (self.rx_word_done & 1)
        elif debug_mux == 0x3:
            dbg = (crc_match << 3) | (stuff_hit << 2) | (tx_bit_out << 1) | (self.morph_pending & 1)
        elif debug_mux == 0x4:
            dbg = self.l1_q & 0xF
        elif debug_mux == 0x5:
            dbg = (self.l1_q >> 4) & 0xF
        elif debug_mux == 0x6:
            dbg = (self.l1_q >> 8) & 0xF
        elif debug_mux == 0x7:
            dbg = l0_out_bus & 0xF
        elif debug_mux == 0x8:
            dbg = (l0_out_bus >> 4) & 0xF
        elif debug_mux == 0x9:
            dbg = (l0_out_bus >> 8) & 0xF
        elif debug_mux == 0xA:
            dbg = uio_oe_lo & 0xF
        elif debug_mux == 0xB:
            dbg = uio_out_lo & 0xF
        elif debug_mux == 0xC:
            dbg = ui_in_sync & 0xF
        elif debug_mux == 0xD:
            dbg = (ui_in_sync >> 4) & 0xF
        elif debug_mux == 0xE:
            dbg = uio_in_sync & 0xF
        else:
            dbg = 0

        host_irq = int(not rx_empty)
        cs_n_pin = (uio_in >> 4) & 1
        miso_bit = 0 if self.spi_csn_ff2 else ((self.spi_tx_shift >> 7) & 1)

        uo_out = (
            uo0
            | (uo1 << 1)
            | (host_irq << 2)
            | ((self.watchdog_fault & 1) << 3)
            | ((dbg & 0xF) << 4)
        )
        uio_out = (uio_out_lo & 0x0F) | (miso_bit << 6)
        uio_oe = (uio_oe_lo & 0x0F) | ((1 - cs_n_pin) << 6)

        return {
            "uo_out": uo_out,
            "uio_out": uio_out,
            "uio_oe": uio_oe,
            "ui_in_sync": ui_in_sync,
            "uio_in_sync": uio_in_sync,
            "p0_prescale": p0_prescale,
            "p0_mode": p0_mode,
            "p0_edge_src": p0_edge_src,
            "p0_presc_tick": p0_presc_tick,
            "pret0_period": pret0_period,
            "pret0_hit": pret0_hit,
            "pret0_half": pret0_half,
            "p1_prescale": p1_prescale,
            "p1_mode": p1_mode,
            "p1_wd_action": p1_wd_action,
            "p1_presc_tick": p1_presc_tick,
            "pret1_period": pret1_period,
            "pret1_hit": pret1_hit,
            "tx_len_m1": tx_len_m1,
            "rx_len_m1": rx_len_m1,
            "tx_lsb": tx_lsb,
            "rx_lsb": rx_lsb,
            "tx_auto": tx_auto,
            "rx_auto": rx_auto,
            "stuff_en": stuff_en,
            "stuff_thresh": stuff_thresh,
            "tx_raw_bit": tx_raw_bit,
            "tx_stuff_now": tx_stuff_now,
            "rx_stuff_now": rx_stuff_now,
            "stuff_hit": stuff_hit,
            "tx_bit_out": tx_bit_out,
            "tx_fifo_empty": tx_fifo_empty,
            "tx_full": tx_full,
            "rx_empty": rx_empty,
            "crc_match": crc_match,
            "l1_post_xor_bus": l1_post_xor_bus,
            "l0_out_bus": l0_out_bus,
            "gbus": gbus,
            "mbus": mbus,
            "obus": obus,
            "trig_tx_shift_en": trig_tx_shift_en,
            "trig_rx_shift_en": trig_rx_shift_en,
            "trig_rx_sample_bit": trig_rx_sample_bit,
            "trig_crc_step_en": trig_crc_step_en,
            "trig_pret0_sync": trig_pret0_sync,
            "trig_pret1_sync": trig_pret1_sync,
            "trig_morph_req": trig_morph_req,
            "trig_fifo_evt": trig_fifo_evt,
        }

    def eval_outputs(self, ui_in: int = 0, uio_in: int = SPI_IDLE_UIO) -> Tuple[int, int, int]:
        """Return current combinational `(uo_out, uio_out, uio_oe)` without advancing `clk`."""
        c = self._eval_comb(ui_in, uio_in)
        return c["uo_out"], c["uio_out"], c["uio_oe"]

    def step(
        self,
        ui_in: int = 0,
        uio_in: int = SPI_IDLE_UIO,
        rst_n: int = 1,
        ena: int = 1,
    ) -> Tuple[int, int, int]:
        """Advance simulation by one `posedge clk` and return post-edge `(uo_out, uio_out, uio_oe)`."""
        _ = ena  # `ena` is held 1 while selected on Tiny Tapeout
        ui_in &= 0xFF
        uio_in &= 0xFF
        self.cycle_count += 1

        if not rst_n:
            self._reset_registers()
            return self.eval_outputs(ui_in, uio_in)

        # Snapshot pre-edge state & combinational values (non-blocking semantics)
        c = self._eval_comb(ui_in, uio_in)
        w = list(self.bank_b if self.bank_sel else self.bank_a)
        sw = list(self.bank_a if self.bank_sel else self.bank_b)
        prev_sram_dout = self.sram_dr_r
        prev_status = self._status_byte()

        # Prepare next-state variables (default hold)
        n_bank_a = list(self.bank_a)
        n_bank_b = list(self.bank_b)
        n_bank_sel = self.bank_sel
        n_active_ctx = self.active_ctx
        n_standby_ctx = self.standby_ctx
        n_running = self.running
        n_dma_busy = self.dma_busy
        n_morph_pending = self.morph_pending
        n_watchdog_fault = self.watchdog_fault
        n_just_morphed = 0

        n_dma_req_active = self.dma_req_active
        n_dma_target_ctx = self.dma_target_ctx
        n_dma_idx = self.dma_idx
        n_dma_auto_run = self.dma_auto_run
        n_dma_pipe_v0 = self.dma_pipe_v0
        n_dma_pipe_v1 = self.dma_pipe_v1
        n_dma_pipe_idx0 = self.dma_pipe_idx0
        n_dma_pipe_idx1 = self.dma_pipe_idx1

        n_sram_men_q = 0
        n_sram_wen_q = 0
        n_sram_ren_q = 0
        n_sram_addr_q = self.sram_addr_q
        n_sram_din_q = self.sram_din_q
        n_sram_bm_q = self.sram_bm_q
        n_spi_rd_pipe0 = 0
        n_spi_rd_pipe1 = self.spi_rd_pipe0
        n_spi_sram_rd_buf = self.spi_sram_rd_buf

        n_l1_q = self.l1_q
        n_tm_cnt = self.tm_cnt

        n_pret0_presc_cnt = self.pret0_presc_cnt
        n_pret0_cnt = self.pret0_cnt
        n_pret0_armed = self.pret0_armed
        n_pret1_presc_cnt = self.pret1_presc_cnt
        n_pret1_cnt = self.pret1_cnt
        n_pret1_armed = self.pret1_armed

        n_tx_fifo = list(self.tx_fifo)
        n_tx_wptr = self.tx_wptr
        n_tx_rptr = self.tx_rptr
        n_tx_cnt = self.tx_cnt
        n_rx_fifo = list(self.rx_fifo)
        n_rx_wptr = self.rx_wptr
        n_rx_rptr = self.rx_rptr
        n_rx_cnt = self.rx_cnt

        n_tx_shifter = self.tx_shifter
        n_tx_bit_cnt = self.tx_bit_cnt
        n_tx_loaded = self.tx_loaded
        n_tx_ones_cnt = self.tx_ones_cnt
        n_rx_shifter = self.rx_shifter
        n_rx_bit_cnt = self.rx_bit_cnt
        n_rx_word_done = 0
        n_rx_ones_cnt = self.rx_ones_cnt
        n_rx_hold_word = self.rx_hold_word
        n_rx_hold_valid = self.rx_hold_valid
        n_crc_reg = self.crc_reg

        # ------------------------------------------------------------------
        # 1. Behavioral SRAM Macro (`RM_IHPSG13_1P_core_behavioral_bm_bist`)
        # ------------------------------------------------------------------
        if self.sram_men_q and self.sram_wen_q:
            bm = self.sram_bm_q & 0xFFFF
            inv_bm = (~bm) & 0xFFFF
            new_mem = (self.sram_mem[self.sram_addr_q] & inv_bm) | (self.sram_din_q & bm)
            self.sram_mem[self.sram_addr_q] = new_mem
            if self.sram_ren_q:
                self.sram_dr_r = new_mem
        elif self.sram_men_q and self.sram_ren_q:
            self.sram_dr_r = self.sram_mem[self.sram_addr_q]

        # Capture returning SRAM read data from 2-stage pipeline
        if self.spi_rd_pipe1:
            n_spi_sram_rd_buf = prev_sram_dout
        if self.dma_pipe_v1:
            if self.bank_sel:
                n_bank_a[self.dma_pipe_idx1] = prev_sram_dout
            else:
                n_bank_b[self.dma_pipe_idx1] = prev_sram_dout

        # ------------------------------------------------------------------
        # 2. 2-FF Synchronizers (fabric pins + Host SPI pins)
        # ------------------------------------------------------------------
        n_ui_ff1 = ui_in
        n_ui_ff2 = self.ui_ff1
        n_uio_ff1 = uio_in & 0x0F
        n_uio_ff2 = self.uio_ff1

        n_spi_csn_ff1 = (uio_in >> 4) & 1
        n_spi_csn_ff2 = self.spi_csn_ff1
        n_spi_mosi_ff1 = (uio_in >> 5) & 1
        n_spi_mosi_ff2 = self.spi_mosi_ff1
        n_spi_sclk_ff1 = (uio_in >> 7) & 1
        n_spi_sclk_ff2 = self.spi_sclk_ff1
        n_spi_sclk_d = self.spi_sclk_ff2

        sclk_rise = (self.spi_sclk_ff2 == 1) and (self.spi_sclk_d == 0)
        sclk_fall = (self.spi_sclk_ff2 == 0) and (self.spi_sclk_d == 1)

        # ------------------------------------------------------------------
        # 3. Host SPI Slave Mode 0 Non-Wrapping Byte-Phase FSM
        # ------------------------------------------------------------------
        spi_sram_wr_req = 0
        spi_sram_rd_req = 0
        spi_req_addr = 0
        spi_req_wdata = 0
        spi_load_run_req = 0
        spi_load_run_ctx = 0
        spi_tx_push = 0
        spi_tx_push_data = 0
        spi_rx_pop = 0
        spi_ctrl_req = 0
        spi_ctrl_val = 0

        n_spi_state = self.spi_state
        n_spi_bit_cnt = self.spi_bit_cnt
        n_spi_rx_shift = self.spi_rx_shift
        n_spi_tx_shift = self.spi_tx_shift
        n_spi_addr = self.spi_addr
        n_spi_hi_byte = self.spi_hi_byte
        n_spi_lo_buf = self.spi_lo_buf
        n_spi_pop_valid = self.spi_pop_valid
        n_spi_crc_snap = self.spi_crc_snap

        if self.spi_csn_ff2:
            n_spi_state = self.ST_CMD
            n_spi_bit_cnt = 0
            n_spi_rx_shift = 0
            n_spi_tx_shift = 0
            n_spi_pop_valid = 0
        else:
            if sclk_rise:
                next_byte = ((self.spi_rx_shift << 1) | self.spi_mosi_ff2) & 0xFF
                n_spi_rx_shift = next_byte

                # Single-bit pop trigger on 8th rising edge of ST_RX_HI (never over-pops)
                if self.spi_bit_cnt == 7:
                    n_spi_bit_cnt = 0
                    st = self.spi_state
                    if st == self.ST_CMD:
                        if next_byte == self.CMD_WRITE_SRAM:
                            n_spi_state = self.ST_W_ADDR
                        elif next_byte == self.CMD_READ_SRAM:
                            n_spi_state = self.ST_R_ADDR
                        elif next_byte == self.CMD_LOAD_AND_RUN:
                            n_spi_state = self.ST_LOAD_CTX
                        elif next_byte == self.CMD_PUSH_TX_FIFO:
                            n_spi_state = self.ST_TX_HI
                        elif next_byte == self.CMD_POP_RX_FIFO:
                            n_spi_state = self.ST_RX_DUMMY
                        elif next_byte == self.CMD_READ_STATUS:
                            n_spi_state = self.ST_STATUS
                        elif next_byte == self.CMD_WRITE_CTRL:
                            n_spi_state = self.ST_CTRL
                        elif next_byte == self.CMD_READ_CRC32:
                            n_spi_state = self.ST_CRC_DUMMY
                        else:
                            n_spi_state = self.ST_IDLE_WAIT
                    elif st == self.ST_W_ADDR:
                        n_spi_addr = next_byte
                        n_spi_state = self.ST_W_HI
                    elif st == self.ST_W_HI:
                        n_spi_hi_byte = next_byte
                        n_spi_state = self.ST_W_LO
                    elif st == self.ST_W_LO:
                        spi_sram_wr_req = 1
                        spi_req_addr = self.spi_addr
                        spi_req_wdata = (self.spi_hi_byte << 8) | next_byte
                        n_spi_addr = (self.spi_addr + 1) & 0xFF
                        n_spi_state = self.ST_W_HI
                    elif st == self.ST_R_ADDR:
                        n_spi_addr = next_byte
                        spi_sram_rd_req = 1
                        spi_req_addr = next_byte
                        n_spi_state = self.ST_R_DUMMY
                    elif st == self.ST_R_DUMMY:
                        n_spi_state = self.ST_R_HI
                    elif st == self.ST_R_HI:
                        next_addr = (self.spi_addr + 1) & 0xFF
                        n_spi_addr = next_addr
                        spi_sram_rd_req = 1
                        spi_req_addr = next_addr
                        n_spi_state = self.ST_R_LO
                    elif st == self.ST_R_LO:
                        n_spi_state = self.ST_R_HI
                    elif st == self.ST_LOAD_CTX:
                        spi_load_run_req = 1
                        spi_load_run_ctx = next_byte & 0x3
                        n_spi_state = self.ST_IDLE_WAIT
                    elif st == self.ST_TX_HI:
                        n_spi_hi_byte = next_byte
                        n_spi_state = self.ST_TX_LO
                    elif st == self.ST_TX_LO:
                        spi_tx_push = 1
                        spi_tx_push_data = (self.spi_hi_byte << 8) | next_byte
                        n_spi_state = self.ST_TX_HI
                    elif st == self.ST_RX_DUMMY:
                        n_spi_state = self.ST_RX_HI
                    elif st == self.ST_RX_HI:
                        if self.spi_pop_valid:
                            spi_rx_pop = 1
                            n_spi_pop_valid = 0
                        n_spi_state = self.ST_RX_LO
                    elif st == self.ST_RX_LO:
                        n_spi_state = self.ST_RX_HI
                    elif st == self.ST_STATUS:
                        n_spi_state = self.ST_IDLE_WAIT
                    elif st == self.ST_CTRL:
                        spi_ctrl_req = 1
                        spi_ctrl_val = next_byte
                        n_spi_state = self.ST_IDLE_WAIT
                    elif st == self.ST_CRC_DUMMY:
                        n_spi_state = self.ST_CRC3
                    elif st == self.ST_CRC3:
                        n_spi_state = self.ST_CRC2
                    elif st == self.ST_CRC2:
                        n_spi_state = self.ST_CRC1
                    elif st == self.ST_CRC1:
                        n_spi_state = self.ST_CRC0
                    elif st == self.ST_CRC0:
                        n_spi_state = self.ST_IDLE_WAIT
                    else:
                        n_spi_state = self.ST_IDLE_WAIT
                else:
                    n_spi_bit_cnt = self.spi_bit_cnt + 1

            elif sclk_fall:
                if self.spi_bit_cnt == 0:
                    st = self.spi_state
                    if st == self.ST_STATUS:
                        n_spi_tx_shift = prev_status
                    elif st == self.ST_R_HI:
                        n_spi_tx_shift = (self.spi_sram_rd_buf >> 8) & 0xFF
                        n_spi_lo_buf = self.spi_sram_rd_buf & 0xFF
                    elif st == self.ST_R_LO:
                        n_spi_tx_shift = self.spi_lo_buf
                    elif st == self.ST_RX_HI:
                        if self.rx_cnt > 0:
                            rx_head = self.rx_fifo[self.rx_rptr]
                            n_spi_tx_shift = (rx_head >> 8) & 0xFF
                            n_spi_lo_buf = rx_head & 0xFF
                            n_spi_pop_valid = 1
                        else:
                            n_spi_tx_shift = 0
                            n_spi_lo_buf = 0
                            n_spi_pop_valid = 0
                    elif st == self.ST_RX_LO:
                        n_spi_tx_shift = self.spi_lo_buf
                    elif st == self.ST_CRC3:
                        _, _, crc_mask, _, _, xor_out, _, _, _ = self._crc_params(w)
                        crc_final = (self.crc_reg ^ (0xFFFFFFFF if xor_out else 0)) & crc_mask
                        n_spi_crc_snap = crc_final
                        n_spi_tx_shift = (crc_final >> 24) & 0xFF
                    elif st == self.ST_CRC2:
                        n_spi_tx_shift = (self.spi_crc_snap >> 16) & 0xFF
                    elif st == self.ST_CRC1:
                        n_spi_tx_shift = (self.spi_crc_snap >> 8) & 0xFF
                    elif st == self.ST_CRC0:
                        n_spi_tx_shift = self.spi_crc_snap & 0xFF
                    else:
                        n_spi_tx_shift = 0
                else:
                    n_spi_tx_shift = (self.spi_tx_shift << 1) & 0xFF

        # Decode 0x07 CTRL command fields
        ctrl_run_we = bool(spi_ctrl_req)
        ctrl_run_en = spi_ctrl_val & 1
        ctrl_soft_rst = bool(spi_ctrl_req and ((spi_ctrl_val >> 1) & 1))
        ctrl_fifo_clr = bool(spi_ctrl_req and ((spi_ctrl_val >> 2) & 1))
        ctrl_wd_clr = bool(spi_ctrl_req and ((spi_ctrl_val >> 3) & 1))
        ctrl_force_morph = bool(spi_ctrl_req and ((spi_ctrl_val >> 4) & 1))
        ctrl_prefetch_trig = bool(spi_ctrl_req and ((spi_ctrl_val >> 5) & 1))
        ctrl_prefetch_ctx = (spi_ctrl_val >> 6) & 0x3

        # ------------------------------------------------------------------
        # 4. SRAM Arbiter & 66-Cycle DMA Pipeline (Strict SPI Priority)
        # ------------------------------------------------------------------
        n_dma_pipe_v1 = self.dma_pipe_v0
        n_dma_pipe_idx1 = self.dma_pipe_idx0

        if spi_sram_wr_req:
            n_sram_men_q = 1
            n_sram_wen_q = 1
            n_sram_ren_q = 0
            n_sram_addr_q = spi_req_addr
            n_sram_din_q = spi_req_wdata
            n_sram_bm_q = 0xFFFF
            n_spi_rd_pipe0 = 0
            n_dma_pipe_v0 = 0
        elif spi_sram_rd_req:
            n_sram_men_q = 1
            n_sram_wen_q = 0
            n_sram_ren_q = 1
            n_sram_addr_q = spi_req_addr
            n_spi_rd_pipe0 = 1
            n_dma_pipe_v0 = 0
        elif self.dma_req_active:
            n_sram_men_q = 1
            n_sram_wen_q = 0
            n_sram_ren_q = 1
            n_sram_addr_q = ((self.dma_target_ctx & 0x3) << 6) | (self.dma_idx & 0x3F)
            n_spi_rd_pipe0 = 0
            n_dma_pipe_v0 = 1
            n_dma_pipe_idx0 = self.dma_idx
            if self.dma_idx == 63:
                n_dma_req_active = 0
            else:
                n_dma_idx = self.dma_idx + 1
        else:
            n_sram_men_q = 0
            n_sram_wen_q = 0
            n_sram_ren_q = 0
            n_spi_rd_pipe0 = 0
            n_dma_pipe_v0 = 0

        # Complete DMA after word 63 has been captured into standby bank
        if self.dma_busy and (not self.dma_req_active) and (not self.dma_pipe_v0) and self.dma_pipe_v1:
            n_dma_busy = 0
            n_standby_ctx = self.dma_target_ctx

        # ------------------------------------------------------------------
        # 5. Control, Watchdog, Morphing & Fabric State
        # ------------------------------------------------------------------
        _, _, act_mask, act_poly, act_init_1, _, act_reflect, act_src_tx, act_lfsr = self._crc_params(w)
        _, _, sb_mask, _, sb_init_1, _, _, _, _ = self._crc_params(sw)

        if ctrl_run_we:
            n_running = ctrl_run_en

        if ctrl_wd_clr:
            n_watchdog_fault = 0
            n_pret1_presc_cnt = 0
            n_pret1_cnt = 0
            n_pret1_armed = 0

        # Watchdog / PRET1 evaluation
        wd_safe_morph = False
        if not ctrl_soft_rst:
            p1_mode = c["p1_mode"]
            if p1_mode == 0:
                n_pret1_presc_cnt = 0
                n_pret1_cnt = 0
                n_pret1_armed = 0
            elif self.running and not ctrl_wd_clr:
                if p1_mode == 1:
                    if c["trig_pret1_sync"]:
                        n_pret1_presc_cnt = 0
                        n_pret1_cnt = 0
                    elif c["p1_presc_tick"]:
                        n_pret1_presc_cnt = 0
                        n_pret1_cnt = 0 if (self.pret1_cnt == c["pret1_period"]) else (self.pret1_cnt + 1)
                    else:
                        n_pret1_presc_cnt = self.pret1_presc_cnt + 1
                elif p1_mode == 2:
                    if not self.pret1_armed:
                        if c["trig_pret1_sync"]:
                            n_pret1_armed = 1
                            n_pret1_presc_cnt = 0
                            n_pret1_cnt = 0
                    else:
                        if c["p1_presc_tick"]:
                            n_pret1_presc_cnt = 0
                            if self.pret1_cnt == c["pret1_period"]:
                                n_pret1_cnt = 0
                                n_pret1_armed = 0
                            else:
                                n_pret1_cnt = self.pret1_cnt + 1
                        else:
                            n_pret1_presc_cnt = self.pret1_presc_cnt + 1
                elif p1_mode == 3:
                    # Hardware Watchdog (SPEC 5.1)
                    if c["trig_pret1_sync"]:
                        n_pret1_presc_cnt = 0
                        n_pret1_cnt = 0
                    elif c["p1_presc_tick"]:
                        n_pret1_presc_cnt = 0
                        if self.pret1_cnt == c["pret1_period"]:
                            n_pret1_cnt = 0
                            wd_act = c["p1_wd_action"]
                            if wd_act == 1:
                                n_watchdog_fault = 1
                            elif wd_act == 2:
                                n_watchdog_fault = 1
                                n_running = 0
                            elif wd_act == 3:
                                n_watchdog_fault = 1
                                wd_safe_morph = True
                        else:
                            n_pret1_cnt = self.pret1_cnt + 1
                    else:
                        n_pret1_presc_cnt = self.pret1_presc_cnt + 1

            # PRET0 evaluation
            p0_mode = c["p0_mode"]
            if p0_mode == 0:
                n_pret0_presc_cnt = 0
                n_pret0_cnt = 0
                n_pret0_armed = 0
            elif self.running:
                if p0_mode == 1:
                    if c["trig_pret0_sync"]:
                        n_pret0_presc_cnt = 0
                        n_pret0_cnt = 0
                    elif c["p0_presc_tick"]:
                        n_pret0_presc_cnt = 0
                        n_pret0_cnt = 0 if (self.pret0_cnt == c["pret0_period"]) else (self.pret0_cnt + 1)
                    else:
                        n_pret0_presc_cnt = self.pret0_presc_cnt + 1
                elif p0_mode == 2:
                    if not self.pret0_armed:
                        if c["trig_pret0_sync"]:
                            n_pret0_armed = 1
                            n_pret0_presc_cnt = 0
                            n_pret0_cnt = 0
                    else:
                        if c["p0_presc_tick"]:
                            n_pret0_presc_cnt = 0
                            if self.pret0_cnt == c["pret0_period"]:
                                n_pret0_cnt = 0
                                n_pret0_armed = 0
                            else:
                                n_pret0_cnt = self.pret0_cnt + 1
                        else:
                            n_pret0_presc_cnt = self.pret0_presc_cnt + 1
                elif p0_mode == 3:
                    # DPLL Edge-Synced Periodic (SPEC 5.1)
                    edge_src = c["p0_edge_src"]
                    ui0_cur = c["ui_in_sync"] & 1
                    uio0_cur = c["uio_in_sync"] & 1
                    if edge_src == 0:
                        dpll_edge = (ui0_cur != self.prev_ui0)
                    elif edge_src == 1:
                        dpll_edge = (self.prev_ui0 == 1) and (ui0_cur == 0)
                    elif edge_src == 2:
                        dpll_edge = (uio0_cur != self.prev_uio0)
                    else:
                        dpll_edge = (self.prev_uio0 == 1) and (uio0_cur == 0)

                    if dpll_edge or c["trig_pret0_sync"]:
                        n_pret0_presc_cnt = 0
                        n_pret0_cnt = 0
                    elif c["p0_presc_tick"]:
                        n_pret0_presc_cnt = 0
                        n_pret0_cnt = 0 if (self.pret0_cnt == c["pret0_period"]) else (self.pret0_cnt + 1)
                    else:
                        n_pret0_presc_cnt = self.pret0_presc_cnt + 1

        # L1 FF update (SPEC 4.2)
        if self.running and not ctrl_soft_rst:
            n_l1_q = c["l1_post_xor_bus"]

        # Morph trigger evaluation (SPEC 2.2 & 2.4)
        w57 = w[57]
        auto_prefetch = (w57 >> 2) & 1
        tm_mode_en = (w57 >> 3) & 1
        morph_cond = (w57 >> 4) & 0x3
        preserve_state = (w57 >> 6) & 1
        tm_period = (w57 >> 8) & 0xFF
        next_ctx = w57 & 0x3

        morph_req_rise = bool(self.running and (c["trig_morph_req"] == 1) and (self.prev_morph_req == 0))
        if tm_mode_en:
            morph_cond_hit = bool(self.running and (self.tm_cnt == tm_period))
            if self.running and not ctrl_soft_rst:
                n_tm_cnt = 0 if (self.tm_cnt == tm_period) else (self.tm_cnt + 1)
        else:
            n_tm_cnt = 0
            if morph_cond == 1:
                morph_cond_hit = morph_req_rise
            elif morph_cond == 2:
                morph_cond_hit = bool(self.running and c["pret0_hit"])
            elif morph_cond == 3:
                morph_cond_hit = bool(self.running and self.rx_word_done)
            else:
                morph_cond_hit = False

        # Start DMA prefetch requests (SPEC 2.3)
        if not self.dma_busy:
            if spi_load_run_req:
                n_dma_busy = 1
                n_dma_req_active = 1
                n_dma_idx = 0
                n_dma_target_ctx = spi_load_run_ctx
                n_dma_auto_run = 1
                n_morph_pending = 1
            elif ctrl_prefetch_trig:
                n_dma_busy = 1
                n_dma_req_active = 1
                n_dma_idx = 0
                n_dma_target_ctx = ctrl_prefetch_ctx
            elif self.just_morphed and auto_prefetch:
                n_dma_busy = 1
                n_dma_req_active = 1
                n_dma_idx = 0
                n_dma_target_ctx = next_ctx

        any_morph_trig = bool(
            ctrl_force_morph or self.morph_pending or morph_cond_hit or wd_safe_morph
        )
        morph_fired = False
        if not ctrl_soft_rst:
            if any_morph_trig and self.dma_busy:
                n_morph_pending = 1
            elif any_morph_trig and not self.dma_busy:
                morph_fired = True
                n_bank_sel = 1 - self.bank_sel
                n_active_ctx = self.standby_ctx
                n_standby_ctx = self.active_ctx
                n_morph_pending = 0
                n_just_morphed = 1
                n_tm_cnt = 0
                if self.dma_auto_run:
                    n_running = 1
                    n_dma_auto_run = 0
                if not preserve_state:
                    n_l1_q = 0
                    n_crc_reg = sb_mask if sb_init_1 else 0

        # ------------------------------------------------------------------
        # 6. TX/RX FIFOs, Shifters, Bit-Stuffer & CRC/LFSR
        # ------------------------------------------------------------------
        tx_pop = False
        rx_push = False
        rx_push_data = 0

        if ctrl_fifo_clr or ctrl_soft_rst:
            n_tx_wptr = 0
            n_tx_rptr = 0
            n_tx_cnt = 0
            n_rx_wptr = 0
            n_rx_rptr = 0
            n_rx_cnt = 0
            n_tx_shifter = 0
            n_tx_bit_cnt = 0
            n_tx_loaded = 0
            n_tx_ones_cnt = 0
            n_rx_shifter = 0
            n_rx_bit_cnt = 0
            n_rx_word_done = 0
            n_rx_ones_cnt = 0
            n_rx_hold_word = 0
            n_rx_hold_valid = 0
            n_crc_reg = act_mask if act_init_1 else 0
        else:
            if self.running:
                # TX Shifter & Bit-Stuffer
                if not self.tx_loaded:
                    if (c["tx_auto"] or c["trig_fifo_evt"]) and not c["tx_fifo_empty"]:
                        tx_pop = True
                        n_tx_shifter = self.tx_fifo[self.tx_rptr]
                        n_tx_loaded = 1
                        n_tx_bit_cnt = 0
                        n_tx_ones_cnt = 0
                elif c["trig_tx_shift_en"]:
                    if c["tx_stuff_now"]:
                        n_tx_ones_cnt = 0
                    else:
                        if c["stuff_en"] and c["tx_raw_bit"]:
                            n_tx_ones_cnt = (self.tx_ones_cnt + 1) & 0x7
                        else:
                            n_tx_ones_cnt = 0
                        if self.tx_bit_cnt == c["tx_len_m1"]:
                            if (c["tx_auto"] or c["trig_fifo_evt"]) and not c["tx_fifo_empty"]:
                                tx_pop = True
                                n_tx_shifter = self.tx_fifo[self.tx_rptr]
                                n_tx_loaded = 1
                                n_tx_bit_cnt = 0
                            else:
                                n_tx_loaded = 0
                                n_tx_bit_cnt = 0
                        else:
                            if c["tx_lsb"]:
                                n_tx_shifter = (self.tx_shifter >> 1) & 0xFFFF
                            else:
                                n_tx_shifter = (self.tx_shifter << 1) & 0xFFFF
                            n_tx_bit_cnt = self.tx_bit_cnt + 1

                # RX Shifter & Bit-Destuffer
                rx_completed_this_cycle = False
                rx_completed_word = 0
                if c["trig_rx_shift_en"]:
                    if c["rx_stuff_now"]:
                        n_rx_ones_cnt = 0
                    else:
                        rx_bit = c["trig_rx_sample_bit"]
                        if c["stuff_en"] and rx_bit:
                            n_rx_ones_cnt = (self.rx_ones_cnt + 1) & 0x7
                        else:
                            n_rx_ones_cnt = 0
                        rx_len_m1 = c["rx_len_m1"]
                        rx_mask = (1 << (rx_len_m1 + 1)) - 1
                        if c["rx_lsb"]:
                            rx_next = ((self.rx_shifter >> 1) | (rx_bit << rx_len_m1)) & rx_mask
                        else:
                            rx_next = ((self.rx_shifter << 1) | rx_bit) & rx_mask
                        n_rx_shifter = rx_next
                        if self.rx_bit_cnt == rx_len_m1:
                            n_rx_word_done = 1
                            n_rx_bit_cnt = 0
                            rx_completed_this_cycle = True
                            rx_completed_word = rx_next
                        else:
                            n_rx_bit_cnt = self.rx_bit_cnt + 1

                if rx_completed_this_cycle:
                    if c["rx_auto"] or c["trig_fifo_evt"]:
                        rx_push = True
                        rx_push_data = rx_completed_word
                        n_rx_hold_valid = 0
                    else:
                        n_rx_hold_word = rx_completed_word
                        n_rx_hold_valid = 1
                elif (not c["rx_auto"]) and c["trig_fifo_evt"] and self.rx_hold_valid:
                    rx_push = True
                    rx_push_data = self.rx_hold_word
                    n_rx_hold_valid = 0

                # CRC / LFSR Step (skip re-init overwrite if morph just reset CRC for new bank)
                if c["trig_crc_step_en"] and not (morph_fired and not preserve_state):
                    data_bit = 0 if act_lfsr else (c["tx_bit_out"] if act_src_tx else c["trig_rx_sample_bit"])
                    width_m1 = w[63] & 0x1F
                    width_n = width_m1 + 1
                    if act_reflect:
                        poly_rev = _bit_reverse(act_poly, width_n)
                        fb = (self.crc_reg & 1) ^ data_bit
                        n_crc_reg = ((self.crc_reg >> 1) ^ (poly_rev if fb else 0)) & act_mask
                    else:
                        fb = ((self.crc_reg >> width_m1) & 1) ^ data_bit
                        n_crc_reg = ((self.crc_reg << 1) ^ (act_poly if fb else 0)) & act_mask

            # Apply simultaneous TX FIFO push (SPI 0x04) & pop (shifter)
            tx_do_push = bool(spi_tx_push and (self.tx_cnt < 8 or tx_pop))
            if tx_do_push:
                n_tx_fifo[self.tx_wptr] = spi_tx_push_data & 0xFFFF
                n_tx_wptr = (self.tx_wptr + 1) & 7
            if tx_pop:
                n_tx_rptr = (self.tx_rptr + 1) & 7
            n_tx_cnt = self.tx_cnt + (1 if tx_do_push else 0) - (1 if tx_pop else 0)

            # Apply simultaneous RX FIFO push (shifter) & pop (SPI 0x05)
            rx_do_push = bool(rx_push and (self.rx_cnt < 8 or spi_rx_pop))
            if rx_do_push:
                n_rx_fifo[self.rx_wptr] = rx_push_data & 0xFFFF
                n_rx_wptr = (self.rx_wptr + 1) & 7
            if spi_rx_pop:
                n_rx_rptr = (self.rx_rptr + 1) & 7
            n_rx_cnt = self.rx_cnt + (1 if rx_do_push else 0) - (1 if spi_rx_pop else 0)

        # Soft reset overrides (SPEC 6.2: preserves SRAM, bank_a/b, bank_sel, active_ctx)
        if ctrl_soft_rst:
            n_running = 0
            n_l1_q = 0
            n_tm_cnt = 0
            n_pret0_presc_cnt = 0
            n_pret0_cnt = 0
            n_pret0_armed = 0
            n_pret1_presc_cnt = 0
            n_pret1_cnt = 0
            n_pret1_armed = 0
            n_watchdog_fault = 0
            n_morph_pending = 0
            n_just_morphed = 0
            n_dma_auto_run = 0
            n_crc_reg = act_mask if act_init_1 else 0

        # Commit non-blocking updates
        self.bank_a = n_bank_a
        self.bank_b = n_bank_b
        self.bank_sel = n_bank_sel
        self.active_ctx = n_active_ctx
        self.standby_ctx = n_standby_ctx
        self.running = n_running
        self.dma_busy = n_dma_busy
        self.morph_pending = n_morph_pending
        self.watchdog_fault = n_watchdog_fault
        self.just_morphed = n_just_morphed

        self.dma_req_active = n_dma_req_active
        self.dma_target_ctx = n_dma_target_ctx
        self.dma_idx = n_dma_idx
        self.dma_auto_run = n_dma_auto_run
        self.dma_pipe_v0 = n_dma_pipe_v0
        self.dma_pipe_v1 = n_dma_pipe_v1
        self.dma_pipe_idx0 = n_dma_pipe_idx0
        self.dma_pipe_idx1 = n_dma_pipe_idx1

        self.sram_men_q = n_sram_men_q
        self.sram_wen_q = n_sram_wen_q
        self.sram_ren_q = n_sram_ren_q
        self.sram_addr_q = n_sram_addr_q
        self.sram_din_q = n_sram_din_q
        self.sram_bm_q = n_sram_bm_q
        self.spi_rd_pipe0 = n_spi_rd_pipe0
        self.spi_rd_pipe1 = n_spi_rd_pipe1
        self.spi_sram_rd_buf = n_spi_sram_rd_buf

        self.l1_q = n_l1_q
        self.tm_cnt = n_tm_cnt
        self.ui_ff1 = n_ui_ff1
        self.ui_ff2 = n_ui_ff2
        self.uio_ff1 = n_uio_ff1
        self.uio_ff2 = n_uio_ff2
        self.prev_ui0 = c["ui_in_sync"] & 1
        self.prev_uio0 = c["uio_in_sync"] & 1
        self.prev_morph_req = c["trig_morph_req"]

        self.pret0_presc_cnt = n_pret0_presc_cnt
        self.pret0_cnt = n_pret0_cnt
        self.pret0_armed = n_pret0_armed
        self.pret1_presc_cnt = n_pret1_presc_cnt
        self.pret1_cnt = n_pret1_cnt
        self.pret1_armed = n_pret1_armed

        self.tx_fifo = n_tx_fifo
        self.tx_wptr = n_tx_wptr
        self.tx_rptr = n_tx_rptr
        self.tx_cnt = n_tx_cnt
        self.rx_fifo = n_rx_fifo
        self.rx_wptr = n_rx_wptr
        self.rx_rptr = n_rx_rptr
        self.rx_cnt = n_rx_cnt

        self.tx_shifter = n_tx_shifter
        self.tx_bit_cnt = n_tx_bit_cnt
        self.tx_loaded = n_tx_loaded
        self.tx_ones_cnt = n_tx_ones_cnt
        self.rx_shifter = n_rx_shifter
        self.rx_bit_cnt = n_rx_bit_cnt
        self.rx_word_done = n_rx_word_done
        self.rx_ones_cnt = n_rx_ones_cnt
        self.rx_hold_word = n_rx_hold_word
        self.rx_hold_valid = n_rx_hold_valid
        self.crc_reg = n_crc_reg

        self.spi_csn_ff1 = n_spi_csn_ff1
        self.spi_csn_ff2 = n_spi_csn_ff2
        self.spi_sclk_ff1 = n_spi_sclk_ff1
        self.spi_sclk_ff2 = n_spi_sclk_ff2
        self.spi_sclk_d = n_spi_sclk_d
        self.spi_mosi_ff1 = n_spi_mosi_ff1
        self.spi_mosi_ff2 = n_spi_mosi_ff2
        self.spi_state = n_spi_state
        self.spi_bit_cnt = n_spi_bit_cnt
        self.spi_rx_shift = n_spi_rx_shift
        self.spi_tx_shift = n_spi_tx_shift
        self.spi_addr = n_spi_addr
        self.spi_hi_byte = n_spi_hi_byte
        self.spi_lo_buf = n_spi_lo_buf
        self.spi_pop_valid = n_spi_pop_valid
        self.spi_crc_snap = n_spi_crc_snap

        return self.eval_outputs(ui_in, uio_in)

    # ----------------------------------------------------------------------
    # Pin-Level Convenience Helpers (Host SPI Master on `uio[7:4]`)
    # ----------------------------------------------------------------------

    def reset(self, cycles: int = 10) -> None:
        """Hold `rst_n = 0` for `cycles` clocks, then release and settle 2 clocks."""
        for _ in range(cycles):
            self.step(ui_in=0, uio_in=self.SPI_IDLE_UIO, rst_n=0, ena=1)
        for _ in range(2):
            self.step(ui_in=0, uio_in=self.SPI_IDLE_UIO, rst_n=1, ena=1)

    def run_cycles(
        self,
        cycles: int,
        ui_in: int = 0,
        uio_in: int = SPI_IDLE_UIO,
    ) -> Tuple[int, int, int]:
        out = self.eval_outputs(ui_in, uio_in)
        for _ in range(cycles):
            out = self.step(ui_in=ui_in, uio_in=uio_in, rst_n=1, ena=1)
        return out

    def spi_transfer_bytes(
        self,
        tx_bytes: Sequence[int],
        sclk_half_cycles: int = 5,
        ui_in: int = 0,
        uio_lo: int = 0,
    ) -> List[int]:
        """Perform a full Host SPI Mode 0 transaction driving `uio_in[7,5,4]` pins."""
        lo = uio_lo & 0x0F
        rx_bytes: List[int] = []

        # Assert CS_n = 0 (keep SCLK = 0, MOSI = 0)
        self.run_cycles(sclk_half_cycles, ui_in=ui_in, uio_in=lo)

        for byte in tx_bytes:
            rx = 0
            for bit_idx in range(7, -1, -1):
                mosi = (byte >> bit_idx) & 1
                # SCLK low phase (MOSI setup)
                self.run_cycles(sclk_half_cycles, ui_in=ui_in, uio_in=lo | (mosi << 5))
                # Sample MISO just before/at SCLK rising edge
                _, uio_out, uio_oe = self.eval_outputs(ui_in=ui_in, uio_in=lo | (mosi << 5))
                assert (uio_oe >> 6) & 1 == 1, "Host SPI MISO OE must be 1 when CS_n == 0"
                miso = (uio_out >> 6) & 1
                rx = (rx << 1) | miso
                # SCLK high phase
                self.run_cycles(sclk_half_cycles, ui_in=ui_in, uio_in=lo | (mosi << 5) | (1 << 7))
            rx_bytes.append(rx)

        # Final SCLK low hold & CS_n deassert
        self.run_cycles(sclk_half_cycles, ui_in=ui_in, uio_in=lo)
        self.run_cycles(sclk_half_cycles, ui_in=ui_in, uio_in=lo | self.SPI_IDLE_UIO)
        return rx_bytes

    def spi_write_sram(
        self,
        addr: int,
        words: Sequence[int] | int,
        sclk_half_cycles: int = 5,
    ) -> None:
        wlist = [words] if isinstance(words, int) else list(words)
        tx = [self.CMD_WRITE_SRAM, addr & 0xFF]
        for val in wlist:
            tx.append((val >> 8) & 0xFF)
            tx.append(val & 0xFF)
        self.spi_transfer_bytes(tx, sclk_half_cycles=sclk_half_cycles)

    def spi_read_sram(
        self,
        addr: int,
        count: int = 1,
        sclk_half_cycles: int = 5,
    ) -> List[int]:
        tx = [self.CMD_READ_SRAM, addr & 0xFF, 0x00] + [0x00] * (2 * count)
        rx = self.spi_transfer_bytes(tx, sclk_half_cycles=sclk_half_cycles)
        out: List[int] = []
        for i in range(count):
            hi = rx[3 + 2 * i]
            lo = rx[4 + 2 * i]
            out.append((hi << 8) | lo)
        return out

    def spi_load_and_run(self, ctx_id: int, sclk_half_cycles: int = 5) -> None:
        self.spi_transfer_bytes([self.CMD_LOAD_AND_RUN, ctx_id & 0x3], sclk_half_cycles=sclk_half_cycles)

    def spi_push_tx(
        self,
        words: Sequence[int] | int,
        sclk_half_cycles: int = 5,
        ui_in: int = 0,
        uio_lo: int = 0,
    ) -> None:
        wlist = [words] if isinstance(words, int) else list(words)
        tx = [self.CMD_PUSH_TX_FIFO]
        for val in wlist:
            tx.append((val >> 8) & 0xFF)
            tx.append(val & 0xFF)
        self.spi_transfer_bytes(tx, sclk_half_cycles=sclk_half_cycles, ui_in=ui_in, uio_lo=uio_lo)

    def spi_pop_rx(
        self,
        count: int = 1,
        sclk_half_cycles: int = 5,
        ui_in: int = 0,
        uio_lo: int = 0,
    ) -> List[int]:
        tx = [self.CMD_POP_RX_FIFO, 0x00] + [0x00] * (2 * count)
        rx = self.spi_transfer_bytes(tx, sclk_half_cycles=sclk_half_cycles, ui_in=ui_in, uio_lo=uio_lo)
        out: List[int] = []
        for i in range(count):
            hi = rx[2 + 2 * i]
            lo = rx[3 + 2 * i]
            out.append((hi << 8) | lo)
        return out

    def spi_read_status(
        self,
        sclk_half_cycles: int = 5,
        ui_in: int = 0,
        uio_lo: int = 0,
    ) -> int:
        rx = self.spi_transfer_bytes(
            [self.CMD_READ_STATUS, 0x00],
            sclk_half_cycles=sclk_half_cycles,
            ui_in=ui_in,
            uio_lo=uio_lo,
        )
        return rx[1]

    def spi_write_ctrl(
        self,
        ctrl: int,
        sclk_half_cycles: int = 5,
        ui_in: int = 0,
        uio_lo: int = 0,
    ) -> None:
        self.spi_transfer_bytes(
            [self.CMD_WRITE_CTRL, ctrl & 0xFF],
            sclk_half_cycles=sclk_half_cycles,
            ui_in=ui_in,
            uio_lo=uio_lo,
        )

    def spi_read_crc32(self, sclk_half_cycles: int = 5) -> int:
        rx = self.spi_transfer_bytes(
            [self.CMD_READ_CRC32, 0x00, 0x00, 0x00, 0x00, 0x00],
            sclk_half_cycles=sclk_half_cycles,
        )
        return (rx[2] << 24) | (rx[3] << 16) | (rx[4] << 8) | rx[5]
