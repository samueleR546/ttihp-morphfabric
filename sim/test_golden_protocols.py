# SPDX-FileCopyrightText: (c) 2026 Samuele Ravetta
# SPDX-License-Identifier: Apache-2.0
"""Comprehensive Golden Model verification suite for MorphFabric (Gate 1).

Tests every SPEC.md architectural subsystem and all 4 compiled protocol suites
in `examples/` strictly through the top-level pin interface of
`MorphFabricGoldenModel` (`step`, `eval_outputs`, and Host SPI Mode 0 on `uio[7:4]`).
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import List, Tuple

import pytest

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples"
sys.path.insert(0, str(ROOT))

from compiler import morph_pack  # noqa: E402
from sim.golden_model import MorphFabricGoldenModel  # noqa: E402


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _load_hex_words(path: Path) -> List[int]:
    return [int(ln.strip(), 16) for ln in path.read_text(encoding="utf-8").splitlines() if ln.strip()]


def _wait_dma_and_run(dut: MorphFabricGoldenModel, max_polls: int = 20, ui_in: int = 0) -> int:
    for _ in range(max_polls):
        st = dut.spi_read_status(sclk_half_cycles=4, ui_in=ui_in)
        if ((st >> 6) & 1) == 0 and (st & 1) == 1:
            return st
        dut.run_cycles(10, ui_in=ui_in)
    raise AssertionError(f"Timed out waiting for DMA completion; last status={st:#04x}")


def _build_pret_watchdog_ctx(
    pret0_period: int = 9,
    p0_prescale: int = 0,
    pret1_period: int = 19,
    p1_prescale: int = 0,
    p1_wd_action: int = 1,
) -> List[int]:
    """Direct 64-word context: uio_oe[3:0]=1, pret1_sync=ui_in[0], debug_mux=1."""
    w = morph_pack.make_default_nop_context()
    # L0[0] = ui_in_sync[0] (GBUS[0]) -> MBUS[0]
    w[0] = 0xAAAA
    w[24] = 0  # sel_in0 = GBUS[0]
    # L1[0] = MBUS[0] (ff=0) -> OBUS[0]
    w[12] = 0xAAAA
    w[39] = 0
    w[51] = 0x0000
    w[52] = 0xCC00
    # uio_out[3:0] = 4'b1010 (13, 12, 13, 12)
    w[53] = (13 << 12) | (12 << 8) | (13 << 4) | 12
    # uio_oe[3:0] = 4'b1111 (all OBUS[13] = 1)
    w[54] = (13 << 12) | (13 << 8) | (13 << 4) | 13
    w[55] = 0xCCCC
    # pret1_sync = OBUS[0] (ui_in_sync[0])
    w[56] = (12 << 12) | (12 << 8) | (0 << 4) | 12
    w[57] = 0x0000
    w[58] = pret0_period & 0xFFFF
    w[59] = ((p1_wd_action & 3) << 14) | (3 << 12) | ((p1_prescale & 0xF) << 8) | (1 << 4) | (p0_prescale & 0xF)
    w[60] = pret1_period & 0xFFFF
    w[61] = 0xC077
    w[62] = 0x0000
    # debug_mux = 1 ({pret1_hit, pret0_hit, pret0_half, running}), sync_bypass = 1 (direct ui_in)
    w[63] = (1 << 12) | (1 << 10) | 15
    return w


def _build_crc_stuff_ctx(
    crc_width_m1: int,
    crc_poly: int,
    init_1: int,
    xor_out: int,
    reflect: int,
    tx_lsb: int = 1,
    rx_lsb: int = 1,
    stuff_en: int = 0,
    stuff_thresh: int = 6,
) -> List[int]:
    """Direct 64-word context: ui_in[0]=tx_shift_en, ui_in[1]=crc_step_en, ui_in[2]=rx_shift_en, ui_in[3]=rx_sample_bit."""
    w = morph_pack.make_default_nop_context()
    # L0[0..3] pass-through ui_in_sync[0..3] -> MBUS[0..3]
    for k in range(4):
        w[k] = 0xAAAA
        w[12 + k] = 0xAAAA
        w[39 + k] = k
    l0_xbar = 0
    for k in range(4):
        l0_xbar |= k << (k * 20)
    for m in range(15):
        w[24 + m] = (l0_xbar >> (16 * m)) & 0xFFFF
    w[51] = 0x0000
    w[52] = (12 << 12) | (14 << 8)  # uo_out0 = tx_bit_out (OBUS[14])
    w[53] = 0xCCCC
    w[54] = 0xCCCC
    # tx_shift_en=OBUS[0], rx_shift_en=OBUS[2], rx_sample_bit=OBUS[3], crc_step_en=OBUS[1]
    w[55] = (1 << 12) | (3 << 8) | (2 << 4) | 0
    w[56] = 0xCCCC
    w[57] = 0x0000
    w[58] = 0x0000
    w[59] = 0x0000
    w[60] = 0x0000
    w[61] = (
        ((stuff_thresh & 7) << 13)
        | ((stuff_en & 1) << 12)
        | (1 << 11)  # rx_auto=1
        | (1 << 10)  # tx_auto=1
        | ((rx_lsb & 1) << 9)
        | ((tx_lsb & 1) << 8)
        | (7 << 4)
        | 7
    )
    w[62] = crc_poly & 0xFFFF
    w[63] = (
        (3 << 12)  # debug_mux=3 ({crc_match, stuff_hit, tx_bit_out, morph_pending})
        | (1 << 10)  # sync_bypass[0]=1 (direct ui_in)
        | (1 << 8)  # src_tx=1
        | ((reflect & 1) << 7)
        | ((xor_out & 1) << 6)
        | ((init_1 & 1) << 5)
        | (crc_width_m1 & 0x1F)
    )
    return w


# ---------------------------------------------------------------------------
# 1. Host SPI Slave Loader (0x01..0x07), FIFOs, Status & Soft-Reset
# ---------------------------------------------------------------------------

def test_spi_host_loader_full_256w_fifos_status_soft_reset():
    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)

    uo, uio_o, uio_oe = dut.eval_outputs(ui_in=0, uio_in=0x10)
    assert uo == 0x00
    assert uio_o == 0x00
    assert uio_oe == 0x00

    # Status after reset: running=0, rx_empty=1, tx_full=0, dma_busy=0, wd=0
    st = dut.spi_read_status(sclk_half_cycles=4)
    assert st == 0b0010_0000, f"Unexpected post-reset status: {st:#010b}"

    # Write & read back all 256 SRAM words using deterministic distinct patterns
    expected = [((i * 0x0101) ^ 0xA55A ^ ((i >> 4) << 12)) & 0xFFFF for i in range(256)]
    for ctx in range(4):
        dut.spi_write_sram(ctx * 64, expected[ctx * 64 : (ctx + 1) * 64], sclk_half_cycles=4)

    # Full 256-word burst readback
    got_all = dut.spi_read_sram(0x00, count=256, sclk_half_cycles=4)
    assert got_all == expected

    # Spot-check single-word reads across all 4 context boundaries
    for addr in (0x00, 0x3F, 0x40, 0x7F, 0x80, 0xBF, 0xC0, 0xFF):
        assert dut.spi_read_sram(addr, count=1, sclk_half_cycles=4) == [expected[addr]]

    # Fill TX FIFO (8 words) and verify tx_full=1 (bit 4)
    dut.spi_push_tx([0x1000 + i for i in range(8)], sclk_half_cycles=4)
    st = dut.spi_read_status(sclk_half_cycles=4)
    assert (st >> 4) & 1 == 1, f"Expected tx_full=1, got status={st:#010b}"

    # Extra push while full must be ignored
    dut.spi_push_tx([0xDEAD], sclk_half_cycles=4)

    # Load loopback context (tx_auto=1, rx_auto=1, tx_len=8b, rx_len=8b) and shift 1 byte
    lb = _build_crc_stuff_ctx(crc_width_m1=15, crc_poly=0x8005, init_1=0, xor_out=0, reflect=0)
    # Route rx_sample_bit = tx_bit_out (OBUS[14])
    lb[55] = (1 << 12) | (14 << 8) | (0 << 4) | 0
    dut.spi_write_sram(0x00, lb, sclk_half_cycles=4)
    dut.spi_write_ctrl(0x04, sclk_half_cycles=4)  # fifo_clr
    dut.spi_push_tx([0x00A5, 0x003C], sclk_half_cycles=4)
    dut.spi_load_and_run(0, sclk_half_cycles=4)
    st = _wait_dma_and_run(dut)
    assert st & 1 == 1

    # Shift 16 bits (2 bytes) by pulsing ui_in[0] (tx_shift_en & rx_shift_en)
    for _ in range(16):
        dut.step(ui_in=0x01, uio_in=0x10)
        dut.step(ui_in=0x00, uio_in=0x10)

    uo, _, _ = dut.eval_outputs(ui_in=0, uio_in=0x10)
    assert (uo >> 2) & 1 == 1, "Expected host_irq (uo_out[2]) high when RX FIFO non-empty"
    st = dut.spi_read_status(sclk_half_cycles=4)
    assert (st >> 5) & 1 == 0, "Expected rx_empty=0"

    # Pop 1 word at a time (verifying single-word pop never over-pops!)
    assert dut.spi_pop_rx(1, sclk_half_cycles=4) == [0x00A5]
    assert dut.spi_pop_rx(1, sclk_half_cycles=4) == [0x003C]
    uo, _, _ = dut.eval_outputs(ui_in=0, uio_in=0x10)
    assert (uo >> 2) & 1 == 0, "Expected host_irq low after popping all RX words"

    # Soft reset (0x07, CTRL=0x02): stops core, clears state, preserves SRAM!
    dut.spi_write_ctrl(0x02, sclk_half_cycles=4)
    st = dut.spi_read_status(sclk_half_cycles=4)
    assert st & 1 == 0
    assert dut.spi_read_sram(0x00, count=64, sclk_half_cycles=4) == lb
    assert dut.spi_read_sram(0x40, count=64, sclk_half_cycles=4) == expected[64:128]


# ---------------------------------------------------------------------------
# 2. Ping-Pong Phase-Morphing (1-cycle zero-glitch + dma_busy block + TM mode)
# ---------------------------------------------------------------------------

def test_morph_demo_1cycle_glitch_free_and_dma_busy_deferral():
    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)

    # Load via generated SPI 0x01 transaction bundle!
    spi_bundle = json.loads((EXAMPLES / "morph_demo" / "morph_demo_spi_cmds.json").read_text(encoding="utf-8"))
    for tx in spi_bundle["spi_transactions"]:
        dut.spi_transfer_bytes(tx["mosi_bytes"], sclk_half_cycles=4)

    # Verify SRAM matches merged hex
    expected_sram = _load_hex_words(EXAMPLES / "morph_demo" / "morph_demo_sram.hex")
    assert dut.spi_read_sram(0x00, count=128, sclk_half_cycles=4) == expected_sram[0:128]

    # Push payload byte for Phase 1
    dut.spi_push_tx([0x00A6], sclk_half_cycles=4)

    # Start Context 0 via 0x03 0x00 (auto_prefetch=1 -> immediately prefetches Context 1 in background!)
    dut.spi_load_and_run(0, sclk_half_cycles=4)

    saw_dma_busy = False
    saw_morph = False
    saw_deferral = False
    ctx0_bank = None
    prev_bank = 0
    prev_ctx = 0
    preserved_l1_before = None

    for cyc in range(250):
        # Assert early morph_req (ui_in[0]=1) right after Context 0 starts running to prove deferral while dma_busy==1!
        early_req = 1 if (dut.running == 1 and dut.active_ctx == 0 and dut.dma_busy == 1 and cyc < 180) else 0
        uo, uio_o, uio_oe = dut.step(ui_in=early_req, uio_in=0x10)
        dbg = (uo >> 4) & 0xF
        bank_sel = (dbg >> 3) & 1
        active_ctx = (dbg >> 1) & 3
        dma_busy = dbg & 1

        if dut.running:
            # Zero-glitch invariant: uio_oe[1:0] MUST remain 2'b11 on EVERY SINGLE running cycle!
            assert (uio_oe & 0x3) == 0x3, f"Glitch on uio_oe at cyc={cyc}: {uio_oe:#04x}"
            if ctx0_bank is None and active_ctx == 0:
                ctx0_bank = bank_sel

        if early_req and dma_busy:
            saw_dma_busy = True
            saw_deferral = True
            assert active_ctx == 0 and bank_sel == ctx0_bank, (
                f"bank_sel flipped illegally while dma_busy==1 at cyc={cyc} (ctx={active_ctx}, bank={bank_sel}, exp={ctx0_bank})!"
            )
            assert (uio_o & 0x2) == 0, "Phase 1 marker appeared while dma_busy==1!"

        if not saw_morph and prev_ctx == 0 and active_ctx == 1:
            saw_morph = True
            assert bank_sel == (1 - prev_bank), f"bank_sel did not flip atomically: {prev_bank}->{bank_sel}"
            assert dma_busy == 0, "Morphed while dma_busy==1!"
            assert (uio_o & 0x2) == 0x2, "Phase 1 marker must go 1 on exact morph cycle!"
            # l1_q[0] was preserved (either held or incremented from cnt[0] on concurrent pret0_hit)
            # and must remain latched identically across Phase 1 (never cleared to 0 by morph).
            preserved_l1_post = uo & 0x1
            assert preserved_l1_post == ((preserved_l1_before ^ 1) if (dut.pret0_cnt == 0) else preserved_l1_before)
            assert (uio_o & 0x1) == 1, "Phase 1 payload 0xA6 MSB (1) expected immediately on morph cycle!"
        elif saw_morph and active_ctx == 1:
            assert (uo & 0x1) == preserved_l1_post, "Preserved l1_q[0] did not hold in Phase 1!"
            assert (uio_o & 0x2) == 0x2
        elif not saw_morph and dut.running and active_ctx == 0:
            preserved_l1_before = uo & 0x1

        prev_bank = bank_sel
        prev_ctx = active_ctx

    assert saw_dma_busy and saw_deferral, "Did not observe auto_prefetch dma_busy deferral"
    assert saw_morph, "Did not observe 1-cycle bank_sel 0->1 phase morph"


def test_trimberger_cyclic_time_multiplexing():
    """Verify cyclic bank_sel toggling at tm_mode_en=1 without SRAM contention."""
    ctx0 = morph_pack.make_default_nop_context()
    ctx0[53] = 0xCCCC  # uio_out[0] = 0
    ctx0[54] = 0xCCCD  # uio_oe[0] = 1
    ctx0[57] = (3 << 8) | (1 << 3) | 1  # tm_period=3 (4 cycles), tm_mode_en=1, next_ctx=1
    ctx0[63] = (0 << 12) | 15

    ctx1 = morph_pack.make_default_nop_context()
    ctx1[53] = 0xCCCD  # uio_out[0] = 1
    ctx1[54] = 0xCCCD  # uio_oe[0] = 1
    ctx1[57] = (3 << 8) | (1 << 3) | 0  # tm_period=3 (4 cycles), tm_mode_en=1, next_ctx=0
    ctx1[63] = (0 << 12) | 15

    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)
    dut.spi_write_sram(0x00, ctx0, sclk_half_cycles=4)
    dut.spi_write_sram(0x40, ctx1, sclk_half_cycles=4)

    # Load ctx1 into standby bank, activate ctx0 via two-phase boot (0x07)
    dut.spi_write_ctrl(0x20, sclk_half_cycles=4)  # prefetch ctx0
    dut.run_cycles(70)
    dut.spi_write_ctrl(0x10, sclk_half_cycles=4)  # force_morph -> ctx0 active
    dut.spi_write_ctrl(0x60, sclk_half_cycles=4)  # prefetch ctx1 into standby
    dut.run_cycles(70)
    dut.spi_write_ctrl(0x01, sclk_half_cycles=4)  # run_en=1

    toggles = 0
    last_b = None
    for _ in range(30):
        uo, uio_o, uio_oe = dut.step(ui_in=0, uio_in=0x10)
        assert (uio_oe & 1) == 1
        b = (uo >> 7) & 1
        act = (uo >> 5) & 3
        assert (uio_o & 1) == act
        if last_b is not None and b != last_b:
            toggles += 1
        last_b = b
    assert toggles >= 5, f"Expected >=5 cyclic TM toggles, got {toggles}"


# ---------------------------------------------------------------------------
# 3. PRET Timers & 1-Cycle Watchdog Safety Clamp
# ---------------------------------------------------------------------------

def test_pret_timers_cycle_exact_and_watchdog_1cycle_clamp():
    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)

    # PRET0 period = 9 (10 cycles exactly), PRET1 watchdog period = 19 (20 cycles)
    ctx = _build_pret_watchdog_ctx(pret0_period=9, p0_prescale=0, pret1_period=19, p1_prescale=0, p1_wd_action=1)
    dut.spi_write_sram(0x00, ctx, sclk_half_cycles=4)
    # Load ctx0 via two-phase boot (0x07), keeping ui_in=1 kick ready before run_en=1
    dut.spi_write_ctrl(0x20, sclk_half_cycles=4)  # prefetch ctx0
    dut.run_cycles(70)
    dut.spi_write_ctrl(0x10, sclk_half_cycles=4)  # force_morph -> ctx0 active
    dut.spi_write_ctrl(0x01, sclk_half_cycles=4, ui_in=1)  # run_en=1 with kick held high!

    # Measure exact PRET0 hit spacing while kicking PRET1 periodically (ui_in[0]=1)
    hit_cycles = []
    half_hi = 0
    for c in range(45):
        kick = 1 if (c % 10 == 0) else 0
        uo, _, uio_oe = dut.step(ui_in=kick, uio_in=0x10)
        dbg = (uo >> 4) & 0xF
        assert (uo >> 3) & 1 == 0, "Watchdog faulted despite periodic kicks!"
        assert (uio_oe & 0xF) == 0xF, "uio_oe dropped before watchdog fault!"
        if (dbg >> 2) & 1:
            hit_cycles.append(c)
        if (dbg >> 1) & 1:
            half_hi += 1

    assert len(hit_cycles) >= 3
    spacings = [hit_cycles[i + 1] - hit_cycles[i] for i in range(len(hit_cycles) - 1)]
    assert all(s == 10 for s in spacings), f"Expected exact 10-cycle PRET0 period, got {spacings}"
    assert 18 <= half_hi <= 26

    # Stop kicking PRET1 and verify 1-cycle tri-state clamp immediately after pret1_hit!
    prev_p1_hit = 0
    clamped = False
    for _ in range(40):
        uo, _, uio_oe = dut.step(ui_in=0, uio_in=0x10)
        p1_hit = (uo >> 7) & 1
        wd_fault = (uo >> 3) & 1
        if prev_p1_hit == 1:
            assert wd_fault == 1, "Watchdog fault did not assert within 1 cycle of deadline miss!"
            assert (uio_oe & 0xF) == 0x0, f"uio_oe[3:0] not clamped to 0 within 1 cycle: {uio_oe:#04x}"
            clamped = True
            break
        prev_p1_hit = p1_hit
    assert clamped, "PRET1 watchdog never triggered!"

    # Confirm STATUS[7] == 1 and wd_clr (0x07, CTRL=0x09) recovers cleanly
    assert (dut.spi_read_status(sclk_half_cycles=4) >> 7) & 1 == 1
    dut.spi_write_ctrl(0x09, sclk_half_cycles=4)  # wd_clr=1, run_en=1
    uo, _, uio_oe = dut.eval_outputs(ui_in=0, uio_in=0x10)
    assert (uo >> 3) & 1 == 0
    assert (uio_oe & 0xF) == 0xF


# ---------------------------------------------------------------------------
# 4. Hardware CRC-32 & USB 6-Ones Bit-Stuffing / Destuffing
# ---------------------------------------------------------------------------

def test_crc32_ieee8023_and_usb_bit_stuffing():
    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)

    # IEEE 802.3 CRC-32: width=32 (m1=31), poly=0x1DB7, init=1, xor_out=1, reflect=1, LSB-first
    ctx = _build_crc_stuff_ctx(crc_width_m1=31, crc_poly=0x1DB7, init_1=1, xor_out=1, reflect=1, tx_lsb=1)
    dut.spi_write_sram(0x00, ctx, sclk_half_cycles=4)
    dut.spi_load_and_run(0, sclk_half_cycles=4)
    _wait_dma_and_run(dut)

    for b in b"123456789":
        dut.spi_push_tx([b], sclk_half_cycles=4)
        for _ in range(8):
            dut.step(ui_in=0x03, uio_in=0x10)  # tx_shift_en=1 & crc_step_en=1

    crc = dut.spi_read_crc32(sclk_half_cycles=4)
    assert crc == 0xCBF43926, f"Expected IEEE CRC-32 0xCBF43926, got {crc:#010x}"

    # Feed appended CRC bytes LSB-first -> crc_match (debug_mux=3 bit 3 = uo_out[7]) MUST become 1!
    for shift in (0, 8, 16, 24):
        dut.spi_push_tx([(crc >> shift) & 0xFF], sclk_half_cycles=4)
        for _ in range(8):
            dut.step(ui_in=0x03, uio_in=0x10)
    uo, _, _ = dut.eval_outputs(ui_in=0, uio_in=0x10)
    assert (uo >> 7) & 1 == 1, "Expected crc_match==1 after feeding IEEE CRC-32 check bytes!"

    # USB 6-ones bit-stuffing test (0xFF -> six '1's followed by stuffed '0', then remaining two '1's)
    st_ctx = _build_crc_stuff_ctx(crc_width_m1=4, crc_poly=0x0005, init_1=1, xor_out=1, reflect=1, tx_lsb=1, stuff_en=1, stuff_thresh=6)
    dut.spi_write_sram(0x00, st_ctx, sclk_half_cycles=4)
    dut.spi_write_ctrl(0x04, sclk_half_cycles=4)  # fifo_clr
    dut.spi_load_and_run(0, sclk_half_cycles=4)
    _wait_dma_and_run(dut)
    dut.spi_push_tx([0x00FF], sclk_half_cycles=4)
    dut.run_cycles(2)
    tx_stream = []
    for _ in range(9):
        uo, _, _ = dut.eval_outputs(ui_in=0, uio_in=0x10)
        tx_stream.append(uo & 1)
        dut.step(ui_in=0x01, uio_in=0x10)  # tx_shift_en
    assert tx_stream == [1, 1, 1, 1, 1, 1, 0, 1, 1], f"Bad USB bit-stuff stream: {tx_stream}"


# ---------------------------------------------------------------------------
# 5. Compiled Protocol Suite 1: UART TX/RX (Multi-Baud + 8N1 / 8E1 / 8O1)
# ---------------------------------------------------------------------------

def _capture_uart_tx_frame(dut: MorphFabricGoldenModel, bit_cycles: int, parity_en: int, parity_odd: int) -> Tuple[int, int, int]:
    """Capture one UART TX frame from uo_out[0] returning (byte, parity_bit_or_-1, stop_bit)."""
    ui = (parity_odd << 2) | (parity_en << 1)
    # Wait for START bit (falling edge to 0)
    for _ in range(bit_cycles * 6):
        uo, _, _ = dut.step(ui_in=ui, uio_in=0x10)
        if (uo & 1) == 0:
            break
    else:
        raise AssertionError("Timed out waiting for UART TX START bit")

    # Move to center of START bit
    half = bit_cycles // 2
    dut.run_cycles(half - 1, ui_in=ui)
    uo, _, _ = dut.eval_outputs(ui_in=ui)
    assert (uo & 1) == 0, "START bit did not stay low at mid-bit!"

    val = 0
    for i in range(8):
        uo, _, _ = dut.run_cycles(bit_cycles, ui_in=ui)
        val |= (uo & 1) << i

    par_bit = -1
    if parity_en:
        uo, _, _ = dut.run_cycles(bit_cycles, ui_in=ui)
        par_bit = uo & 1

    uo, _, _ = dut.run_cycles(bit_cycles, ui_in=ui)
    stop_bit = uo & 1
    return val, par_bit, stop_bit


def _drive_uart_rx_frame(
    dut: MorphFabricGoldenModel,
    byte_val: int,
    bit_cycles: int,
    parity_en: int,
    parity_odd: int,
    flip_parity: bool = False,
    bad_stop: bool = False,
) -> bool:
    mode_bits = (parity_odd << 2) | (parity_en << 1)
    saw_err = False
    # Idle high
    dut.run_cycles(bit_cycles, ui_in=mode_bits | 1)
    # Start bit (0)
    dut.run_cycles(bit_cycles, ui_in=mode_bits | 0)
    # 8 LSB-first data bits
    ones = 0
    for i in range(8):
        b = (byte_val >> i) & 1
        ones ^= b
        dut.run_cycles(bit_cycles, ui_in=mode_bits | b)
    if parity_en:
        pb = ones ^ parity_odd
        if flip_parity:
            pb ^= 1
        dut.run_cycles(bit_cycles, ui_in=mode_bits | pb)
    stop_val = 0 if bad_stop else 1
    for _ in range(bit_cycles):
        uo, _, _ = dut.step(ui_in=mode_bits | stop_val, uio_in=0x10)
        if (uo >> 1) & 1:
            saw_err = True
    # Return to idle high
    for _ in range(bit_cycles * 2):
        uo, _, _ = dut.step(ui_in=mode_bits | 1, uio_in=0x10)
        if (uo >> 1) & 1:
            saw_err = True
    return saw_err


@pytest.mark.parametrize("pret0_period", [7, 15])
@pytest.mark.parametrize("parity_en,parity_odd", [(0, 0), (1, 0), (1, 1)])
def test_compiled_uart_tx_multibaud_and_parity(pret0_period: int, parity_en: int, parity_odd: int):
    bit_cycles = pret0_period + 1
    sram = _load_hex_words(EXAMPLES / "uart" / "uart_sram.hex")
    sram[58] = pret0_period  # Runtime baud update in W[58]
    mode_ui = (parity_odd << 2) | (parity_en << 1)

    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)
    dut.spi_write_sram(0x00, sram[0:64], sclk_half_cycles=4)
    # Preload Context 0 and TX FIFO BEFORE asserting run_en=1 (SPEC.md 1.4)
    dut.spi_write_ctrl(0x20, sclk_half_cycles=4)
    dut.run_cycles(70)
    dut.spi_write_ctrl(0x10, sclk_half_cycles=4)
    test_bytes = [0x53, 0xA6]
    dut.spi_push_tx(test_bytes, sclk_half_cycles=4, ui_in=mode_ui)
    dut.spi_write_ctrl(0x01, sclk_half_cycles=4, ui_in=mode_ui)  # run_en=1

    for exp in test_bytes:
        got, par_bit, stop_bit = _capture_uart_tx_frame(dut, bit_cycles, parity_en, parity_odd)
        assert got == exp, f"UART TX mismatch: exp={exp:#04x}, got={got:#04x}"
        assert stop_bit == 1
        if parity_en:
            exp_par = (bin(exp).count("1") ^ parity_odd) & 1
            assert par_bit == exp_par
    assert (dut.spi_read_status(sclk_half_cycles=4) >> 5) & 1 == 1, "UART TX polluted RX FIFO!"


@pytest.mark.parametrize("pret0_period,pret1_period", [(7, 3), (15, 7)])
@pytest.mark.parametrize("parity_en,parity_odd", [(0, 0), (1, 0), (1, 1)])
def test_compiled_uart_rx_multibaud_parity_and_errors(
    pret0_period: int,
    pret1_period: int,
    parity_en: int,
    parity_odd: int,
):
    bit_cycles = pret0_period + 1
    sram = _load_hex_words(EXAMPLES / "uart" / "uart_sram.hex")
    sram[64 + 58] = pret0_period
    sram[64 + 60] = pret1_period

    mode_ui = (parity_odd << 2) | (parity_en << 1) | 1
    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)
    dut.spi_write_sram(0x40, sram[64:128], sclk_half_cycles=4)
    dut.spi_load_and_run(1, sclk_half_cycles=4)
    _wait_dma_and_run(dut, ui_in=mode_ui)

    # Valid frame
    saw_err_ok = _drive_uart_rx_frame(dut, 0xA5, bit_cycles, parity_en, parity_odd)
    uo, _, _ = dut.eval_outputs(ui_in=mode_ui)
    assert not saw_err_ok and (uo >> 1) & 1 == 0, "Unexpected rx_err on valid UART frame"
    assert (uo >> 2) & 1 == 1, "Expected host_irq high on valid UART RX frame"
    assert dut.spi_pop_rx(1, sclk_half_cycles=4, ui_in=mode_ui) == [0x00A5]

    # Corrupt parity (when parity enabled) or framing error (bad stop bit)
    saw_err_bad = _drive_uart_rx_frame(
        dut,
        0x3C,
        bit_cycles,
        parity_en,
        parity_odd,
        flip_parity=bool(parity_en),
        bad_stop=not bool(parity_en),
    )
    uo, _, _ = dut.eval_outputs(ui_in=mode_ui)
    assert saw_err_bad, "Expected rx_err==1 on corrupt UART frame"
    assert (uo >> 2) & 1 == 0, "Corrupt UART frame must NOT be pushed to RX FIFO!"


# ---------------------------------------------------------------------------
# 6. Compiled Protocol Suite 2: SPI Master & Slave (All 4 Modes 0, 1, 2, 3)
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("cpol,cpha", [(0, 0), (0, 1), (1, 0), (1, 1)])
def test_compiled_spi_master_all_modes(cpol: int, cpha: int):
    sram = _load_hex_words(EXAMPLES / "spi" / "spi_sram.hex")
    sram[58] = 15  # 16 clk cycles/half-SCK so SPI 0x04 tail completes before 1st SCK edge
    mode_ui = (cpha << 1) | cpol

    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)
    dut.spi_write_sram(0x00, sram[0:64], sclk_half_cycles=4)
    dut.spi_load_and_run(0, sclk_half_cycles=4)
    _wait_dma_and_run(dut, ui_in=mode_ui)

    # Idle SCK must equal CPOL, CS_n == 1 while TX FIFO is empty
    _, uio_o, uio_oe = dut.eval_outputs(ui_in=mode_ui, uio_in=0x10)
    assert (uio_oe & 0xF) == 0b1011
    assert (uio_o & 1) == 1
    assert ((uio_o >> 3) & 1) == cpol

    master_tx = 0xB3
    slave_tx = 0x6D
    slave_msb = (slave_tx >> 7) & 1
    dut.spi_push_tx([master_tx], sclk_half_cycles=2, ui_in=mode_ui, uio_lo=(slave_msb << 2))

    # Full-duplex external SPI slave responder
    prev_sck = cpol
    rx_from_master = 0
    rx_bits = 0
    tx_idx = 7
    lead_seen = False
    for _ in range(400):
        miso_bit = (slave_tx >> tx_idx) & 1 if tx_idx >= 0 else 0
        uio_in = 0x10 | (miso_bit << 2)
        _, uio_o, _ = dut.step(ui_in=mode_ui, uio_in=uio_in)
        cs_n = uio_o & 1
        mosi = (uio_o >> 1) & 1
        sck = (uio_o >> 3) & 1

        if cs_n == 0 and sck != prev_sck:
            is_lead = (prev_sck == cpol)
            sample_now = (not is_lead) if cpha else is_lead
            shift_now = is_lead if cpha else (not is_lead)
            if sample_now and rx_bits < 8:
                rx_from_master = (rx_from_master << 1) | mosi
                rx_bits += 1
            if shift_now:
                if cpha and not lead_seen:
                    lead_seen = True
                elif tx_idx > 0:
                    tx_idx -= 1
        prev_sck = sck
        if rx_bits == 8 and cs_n == 1:
            break

    assert rx_bits == 8 and rx_from_master == master_tx, (
        f"SPI Master Mode ({cpol},{cpha}) MOSI mismatch: exp={master_tx:#04x}, got={rx_from_master:#04x} ({rx_bits}b)"
    )
    assert dut.spi_pop_rx(1, sclk_half_cycles=4, ui_in=mode_ui) == [slave_tx]


@pytest.mark.parametrize("cpol,cpha", [(0, 0), (0, 1), (1, 0), (1, 1)])
def test_compiled_spi_slave_all_modes_and_tristate(cpol: int, cpha: int):
    sram = _load_hex_words(EXAMPLES / "spi" / "spi_sram.hex")
    mode_ui = (cpha << 1) | cpol

    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)
    dut.spi_write_sram(0x40, sram[64:128], sclk_half_cycles=4)
    dut.spi_load_and_run(1, sclk_half_cycles=4)
    _wait_dma_and_run(dut, ui_in=mode_ui)

    # MISO must be tri-stated (uio_oe[2] == 0) when CS_n == 1
    idle_lo = (cpol << 3) | 0x01
    _, _, uio_oe = dut.eval_outputs(ui_in=mode_ui, uio_in=0x10 | idle_lo)
    assert (uio_oe & 0xF) == 0b0000

    slave_tx = 0xD5
    master_tx = 0x4E
    dut.spi_push_tx([slave_tx], sclk_half_cycles=4, ui_in=mode_ui, uio_lo=idle_lo)

    # External SPI Master driving uio[0]=CS_n, uio[1]=MOSI, uio[3]=SCK
    dut.run_cycles(4, ui_in=mode_ui, uio_in=0x10 | (cpol << 3))  # CS_n low
    _, _, uio_oe = dut.eval_outputs(ui_in=mode_ui, uio_in=0x10 | (cpol << 3))
    assert (uio_oe & 0xF) == 0b0100, "MISO OE must be 1 when CS_n == 0"

    got_miso = 0
    for b in range(7, -1, -1):
        mosi = (master_tx >> b) & 1
        if cpha == 0:
            dut.run_cycles(4, ui_in=mode_ui, uio_in=0x10 | (cpol << 3) | (mosi << 1))
            _, uio_o, _ = dut.eval_outputs(ui_in=mode_ui, uio_in=0x10 | (cpol << 3) | (mosi << 1))
            got_miso = (got_miso << 1) | ((uio_o >> 2) & 1)
            dut.run_cycles(4, ui_in=mode_ui, uio_in=0x10 | ((1 - cpol) << 3) | (mosi << 1))
        else:
            dut.run_cycles(4, ui_in=mode_ui, uio_in=0x10 | ((1 - cpol) << 3) | (mosi << 1))
            _, uio_o, _ = dut.eval_outputs(ui_in=mode_ui, uio_in=0x10 | ((1 - cpol) << 3) | (mosi << 1))
            got_miso = (got_miso << 1) | ((uio_o >> 2) & 1)
            dut.run_cycles(4, ui_in=mode_ui, uio_in=0x10 | (cpol << 3) | (mosi << 1))

    dut.run_cycles(4, ui_in=mode_ui, uio_in=0x10 | idle_lo)
    assert got_miso == slave_tx, f"SPI Slave Mode ({cpol},{cpha}) MISO mismatch: exp={slave_tx:#04x}, got={got_miso:#04x}"
    assert dut.spi_pop_rx(1, sclk_half_cycles=4, ui_in=mode_ui, uio_lo=idle_lo) == [master_tx]


# ---------------------------------------------------------------------------
# 7. Compiled Protocol Suite 3: I2C Master (Open-Drain, ACK/NACK, Stretching)
# ---------------------------------------------------------------------------

def test_compiled_i2c_open_drain_ack_nack_and_clock_stretching():
    sram = _load_hex_words(EXAMPLES / "i2c" / "i2c_sram.hex")
    sram[58] = 15  # 16 clk cycles/half-SCL so START is cleanly observed after 0x07 tail
    dut = MorphFabricGoldenModel()
    dut.reset(cycles=10)
    dut.spi_write_sram(0x00, sram[0:64], sclk_half_cycles=4)
    dut.spi_write_ctrl(0x20, sclk_half_cycles=4)
    dut.run_cycles(70)
    dut.spi_write_ctrl(0x10, sclk_half_cycles=4)

    # 2-byte burst: byte 0 gets Slave ACK (0), byte 1 gets Slave NACK (1), plus 20-cycle clock stretch!
    tx_bytes = [0xA4, 0x39]
    ack_nack_bits = [0, 1]
    dut.spi_push_tx([(b << 1) | 1 for b in tx_bytes], sclk_half_cycles=4, uio_lo=0x03)
    dut.spi_write_ctrl(0x01, sclk_half_cycles=4, uio_lo=0x03)

    prev_scl = 1
    prev_sda = 1
    saw_start = False
    saw_stop = False
    stretched_cycles = 0
    stretch_hold_low = False
    did_stretch = False
    bit_idx = 0
    byte_idx = 0
    cur_rx = 0
    rx_bytes: List[int] = []
    slave_pull_sda = 0
    bus_scl = 1
    bus_sda = 1

    for _ in range(1200):
        _, uio_o, uio_oe = dut.eval_outputs(ui_in=0, uio_in=0x10 | (bus_sda << 1) | bus_scl)
        assert (uio_o & 0x3) == 0, f"Open-drain violation: uio_out[1:0]={uio_o & 3:#04b} != 0!"
        m_scl_low = (uio_oe >> 0) & 1
        m_sda_low = (uio_oe >> 1) & 1

        slave_pull_scl = 1 if stretch_hold_low else 0
        if stretch_hold_low and m_scl_low == 0:
            stretched_cycles += 1
            if stretched_cycles >= 20:
                stretch_hold_low = False
                did_stretch = True
                slave_pull_scl = 0

        bus_scl = 0 if (m_scl_low or slave_pull_scl) else 1
        bus_sda = 0 if (m_sda_low or slave_pull_sda) else 1
        dut.step(ui_in=0, uio_in=0x10 | (bus_sda << 1) | bus_scl)

        # Detect I2C START & STOP
        if prev_scl == 1 and bus_scl == 1:
            if prev_sda == 1 and bus_sda == 0:
                saw_start = True
            elif prev_sda == 0 and bus_sda == 1:
                saw_stop = True

        # Sample SDA on SCL rising edge
        if prev_scl == 0 and bus_scl == 1 and saw_start:
            if bit_idx < 8:
                cur_rx = (cur_rx << 1) | bus_sda
            bit_idx += 1

        # Update slave ACK/NACK and arm clock stretching strictly on SCL falling edge
        if prev_scl == 1 and bus_scl == 0 and saw_start:
            if bit_idx == 8:
                slave_pull_sda = 1 if (ack_nack_bits[byte_idx] == 0) else 0
            elif bit_idx == 9:
                slave_pull_sda = 0
                rx_bytes.append(cur_rx)
                cur_rx = 0
                bit_idx = 0
                byte_idx += 1
            if byte_idx == 0 and bit_idx == 3 and not did_stretch:
                stretch_hold_low = True

        prev_scl = bus_scl
        prev_sda = bus_sda
        if saw_stop:
            break

    assert saw_start, "Missing I2C START condition!"
    assert saw_stop, "Missing I2C STOP condition!"
    assert did_stretch and stretched_cycles == 20, "Slave clock stretching did not execute!"
    assert rx_bytes == tx_bytes, f"I2C wire bytes mismatch: exp={tx_bytes}, got={rx_bytes}"

    popped = dut.spi_pop_rx(2, sclk_half_cycles=4, uio_lo=0x03)
    assert popped == [(tx_bytes[0] << 1) | 0, (tx_bytes[1] << 1) | 1], f"I2C RX FIFO mismatch: {popped}"
