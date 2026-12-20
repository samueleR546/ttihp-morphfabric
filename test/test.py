# SPDX-FileCopyrightText: (c) 2026 Samuele Ravetta
# SPDX-License-Identifier: Apache-2.0
"""Locked Gate 1 cocotb Verification Suite for MorphFabric (`tt_um_morphfabric`).

STRICT ANTI-CHEAT / BLACK-BOX CONTRACT:
  - Drives and observes ONLY top-level Tiny Tapeout pins (`clk`, `rst_n`, `ena`,
    `ui_in`, `uo_out`, `uio_in`, `uio_out`, `uio_oe`). Zero hierarchical probing
    into internal DUT signals — identical behavior on Icarus RTL, Verilator
    (`+verilator+rand+reset+2`), and Post-P&R Gate-Level Simulation (`GATES=yes`).
  - Loads compiled 64-word/256-word reference protocol bitstreams directly from
    `../examples/` (`uart/`, `spi/`, `i2c/`, `morph_demo/`).
  - Protected by `test/LOCKED_TESTS.sha256` from Gate 1 onward.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import List, Sequence, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

REPO_ROOT = Path(__file__).resolve().parent.parent
EXAMPLES_DIR = REPO_ROOT / "examples"

SPI_IDLE_UIO = 0x10  # CS_n (uio_in[4]) = 1, SCLK = 0, MOSI = 0

CMD_WRITE_SRAM = 0x01
CMD_READ_SRAM = 0x02
CMD_LOAD_AND_RUN = 0x03
CMD_PUSH_TX_FIFO = 0x04
CMD_POP_RX_FIFO = 0x05
CMD_READ_STATUS = 0x06
CMD_WRITE_CTRL = 0x07
CMD_READ_CRC32 = 0x08

DEFAULT_NOP_CTX = [0] * 64
DEFAULT_NOP_CTX[52] = 0xCC00
DEFAULT_NOP_CTX[53] = 0xCCCC
DEFAULT_NOP_CTX[54] = 0xCCCC
DEFAULT_NOP_CTX[55] = 0xCCCC
DEFAULT_NOP_CTX[56] = 0xCCCC
DEFAULT_NOP_CTX[61] = 0xC077
DEFAULT_NOP_CTX[63] = 0x000F


# ---------------------------------------------------------------------------
# Top-Level Pin-Only Helpers (Icarus + Verilator + GATES=yes safe)
# ---------------------------------------------------------------------------

def _load_hex_words(path: Path) -> List[int]:
    return [int(ln.strip(), 16) for ln in path.read_text(encoding="utf-8").splitlines() if ln.strip()]


def _read_outputs(dut) -> Tuple[int, int, int]:
    return int(dut.uo_out.value), int(dut.uio_out.value), int(dut.uio_oe.value)


async def _drive_and_step(
    dut,
    ui_in: int = 0,
    uio_in: int = SPI_IDLE_UIO,
    rst_n: int = 1,
    ena: int = 1,
) -> Tuple[int, int, int]:
    dut.ena.value = ena
    dut.rst_n.value = rst_n
    dut.ui_in.value = ui_in & 0xFF
    dut.uio_in.value = uio_in & 0xFF
    await RisingEdge(dut.clk)
    await Timer(2, unit="ns")
    return _read_outputs(dut)


async def _run_cycles(
    dut,
    cycles: int,
    ui_in: int = 0,
    uio_in: int = SPI_IDLE_UIO,
) -> Tuple[int, int, int]:
    out = _read_outputs(dut)
    for _ in range(cycles):
        out = await _drive_and_step(dut, ui_in=ui_in, uio_in=uio_in, rst_n=1, ena=1)
    return out


async def _reset_dut(dut, cycles: int = 10) -> None:
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = SPI_IDLE_UIO
    dut.rst_n.value = 0
    for _ in range(cycles):
        await _drive_and_step(dut, ui_in=0, uio_in=SPI_IDLE_UIO, rst_n=0, ena=1)
    uo, uio_o, uio_oe = _read_outputs(dut)
    assert uo == 0x00, f"Expected uo_out==0 in reset, got {uo:#04x}"
    assert uio_o == 0x00, f"Expected uio_out==0 in reset, got {uio_o:#04x}"
    assert uio_oe == 0x00, f"Expected uio_oe==0 in reset with CS_n=1, got {uio_oe:#04x}"
    await _run_cycles(dut, 2, ui_in=0, uio_in=SPI_IDLE_UIO)


async def _spi_transfer_bytes(
    dut,
    tx_bytes: Sequence[int],
    sclk_half_cycles: int = 4,
    ui_in: int = 0,
    uio_lo: int = 0,
) -> List[int]:
    lo = uio_lo & 0x0F
    rx_bytes: List[int] = []

    # Assert CS_n = 0
    await _run_cycles(dut, sclk_half_cycles, ui_in=ui_in, uio_in=lo)

    for byte in tx_bytes:
        rx = 0
        for bit_idx in range(7, -1, -1):
            mosi = (byte >> bit_idx) & 1
            await _run_cycles(dut, sclk_half_cycles, ui_in=ui_in, uio_in=lo | (mosi << 5))
            _, uio_o, uio_oe = _read_outputs(dut)
            assert (uio_oe >> 6) & 1 == 1, "Host SPI MISO OE (uio_oe[6]) must be 1 when CS_n == 0"
            rx = (rx << 1) | ((uio_o >> 6) & 1)
            await _run_cycles(dut, sclk_half_cycles, ui_in=ui_in, uio_in=lo | (mosi << 5) | (1 << 7))
        rx_bytes.append(rx)

    await _run_cycles(dut, sclk_half_cycles, ui_in=ui_in, uio_in=lo)
    await _run_cycles(dut, sclk_half_cycles, ui_in=ui_in, uio_in=lo | SPI_IDLE_UIO)
    return rx_bytes


async def _spi_write_sram(dut, addr: int, words: Sequence[int], sclk_half_cycles: int = 4) -> None:
    tx = [CMD_WRITE_SRAM, addr & 0xFF]
    for w in words:
        tx.append((w >> 8) & 0xFF)
        tx.append(w & 0xFF)
    await _spi_transfer_bytes(dut, tx, sclk_half_cycles=sclk_half_cycles)


async def _spi_read_sram(dut, addr: int, count: int = 1, sclk_half_cycles: int = 4) -> List[int]:
    tx = [CMD_READ_SRAM, addr & 0xFF, 0x00] + [0x00] * (2 * count)
    rx = await _spi_transfer_bytes(dut, tx, sclk_half_cycles=sclk_half_cycles)
    return [(rx[3 + 2 * i] << 8) | rx[4 + 2 * i] for i in range(count)]


async def _spi_load_and_run(dut, ctx_id: int, sclk_half_cycles: int = 4) -> None:
    await _spi_transfer_bytes(dut, [CMD_LOAD_AND_RUN, ctx_id & 0x3], sclk_half_cycles=sclk_half_cycles)


async def _spi_push_tx(
    dut,
    words: Sequence[int],
    sclk_half_cycles: int = 4,
    ui_in: int = 0,
    uio_lo: int = 0,
) -> None:
    tx = [CMD_PUSH_TX_FIFO]
    for w in words:
        tx.append((w >> 8) & 0xFF)
        tx.append(w & 0xFF)
    await _spi_transfer_bytes(dut, tx, sclk_half_cycles=sclk_half_cycles, ui_in=ui_in, uio_lo=uio_lo)


async def _spi_pop_rx(
    dut,
    count: int = 1,
    sclk_half_cycles: int = 4,
    ui_in: int = 0,
    uio_lo: int = 0,
) -> List[int]:
    tx = [CMD_POP_RX_FIFO, 0x00] + [0x00] * (2 * count)
    rx = await _spi_transfer_bytes(dut, tx, sclk_half_cycles=sclk_half_cycles, ui_in=ui_in, uio_lo=uio_lo)
    return [(rx[2 + 2 * i] << 8) | rx[3 + 2 * i] for i in range(count)]


async def _spi_read_status(
    dut,
    sclk_half_cycles: int = 4,
    ui_in: int = 0,
    uio_lo: int = 0,
) -> int:
    rx = await _spi_transfer_bytes(
        dut, [CMD_READ_STATUS, 0x00], sclk_half_cycles=sclk_half_cycles, ui_in=ui_in, uio_lo=uio_lo
    )
    return rx[1]


async def _spi_write_ctrl(
    dut,
    ctrl: int,
    sclk_half_cycles: int = 4,
    ui_in: int = 0,
    uio_lo: int = 0,
) -> None:
    await _spi_transfer_bytes(
        dut, [CMD_WRITE_CTRL, ctrl & 0xFF], sclk_half_cycles=sclk_half_cycles, ui_in=ui_in, uio_lo=uio_lo
    )


async def _wait_dma_and_run(dut, max_polls: int = 25, ui_in: int = 0) -> int:
    st = 0
    for _ in range(max_polls):
        st = await _spi_read_status(dut, sclk_half_cycles=4, ui_in=ui_in)
        if ((st >> 6) & 1) == 0 and (st & 1) == 1:
            return st
        await _run_cycles(dut, 10, ui_in=ui_in)
    raise AssertionError(f"Timed out waiting for DMA + running=1; last status={st:#04x}")


def _build_loopback_ctx() -> List[int]:
    w = list(DEFAULT_NOP_CTX)
    w[0] = 0xAAAA  # L0[0] = ui_in_sync[0]
    w[24] = 0
    w[12] = 0xAAAA  # L1[0] = MBUS[0] (ff=0) -> tx_shift_en & rx_shift_en
    w[39] = 0
    w[51] = 0x0000
    w[52] = (12 << 12) | (14 << 8)  # uo_out0 = tx_bit_out
    w[55] = (12 << 12) | (14 << 8) | (0 << 4) | 0  # rx_sample_bit = OBUS[14] (tx_bit_out)
    w[61] = (6 << 13) | (1 << 11) | (1 << 10) | (1 << 9) | (1 << 8) | (7 << 4) | 7
    w[63] = (3 << 12) | (1 << 10) | 15  # debug_mux=3, sync_bypass[0]=1
    return w


def _build_pret_watchdog_ctx(
    pret0_period: int = 9,
    pret1_period: int = 19,
    p1_wd_action: int = 1,
) -> List[int]:
    w = list(DEFAULT_NOP_CTX)
    w[0] = 0xAAAA
    w[24] = 0
    w[12] = 0xAAAA
    w[39] = 0
    w[51] = 0x0000
    w[52] = 0xCC00
    w[53] = (13 << 12) | (12 << 8) | (13 << 4) | 12  # uio_out[3:0] = 4'b1010
    w[54] = (13 << 12) | (13 << 8) | (13 << 4) | 13  # uio_oe[3:0] = 4'b1111
    w[55] = 0xCCCC
    w[56] = (12 << 12) | (12 << 8) | (0 << 4) | 12   # pret1_sync = ui_in_sync[0]
    w[58] = pret0_period & 0xFFFF
    w[59] = ((p1_wd_action & 3) << 14) | (3 << 12) | (1 << 4)
    w[60] = pret1_period & 0xFFFF
    w[63] = (1 << 12) | (1 << 10) | 15  # debug_mux=1 ({p1_hit, p0_hit, p0_half, running})
    return w


async def _start_clock(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())


# ---------------------------------------------------------------------------
# 1. Host SPI Loader: 256w SRAM, 8x16 TX/RX FIFOs, Status & Soft-Reset
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_spi_host_loader_sram_256w_fifos_status_soft_reset(dut):
    """Verify full 256-word SRAM write/readback, 8x16 FIFOs, status byte, and soft-reset."""
    await _start_clock(dut)
    await _reset_dut(dut, cycles=10)

    # Confirm post-reset status: rx_empty=1 (bit 5), all other bits 0
    st = await _spi_read_status(dut)
    assert st == 0b0010_0000, f"Unexpected post-reset status: {st:#010b}"

    # Write & read back all 256 SRAM words across all 4 context regions
    expected = [((i * 0x0101) ^ 0xA55A ^ ((i >> 4) << 12)) & 0xFFFF for i in range(256)]
    for ctx in range(4):
        await _spi_write_sram(dut, ctx * 64, expected[ctx * 64 : (ctx + 1) * 64])

    got_all = await _spi_read_sram(dut, 0x00, count=256)
    assert got_all == expected, "Full 256-word SRAM burst readback mismatch!"

    for addr in (0x00, 0x3F, 0x40, 0x7F, 0x80, 0xBF, 0xC0, 0xFF):
        assert await _spi_read_sram(dut, addr, count=1) == [expected[addr]]

    # Fill 8-deep TX FIFO and confirm tx_full == 1 (STATUS[4])
    await _spi_push_tx(dut, [0x1000 + i for i in range(8)])
    st = await _spi_read_status(dut)
    assert (st >> 4) & 1 == 1, f"Expected tx_full=1, got status={st:#010b}"

    # Extra push while full must be dropped
    await _spi_push_tx(dut, [0xDEAD])

    # Load loopback context, flush FIFOs, push 2 bytes, shift 16 bits, pop 1 word at a time
    lb = _build_loopback_ctx()
    await _spi_write_sram(dut, 0x00, lb)
    await _spi_write_ctrl(dut, 0x04)  # fifo_clr
    await _spi_push_tx(dut, [0x00A5, 0x003C])
    await _spi_load_and_run(dut, 0)
    await _wait_dma_and_run(dut)

    for _ in range(16):
        await _drive_and_step(dut, ui_in=0x01, uio_in=SPI_IDLE_UIO)
        await _drive_and_step(dut, ui_in=0x00, uio_in=SPI_IDLE_UIO)

    uo, _, _ = _read_outputs(dut)
    assert (uo >> 2) & 1 == 1, "Expected host_irq (uo_out[2]) high when RX FIFO non-empty"
    st = await _spi_read_status(dut)
    assert (st >> 5) & 1 == 0, "Expected rx_empty=0"

    assert await _spi_pop_rx(dut, 1) == [0x00A5]
    assert await _spi_pop_rx(dut, 1) == [0x003C]
    uo, _, _ = _read_outputs(dut)
    assert (uo >> 2) & 1 == 0, "Expected host_irq low after popping RX FIFO"

    # Soft reset (0x07 CTRL=0x02): halts core while preserving SRAM contents!
    await _spi_write_ctrl(dut, 0x02)
    st = await _spi_read_status(dut)
    assert (st & 1) == 0, "Expected running==0 after soft_rst"
    assert await _spi_read_sram(dut, 0x00, count=64) == lb
    assert await _spi_read_sram(dut, 0x40, count=64) == expected[64:128]


# ---------------------------------------------------------------------------
# 2. Ping-Pong Phase-Morphing: 66-Cycle DMA, Deferral & 1-Cycle Zero-Glitch
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_ping_pong_phase_morphing_1cycle_zero_glitch(dut):
    """Verify background DMA prefetch, dma_busy morph deferral, and 1-cycle glitch-free switch."""
    await _start_clock(dut)
    await _reset_dut(dut, cycles=10)

    spi_bundle = json.loads((EXAMPLES_DIR / "morph_demo" / "morph_demo_spi_cmds.json").read_text(encoding="utf-8"))
    for tx in spi_bundle["spi_transactions"]:
        await _spi_transfer_bytes(dut, tx["mosi_bytes"])

    expected_sram = _load_hex_words(EXAMPLES_DIR / "morph_demo" / "morph_demo_sram.hex")
    assert await _spi_read_sram(dut, 0x00, count=128) == expected_sram[0:128]

    await _spi_push_tx(dut, [0x00A6])
    await _spi_load_and_run(dut, 0)

    saw_dma_busy = False
    saw_morph = False
    saw_running = False
    ctx0_bank = None
    prev_bank = 0
    prev_ctx = 0
    preserved_l1_before = None
    preserved_l1_post = None

    for cyc in range(260):
        # Observe prior cycle outputs to decide when to drive early morph_req while dma_busy==1
        uo_cur, _, _ = _read_outputs(dut)
        dbg_cur = (uo_cur >> 4) & 0xF
        cur_ctx = (dbg_cur >> 1) & 3
        cur_dma = dbg_cur & 1
        early_req = 1 if (saw_running and cur_ctx == 0 and cur_dma == 1 and cyc < 200) else 0

        uo, uio_o, uio_oe = await _drive_and_step(dut, ui_in=early_req, uio_in=SPI_IDLE_UIO)
        dbg = (uo >> 4) & 0xF
        bank_sel = (dbg >> 3) & 1
        active_ctx = (dbg >> 1) & 3
        dma_busy = dbg & 1

        if (uio_oe & 0x3) == 0x3:
            saw_running = True
            if ctx0_bank is None and active_ctx == 0:
                ctx0_bank = bank_sel
        elif saw_running:
            raise AssertionError(f"Glitch on uio_oe[1:0] at cyc={cyc}: {uio_oe:#04x}")

        if early_req and dma_busy:
            saw_dma_busy = True
            assert active_ctx == 0 and bank_sel == ctx0_bank, (
                f"Illegal morph while dma_busy==1 at cyc={cyc}: ctx={active_ctx}, bank={bank_sel}"
            )
            assert (uio_o & 0x2) == 0, "Phase 1 marker driven before DMA finished!"

        if not saw_morph and prev_ctx == 0 and active_ctx == 1 and saw_running:
            saw_morph = True
            assert bank_sel == (1 - prev_bank), f"bank_sel did not flip atomically: {prev_bank}->{bank_sel}"
            assert dma_busy == 0, "Morphed while dma_busy==1!"
            assert (uio_oe & 0x3) == 0x3, "Glitch on uio_oe during 1-cycle morph!"
            assert (uio_o & 0x2) == 0x2, "Phase 1 marker must assert on exact morph cycle!"
            assert (uio_o & 0x1) == 1, "Phase 1 payload 0xA6 MSB (1) expected immediately on morph cycle!"
            preserved_l1_post = uo & 0x1
            assert preserved_l1_post in (0, 1) and preserved_l1_before is not None
        elif saw_morph and active_ctx == 1:
            assert (uo & 0x1) == preserved_l1_post, "Preserved l1_q[0] did not hold in Phase 1!"
            assert (uio_o & 0x2) == 0x2
        elif not saw_morph and saw_running and active_ctx == 0:
            preserved_l1_before = uo & 0x1

        prev_bank = bank_sel
        prev_ctx = active_ctx

    assert saw_dma_busy, "Did not observe auto_prefetch dma_busy deferral"
    assert saw_morph, "Did not observe 1-cycle atomic ctx 0->1 morph"


# ---------------------------------------------------------------------------
# 3. PRET Timers Cycle-Exact Period & 1-Cycle Watchdog Clamp
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_pret_timers_cycle_exact_and_watchdog_1cycle_clamp(dut):
    """Verify exact PRET0 hit spacing and 1-cycle PRET1 watchdog tri-state clamp."""
    await _start_clock(dut)
    await _reset_dut(dut, cycles=10)

    ctx = _build_pret_watchdog_ctx(pret0_period=9, pret1_period=19, p1_wd_action=1)
    await _spi_write_sram(dut, 0x00, ctx)
    await _spi_write_ctrl(dut, 0x20)  # prefetch ctx0
    await _run_cycles(dut, 70)
    await _spi_write_ctrl(dut, 0x10)  # force_morph -> ctx0 active
    await _spi_write_ctrl(dut, 0x01, ui_in=1)  # run_en=1 with kick held high

    hit_cycles: List[int] = []
    half_hi = 0
    for c in range(45):
        kick = 1 if (c % 10 == 0) else 0
        uo, _, uio_oe = await _drive_and_step(dut, ui_in=kick, uio_in=SPI_IDLE_UIO)
        dbg = (uo >> 4) & 0xF
        assert (uo >> 3) & 1 == 0, "Watchdog faulted despite periodic kicks!"
        assert (uio_oe & 0xF) == 0xF, "uio_oe[3:0] dropped before watchdog fault!"
        if (dbg >> 2) & 1:
            hit_cycles.append(c)
        if (dbg >> 1) & 1:
            half_hi += 1

    assert len(hit_cycles) >= 3
    spacings = [hit_cycles[i + 1] - hit_cycles[i] for i in range(len(hit_cycles) - 1)]
    assert all(s == 10 for s in spacings), f"Expected exact 10-cycle PRET0 period, got {spacings}"
    assert 18 <= half_hi <= 26

    # Stop kicking and verify uio_oe[3:0] == 0 and uo_out[3] == 1 within 1 cycle of pret1_hit!
    prev_p1_hit = 0
    clamped = False
    for _ in range(40):
        uo, _, uio_oe = await _drive_and_step(dut, ui_in=0, uio_in=SPI_IDLE_UIO)
        p1_hit = (uo >> 7) & 1
        wd_fault = (uo >> 3) & 1
        if prev_p1_hit == 1:
            assert wd_fault == 1, "watchdog_fault (uo_out[3]) did not assert within 1 cycle!"
            assert (uio_oe & 0xF) == 0x0, f"uio_oe[3:0] not clamped within 1 cycle: {uio_oe:#04x}"
            clamped = True
            break
        prev_p1_hit = p1_hit
    assert clamped, "PRET1 watchdog never triggered!"

    assert (await _spi_read_status(dut) >> 7) & 1 == 1
    await _spi_write_ctrl(dut, 0x09)  # wd_clr=1, run_en=1
    uo, _, uio_oe = _read_outputs(dut)
    assert (uo >> 3) & 1 == 0
    assert (uio_oe & 0xF) == 0xF


# ---------------------------------------------------------------------------
# 4. Compiled UART TX/RX (Multi-Baud, 8N1 / 8E1 / 8O1 & Error Rejection)
# ---------------------------------------------------------------------------

async def _capture_uart_tx(dut, bit_cycles: int, parity_en: int, parity_odd: int) -> Tuple[int, int, int]:
    ui = (parity_odd << 2) | (parity_en << 1)
    for _ in range(bit_cycles * 6):
        uo, _, _ = await _drive_and_step(dut, ui_in=ui, uio_in=SPI_IDLE_UIO)
        if (uo & 1) == 0:
            break
    else:
        raise AssertionError("Timed out waiting for UART TX START bit")

    await _run_cycles(dut, (bit_cycles // 2) - 1, ui_in=ui)
    uo, _, _ = _read_outputs(dut)
    assert (uo & 1) == 0, "UART TX START bit did not stay low at mid-bit"

    val = 0
    for i in range(8):
        uo, _, _ = await _run_cycles(dut, bit_cycles, ui_in=ui)
        val |= (uo & 1) << i

    par_bit = -1
    if parity_en:
        uo, _, _ = await _run_cycles(dut, bit_cycles, ui_in=ui)
        par_bit = uo & 1

    uo, _, _ = await _run_cycles(dut, bit_cycles, ui_in=ui)
    return val, par_bit, (uo & 1)


async def _drive_uart_rx(
    dut,
    byte_val: int,
    bit_cycles: int,
    parity_en: int,
    parity_odd: int,
    flip_parity: bool = False,
    bad_stop: bool = False,
) -> bool:
    mode_bits = (parity_odd << 2) | (parity_en << 1)
    saw_err = False
    await _run_cycles(dut, bit_cycles, ui_in=mode_bits | 1)
    await _run_cycles(dut, bit_cycles, ui_in=mode_bits | 0)
    ones = 0
    for i in range(8):
        b = (byte_val >> i) & 1
        ones ^= b
        await _run_cycles(dut, bit_cycles, ui_in=mode_bits | b)
    if parity_en:
        pb = ones ^ parity_odd ^ (1 if flip_parity else 0)
        await _run_cycles(dut, bit_cycles, ui_in=mode_bits | pb)
    stop_val = 0 if bad_stop else 1
    for _ in range(bit_cycles):
        uo, _, _ = await _drive_and_step(dut, ui_in=mode_bits | stop_val, uio_in=SPI_IDLE_UIO)
        if (uo >> 1) & 1:
            saw_err = True
    for _ in range(bit_cycles * 2):
        uo, _, _ = await _drive_and_step(dut, ui_in=mode_bits | 1, uio_in=SPI_IDLE_UIO)
        if (uo >> 1) & 1:
            saw_err = True
    return saw_err


@cocotb.test()
async def test_compiled_uart_tx_rx_multibaud_and_parity(dut):
    """Verify compiled examples/uart/ TX and RX across two baud rates and 8N1/8E1/8O1."""
    await _start_clock(dut)
    await _reset_dut(dut, cycles=10)

    sram = _load_hex_words(EXAMPLES_DIR / "uart" / "uart_sram.hex")

    # TX: baud=8 & 16 cycles/bit, 8N1 / 8E1 / 8O1
    for pret0_period in (7, 15):
        bit_cycles = pret0_period + 1
        for parity_en, parity_odd in ((0, 0), (1, 0), (1, 1)):
            await _spi_write_ctrl(dut, 0x02)  # soft_rst
            ctx_tx = list(sram[0:64])
            ctx_tx[58] = pret0_period
            mode_ui = (parity_odd << 2) | (parity_en << 1)
            await _spi_write_sram(dut, 0x00, ctx_tx)
            await _spi_write_ctrl(dut, 0x20)
            await _run_cycles(dut, 70)
            await _spi_write_ctrl(dut, 0x10)
            await _spi_push_tx(dut, [0x53, 0xA6], ui_in=mode_ui)
            await _spi_write_ctrl(dut, 0x01, ui_in=mode_ui)
            for exp in (0x53, 0xA6):
                got, par_bit, stop_bit = await _capture_uart_tx(dut, bit_cycles, parity_en, parity_odd)
                assert got == exp, f"UART TX ({pret0_period},{parity_en},{parity_odd}): exp={exp:#04x}, got={got:#04x}"
                assert stop_bit == 1
                if parity_en:
                    assert par_bit == ((bin(exp).count("1") ^ parity_odd) & 1)
            assert (await _spi_read_status(dut) >> 5) & 1 == 1, "UART TX polluted RX FIFO!"

    # RX: baud=8 (half=4) & 16 (half=8), 8N1 / 8E1 / 8O1 + error rejection
    for pret0_period, pret1_period in ((7, 3), (15, 7)):
        bit_cycles = pret0_period + 1
        for parity_en, parity_odd in ((0, 0), (1, 0), (1, 1)):
            await _spi_write_ctrl(dut, 0x02)  # soft_rst
            ctx_rx = list(sram[64:128])
            ctx_rx[58] = pret0_period
            ctx_rx[60] = pret1_period
            mode_ui = (parity_odd << 2) | (parity_en << 1) | 1
            await _spi_write_sram(dut, 0x40, ctx_rx)
            await _spi_load_and_run(dut, 1)
            await _wait_dma_and_run(dut, ui_in=mode_ui)

            saw_err_ok = await _drive_uart_rx(dut, 0xA5, bit_cycles, parity_en, parity_odd)
            uo, _, _ = _read_outputs(dut)
            assert not saw_err_ok and (uo >> 1) & 1 == 0
            assert (uo >> 2) & 1 == 1
            assert await _spi_pop_rx(dut, 1, ui_in=mode_ui) == [0x00A5]

            saw_err_bad = await _drive_uart_rx(
                dut, 0x3C, bit_cycles, parity_en, parity_odd,
                flip_parity=bool(parity_en), bad_stop=not bool(parity_en),
            )
            uo, _, _ = _read_outputs(dut)
            assert saw_err_bad, "Expected rx_err on corrupt UART frame"
            assert (uo >> 2) & 1 == 0, "Corrupt UART frame must NOT push to RX FIFO"


# ---------------------------------------------------------------------------
# 5. Compiled SPI Master & Slave (All 4 CPOL/CPHA Modes 0..3 + Tri-State)
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_compiled_spi_master_and_slave_all_modes(dut):
    """Verify compiled examples/spi/ Master and Slave across all 4 CPOL/CPHA modes."""
    await _start_clock(dut)
    await _reset_dut(dut, cycles=10)

    sram = _load_hex_words(EXAMPLES_DIR / "spi" / "spi_sram.hex")
    m_ctx = list(sram[0:64])
    m_ctx[58] = 15  # 16 cycles/half-SCK so SPI 0x04 tail completes before 1st SCK edge
    await _spi_write_sram(dut, 0x00, m_ctx)
    await _spi_write_sram(dut, 0x40, sram[64:128])

    # Master across Modes 0..3
    for cpol, cpha in ((0, 0), (0, 1), (1, 0), (1, 1)):
        mode_ui = (cpha << 1) | cpol
        await _spi_write_ctrl(dut, 0x02)  # soft_rst
        await _spi_load_and_run(dut, 0)
        await _wait_dma_and_run(dut, ui_in=mode_ui)

        _, uio_o, uio_oe = _read_outputs(dut)
        assert (uio_oe & 0xF) == 0b1011
        assert (uio_o & 1) == 1
        assert ((uio_o >> 3) & 1) == cpol

        master_tx, slave_tx = 0xB3, 0x6D
        await _spi_push_tx(dut, [master_tx], sclk_half_cycles=2, ui_in=mode_ui, uio_lo=(((slave_tx >> 7) & 1) << 2))

        prev_sck = cpol
        rx_from_master = 0
        rx_bits = 0
        tx_idx = 7
        lead_seen = False
        for _ in range(400):
            miso_bit = (slave_tx >> tx_idx) & 1 if tx_idx >= 0 else 0
            _, uio_o, _ = await _drive_and_step(dut, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | (miso_bit << 2))
            cs_n, mosi, sck = uio_o & 1, (uio_o >> 1) & 1, (uio_o >> 3) & 1
            if cs_n == 0 and sck != prev_sck:
                is_lead = prev_sck == cpol
                if ((not is_lead) if cpha else is_lead) and rx_bits < 8:
                    rx_from_master = (rx_from_master << 1) | mosi
                    rx_bits += 1
                if is_lead if cpha else (not is_lead):
                    if cpha and not lead_seen:
                        lead_seen = True
                    elif tx_idx > 0:
                        tx_idx -= 1
            prev_sck = sck
            if rx_bits == 8 and cs_n == 1:
                break

        assert rx_bits == 8 and rx_from_master == master_tx
        assert await _spi_pop_rx(dut, 1, ui_in=mode_ui) == [slave_tx]

    # Slave across Modes 0..3 + MISO tri-state when CS_n == 1
    for cpol, cpha in ((0, 0), (0, 1), (1, 0), (1, 1)):
        mode_ui = (cpha << 1) | cpol
        idle_lo = (cpol << 3) | 0x01
        await _spi_write_ctrl(dut, 0x02)  # soft_rst
        await _spi_load_and_run(dut, 1)
        await _wait_dma_and_run(dut, ui_in=mode_ui)

        await _run_cycles(dut, 2, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | idle_lo)
        _, _, uio_oe = _read_outputs(dut)
        assert (uio_oe & 0xF) == 0b0000, "SPI Slave MISO must be tri-stated when CS_n == 1"

        slave_tx, master_tx = 0xD5, 0x4E
        await _spi_push_tx(dut, [slave_tx], ui_in=mode_ui, uio_lo=idle_lo)
        await _run_cycles(dut, 4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | (cpol << 3))
        _, _, uio_oe = _read_outputs(dut)
        assert (uio_oe & 0xF) == 0b0100, "SPI Slave MISO OE must be 1 when CS_n == 0"

        got_miso = 0
        for b in range(7, -1, -1):
            mosi = (master_tx >> b) & 1
            if cpha == 0:
                await _run_cycles(dut, 4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | (cpol << 3) | (mosi << 1))
                _, uio_o, _ = _read_outputs(dut)
                got_miso = (got_miso << 1) | ((uio_o >> 2) & 1)
                await _run_cycles(dut, 4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | ((1 - cpol) << 3) | (mosi << 1))
            else:
                await _run_cycles(dut, 4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | ((1 - cpol) << 3) | (mosi << 1))
                _, uio_o, _ = _read_outputs(dut)
                got_miso = (got_miso << 1) | ((uio_o >> 2) & 1)
                await _run_cycles(dut, 4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | (cpol << 3) | (mosi << 1))

        await _run_cycles(dut, 4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | idle_lo)
        assert got_miso == slave_tx
        assert await _spi_pop_rx(dut, 1, ui_in=mode_ui, uio_lo=idle_lo) == [master_tx]


# ---------------------------------------------------------------------------
# 6. Compiled I2C Master: Open-Drain, ACK/NACK, Burst & Clock Stretching
# ---------------------------------------------------------------------------

@cocotb.test()
async def test_compiled_i2c_open_drain_ack_nack_and_clock_stretching(dut):
    """Verify compiled examples/i2c/ open-drain invariant, START/STOP, ACK/NACK, and clock stretching."""
    await _start_clock(dut)
    await _reset_dut(dut, cycles=10)

    sram = _load_hex_words(EXAMPLES_DIR / "i2c" / "i2c_sram.hex")
    i2c_ctx = list(sram[0:64])
    i2c_ctx[58] = 15  # 16 cycles/half-SCL so START is observed cleanly after 0x07 tail
    await _spi_write_sram(dut, 0x00, i2c_ctx)
    await _spi_write_ctrl(dut, 0x20)
    await _run_cycles(dut, 70)
    await _spi_write_ctrl(dut, 0x10)

    tx_bytes = [0xA4, 0x39]
    ack_nack_bits = [0, 1]
    await _spi_push_tx(dut, [(b << 1) | 1 for b in tx_bytes], uio_lo=0x03)
    await _spi_write_ctrl(dut, 0x01, uio_lo=0x03)

    prev_scl, prev_sda = 1, 1
    bus_scl, bus_sda = 1, 1
    saw_start = saw_stop = False
    stretch_hold_low = did_stretch = False
    stretched_cycles = 0
    bit_idx = byte_idx = cur_rx = 0
    rx_bytes: List[int] = []
    slave_pull_sda = 0

    for _ in range(1200):
        _, uio_o, uio_oe = _read_outputs(dut)
        assert (uio_o & 0x3) == 0, f"Open-drain violation: uio_out[1:0]={uio_o & 3:#04b} != 0"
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
        await _drive_and_step(dut, ui_in=0, uio_in=SPI_IDLE_UIO | (bus_sda << 1) | bus_scl)

        if prev_scl == 1 and bus_scl == 1:
            if prev_sda == 1 and bus_sda == 0:
                saw_start = True
            elif prev_sda == 0 and bus_sda == 1:
                saw_stop = True

        if prev_scl == 0 and bus_scl == 1 and saw_start:
            if bit_idx < 8:
                cur_rx = (cur_rx << 1) | bus_sda
            bit_idx += 1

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

        prev_scl, prev_sda = bus_scl, bus_sda
        if saw_stop:
            break

    assert saw_start, "Missing I2C START condition!"
    assert saw_stop, "Missing I2C STOP condition!"
    assert did_stretch and stretched_cycles == 20, "Slave clock stretching did not execute!"
    assert rx_bytes == tx_bytes, f"I2C wire bytes mismatch: exp={tx_bytes}, got={rx_bytes}"

    popped = await _spi_pop_rx(dut, 2, uio_lo=0x03)
    assert popped == [(tx_bytes[0] << 1) | 0, (tx_bytes[1] << 1) | 1]
