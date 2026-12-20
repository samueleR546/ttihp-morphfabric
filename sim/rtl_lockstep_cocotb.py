# SPDX-FileCopyrightText: (c) 2026 Samuele Ravetta
# SPDX-License-Identifier: Apache-2.0
"""Bit-by-bit, cycle-by-cycle lockstep verification: RTL vs. MorphFabricGoldenModel.

Lives in `sim/` (never in `test/`, keeping `test/LOCKED_TESTS.sha256` untouched).
Drives identical pin waveforms into both the Verilog DUT (`tt_um_morphfabric`)
and `MorphFabricGoldenModel` across all 4 compiled `examples/` protocol suites:
  1. `uart`       (UART TX + RX loopback/framing)
  2. `spi`        (SPI Master + Slave)
  3. `i2c`        (I2C Master open-drain + ACK/NACK + clock stretching)
  4. `morph_demo` (66-cycle DMA prefetch + deferral + 1-cycle atomic morph)

Asserts exact equality on `(uo_out, uio_out, uio_oe)` on EVERY clock edge.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import List, Sequence, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

from sim.golden_model import MorphFabricGoldenModel

REPO_ROOT = Path(__file__).resolve().parent.parent
EXAMPLES_DIR = REPO_ROOT / "examples"
SPI_IDLE_UIO = MorphFabricGoldenModel.SPI_IDLE_UIO


def _load_hex_words(path: Path) -> List[int]:
    return [int(ln.strip(), 16) for ln in path.read_text(encoding="utf-8").splitlines() if ln.strip()]


class LockstepHarness:
    """Simultaneously steps the cocotb DUT and Python Golden Model."""

    def __init__(self, dut, label: str) -> None:
        self.dut = dut
        self.label = label
        self.gm = MorphFabricGoldenModel()
        self.cycles = 0

    async def step(
        self,
        ui_in: int = 0,
        uio_in: int = SPI_IDLE_UIO,
        rst_n: int = 1,
        ena: int = 1,
        check_outputs: bool = True,
    ) -> Tuple[int, int, int]:
        ui_in &= 0xFF
        uio_in &= 0xFF
        self.dut.ena.value = ena
        self.dut.rst_n.value = rst_n
        self.dut.ui_in.value = ui_in
        self.dut.uio_in.value = uio_in
        await RisingEdge(self.dut.clk)
        await Timer(2, unit="ns")
        gm_uo, gm_uio_o, gm_uio_oe = self.gm.step(ui_in=ui_in, uio_in=uio_in, rst_n=rst_n, ena=ena)
        self.cycles += 1
        if check_outputs:
            rtl_uo = int(self.dut.uo_out.value)
            rtl_uio_o = int(self.dut.uio_out.value)
            rtl_uio_oe = int(self.dut.uio_oe.value)
            assert (rtl_uo, rtl_uio_o, rtl_uio_oe) == (gm_uo, gm_uio_o, gm_uio_oe), (
                f"[{self.label}] Cycle {self.cycles} mismatch! "
                f"RTL=({rtl_uo:#04x}, {rtl_uio_o:#04x}, {rtl_uio_oe:#04x}) "
                f"GM=({gm_uo:#04x}, {gm_uio_o:#04x}, {gm_uio_oe:#04x}) "
                f"inputs=(ui={ui_in:#04x}, uio={uio_in:#04x}, rst_n={rst_n})"
            )
        return gm_uo, gm_uio_o, gm_uio_oe

    async def reset(self, cycles: int = 10) -> None:
        for _ in range(cycles):
            await self.step(ui_in=0, uio_in=SPI_IDLE_UIO, rst_n=0, ena=1)
        for _ in range(2):
            await self.step(ui_in=0, uio_in=SPI_IDLE_UIO, rst_n=1, ena=1)

    async def run_cycles(
        self,
        cycles: int,
        ui_in: int = 0,
        uio_in: int = SPI_IDLE_UIO,
    ) -> Tuple[int, int, int]:
        out = self.gm.eval_outputs(ui_in=ui_in, uio_in=uio_in)
        for _ in range(cycles):
            out = await self.step(ui_in=ui_in, uio_in=uio_in)
        return out

    async def spi_transfer(
        self,
        tx_bytes: Sequence[int],
        sclk_half_cycles: int = 4,
        ui_in: int = 0,
        uio_lo: int = 0,
    ) -> List[int]:
        lo = uio_lo & 0x0F
        rx_bytes: List[int] = []
        await self.run_cycles(sclk_half_cycles, ui_in=ui_in, uio_in=lo)
        for byte in tx_bytes:
            rx = 0
            for bit_idx in range(7, -1, -1):
                mosi = (byte >> bit_idx) & 1
                await self.run_cycles(sclk_half_cycles, ui_in=ui_in, uio_in=lo | (mosi << 5))
                _, gm_uio_o, _ = self.gm.eval_outputs(ui_in=ui_in, uio_in=lo | (mosi << 5))
                rtl_uio_o = int(self.dut.uio_out.value)
                assert rtl_uio_o == gm_uio_o
                rx = (rx << 1) | ((rtl_uio_o >> 6) & 1)
                await self.run_cycles(
                    sclk_half_cycles, ui_in=ui_in, uio_in=lo | (mosi << 5) | (1 << 7)
                )
            rx_bytes.append(rx)
        await self.run_cycles(sclk_half_cycles, ui_in=ui_in, uio_in=lo)
        await self.run_cycles(sclk_half_cycles, ui_in=ui_in, uio_in=lo | SPI_IDLE_UIO)
        return rx_bytes

    async def spi_write_sram(self, addr: int, words: Sequence[int]) -> None:
        tx = [0x01, addr & 0xFF]
        for w in words:
            tx.extend([(w >> 8) & 0xFF, w & 0xFF])
        await self.spi_transfer(tx)

    async def spi_read_sram(self, addr: int, count: int) -> List[int]:
        rx = await self.spi_transfer([0x02, addr & 0xFF, 0x00] + [0x00] * (2 * count))
        return [(rx[3 + 2 * i] << 8) | rx[4 + 2 * i] for i in range(count)]


async def _start_clk(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())


@cocotb.test()
async def test_lockstep_uart(dut):
    """Exact cycle-by-cycle lockstep on compiled examples/uart/ (TX 8E1 + RX 8O1)."""
    await _start_clk(dut)
    h = LockstepHarness(dut, "uart")
    await h.reset()

    sram = _load_hex_words(EXAMPLES_DIR / "uart" / "uart_sram.hex")
    ctx_tx = list(sram[0:64])
    ctx_tx[58] = 7
    ctx_rx = list(sram[64:128])
    ctx_rx[58] = 7
    ctx_rx[60] = 3

    await h.spi_write_sram(0x00, ctx_tx)
    await h.spi_write_sram(0x40, ctx_rx)
    assert await h.spi_read_sram(0x00, 64) == ctx_tx

    # TX 8E1 (parity_en=1, parity_odd=0 -> ui=0x02)
    await h.spi_transfer([0x07, 0x20], ui_in=0x02)
    await h.run_cycles(70, ui_in=0x02)
    await h.spi_transfer([0x07, 0x10], ui_in=0x02)
    await h.spi_transfer([0x04, 0x00, 0x53], ui_in=0x02)
    await h.spi_transfer([0x07, 0x01], ui_in=0x02)
    await h.run_cycles(120, ui_in=0x02)

    # RX 8O1 (parity_en=1, parity_odd=1, rx_idle=1 -> ui=0x07)
    await h.spi_transfer([0x07, 0x02], ui_in=0x07)
    await h.spi_transfer([0x03, 0x01], ui_in=0x07)
    await h.run_cycles(80, ui_in=0x07)
    # Drive frame 0xA5 with odd parity
    mode = 0x06
    for _ in range(8):
        await h.step(ui_in=mode | 1)
    await h.run_cycles(8, ui_in=mode | 0)  # START
    ones = 0
    for i in range(8):
        b = (0xA5 >> i) & 1
        ones ^= b
        await h.run_cycles(8, ui_in=mode | b)
    await h.run_cycles(8, ui_in=mode | (ones ^ 1))  # ODD parity
    await h.run_cycles(24, ui_in=mode | 1)  # STOP + idle
    rx_pop = await h.spi_transfer([0x05, 0x00, 0x00, 0x00], ui_in=mode | 1)
    assert ((rx_pop[2] << 8) | rx_pop[3]) == 0x00A5
    dut._log.info("PASS lockstep_uart: %d cycles, 0 mismatches", h.cycles)


@cocotb.test()
async def test_lockstep_spi(dut):
    """Exact cycle-by-cycle lockstep on compiled examples/spi/ (Master Mode 0 + Slave Mode 3)."""
    await _start_clk(dut)
    h = LockstepHarness(dut, "spi")
    await h.reset()

    sram = _load_hex_words(EXAMPLES_DIR / "spi" / "spi_sram.hex")
    m_ctx = list(sram[0:64])
    m_ctx[58] = 15
    await h.spi_write_sram(0x00, m_ctx)
    await h.spi_write_sram(0x40, sram[64:128])

    # Master Mode 0
    await h.spi_transfer([0x03, 0x00], ui_in=0x00)
    await h.run_cycles(80, ui_in=0x00)
    await h.spi_transfer([0x04, 0x00, 0xB3], ui_in=0x00, uio_lo=0x00)
    for c in range(320):
        miso = (0x6D >> (7 - ((c // 32) % 8))) & 1
        await h.step(ui_in=0x00, uio_in=SPI_IDLE_UIO | (miso << 2))
    await h.spi_transfer([0x05, 0x00, 0x00, 0x00], ui_in=0x00)

    # Slave Mode 3 (CPOL=1, CPHA=1)
    mode_ui = 0x03
    idle_lo = 0x09  # SCK=1, CS_n=1
    await h.spi_transfer([0x07, 0x02], ui_in=mode_ui, uio_lo=idle_lo)
    await h.spi_transfer([0x03, 0x01], ui_in=mode_ui, uio_lo=idle_lo)
    await h.run_cycles(80, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | idle_lo)
    await h.spi_transfer([0x04, 0x00, 0xD5], ui_in=mode_ui, uio_lo=idle_lo)
    await h.run_cycles(4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | 0x08)
    for b in range(7, -1, -1):
        mosi = (0x4E >> b) & 1
        await h.run_cycles(4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | 0x00 | (mosi << 1))
        await h.run_cycles(4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | 0x08 | (mosi << 1))
    await h.run_cycles(4, ui_in=mode_ui, uio_in=SPI_IDLE_UIO | idle_lo)
    rx_pop = await h.spi_transfer([0x05, 0x00, 0x00, 0x00], ui_in=mode_ui, uio_lo=idle_lo)
    assert ((rx_pop[2] << 8) | rx_pop[3]) == 0x004E
    dut._log.info("PASS lockstep_spi: %d cycles, 0 mismatches", h.cycles)


@cocotb.test()
async def test_lockstep_i2c(dut):
    """Exact cycle-by-cycle lockstep on compiled examples/i2c/ (open-drain + clock stretching)."""
    await _start_clk(dut)
    h = LockstepHarness(dut, "i2c")
    await h.reset()

    sram = _load_hex_words(EXAMPLES_DIR / "i2c" / "i2c_sram.hex")
    i2c_ctx = list(sram[0:64])
    i2c_ctx[58] = 15
    await h.spi_write_sram(0x00, i2c_ctx)
    await h.spi_transfer([0x07, 0x20], uio_lo=0x03)
    await h.run_cycles(70, uio_in=SPI_IDLE_UIO | 0x03)
    await h.spi_transfer([0x07, 0x10], uio_lo=0x03)
    await h.spi_transfer([0x04, 0x01, 0x49], uio_lo=0x03)
    await h.spi_transfer([0x07, 0x01], uio_lo=0x03)

    prev_scl, prev_sda = 1, 1
    saw_start = False
    stretch_hold = False
    did_stretch = False
    stretched = 0
    bit_idx = 0
    slave_pull_sda = 0

    for _ in range(700):
        _, gm_uio_o, gm_uio_oe = h.gm.eval_outputs(ui_in=0, uio_in=SPI_IDLE_UIO | 0x03)
        m_scl_low = (gm_uio_oe >> 0) & 1
        m_sda_low = (gm_uio_oe >> 1) & 1
        slave_pull_scl = 1 if stretch_hold else 0
        if stretch_hold and m_scl_low == 0:
            stretched += 1
            if stretched >= 20:
                stretch_hold = False
                did_stretch = True
                slave_pull_scl = 0
        bus_scl = 0 if (m_scl_low or slave_pull_scl) else 1
        bus_sda = 0 if (m_sda_low or slave_pull_sda) else 1
        await h.step(ui_in=0, uio_in=SPI_IDLE_UIO | (bus_sda << 1) | bus_scl)
        if prev_scl == 1 and bus_scl == 1 and prev_sda == 1 and bus_sda == 0:
            saw_start = True
        if prev_scl == 0 and bus_scl == 1 and saw_start:
            bit_idx += 1
        if prev_scl == 1 and bus_scl == 0 and saw_start:
            if bit_idx == 8:
                slave_pull_sda = 1
            elif bit_idx == 9:
                slave_pull_sda = 0
                bit_idx = 0
            if bit_idx == 3 and not did_stretch:
                stretch_hold = True
        prev_scl, prev_sda = bus_scl, bus_sda

    assert saw_start and did_stretch
    dut._log.info("PASS lockstep_i2c: %d cycles, 0 mismatches", h.cycles)


@cocotb.test()
async def test_lockstep_morph_demo(dut):
    """Exact cycle-by-cycle lockstep on compiled examples/morph_demo/ (DMA + 1-cycle morph)."""
    await _start_clk(dut)
    h = LockstepHarness(dut, "morph_demo")
    await h.reset()

    bundle = json.loads((EXAMPLES_DIR / "morph_demo" / "morph_demo_spi_cmds.json").read_text(encoding="utf-8"))
    for tx in bundle["spi_transactions"]:
        await h.spi_transfer(tx["mosi_bytes"])

    await h.spi_transfer([0x04, 0x00, 0xA6])
    await h.spi_transfer([0x03, 0x00])

    for cyc in range(260):
        gm_uo, _, _ = h.gm.eval_outputs()
        dbg = (gm_uo >> 4) & 0xF
        early_req = 1 if (h.gm.running and ((dbg >> 1) & 3) == 0 and (dbg & 1) == 1 and cyc < 200) else 0
        await h.step(ui_in=early_req, uio_in=SPI_IDLE_UIO)

    assert h.gm.active_ctx == 1
    dut._log.info("PASS lockstep_morph_demo: %d cycles, 0 mismatches", h.cycles)
