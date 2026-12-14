# SPDX-FileCopyrightText: © 2026 Samuele Ravetta
# SPDX-License-Identifier: Apache-2.0
"""Gate 0 SRAM smoke-test cocotb suite for tt_um_morphfabric."""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly


async def _reset_dut(dut, cycles: int = 5) -> None:
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, cycles)
    await ReadOnly()
    assert int(dut.uo_out.value) == 0, f"Expected uo_out==0 in reset, got {int(dut.uo_out.value):#04x}"
    assert int(dut.uio_out.value) == 0, f"Expected uio_out==0 in reset, got {int(dut.uio_out.value):#04x}"
    assert int(dut.uio_oe.value) == 0, f"Expected uio_oe==0 in reset, got {int(dut.uio_oe.value):#04x}"
    await ClockCycles(dut.clk, 1)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


async def _sram_write(dut, addr: int, word16: int) -> None:
    lo = word16 & 0xFF
    hi = (word16 >> 8) & 0xFF

    # cmd = 2'b01: latch 8-bit SRAM address
    dut.ui_in.value = 0x40
    dut.uio_in.value = addr & 0xFF
    await ClockCycles(dut.clk, 1)

    # cmd = 2'b10: latch low data byte
    dut.ui_in.value = 0x80
    dut.uio_in.value = lo
    await ClockCycles(dut.clk, 1)

    # cmd = 2'b11: latch high byte and trigger 16-bit write
    dut.ui_in.value = 0xC0
    dut.uio_in.value = hi
    await ClockCycles(dut.clk, 1)

    # Return to idle and allow registered sram_*_q write to complete inside SRAM
    dut.ui_in.value = 0x00
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 2)


async def _sram_read(dut, addr: int) -> tuple[int, int]:
    # cmd = 2'b01: latch 8-bit SRAM address
    dut.ui_in.value = 0x40
    dut.uio_in.value = addr & 0xFF
    await ClockCycles(dut.clk, 1)

    # cmd = 2'b00, rd_en = 1, byte_sel = 0: request SRAM read and select low byte
    dut.ui_in.value = 0x02
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 1)

    # Return rd_en = 0 while keeping byte_sel = 0; wait for registered SRAM read + capture + output
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 4)
    await ReadOnly()
    lo = int(dut.uo_out.value)
    assert int(dut.uio_out.value) == 0
    assert int(dut.uio_oe.value) == 0

    # Switch byte_sel = 1 (high byte) and wait for byte_sel_q -> uo_out_q pipeline
    await ClockCycles(dut.clk, 1)
    dut.ui_in.value = 0x01
    await ClockCycles(dut.clk, 2)
    await ReadOnly()
    hi = int(dut.uo_out.value)
    assert int(dut.uio_out.value) == 0
    assert int(dut.uio_oe.value) == 0

    await ClockCycles(dut.clk, 1)
    dut.ui_in.value = 0x00
    return lo, hi


@cocotb.test()
async def test_reset_defaults(dut):
    """Verify deterministic zero outputs on uo_out, uio_out, and uio_oe after rst_n pulse."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    await _reset_dut(dut, cycles=5)
    await ClockCycles(dut.clk, 5)
    await ReadOnly()

    assert int(dut.uo_out.value) == 0
    assert int(dut.uio_out.value) == 0
    assert int(dut.uio_oe.value) == 0


@cocotb.test()
async def test_sram_context_read_write(dut):
    """Write and read back 16-bit words across all 4 SRAM context regions and verify reset clear."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    await _reset_dut(dut, cycles=5)

    test_vectors = [
        (0x00, 0xA55A),  # Context 0 start
        (0x3F, 0x1234),  # Context 0 end
        (0x40, 0xBEEF),  # Context 1 start
        (0x80, 0xCAFE),  # Context 2 start
        (0xC0, 0x5A0F),  # Context 3 start
        (0xFF, 0xFACE),  # Context 3 end
    ]

    for addr, word16 in test_vectors:
        await _sram_write(dut, addr, word16)

    for addr, word16 in test_vectors:
        lo, hi = await _sram_read(dut, addr)
        got = (hi << 8) | lo
        assert got == word16, (
            f"SRAM mismatch at addr={addr:#04x}: expected {word16:#06x}, got {got:#06x}"
        )

    # Overwrite with inverted pattern to confirm all 16 bit-mask bits clear/set cleanly
    await _sram_write(dut, 0xFF, 0x1357)
    lo, hi = await _sram_read(dut, 0xFF)
    assert ((hi << 8) | lo) == 0x1357

    # Switch to high byte (0x13 != 0) so uo_out is non-zero before asserting reset
    dut.ui_in.value = 0x01
    await ClockCycles(dut.clk, 2)
    await ReadOnly()
    assert int(dut.uo_out.value) == 0x13

    # Assert rst_n low and verify uo_out clears back to 0 deterministically
    await ClockCycles(dut.clk, 1)
    dut.rst_n.value = 0
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 3)
    await ReadOnly()
    assert int(dut.uo_out.value) == 0
    assert int(dut.uio_out.value) == 0
    assert int(dut.uio_oe.value) == 0

    await ClockCycles(dut.clk, 1)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 3)
    await ReadOnly()
    assert int(dut.uo_out.value) == 0
