"""Comprehensive unit & integration test suite for MorphFabric Gate 0 compiler."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List

import pytest

COMPILER_DIR = Path(__file__).resolve().parents[1]
EXAMPLES_DIR = COMPILER_DIR / "examples"
MORPH_PACK_PY = COMPILER_DIR / "morph_pack.py"

sys.path.insert(0, str(COMPILER_DIR))
import morph_pack  # noqa: E402


# ---------------------------------------------------------------------------
# Helpers for building synthetic Yosys JSONs & running external yowasp-yosys
# ---------------------------------------------------------------------------

def _yosys_synth_lut4(verilog_src: str, tmp_path: Path, filename: str = "design.v") -> Dict[str, Any]:
    """Run external `yowasp-yosys` exactly as specified (`synth -lut 4; write_json`)."""
    vfile = tmp_path / filename
    jfile = tmp_path / (Path(filename).stem + ".json")
    vfile.write_text(verilog_src, encoding="utf-8")
    yosys_bin = morph_pack.find_yosys_executable()
    proc = subprocess.run(
        [
            yosys_bin,
            "-q",
            "-p",
            f"read_verilog {vfile.name}; hierarchy -auto-top; synth -flatten -lut 4; write_json {jfile.name}",
        ],
        cwd=str(tmp_path),
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, proc.stderr
    return json.loads(jfile.read_text(encoding="utf-8"))


def _make_json_module(
    ports: Dict[str, Any],
    cells: Dict[str, Any],
    name: str = "top",
    include_abc9_boxes: bool = False,
) -> Dict[str, Any]:
    modules: Dict[str, Any] = {}
    if include_abc9_boxes:
        modules["$__ABC9_DELAY"] = {
            "attributes": {"blackbox": "00000000000000000000000000000001"},
            "ports": {"I": {"direction": "input", "bits": [2]}, "O": {"direction": "output", "bits": [3]}},
            "cells": {},
        }
        modules["$__DFF_P__$abc9_flop"] = {
            "attributes": {"whitebox": "00000000000000000000000000000001"},
            "ports": {},
            "cells": {},
        }
    modules[name] = {
        "attributes": {"top": "00000000000000000000000000000001"},
        "ports": ports,
        "cells": cells,
    }
    return {"modules": modules}


def _lut_cell(inputs: List[Any], output: int, tt_bits: str) -> Dict[str, Any]:
    return {
        "type": "$lut",
        "parameters": {
            "WIDTH": format(len(inputs), "032b"),
            "LUT": tt_bits,
        },
        "port_directions": {"A": "input", "Y": "output"},
        "connections": {"A": inputs, "Y": [output]},
    }


# ---------------------------------------------------------------------------
# 1. Bit-Exact Packing & Unpacking Format Tests (W[0..63])
# ---------------------------------------------------------------------------

def test_word_map_l0_xbar_straddling_and_roundtrip():
    """Verify contiguous 240-bit L0_XBAR[239:0] straddles 16-bit W[24..38] bit-exactly."""
    words = morph_pack.make_default_nop_context()
    # Set unique 5-bit GBUS selectors across all 12*4 = 48 L0 inputs, including word-straddling ones
    expected_xbar = []
    l0_xbar_bits = 0
    for k in range(12):
        row = []
        for j in range(4):
            sel = (k * 7 + j * 5 + 3) & 0x1F
            row.append(sel)
            l0_xbar_bits |= sel << (k * 20 + j * 5)
        expected_xbar.append(row)

    for m in range(15):
        words[24 + m] = (l0_xbar_bits >> (16 * m)) & 0xFFFF

    # Set L0/L1 LUTs, L1_XBAR, W[51..63]
    for k in range(12):
        words[k] = (0xA100 + k) & 0xFFFF
        words[12 + k] = (0xB200 + k) & 0xFFFF
        words[39 + k] = ((k % 16) << 12) | (((k + 1) % 16) << 8) | (((k + 2) % 16) << 4) | ((k + 3) % 16)

    # W[51] = {l1_xor_en[3:0]=4'b1010, l1_ff_en[11:0]=12'b1100_0011_0101}
    # W[52] = {uo_out1_sel=4'd5, uo_out0_sel=4'd14, l1_xor_en[11:4]=8'b0110_1001}
    words[51] = (0b1010 << 12) | 0b110000110101
    words[52] = (5 << 12) | (14 << 8) | 0b01101001
    words[53] = (15 << 12) | (13 << 8) | (12 << 4) | 2
    words[54] = (0 << 12) | (1 << 8) | (12 << 4) | 3
    words[55] = (4 << 12) | (5 << 8) | (6 << 4) | 7
    words[56] = (8 << 12) | (9 << 8) | (10 << 4) | 11

    unpacked = morph_pack.unpack_context(words)
    assert unpacked["l0_xbar"] == expected_xbar
    assert unpacked["l0_lut"] == [(0xA100 + k) for k in range(12)]
    assert unpacked["l1_lut"] == [(0xB200 + k) for k in range(12)]
    for k in range(12):
        assert unpacked["l1_xbar"][k] == [(k + 3) % 16, (k + 2) % 16, (k + 1) % 16, k % 16]
    assert unpacked["l1_ff_en"] == [1, 0, 1, 0, 1, 1, 0, 0, 0, 0, 1, 1]
    assert unpacked["l1_xor_en"] == [0, 1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 0]
    assert unpacked["obus_selectors"] == {
        "uo_out0": 14,
        "uo_out1": 5,
        "uio_out0": 2,
        "uio_out1": 12,
        "uio_out2": 13,
        "uio_out3": 15,
        "uio_oe0": 3,
        "uio_oe1": 12,
        "uio_oe2": 1,
        "uio_oe3": 0,
        "tx_shift_en": 7,
        "rx_shift_en": 6,
        "rx_sample_bit": 5,
        "crc_step_en": 4,
        "pret0_sync": 11,
        "pret1_sync": 10,
        "morph_req": 9,
        "fifo_evt": 8,
    }


def test_unused_obus_and_safe_defaults():
    """Unused OBUS selectors MUST be 12 (OBUS[12]=0), uio_oe=12, W[61]/W[63] safe."""
    yjson = _make_json_module(
        ports={
            "ui_in": {"direction": "input", "bits": [2, 3]},
            "uo_out0": {"direction": "output", "bits": [4]},
        },
        cells={"inv0": _lut_cell([2], 4, "01")},
        include_abc9_boxes=True,
    )
    words = morph_pack.pack_yosys_json(yjson)
    unpacked = morph_pack.unpack_context(words)

    # uo_out0 is mapped, every other OBUS output/OE/trigger must default to 12 (OBUS[12]=0)
    for k, v in unpacked["obus_selectors"].items():
        if k == "uo_out0":
            assert v < 12
        else:
            assert v == 12, f"Expected unused {k} selector == 12, got {v}"

    # Safe W[61]/W[63] defaults: auto shifts disabled, stuffing disabled, sync_bypass=0
    assert unpacked["serial_cfg"]["tx_auto"] == 0
    assert unpacked["serial_cfg"]["rx_auto"] == 0
    assert unpacked["serial_cfg"]["stuff_en"] == 0
    assert unpacked["crc_cfg"]["sync_bypass"] == 0
    assert morph_pack.verify_equivalence(yjson, words, vectors=1000)


def test_l1_xor_macrocell_simulation():
    """Verify bit-exact L1 macrocell XOR stage with xor_src=0 (pret0_half) and xor_src=1 (l0_out[k^1])."""
    words = morph_pack.make_default_nop_context()
    # L0[0] = ui_in_sync[0] (GBUS[0]), L0[1] = ui_in_sync[1] (GBUS[1])
    words[0] = 0xAAAA
    words[1] = 0xAAAA
    # L0_XBAR: k=0 in0=0 (GBUS[0]), k=1 in0=1 (GBUS[1]) -> bit 20..24 = 1
    l0_xbar = (1 << 20) | 0
    words[24] = l0_xbar & 0xFFFF
    words[25] = (l0_xbar >> 16) & 0xFFFF

    # L1[0] reads MBUS[0] (L0[0]) as BUF (0xAAAA), XOR enabled on bit 0
    words[12] = 0xAAAA
    words[39] = 0x0000
    words[51] = 1 << 12  # l1_xor_en[0] = 1, l1_ff_en = 0
    words[52] = (12 << 12) | (0 << 8)  # uo_out0 = OBUS[0] = l1_out[0]

    # Case 1: xor_src = 0 -> l1_post_xor[0] = ui_in[0] ^ pret0_half (GBUS[26])
    words[57] = 0x0000
    unpacked0 = morph_pack.unpack_context(words)
    for ui0 in (0, 1):
        for p0h in (0, 1):
            gbus = (ui0 << 0) | (p0h << 26)
            out, d_vals = morph_pack.eval_unpacked_context(unpacked0, gbus)
            assert out["uo_out0"] == (ui0 ^ p0h)
            assert d_vals[0] == (ui0 ^ p0h)

    # Case 2: xor_src = 1 -> l1_post_xor[0] = l0_out[0] ^ l0_out[0 ^ 1] = ui_in[0] ^ ui_in[1]
    words[57] = 1 << 7  # xor_src = 1
    unpacked1 = morph_pack.unpack_context(words)
    for ui0 in (0, 1):
        for ui1 in (0, 1):
            gbus = (ui0 << 0) | (ui1 << 1) | (1 << 26)  # pret0_half=1 should be ignored
            out, d_vals = morph_pack.eval_unpacked_context(unpacked1, gbus)
            assert out["uo_out0"] == (ui0 ^ ui1)
            assert d_vals[0] == (ui0 ^ ui1)


# ---------------------------------------------------------------------------
# 2. Optimizations: OBUS 0-LUT, MBUS Direct, Deduplication & Optimal Placement
# ---------------------------------------------------------------------------

def test_obus_zero_lut_direct_signals():
    """Constants 0/1, tx_bit_out, and pret0_half route directly on OBUS[12..15] with 0 LUTs."""
    yjson = _make_json_module(
        ports={
            "tx_bit_out": {"direction": "input", "bits": [2]},
            "pret0_half": {"direction": "input", "bits": [3]},
            "uo_out0": {"direction": "output", "bits": ["0"]},
            "uo_out1": {"direction": "output", "bits": ["1"]},
            "uio_out": {"direction": "output", "bits": [2, 3, "0", "1"]},
            "uio_oe": {"direction": "output", "bits": ["1", "1", "0", "0"]},
        },
        cells={},
    )
    res = morph_pack.compile_yosys_json(yjson)
    assert res.l0_used == 0
    assert res.l1_used == 0
    assert res.obus_selectors["uo_out0"] == 12
    assert res.obus_selectors["uo_out1"] == 13
    assert res.obus_selectors["uio_out0"] == 14
    assert res.obus_selectors["uio_out1"] == 15
    assert res.obus_selectors["uio_out2"] == 12
    assert res.obus_selectors["uio_out3"] == 13
    assert res.obus_selectors["uio_oe0"] == 13
    assert res.obus_selectors["uio_oe1"] == 13
    assert res.obus_selectors["uio_oe2"] == 12
    assert res.obus_selectors["uio_oe3"] == 12
    assert morph_pack.verify_equivalence(yjson, res.words, vectors=1000)


def test_mbus_direct_and_l0_passthrough_dedup():
    """MBUS[12..15] inputs skip L0 pass-throughs, and shared GBUS inputs deduplicate to 1 L0."""
    yjson = _make_json_module(
        ports={
            "ui_in": {"direction": "input", "bits": [2, 3]},
            "uio_in_sync": {"direction": "input", "bits": [4, 5]},
            "pret0_hit": {"direction": "input", "bits": [6]},
            "tx_bit_out": {"direction": "input", "bits": [7]},
            "uo_out0": {"direction": "output", "bits": [10]},
            "uo_out1": {"direction": "output", "bits": [11]},
            "tx_shift_en": {"direction": "output", "bits": [12]},
        },
        cells={
            # Direct MBUS[12..15] LUT -> needs 0 L0 LUTs!
            "mbus_lut": _lut_cell([4, 5, 6, 7], 10, "1001011010010110"),
            # Two outputs sharing ui_in[0] (net 2) via L0 pass-through + L1 LUTs
            "shared_a": _lut_cell([2, 4], 11, "1000"),
            "shared_b": _lut_cell([2, 6], 12, "1110"),
        },
    )
    res = morph_pack.compile_yosys_json(yjson)
    # Only ONE L0 pass-through for ui_in[0] should be allocated (shared by shared_a and shared_b),
    # while uio_in_sync[0,1], pret0_hit, tx_bit_out use MBUS[12..15] directly -> L0_used == 1!
    assert res.l0_used == 1
    assert res.l1_used == 3
    assert morph_pack.verify_equivalence(yjson, res.words, vectors=1000)


def test_twelve_parallel_luts_shared_inputs_optimal_allocation():
    """12 depth-1 4-LUTs sharing ui_in[0..3] fit using only 4 L0 pass-throughs + 12 L1 LUTs."""
    outputs = {}
    cells = {}
    out_nets = list(range(20, 32))
    port_names = [
        "uo_out0", "uo_out1",
        "uio_out0", "uio_out1", "uio_out2", "uio_out3",
        "uio_oe0", "uio_oe1", "uio_oe2", "uio_oe3",
        "tx_shift_en", "rx_shift_en",
    ]
    for i, (pname, onet) in enumerate(zip(port_names, out_nets)):
        outputs[pname] = {"direction": "output", "bits": [onet]}
        tt = format((0x6996 ^ (i * 0x1357)) & 0xFFFF, "016b")
        cells[f"lut_{i}"] = _lut_cell([2, 3, 4, 5], onet, tt)

    yjson = _make_json_module(
        ports={"ui_in": {"direction": "input", "bits": [2, 3, 4, 5]}, **outputs},
        cells=cells,
    )
    res = morph_pack.compile_yosys_json(yjson)
    assert res.l0_used == 4  # Optimal 4 pass-throughs instead of 12!
    assert res.l1_used == 12
    assert morph_pack.verify_equivalence(yjson, res.words, vectors=1000)


# ---------------------------------------------------------------------------
# 3. Real Yosys `synth -lut 4` Integration + 3 Protocol Phase Examples
# ---------------------------------------------------------------------------

@pytest.mark.parametrize(
    ("verilog_name", "config_name"),
    [
        ("usb_ls_preamble.v", "usb_ls_preamble.cfg.json"),
        ("usb_ls_payload.v", "usb_ls_payload.cfg.json"),
        ("spi_master_phase.v", "spi_master_phase.cfg.json"),
    ],
)
def test_protocol_examples_compile_and_verify_1000_vectors(verilog_name: str, config_name: str):
    """Compile all 3 protocol Verilog examples via yowasp-yosys + verify 1,000 vectors."""
    vpath = EXAMPLES_DIR / verilog_name
    cpath = EXAMPLES_DIR / config_name
    res, yjson = morph_pack.compile_verilog(vpath, config=cpath)
    assert 0 <= res.l0_used <= 12
    assert 1 <= res.l1_used <= 12
    assert len(res.words) == 64
    assert all(0 <= w <= 0xFFFF for w in res.words)
    assert morph_pack.verify_equivalence(yjson, res.words, vectors=1000)


def test_external_yosys_synth_lut4_json_flow(tmp_path: Path):
    """Verify `--json` flow directly from raw `synth -flatten -lut 4; write_json` output."""
    verilog_src = """
    module uart_tx_phase (
        input  wire       clk,
        input  wire       rst_n,
        input  wire [7:0] ui_in_sync,
        input  wire       pret0_hit,
        input  wire       tx_bit_out,
        input  wire       tx_fifo_empty,
        output wire       uo_out0,
        output wire       tx_shift_en,
        output wire       morph_req
    );
      reg active_q;
      always @(posedge clk or negedge rst_n) begin
        if (!rst_n) active_q <= 1'b0;
        else if (active_q && tx_fifo_empty && pret0_hit) active_q <= 1'b0;
        else if (!active_q && ui_in_sync[0] && !tx_fifo_empty) active_q <= 1'b1;
      end
      assign uo_out0     = active_q ? tx_bit_out : 1'b1;
      assign tx_shift_en = active_q & pret0_hit;
      assign morph_req   = active_q & tx_fifo_empty & pret0_hit;
    endmodule
    """
    # Use external raw `synth -flatten -lut 4` (which produces $_DFFE_PN0P_ + $lut + $__ABC9 boxes)
    raw_json = _yosys_synth_lut4(verilog_src, tmp_path, "uart_tx_phase.v")
    res = morph_pack.compile_yosys_json(raw_json)
    assert res.l0_used <= 12
    assert res.l1_used <= 12
    assert morph_pack.verify_equivalence(raw_json, res.words, vectors=1000)


def test_explicit_l1_q_l1_d_ports_and_gate_variants():
    """Verify explicit l1_q/l1_d port naming, $_NOT_, $_BUF_, $dff, and 1,000-vector check."""
    yjson = _make_json_module(
        ports={
            "ui_in": {"direction": "input", "bits": [2, 3]},
            "l1_q": {"direction": "input", "bits": [4, 5]},
            "l1_d": {"direction": "output", "bits": [10, 11]},
            "uo_out0": {"direction": "output", "bits": [4]},    # direct l1_q[0] -> OBUS[0] (l1_ff_en[0]=1)
            "uo_out1": {"direction": "output", "bits": [12]},   # ~ui_in[1]
        },
        cells={
            "g_xor": {
                "type": "$_XOR_",
                "connections": {"A": [2], "B": [4], "Y": [10]},
            },
            "g_buf": {
                "type": "$_BUF_",
                "connections": {"A": [5], "Y": [11]},
            },
            "g_not": {
                "type": "$_NOT_",
                "connections": {"A": [3], "Y": [12]},
            },
        },
    )
    res = morph_pack.compile_yosys_json(yjson)
    assert res.obus_selectors["uo_out0"] == 0
    assert res.unpacked["l1_ff_en"][0] == 1
    assert morph_pack.verify_equivalence(yjson, res.words, vectors=1000)


def test_corrupted_bitstream_fails_verify_equivalence():
    """Corrupting a LUT bit or OBUS selector MUST be caught by verify_equivalence."""
    res, yjson = morph_pack.compile_verilog(EXAMPLES_DIR / "spi_master_phase.v")
    assert morph_pack.verify_equivalence(yjson, res.words, vectors=1000)

    # Flip one bit in an active L1 LUT word
    bad_words = list(res.words)
    bad_words[12] ^= 0x0001
    assert not morph_pack.verify_equivalence(yjson, bad_words, vectors=1000)

    # Corrupt an OBUS selector in W[53]
    bad_obus = list(res.words)
    bad_obus[53] ^= 0x000F
    assert not morph_pack.verify_equivalence(yjson, bad_obus, vectors=1000)


# ---------------------------------------------------------------------------
# 4. Negative Rejection Tests (`MorphCompileError`)
# ---------------------------------------------------------------------------

def test_reject_combinational_depth_gt_2_json():
    """Depth-3 LUT chain in Yosys JSON MUST raise MorphCompileError."""
    yjson = _make_json_module(
        ports={
            "ui_in": {"direction": "input", "bits": [2, 3, 4, 5]},
            "uo_out0": {"direction": "output", "bits": [12]},
        },
        cells={
            "l1": _lut_cell([2, 3], 10, "1000"),   # depth 1
            "l2": _lut_cell([10, 4], 11, "0110"),  # depth 2
            "l3": _lut_cell([11, 5], 12, "1110"),  # depth 3 -> illegal
        },
    )
    with pytest.raises(morph_pack.MorphCompileError, match="depth 3"):
        morph_pack.pack_yosys_json(yjson)


def test_reject_combinational_depth_gt_2_verilog(tmp_path: Path):
    """Complex 12-input Verilog cone exceeding 2 LUT4 levels MUST raise MorphCompileError."""
    # A 12-input unbalanced function needs > 16 inputs / > 2 LUT4 stages (max 4x4=16 only if symmetric tree,
    # while 8-input + extra dependent layer across 12 inputs forces depth >= 3)
    vpath = tmp_path / "deep_cone.v"
    vpath.write_text(
        """
        module deep_cone (
            input  wire [7:0] ui_in,
            input  wire [3:0] uio_in,
            input  wire       pret0_hit,
            input  wire       pret1_hit,
            input  wire       pret0_half,
            input  wire       tx_bit_out,
            input  wire       tx_fifo_empty,
            input  wire       rx_word_done,
            input  wire       stuff_hit,
            input  wire       crc_match,
            output wire       uo_out0
        );
          // 20-variable function: impossible in depth-2 LUT4 (max fan-in at depth 2 is 4*4 = 16)!
          assign uo_out0 = ^{ui_in, uio_in, pret0_hit, pret1_hit, pret0_half,
                             tx_bit_out, tx_fifo_empty, rx_word_done, stuff_hit, crc_match};
        endmodule
        """,
        encoding="utf-8",
    )
    with pytest.raises(morph_pack.MorphCompileError, match="depth"):
        morph_pack.compile_verilog(vpath)


def test_reject_combinational_cycles():
    """Combinational loops through LUTs or buffers MUST raise MorphCompileError."""
    lut_cycle_json = _make_json_module(
        ports={
            "ui_in": {"direction": "input", "bits": [2]},
            "uo_out0": {"direction": "output", "bits": [11]},
        },
        cells={
            "c1": _lut_cell([2, 11], 10, "0110"),
            "c2": _lut_cell([10], 11, "01"),
        },
    )
    with pytest.raises(morph_pack.MorphCompileError, match="cycle"):
        morph_pack.pack_yosys_json(lut_cycle_json)

    buf_cycle_json = _make_json_module(
        ports={"uo_out0": {"direction": "output", "bits": [10]}},
        cells={
            "b1": {"type": "$_BUF_", "connections": {"A": [11], "Y": [10]}},
            "b2": {"type": "$_BUF_", "connections": {"A": [10], "Y": [11]}},
        },
    )
    with pytest.raises(morph_pack.MorphCompileError, match="cycle"):
        morph_pack.pack_yosys_json(buf_cycle_json)


def test_reject_l0_overflow_gt_12():
    """More than 12 L0 LUTs (13 depth-1 LUTs feeding depth-2 LUTs) MUST raise MorphCompileError."""
    # 13 distinct depth-1 LUTs feeding 4 depth-2 LUTs -> L1=4 <= 12, but mandatory L0=13 > 12!
    # 13 distinct non-trivial 2-input LUTs across distinct input pairs feeding 4 depth-2 LUTs
    non_trivial_tts = ["0110", "1000", "1110", "0111", "0001", "1001", "0010", "1011", "0100", "1101"]
    cells = {}
    pairs = [(a, b) for a in range(2, 10) for b in range(a + 1, 10)]
    for i in range(13):
        a, b = pairs[i]
        cells[f"d1_{i}"] = _lut_cell([a, b], 20 + i, non_trivial_tts[i % len(non_trivial_tts)])

    cells["d2_0"] = _lut_cell([20, 21, 22, 23], 40, "0110100110010110")
    cells["d2_1"] = _lut_cell([24, 25, 26, 27], 41, "0110100110010110")
    cells["d2_2"] = _lut_cell([28, 29, 30, 31], 42, "0110100110010110")
    cells["d2_3"] = _lut_cell([32, 20, 21, 22], 43, "1001011001101001")

    yjson = _make_json_module(
        ports={
            "ui_in": {"direction": "input", "bits": list(range(2, 10))},
            "uo_out0": {"direction": "output", "bits": [40]},
            "uo_out1": {"direction": "output", "bits": [41]},
            "uio_out0": {"direction": "output", "bits": [42]},
            "uio_out1": {"direction": "output", "bits": [43]},
        },
        cells=cells,
    )
    with pytest.raises(morph_pack.MorphCompileError, match="L0"):
        morph_pack.pack_yosys_json(yjson)


def test_reject_l1_overflow_gt_12():
    """More than 12 L1 macrocells (13 outputs or 13 DFFs) MUST raise MorphCompileError."""
    # Case A: 13 distinct combinational outputs sharing ui_in[0..3] (L0=4 <= 12, L1=13 > 12)
    port_names = [
        "uo_out0", "uo_out1",
        "uio_out0", "uio_out1", "uio_out2", "uio_out3",
        "uio_oe0", "uio_oe1", "uio_oe2", "uio_oe3",
        "tx_shift_en", "rx_shift_en", "rx_sample_bit",
    ]
    ports = {"ui_in": {"direction": "input", "bits": [2, 3, 4, 5]}}
    cells = {}
    for i, pname in enumerate(port_names):
        onet = 20 + i
        ports[pname] = {"direction": "output", "bits": [onet]}
        cells[f"out_{i}"] = _lut_cell([2, 3, 4, 5], onet, format((0xCAFE ^ (i * 0x1111)) & 0xFFFF, "016b"))

    with pytest.raises(morph_pack.MorphCompileError, match="L1"):
        morph_pack.pack_yosys_json(_make_json_module(ports=ports, cells=cells))

    # Case B: 13 flip-flops
    dff_cells = {}
    for i in range(13):
        dff_cells[f"ff_{i}"] = {
            "type": "$_DFF_P_",
            "connections": {"C": [2], "D": [3], "Q": [20 + i]},
        }
    dff_json = _make_json_module(
        ports={
            "clk": {"direction": "input", "bits": [2]},
            "ui_in": {"direction": "input", "bits": [3]},
            "uo_out0": {"direction": "output", "bits": [20]},
        },
        cells=dff_cells,
    )
    with pytest.raises(morph_pack.MorphCompileError, match="12"):
        morph_pack.pack_yosys_json(dff_json)


def test_reject_latch_and_bad_async_reset():
    """Latches and async-reset-to-1 DFFs MUST raise MorphCompileError."""
    latch_json = _make_json_module(
        ports={
            "clk": {"direction": "input", "bits": [2]},
            "ui_in": {"direction": "input", "bits": [3]},
            "uo_out0": {"direction": "output", "bits": [4]},
        },
        cells={
            "bad_latch": {"type": "$_DLATCH_P_", "connections": {"E": [2], "D": [3], "Q": [4]}},
        },
    )
    with pytest.raises(morph_pack.MorphCompileError, match="Latch"):
        morph_pack.pack_yosys_json(latch_json)

    bad_rst_json = _make_json_module(
        ports={
            "clk": {"direction": "input", "bits": [2]},
            "rst_n": {"direction": "input", "bits": [3]},
            "ui_in": {"direction": "input", "bits": [4]},
            "uo_out0": {"direction": "output", "bits": [5]},
        },
        cells={
            "bad_ff": {"type": "$_DFF_PN1_", "connections": {"C": [2], "D": [4], "R": [3], "Q": [5]}},
        },
    )
    with pytest.raises(morph_pack.MorphCompileError):
        morph_pack.pack_yosys_json(bad_rst_json)


# ---------------------------------------------------------------------------
# 5. CLI End-to-End Tests (--verilog, --config, --out hex/mem/json, --merge)
# ---------------------------------------------------------------------------

def test_cli_compile_and_merge_256_word_sram(tmp_path: Path):
    """Run morph_pack.py CLI end-to-end for all 3 phases + merge into 256-word SRAM image."""
    ctx_files = []
    for idx, (vname, cname, ext) in enumerate([
        ("usb_ls_preamble.v", "usb_ls_preamble.cfg.json", ".hex"),
        ("usb_ls_payload.v", "usb_ls_payload.cfg.json", ".mem"),
        ("spi_master_phase.v", "spi_master_phase.cfg.json", ".json"),
    ]):
        out_path = tmp_path / f"ctx{idx}{ext}"
        proc = subprocess.run(
            [
                sys.executable,
                str(MORPH_PACK_PY),
                "--verilog", str(EXAMPLES_DIR / vname),
                "--config", str(EXAMPLES_DIR / cname),
                "--out", str(out_path),
            ],
            capture_output=True,
            text=True,
        )
        assert proc.returncode == 0, proc.stderr + proc.stdout
        assert "verified=True (1000 vecs)" in proc.stdout
        loaded = morph_pack.load_context_words(out_path)
        assert len(loaded) == 64
        ctx_files.append(out_path)

    # Check config bits took effect in ctx0
    ctx0_words = morph_pack.load_context_words(ctx_files[0])
    ctx0_unpacked = morph_pack.unpack_context(ctx0_words)
    assert ctx0_unpacked["morph_ctrl"]["next_ctx"] == 1
    assert ctx0_unpacked["morph_ctrl"]["auto_prefetch"] == 1
    assert ctx0_unpacked["pret_cfg"]["pret0_period"] == 39
    assert ctx0_unpacked["crc_cfg"]["crc_poly"] == 0x0005

    # Merge 3 contexts -> 256-word SRAM image (4th slot padded with safe NOP context)
    sram_hex = tmp_path / "sram_256x16.hex"
    mproc = subprocess.run(
        [
            sys.executable,
            str(MORPH_PACK_PY),
            "--merge", *[str(p) for p in ctx_files],
            "--out", str(sram_hex),
        ],
        capture_output=True,
        text=True,
    )
    assert mproc.returncode == 0, mproc.stderr + mproc.stdout
    lines = [ln.strip() for ln in sram_hex.read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert len(lines) == 256
    sram_words = [int(ln, 16) for ln in lines]
    assert sram_words[0:64] == ctx0_words
    assert sram_words[192:256] == morph_pack.make_default_nop_context()


def test_cli_returns_nonzero_on_invalid_json(tmp_path: Path):
    """CLI exits with code 1 on architectural violation."""
    bad_json = tmp_path / "bad.json"
    bad_json.write_text(
        json.dumps(
            _make_json_module(
                ports={"ui_in": {"direction": "input", "bits": [2]}, "uo_out0": {"direction": "output", "bits": [12]}},
                cells={
                    "a": _lut_cell([2], 10, "01"),
                    "b": _lut_cell([10], 11, "01"),
                    "c": _lut_cell([11], 12, "01"),
                },
            )
        ),
        encoding="utf-8",
    )
    proc = subprocess.run(
        [sys.executable, str(MORPH_PACK_PY), "--json", str(bad_json), "--out", str(tmp_path / "out.hex")],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 1
    assert "ERROR" in proc.stderr


def test_peripheral_words_57_to_63_bit_exact():
    """Verify bit-exact packing & unpacking of every field in W[57..63]."""
    cfg = {
        "next_ctx": 3,
        "auto_prefetch": 1,
        "tm_mode_en": 1,
        "morph_cond": 2,
        "preserve_state": 1,
        "xor_src": 1,
        "tm_period": 0xA5,
        "pret0_period": 0x1234,
        "p0_prescale": 0x9,
        "p0_mode": 3,
        "p0_edge_src": 2,
        "p1_prescale": 0xC,
        "p1_mode": 2,
        "p1_wd_action": 3,
        "pret1_period": 0x5678,
        "tx_len_m1": 15,
        "rx_len_m1": 7,
        "tx_lsb": 1,
        "rx_lsb": 0,
        "tx_auto": 1,
        "rx_auto": 1,
        "stuff_en": 1,
        "stuff_thresh": 6,
        "crc_poly": "0x1DB7",
        "crc_width": 31,
        "init_1": 1,
        "xor_out": 1,
        "reflect": 1,
        "src_tx": 1,
        "lfsr_mode": 0,
        "sync_bypass": 2,
        "debug_mux": 0xB,
        "l1_xor_en": 0b101100110101,
    }
    yjson = _make_json_module(
        ports={"ui_in": {"direction": "input", "bits": [2]}, "uo_out0": {"direction": "output", "bits": [2]}},
        cells={},
    )
    words = morph_pack.pack_yosys_json(yjson, config=cfg)

    # Check exact raw 16-bit words per SPEC.md Section 3
    assert words[57] == (0xA5 << 8) | (1 << 7) | (1 << 6) | (2 << 4) | (1 << 3) | (1 << 2) | 3
    assert words[58] == 0x1234
    assert words[59] == (3 << 14) | (2 << 12) | (0xC << 8) | (2 << 6) | (3 << 4) | 0x9
    assert words[60] == 0x5678
    assert words[61] == (6 << 13) | (1 << 12) | (1 << 11) | (1 << 10) | (0 << 9) | (1 << 8) | (7 << 4) | 15
    assert words[62] == 0x1DB7
    assert words[63] == (0xB << 12) | (2 << 10) | (0 << 9) | (1 << 8) | (1 << 7) | (1 << 6) | (1 << 5) | 31

    unpacked = morph_pack.unpack_context(words)
    assert unpacked["morph_ctrl"] == {
        "next_ctx": 3,
        "auto_prefetch": 1,
        "tm_mode_en": 1,
        "morph_cond": 2,
        "preserve_state": 1,
        "xor_src": 1,
        "tm_period": 0xA5,
    }
    assert unpacked["pret_cfg"] == {
        "pret0_period": 0x1234,
        "p0_prescale": 0x9,
        "p0_mode": 3,
        "p0_edge_src": 2,
        "p1_prescale": 0xC,
        "p1_mode": 2,
        "p1_wd_action": 3,
        "pret1_period": 0x5678,
    }
    assert unpacked["serial_cfg"] == {
        "tx_len_m1": 15,
        "rx_len_m1": 7,
        "tx_lsb": 1,
        "rx_lsb": 0,
        "tx_auto": 1,
        "rx_auto": 1,
        "stuff_en": 1,
        "stuff_thresh": 6,
    }
    assert unpacked["crc_cfg"] == {
        "crc_poly": 0x1DB7,
        "crc_width": 31,
        "init_1": 1,
        "xor_out": 1,
        "reflect": 1,
        "src_tx": 1,
        "lfsr_mode": 0,
        "sync_bypass": 2,
        "debug_mux": 0xB,
    }


def test_all_gbus_and_obus_port_names():
    """Verify all 32 GBUS input signals and all 18 OBUS output ports map cleanly."""
    yjson = _make_json_module(
        ports={
            "ui_in_sync": {"direction": "input", "bits": list(range(2, 10))},
            "uio_in_sync": {"direction": "input", "bits": list(range(10, 14))},
            "l1_q": {"direction": "input", "bits": list(range(14, 26))},
            "pret0_hit": {"direction": "input", "bits": [26]},
            "pret1_hit": {"direction": "input", "bits": [27]},
            "pret0_half": {"direction": "input", "bits": [28]},
            "tx_bit_out": {"direction": "input", "bits": [29]},
            "tx_fifo_empty": {"direction": "input", "bits": [30]},
            "rx_word_done": {"direction": "input", "bits": [31]},
            "stuff_hit": {"direction": "input", "bits": [32]},
            "crc_match": {"direction": "input", "bits": [33]},
            "uo_out0": {"direction": "output", "bits": [50]},
            "uo_out1": {"direction": "output", "bits": [51]},
            "uio_out": {"direction": "output", "bits": [52, 53, 54, 55]},
            "uio_oe": {"direction": "output", "bits": [28, 29, "1", "0"]},
            "tx_shift_en": {"direction": "output", "bits": [56]},
            "rx_shift_en": {"direction": "output", "bits": [57]},
            "rx_sample_bit": {"direction": "output", "bits": [58]},
            "crc_step_en": {"direction": "output", "bits": [59]},
            "pret0_sync": {"direction": "output", "bits": [60]},
            "pret1_sync": {"direction": "output", "bits": [61]},
            "morph_req": {"direction": "output", "bits": [60]},
            "fifo_evt": {"direction": "output", "bits": [61]},
        },
        cells={
            # 12 distinct LUTs across all 32 GBUS inputs (depth 1 -> L0 + L1 pass-through)
            "o0": _lut_cell([2, 3, 4, 5], 50, "0110100110010110"),
            "o1": _lut_cell([6, 7, 8, 9], 51, "1000000000000000"),
            "o2": _lut_cell([10, 11, 12, 13], 52, "1111111111111110"),
            "o3": _lut_cell([14, 15, 16, 17], 53, "0110100110010110"),
            "o4": _lut_cell([18, 19, 20, 21], 54, "0110100110010110"),
            "o5": _lut_cell([22, 23, 24, 25], 55, "0110100110010110"),
            "o6": _lut_cell([26, 27, 28, 29], 56, "1000000000000000"),
            "o7": _lut_cell([30, 31, 32, 33], 57, "1111111111111110"),
            "o8": _lut_cell([2, 14, 26, 30], 58, "0110100110010110"),
            "o9": _lut_cell([3, 15, 27, 31], 59, "1001011001101001"),
            "o10": _lut_cell([4, 16, 28, 32], 60, "1000000000000000"),
            "o11": _lut_cell([5, 17, 29, 33], 61, "0110100110010110"),
        },
    )
    res = morph_pack.compile_yosys_json(yjson)
    assert res.l0_used == 12
    assert res.l1_used == 12
    assert res.obus_selectors["uio_oe0"] == 15  # pret0_half -> OBUS[15] (0 LUTs)
    assert res.obus_selectors["uio_oe1"] == 14  # tx_bit_out -> OBUS[14] (0 LUTs)
    assert res.obus_selectors["uio_oe2"] == 13  # const 1 -> OBUS[13]
    assert res.obus_selectors["uio_oe3"] == 12  # const 0 -> OBUS[12]
    assert morph_pack.verify_equivalence(yjson, res.words, vectors=1000)


def test_word_level_dff_variants():
    """Verify $dff, $adff, $dffe, and $sdff cells compile and pass 1,000-vector equivalence."""
    yjson = _make_json_module(
        ports={
            "clk": {"direction": "input", "bits": [2]},
            "rst_n": {"direction": "input", "bits": [3]},
            "ui_in": {"direction": "input", "bits": [4, 5, 6, 7]},
            "uo_out0": {"direction": "output", "bits": [20]},
            "uo_out1": {"direction": "output", "bits": [21]},
            "uio_out0": {"direction": "output", "bits": [22]},
            "uio_out1": {"direction": "output", "bits": [23]},
        },
        cells={
            "c_dff": {
                "type": "$dff",
                "parameters": {"WIDTH": 1, "CLK_POLARITY": 1},
                "connections": {"CLK": [2], "D": [4], "Q": [20]},
            },
            "c_adff": {
                "type": "$adff",
                "parameters": {"WIDTH": 1, "CLK_POLARITY": 1, "ARST_POLARITY": 0, "ARST_VALUE": 0},
                "connections": {"CLK": [2], "ARST": [3], "D": [5], "Q": [21]},
            },
            "c_dffe": {
                "type": "$dffe",
                "parameters": {"WIDTH": 1, "CLK_POLARITY": 1, "EN_POLARITY": 1},
                "connections": {"CLK": [2], "EN": [6], "D": [4], "Q": [22]},
            },
            "c_sdff": {
                "type": "$sdff",
                "parameters": {"WIDTH": 1, "CLK_POLARITY": 1, "SRST_POLARITY": 1, "SRST_VALUE": 0},
                "connections": {"CLK": [2], "SRST": [7], "D": [5], "Q": [23]},
            },
        },
    )
    words = morph_pack.pack_yosys_json(yjson)
    assert morph_pack.verify_equivalence(yjson, words, vectors=1000)


def test_reject_unknown_ports_and_comb_rst_n():
    """Unsupported ports and combinational rst_n usage MUST raise MorphCompileError."""
    bad_port_json = _make_json_module(
        ports={"mystery_in": {"direction": "input", "bits": [2]}, "uo_out0": {"direction": "output", "bits": [2]}},
        cells={},
    )
    with pytest.raises(morph_pack.MorphCompileError, match="Unsupported input port"):
        morph_pack.pack_yosys_json(bad_port_json)

    comb_rst_json = _make_json_module(
        ports={
            "rst_n": {"direction": "input", "bits": [2]},
            "ui_in": {"direction": "input", "bits": [3]},
            "uo_out0": {"direction": "output", "bits": [4]},
        },
        cells={"g": _lut_cell([2, 3], 4, "1000")},
    )
    with pytest.raises(morph_pack.MorphCompileError, match="rst_n"):
        morph_pack.pack_yosys_json(comb_rst_json)


def test_spi_write_transactions_and_cli_spi_out(tmp_path: Path):
    """Verify build_spi_write_transactions and CLI --ctx-id / --spi-out outputs."""
    sample_ctx = [(0xA000 + i) for i in range(64)]
    txs_c2 = morph_pack.build_spi_write_transactions(sample_ctx, base_addr=128)
    assert len(txs_c2) == 1
    tx = txs_c2[0]
    assert tx["cmd"] == 0x01
    assert tx["start_addr"] == 128
    assert tx["word_count"] == 64
    assert len(tx["mosi_bytes"]) == 2 + 128
    assert tx["mosi_bytes"][0:4] == [0x01, 0x80, 0xA0, 0x00]
    assert tx["mosi_bytes"][-2:] == [0xA0, 0x3F]
    assert tx["mosi_hex"].startswith("0180a000")

    # Reject out-of-range transactions
    with pytest.raises(morph_pack.MorphCompileError):
        morph_pack.build_spi_write_transactions(sample_ctx, base_addr=200)

    # Full 256-word image splits into 4x 64-word bursts
    merged = morph_pack.merge_contexts([sample_ctx])
    txs_all = morph_pack.build_spi_write_transactions(merged, base_addr=0, max_words_per_tx=64)
    assert len(txs_all) == 4
    assert [t["start_addr"] for t in txs_all] == [0, 64, 128, 192]

    # Test CLI --ctx-id and --spi-out
    out_json = tmp_path / "ctx1.json"
    spi_json = tmp_path / "ctx1_spi.json"
    proc = subprocess.run(
        [
            sys.executable,
            str(MORPH_PACK_PY),
            "--verilog", str(EXAMPLES_DIR / "usb_ls_preamble.v"),
            "--config", str(EXAMPLES_DIR / "usb_ls_preamble.cfg.json"),
            "--ctx-id", "1",
            "--spi-out", str(spi_json),
            "--out", str(out_json),
        ],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, proc.stderr + proc.stdout
    out_obj = json.loads(out_json.read_text(encoding="utf-8"))
    assert out_obj["ctx_id"] == 1
    assert out_obj["base_addr"] == 64
    assert out_obj["spi_transactions"][0]["start_addr"] == 64
    spi_obj = json.loads(spi_json.read_text(encoding="utf-8"))
    assert spi_obj["transaction_count"] == 1
    assert spi_obj["spi_transactions"][0]["mosi_bytes"][0:2] == [0x01, 64]
    assert len(spi_obj["spi_transactions"][0]["mosi_bytes"]) == 2 + 128


def test_config_overrides_w51_to_w56_and_obus_selectors():
    """Verify optional W[51..56], obus_selectors, and l1_ff_en overrides in config JSON."""
    yjson = _make_json_module(
        ports={"ui_in": {"direction": "input", "bits": [2]}, "uo_out0": {"direction": "output", "bits": [2]}},
        cells={},
    )
    cfg = {
        "obus_selectors": {"uo_out1": 15, "uio_oe0": 13},
        "l1_ff_en": 0b0000_0000_0101,
        "words": {"55": "0xDCBA"},
        "W56": "0x1234",
    }
    words = morph_pack.pack_yosys_json(yjson, config=cfg)
    unpacked = morph_pack.unpack_context(words)
    assert unpacked["obus_selectors"]["uo_out1"] == 15
    assert unpacked["obus_selectors"]["uio_oe0"] == 13
    assert unpacked["l1_ff_en"][0] == 1
    assert unpacked["l1_ff_en"][1] == 0
    assert unpacked["l1_ff_en"][2] == 1
    assert words[55] == 0xDCBA
    assert words[56] == 0x1234


