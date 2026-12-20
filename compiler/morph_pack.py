#!/usr/bin/env python3
"""MorphFabric Gate 0 Compiler Packer (`morph_pack.py`).

Compiles a Yosys LUT4 JSON netlist (generated with ``synth -lut 4; write_json``)
or a Verilog file (via ``yowasp-yosys``) plus optional peripheral configuration
into a bit-exact 64 x 16-bit (1,024-bit) MorphFabric hardware context image,
with full DAG validation, optimal L0/L1 allocation, context unpacking,
1,000-vector simulation equivalence verification, and 4-context (256-word)
SRAM image merging.
"""

from __future__ import annotations

import argparse
import itertools
import json
import os
import random
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple, Union


NUM_WORDS = 64
NUM_L0 = 12
NUM_L1 = 12
MAX_CONTEXTS = 4
SRAM_WORDS = NUM_WORDS * MAX_CONTEXTS  # 256

# ---------------------------------------------------------------------------
# Frozen Hardware Bus Maps
# ---------------------------------------------------------------------------

GBUS_NAMES: Tuple[str, ...] = (
    # [7:0] ui_in_sync[7:0]
    *(f"ui_in_sync[{i}]" for i in range(8)),
    # [11:8] uio_in_sync[3:0]
    *(f"uio_in_sync[{i}]" for i in range(4)),
    # [23:12] l1_q[11:0]
    *(f"l1_q[{i}]" for i in range(12)),
    # [31:24] peripheral flags
    "pret0_hit",      # 24
    "pret1_hit",      # 25
    "pret0_half",     # 26
    "tx_bit_out",     # 27
    "tx_fifo_empty",  # 28
    "rx_word_done",   # 29
    "stuff_hit",      # 30
    "crc_match",      # 31
)

# GBUS indices that also appear directly on MBUS[15:12]
# MBUS[15:0] = {tx_bit_out, pret0_hit, uio_in_sync[1:0], l0_out[11:0]}
GBUS_TO_MBUS_DIRECT: Dict[int, int] = {
    8: 12,   # uio_in_sync[0]
    9: 13,   # uio_in_sync[1]
    24: 14,  # pret0_hit
    27: 15,  # tx_bit_out
}

# OBUS[15:0] = {pret0_half, tx_bit_out, 1'b1, 1'b0, l1_out[11:0]}
OBUS_CONST_ZERO = 12
OBUS_CONST_ONE = 13
OBUS_TX_BIT_OUT = 14
OBUS_PRET0_HALF = 15

# All 18 OBUS output selectors in W[52..56]
OBUS_OUTPUT_NAMES: Tuple[str, ...] = (
    "uo_out0",
    "uo_out1",
    "uio_out0",
    "uio_out1",
    "uio_out2",
    "uio_out3",
    "uio_oe0",
    "uio_oe1",
    "uio_oe2",
    "uio_oe3",
    "tx_shift_en",
    "rx_shift_en",
    "rx_sample_bit",
    "crc_step_en",
    "pret0_sync",
    "pret1_sync",
    "morph_req",
    "fifo_evt",
)

# Safe default peripheral configuration for W[57..63]
# W[61]: tx_len_m1=7, rx_len_m1=7, tx_lsb=0, rx_lsb=0, tx_auto=0, rx_auto=0,
#        stuff_en=0, stuff_thresh=6 -> 0xC077
# W[63]: crc_width=15 (16-bit), sync_bypass=0 (2-FF active), debug_mux=0 -> 0x000F
DEFAULT_PERIPHERAL_WORDS: Dict[int, int] = {
    57: 0x0000,
    58: 0x0000,
    59: 0x0000,
    60: 0x0000,
    61: 0xC077,
    62: 0x0000,
    63: 0x000F,
}


class MorphCompileError(Exception):
    """Raised when a design violates MorphFabric architectural or resource constraints."""


# ---------------------------------------------------------------------------
# Internal Netlist & IR Types
# ---------------------------------------------------------------------------

# Canonical signal reference:
#   ("const", 0 | 1)
#   ("gbus", 0..31)
#   ("lut", node_id: int)
SigRef = Tuple[str, int]


@dataclass
class LutNode:
    node_id: int
    name: str
    inputs: List[SigRef]
    truth_table: int  # 0 <= tt < (1 << len(inputs))
    depth: int = 0


@dataclass
class DffSpec:
    name: str
    d_sig: SigRef
    q_net: int
    slot: int
    explicit: bool = False


@dataclass
class ParsedNetlist:
    module_name: str
    gbus_nets: Dict[int, int]                 # yosys net_id -> GBUS index 0..31
    clk_net: Optional[int]
    rst_n_net: Optional[int]
    reserved_in_nets: Dict[int, str]          # non-fabric inputs (e.g., uio_in[7:4], ena)
    output_ports: Dict[str, Any]              # canonical OBUS output name -> raw net_id or "0"/"1"
    explicit_l1_d: Dict[int, Any]             # k -> raw net_id or "0"/"1"
    explicit_l1_q: Dict[int, int]             # k -> yosys net_id
    luts: Dict[int, LutNode]                  # node_id -> LutNode
    dffs: List[DffSpec]                       # all DFFs with assigned L1 slots
    net_aliases: Dict[int, Any]               # net_id -> canonical net_id / "0" / "1"
    net_to_lut: Dict[int, int]                # net_id -> LutNode.node_id


@dataclass
class CompileResult:
    words: List[int]
    module_name: str
    l0_used: int
    l1_used: int
    l0_assignments: Dict[int, str]             # slot -> description
    l1_assignments: Dict[int, str]             # slot -> description
    obus_selectors: Dict[str, int]
    dff_slots: Dict[str, int]                 # DFF cell/q name -> L1 slot
    unpacked: Dict[str, Any] = field(default_factory=dict)


# ---------------------------------------------------------------------------
# Bit / Parameter Parsing Helpers
# ---------------------------------------------------------------------------

def _parse_int_param(val: Any, default: int = 0) -> int:
    if val is None:
        return default
    if isinstance(val, int):
        return val
    if isinstance(val, str):
        s = val.strip()
        if not s:
            return default
        if re.fullmatch(r"[01]+", s):
            return int(s, 2)
        if s.lower().startswith("0x"):
            return int(s, 16)
        m = re.fullmatch(r"\d+'h([0-9a-fA-F_]+)", s)
        if m:
            return int(m.group(1).replace("_", ""), 16)
        m = re.fullmatch(r"\d+'b([01_]+)", s)
        if m:
            return int(m.group(1).replace("_", ""), 2)
        return int(s, 0)
    raise MorphCompileError(f"Unsupported Yosys parameter value: {val!r}")


def _parse_lut_param(val: Any, width: int) -> int:
    expected_bits = 1 << width
    if isinstance(val, int):
        return val & ((1 << expected_bits) - 1)
    if isinstance(val, str):
        s = val.strip()
        if re.fullmatch(r"[01xzXZ]+", s):
            if any(c in s.lower() for c in ("x", "z")):
                # Replace don't-cares deterministically with 0
                s = s.lower().replace("x", "0").replace("z", "0")
            return int(s, 2) & ((1 << expected_bits) - 1)
        if s.lower().startswith("0x"):
            return int(s, 16) & ((1 << expected_bits) - 1)
        return int(s, 0) & ((1 << expected_bits) - 1)
    raise MorphCompileError(f"Unsupported LUT truth-table parameter: {val!r}")


def _expand_tt_to_4(tt: int, width: int) -> int:
    """Replicate a width-input (1..4) truth table across unused inputs up to 4 inputs."""
    if width == 0:
        return 0xFFFF if (tt & 1) else 0x0000
    if width == 4:
        return tt & 0xFFFF
    mask = (1 << width) - 1
    out = 0
    for idx in range(16):
        if (tt >> (idx & mask)) & 1:
            out |= 1 << idx
    return out


def _simplify_tt(inputs: List[SigRef], tt: int) -> Tuple[List[SigRef], int]:
    """Fold constants, duplicate inputs, and don't-care inputs out of a LUT."""
    cur_inputs = list(inputs)
    cur_tt = tt

    # 1. Substitute constant inputs ("const", 0|1)
    idx = 0
    while idx < len(cur_inputs):
        kind, val = cur_inputs[idx]
        if kind == "const":
            new_tt = 0
            n = len(cur_inputs)
            bit_pos = 0
            for m in range(1 << n):
                if ((m >> idx) & 1) == val:
                    if (cur_tt >> m) & 1:
                        new_tt |= 1 << bit_pos
                    bit_pos += 1
            cur_inputs.pop(idx)
            cur_tt = new_tt
        else:
            idx += 1

    # 2. Merge duplicate identical inputs
    i = 0
    while i < len(cur_inputs):
        j = i + 1
        while j < len(cur_inputs):
            if cur_inputs[i] == cur_inputs[j]:
                n = len(cur_inputs)
                new_tt = 0
                bit_pos = 0
                for m in range(1 << n):
                    if ((m >> i) & 1) == ((m >> j) & 1):
                        if (cur_tt >> m) & 1:
                            new_tt |= 1 << bit_pos
                        bit_pos += 1
                cur_inputs.pop(j)
                cur_tt = new_tt
            else:
                j += 1
        i += 1

    # 3. Drop variables that do not affect output
    idx = 0
    while idx < len(cur_inputs):
        n = len(cur_inputs)
        stride = 1 << idx
        depends = False
        for m in range(1 << n):
            if (m & stride) == 0:
                if ((cur_tt >> m) & 1) != ((cur_tt >> (m | stride)) & 1):
                    depends = True
                    break
        if not depends:
            new_tt = 0
            bit_pos = 0
            for m in range(1 << n):
                if (m & stride) == 0:
                    if (cur_tt >> m) & 1:
                        new_tt |= 1 << bit_pos
                    bit_pos += 1
            cur_inputs.pop(idx)
            cur_tt = new_tt
        else:
            idx += 1

    return cur_inputs, cur_tt


# ---------------------------------------------------------------------------
# Port Name Resolution
# ---------------------------------------------------------------------------

def _iter_port_bits(port_obj: Dict[str, Any]) -> Iterable[Tuple[int, Any]]:
    bits = port_obj["bits"]
    offset = int(port_obj.get("offset", 0))
    upto = int(port_obj.get("upto", 0))
    n = len(bits)
    for i, net in enumerate(bits):
        bit_idx = (offset + n - 1 - i) if upto else (offset + i)
        yield bit_idx, net


def _match_indexed_name(name: str, prefixes: Tuple[str, ...]) -> Optional[int]:
    for pref in prefixes:
        if name == pref:
            return 0
        m = re.fullmatch(rf"{re.escape(pref)}(?:_?\[?(\d+)\]?)", name)
        if m:
            return int(m.group(1))
    return None


def _resolve_input_pin(port_name: str, bit_idx: int, is_vector: bool) -> Tuple[str, Optional[int]]:
    """Return (category, index) for an input port bit.

    Categories:
      - ("gbus", 0..31)
      - ("clk", None)
      - ("rst_n", None)
      - ("ignore", None)  # unused TT pins like ena, uio_in[7:4]
      - ("error", None)
    """
    lname = port_name.lower()

    if lname in ("clk", "clock") and not is_vector:
        return ("clk", None)
    if lname in ("rst_n", "reset_n", "areset_n") and not is_vector:
        return ("rst_n", None)
    if lname == "ena" and not is_vector:
        return ("ignore", None)

    # Vector or indexed ui_in / ui_in_sync
    if lname in ("ui_in", "ui_in_sync"):
        if 0 <= bit_idx < 8:
            return ("gbus", bit_idx)
        return ("error", None)
    idx = _match_indexed_name(lname, ("ui_in_sync", "ui_in"))
    if idx is not None and (is_vector or re.search(r"\d+$", lname)):
        if 0 <= idx < 8:
            return ("gbus", idx)
        return ("error", None)

    # Vector or indexed uio_in / uio_in_sync
    if lname in ("uio_in", "uio_in_sync"):
        if 0 <= bit_idx < 4:
            return ("gbus", 8 + bit_idx)
        if 4 <= bit_idx < 8 and lname == "uio_in":
            return ("ignore", None)  # Host SPI pins on TT top-level wrapper
        return ("error", None)
    idx = _match_indexed_name(lname, ("uio_in_sync", "uio_in"))
    if idx is not None and (is_vector or re.search(r"\d+$", lname)):
        if 0 <= idx < 4:
            return ("gbus", 8 + idx)
        return ("error", None)

    # l1_q[0..11]
    if lname == "l1_q":
        if 0 <= bit_idx < 12:
            return ("gbus", 12 + bit_idx)
        return ("error", None)
    idx = _match_indexed_name(lname, ("l1_q",))
    if idx is not None and (is_vector or re.search(r"\d+$", lname)):
        if 0 <= idx < 12:
            return ("gbus", 12 + idx)
        return ("error", None)

    # Scalar GBUS[24..31] flags
    scalar_gbus = {
        "pret0_hit": 24,
        "pret1_hit": 25,
        "pret0_half": 26,
        "tx_bit_out": 27,
        "tx_fifo_empty": 28,
        "rx_word_done": 29,
        "stuff_hit": 30,
        "crc_match": 31,
    }
    if lname in scalar_gbus and bit_idx == 0:
        return ("gbus", scalar_gbus[lname])

    return ("error", None)


def _resolve_output_pin(port_name: str, bit_idx: int, is_vector: bool) -> Tuple[str, Optional[int]]:
    """Return (category, index) for an output port bit.

    Categories:
      - ("obus", canonical_name)
      - ("l1_d", 0..11)
      - ("reserved_zero", None)  # uo_out[7:2], uio_out[7:4], uio_oe[7:4]
      - ("error", None)
    """
    lname = port_name.lower()

    if lname == "uo_out":
        if bit_idx == 0:
            return ("obus", "uo_out0")  # type: ignore[return-value]
        if bit_idx == 1:
            return ("obus", "uo_out1")  # type: ignore[return-value]
        if 2 <= bit_idx < 8:
            return ("reserved_zero", None)
        return ("error", None)
    idx = _match_indexed_name(lname, ("uo_out",))
    if idx is not None and (is_vector or re.search(r"\d+$", lname)):
        if idx in (0, 1):
            return ("obus", f"uo_out{idx}")  # type: ignore[return-value]
        return ("error", None)

    if lname == "uio_out":
        if 0 <= bit_idx < 4:
            return ("obus", f"uio_out{bit_idx}")  # type: ignore[return-value]
        if 4 <= bit_idx < 8:
            return ("reserved_zero", None)
        return ("error", None)
    idx = _match_indexed_name(lname, ("uio_out",))
    if idx is not None and (is_vector or re.search(r"\d+$", lname)):
        if 0 <= idx < 4:
            return ("obus", f"uio_out{idx}")  # type: ignore[return-value]
        return ("error", None)

    if lname == "uio_oe":
        if 0 <= bit_idx < 4:
            return ("obus", f"uio_oe{bit_idx}")  # type: ignore[return-value]
        if 4 <= bit_idx < 8:
            return ("reserved_zero", None)
        return ("error", None)
    idx = _match_indexed_name(lname, ("uio_oe",))
    if idx is not None and (is_vector or re.search(r"\d+$", lname)):
        if 0 <= idx < 4:
            return ("obus", f"uio_oe{idx}")  # type: ignore[return-value]
        return ("error", None)

    if lname == "l1_d":
        if 0 <= bit_idx < 12:
            return ("l1_d", bit_idx)
        return ("error", None)
    idx = _match_indexed_name(lname, ("l1_d",))
    if idx is not None and (is_vector or re.search(r"\d+$", lname)):
        if 0 <= idx < 12:
            return ("l1_d", idx)
        return ("error", None)

    scalar_obus = {
        "tx_shift_en",
        "rx_shift_en",
        "rx_sample_bit",
        "crc_step_en",
        "pret0_sync",
        "pret1_sync",
        "morph_req",
        "fifo_evt",
    }
    if lname in scalar_obus and bit_idx == 0:
        return ("obus", lname)  # type: ignore[return-value]

    return ("error", None)


# ---------------------------------------------------------------------------
# Yosys JSON Loader & Netlist Extraction
# ---------------------------------------------------------------------------

def _load_yosys_json(yosys_json: Union[Dict[str, Any], str, Path]) -> Dict[str, Any]:
    if isinstance(yosys_json, (str, Path)):
        p = Path(yosys_json)
        with p.open("r", encoding="utf-8") as fh:
            return json.load(fh)
    if isinstance(yosys_json, dict):
        return yosys_json
    raise MorphCompileError(f"Expected Yosys JSON dict or file path, got {type(yosys_json)}")


def _select_top_module(data: Dict[str, Any], top: Optional[str] = None) -> Tuple[str, Dict[str, Any]]:
    modules = data.get("modules")
    if not isinstance(modules, dict) or not modules:
        raise MorphCompileError("Yosys JSON contains no modules")

    if top is not None:
        if top not in modules:
            raise MorphCompileError(f"Top module '{top}' not found in Yosys JSON")
        return top, modules[top]

    candidates: List[Tuple[str, Dict[str, Any]]] = []
    for name, mod in modules.items():
        attrs = mod.get("attributes", {})
        if name.startswith("$__"):
            continue
        if _parse_int_param(attrs.get("blackbox"), 0) != 0:
            continue
        if _parse_int_param(attrs.get("whitebox"), 0) != 0:
            continue
        if _parse_int_param(attrs.get("abc9_box"), 0) != 0:
            continue
        candidates.append((name, mod))

    if not candidates:
        raise MorphCompileError("No synthesizable top module found in Yosys JSON")

    for name, mod in candidates:
        if _parse_int_param(mod.get("attributes", {}).get("top"), 0) != 0:
            return name, mod

    if len(candidates) == 1:
        return candidates[0]

    # Prefer 'top' if present among multiple non-blackbox modules
    for name, mod in candidates:
        if name == "top":
            return name, mod

    raise MorphCompileError(
        f"Ambiguous Yosys JSON with multiple modules {[n for n, _ in candidates]}; pass --top"
    )


def _net_is_const(net: Any) -> Optional[int]:
    if net == "0":
        return 0
    if net == "1":
        return 1
    if isinstance(net, str):
        raise MorphCompileError(f"Undriven or invalid constant net value {net!r}")
    return None


def _extract_netlist(data: Dict[str, Any], top: Optional[str] = None) -> ParsedNetlist:
    mod_name, mod = _select_top_module(data, top=top)
    ports = mod.get("ports", {})
    cells = mod.get("cells", {})

    gbus_nets: Dict[int, int] = {}
    clk_net: Optional[int] = None
    rst_n_net: Optional[int] = None
    reserved_in_nets: Dict[int, str] = {}
    output_ports: Dict[str, Any] = {}
    explicit_l1_d: Dict[int, Any] = {}
    explicit_l1_q: Dict[int, int] = {}
    reserved_zero_outputs: List[Tuple[str, Any]] = []

    for pname, pobj in ports.items():
        direction = pobj.get("direction")
        is_vector = len(pobj.get("bits", [])) > 1 or "offset" in pobj or "upto" in pobj
        if direction == "input":
            for bit_idx, net in _iter_port_bits(pobj):
                cat, val = _resolve_input_pin(pname, bit_idx, is_vector)
                if cat == "gbus":
                    assert val is not None
                    if isinstance(net, int):
                        gbus_nets[net] = val
                elif cat == "clk":
                    if isinstance(net, int):
                        clk_net = net
                elif cat == "rst_n":
                    if isinstance(net, int):
                        rst_n_net = net
                elif cat == "ignore":
                    if isinstance(net, int):
                        reserved_in_nets[net] = f"{pname}[{bit_idx}]"
                else:
                    raise MorphCompileError(
                        f"Unsupported input port '{pname}[{bit_idx}]' not mapped to MorphFabric GBUS"
                    )
        elif direction == "output":
            for bit_idx, net in _iter_port_bits(pobj):
                cat, val = _resolve_output_pin(pname, bit_idx, is_vector)
                if net == "x":
                    # Unassigned optional output bit (e.g. partial vector assignment)
                    continue
                if cat == "obus":
                    assert isinstance(val, str)
                    output_ports[val] = net
                elif cat == "l1_d":
                    assert isinstance(val, int)
                    explicit_l1_d[val] = net
                elif cat == "reserved_zero":
                    reserved_zero_outputs.append((f"{pname}[{bit_idx}]", net))
                else:
                    raise MorphCompileError(
                        f"Unsupported output port '{pname}[{bit_idx}]' not mapped to MorphFabric OBUS or l1_d"
                    )
        else:
            raise MorphCompileError(f"Unsupported port direction {direction!r} on '{pname}' (use separate input/output/oe)")

    # Record explicit l1_q[k] slot reservations
    for net, gidx in gbus_nets.items():
        if 12 <= gidx < 24:
            explicit_l1_q[gidx - 12] = net

    # Collect raw combinational drivers, buffers, and FFs
    buf_edges: Dict[int, Any] = {}          # out_net -> in_net
    raw_comb_cells: List[Tuple[str, str, Dict[str, Any], Dict[str, Any]]] = []
    raw_dff_cells: List[Tuple[str, str, Dict[str, Any], Dict[str, Any]]] = []

    SINGLE_GATE_TTS: Dict[str, Tuple[List[str], int]] = {
        "$_NOT_": (["A"], 0b01),
        "$_AND_": (["A", "B"], 0b1000),
        "$_NAND_": (["A", "B"], 0b0111),
        "$_OR_": (["A", "B"], 0b1110),
        "$_NOR_": (["A", "B"], 0b0001),
        "$_XOR_": (["A", "B"], 0b0110),
        "$_XNOR_": (["A", "B"], 0b1001),
        "$_ANDNOT_": (["A", "B"], 0b0010),
        "$_ORNOT_": (["A", "B"], 0b1011),
        "$_MUX_": (["A", "B", "S"], 0b11011000),  # S ? B : A
    }

    DFF_TYPES = {
        "$_DFF_P_",
        "$_DFF_PN0_",
        "$_DFF_PP0_",
        "$_DFFE_PP_",
        "$_DFFE_PN_",
        "$_DFFE_PN0P_",
        "$_DFFE_PN0N_",
        "$_SDFF_PN0_",
        "$_SDFF_PP0_",
        "$dff",
        "$adff",
        "$dffe",
        "$sdff",
    }

    for cname, cell in cells.items():
        ctype = cell["type"]
        params = cell.get("parameters", {})
        conns = cell.get("connections", {})

        if ctype in ("$_BUF_", "$buf"):
            a_list = conns.get("A", [])
            y_list = conns.get("Y", [])
            if len(a_list) != len(y_list):
                raise MorphCompileError(f"Buffer cell '{cname}' port width mismatch")
            for a_net, y_net in zip(a_list, y_list):
                if isinstance(y_net, int):
                    if y_net in buf_edges:
                        raise MorphCompileError(f"Multi-driver conflict on net {y_net}")
                    buf_edges[y_net] = a_net
        elif ctype == "$lut" or ctype in SINGLE_GATE_TTS:
            raw_comb_cells.append((cname, ctype, params, conns))
        elif ctype in DFF_TYPES:
            raw_dff_cells.append((cname, ctype, params, conns))
        elif "LATCH" in ctype.upper():
            raise MorphCompileError(f"Latch cell '{cname}' ({ctype}) is not supported in MorphFabric")
        else:
            raise MorphCompileError(
                f"Unsupported Yosys cell '{cname}' of type '{ctype}'. "
                "Synthesize with `synth -lut 4` (no arithmetic/memories/unflattened cells)."
            )

    # Resolve buffer aliases with explicit cycle check
    net_aliases: Dict[int, Any] = {}

    def resolve_alias(net: Any) -> Any:
        if not isinstance(net, int):
            _net_is_const(net)
            return net
        if net in net_aliases:
            return net_aliases[net]
        seen: Set[int] = set()
        cur: Any = net
        path: List[int] = []
        while isinstance(cur, int) and cur in buf_edges:
            if cur in seen:
                raise MorphCompileError("Combinational cycle detected through buffer chain")
            seen.add(cur)
            path.append(cur)
            cur = buf_edges[cur]
        if not isinstance(cur, int):
            _net_is_const(cur)
        for p in path:
            net_aliases[p] = cur
        return cur

    for y_net in list(buf_edges.keys()):
        resolve_alias(y_net)

    # Check reserved outputs (e.g. uo_out[7:2]) are constant 0 if present
    for rname, rnet in reserved_zero_outputs:
        canon = resolve_alias(rnet)
        if canon != "0":
            raise MorphCompileError(
                f"Reserved Tiny Tapeout pin '{rname}' cannot be driven by custom fabric logic (got {canon!r})"
            )

    # Expand and validate DFF cells -> reserve slots & bind Q nets to GBUS[12+k]
    reserved_slots: Set[int] = set(explicit_l1_d.keys())
    next_free_slot = 0

    def alloc_dff_slot() -> int:
        nonlocal next_free_slot
        while next_free_slot < NUM_L1 and next_free_slot in reserved_slots:
            next_free_slot += 1
        if next_free_slot >= NUM_L1:
            raise MorphCompileError("More than 12 flip-flops/L1 macrocells required (exceeds L1 capacity 12)")
        s = next_free_slot
        reserved_slots.add(s)
        next_free_slot += 1
        return s

    expanded_dffs: List[Tuple[str, Any, Any, Optional[Tuple[Any, int]], Optional[Tuple[Any, int, int]], int]] = []
    # Each entry: (name, d_net, q_net, en_info, srst_info, slot)
    #   en_info: (e_net, active_pol) or None
    #   srst_info: (r_net, active_pol, rst_val) or None

    seen_clk_net = clk_net

    def check_clk(c_net: Any, cname: str) -> None:
        nonlocal seen_clk_net
        c_res = resolve_alias(c_net)
        if not isinstance(c_res, int):
            raise MorphCompileError(f"DFF '{cname}' has constant/invalid clock {c_res!r}")
        if seen_clk_net is None:
            seen_clk_net = c_res
        elif c_res != seen_clk_net:
            raise MorphCompileError(f"DFF '{cname}' uses multiple clocks; MorphFabric supports a single clk")

    def check_async_rst(r_net: Any, pol: int, val: int, cname: str) -> None:
        if val != 0:
            raise MorphCompileError(
                f"DFF '{cname}' async reset value is {val}; MorphFabric l1_q only resets to 0"
            )
        r_res = resolve_alias(r_net)
        if pol == 0:
            if r_res == "1":
                return
            if rst_n_net is not None and r_res == rst_n_net:
                return
            raise MorphCompileError(
                f"DFF '{cname}' async reset net {r_res!r} is not global rst_n"
            )
        else:
            if r_res == "0":
                return
            raise MorphCompileError(
                f"DFF '{cname}' active-high async reset is not supported (use negedge rst_n)"
            )

    # Sort DFFs deterministically by name so slot assignment is deterministic
    for cname, ctype, params, conns in sorted(raw_dff_cells, key=lambda x: x[0]):
        if ctype in ("$_DFF_P_", "$_DFF_PN0_", "$_DFF_PP0_", "$_DFFE_PP_", "$_DFFE_PN_", "$_DFFE_PN0P_", "$_DFFE_PN0N_", "$_SDFF_PN0_", "$_SDFF_PP0_"):
            check_clk(conns["C"][0], cname)
            d_net = resolve_alias(conns["D"][0])
            q_net = conns["Q"][0]
            if not isinstance(q_net, int):
                raise MorphCompileError(f"DFF '{cname}' Q output is not a valid net")

            en_info = None
            srst_info = None

            if ctype == "$_DFF_PN0_":
                check_async_rst(conns["R"][0], 0, 0, cname)
            elif ctype == "$_DFF_PP0_":
                check_async_rst(conns["R"][0], 1, 0, cname)
            elif ctype in ("$_DFFE_PP_", "$_DFFE_PN_"):
                pol = 1 if ctype == "$_DFFE_PP_" else 0
                en_info = (resolve_alias(conns["E"][0]), pol)
            elif ctype in ("$_DFFE_PN0P_", "$_DFFE_PN0N_"):
                check_async_rst(conns["R"][0], 0, 0, cname)
                pol = 1 if ctype == "$_DFFE_PN0P_" else 0
                en_info = (resolve_alias(conns["E"][0]), pol)
            elif ctype in ("$_SDFF_PN0_", "$_SDFF_PP0_"):
                pol = 0 if ctype == "$_SDFF_PN0_" else 1
                srst_info = (resolve_alias(conns["R"][0]), pol, 0)

            slot = alloc_dff_slot()
            gbus_nets[q_net] = 12 + slot
            expanded_dffs.append((cname, d_net, q_net, en_info, srst_info, slot))
        else:
            # Word-level $dff, $adff, $dffe, $sdff
            width = _parse_int_param(params.get("WIDTH"), len(conns.get("Q", [])))
            clk_pol = _parse_int_param(params.get("CLK_POLARITY"), 1)
            if clk_pol != 1:
                raise MorphCompileError(f"DFF '{cname}' must trigger on positive clock edge")
            c_key = "CLK" if "CLK" in conns else "C"
            check_clk(conns[c_key][0], cname)
            d_bits = conns["D"]
            q_bits = conns["Q"]
            if len(d_bits) != width or len(q_bits) != width:
                raise MorphCompileError(f"DFF '{cname}' width mismatch")

            en_net = None
            en_pol = 1
            if ctype == "$dffe":
                en_pol = _parse_int_param(params.get("EN_POLARITY"), 1)
                en_net = resolve_alias(conns["EN"][0])

            arst_val_all = _parse_int_param(params.get("ARST_VALUE"), 0)
            arst_pol = _parse_int_param(params.get("ARST_POLARITY"), 0)
            srst_val_all = _parse_int_param(params.get("SRST_VALUE"), 0)
            srst_pol = _parse_int_param(params.get("SRST_POLARITY"), 0)

            for b in range(width):
                d_net = resolve_alias(d_bits[b])
                q_net = q_bits[b]
                if not isinstance(q_net, int):
                    raise MorphCompileError(f"DFF '{cname}[{b}]' Q output is not a valid net")
                en_info = (en_net, en_pol) if en_net is not None else None
                srst_info = None
                if ctype == "$adff":
                    check_async_rst(conns["ARST"][0], arst_pol, (arst_val_all >> b) & 1, f"{cname}[{b}]")
                elif ctype == "$sdff":
                    srst_info = (resolve_alias(conns["SRST"][0]), srst_pol, (srst_val_all >> b) & 1)

                slot = alloc_dff_slot()
                gbus_nets[q_net] = 12 + slot
                expanded_dffs.append((f"{cname}[{b}]", d_net, q_net, en_info, srst_info, slot))

    # Build combinational node table (net_id -> raw node)
    raw_nodes: Dict[int, Tuple[str, List[Any], int]] = {}  # net_id -> (name, in_nets, tt)
    next_synth_net = -1

    def new_synth_net() -> int:
        nonlocal next_synth_net
        nid = next_synth_net
        next_synth_net -= 1
        return nid

    for cname, ctype, params, conns in raw_comb_cells:
        if ctype == "$lut":
            width = _parse_int_param(params.get("WIDTH"), len(conns.get("A", [])))
            if width < 0 or width > 4:
                raise MorphCompileError(f"$lut cell '{cname}' has unsupported WIDTH={width} (must be 1..4)")
            tt = _parse_lut_param(params.get("LUT"), width)
            in_nets = [resolve_alias(a) for a in conns.get("A", [])]
            if len(in_nets) != width:
                raise MorphCompileError(f"$lut cell '{cname}' A width {len(in_nets)} != WIDTH {width}")
            y_net = conns["Y"][0]
            if not isinstance(y_net, int):
                raise MorphCompileError(f"$lut cell '{cname}' Y is not a net")
            if y_net in raw_nodes or y_net in gbus_nets:
                raise MorphCompileError(f"Multi-driver conflict on net {y_net}")
            raw_nodes[y_net] = (cname, in_nets, tt)
        else:
            port_order, tt = SINGLE_GATE_TTS[ctype]
            in_nets = [resolve_alias(conns[p][0]) for p in port_order]
            y_net = conns["Y"][0]
            if not isinstance(y_net, int):
                raise MorphCompileError(f"Cell '{cname}' Y is not a net")
            if y_net in raw_nodes or y_net in gbus_nets:
                raise MorphCompileError(f"Multi-driver conflict on net {y_net}")
            raw_nodes[y_net] = (cname, in_nets, tt)

    # Desugar DFF clock-enable / synchronous-reset muxes into raw_nodes
    dff_raw_d: List[Tuple[str, Any, int, int]] = []
    synth_dff_mux_nets: Set[int] = set()
    for cname, d_net, q_net, en_info, srst_info, slot in expanded_dffs:
        cur_d = d_net
        if en_info is not None:
            e_net, pol = en_info
            # E_active ? D : Q  (inputs: [Q, D, E])
            mux_net = new_synth_net()
            if pol == 1:
                # E=1 -> D, E=0 -> Q: idx=(E<<2)|(D<<1)|Q -> 11001010 = 0xCA
                tt = 0b11001010
            else:
                # E=0 -> D, E=1 -> Q: 10101100 = 0xAC
                tt = 0b10101100
            raw_nodes[mux_net] = (f"{cname}$ce", [q_net, cur_d, e_net], tt)
            synth_dff_mux_nets.add(mux_net)
            cur_d = mux_net
        if srst_info is not None:
            r_net, pol, rst_val = srst_info
            mux_net = new_synth_net()
            # R_active ? rst_val : cur_d (inputs: [cur_d, R])
            if pol == 0 and rst_val == 0:
                tt = 0b1000  # R & cur_d
            elif pol == 1 and rst_val == 0:
                tt = 0b0010  # (~R) & cur_d
            elif pol == 0 and rst_val == 1:
                tt = 0b1011  # (~R) | cur_d
            else:
                tt = 0b1110  # R | cur_d
            raw_nodes[mux_net] = (f"{cname}$srst", [cur_d, r_net], tt)
            synth_dff_mux_nets.add(mux_net)
            cur_d = mux_net
        dff_raw_d.append((cname, cur_d, q_net, slot))

    # Cycle detection across ALL combinational raw_nodes (3-color DFS)
    WHITE, GRAY, BLACK = 0, 1, 2
    color: Dict[int, int] = {}

    def check_cycle(net: Any) -> None:
        if not isinstance(net, int):
            return
        if net in gbus_nets:
            return
        if net not in raw_nodes:
            return
        st = color.get(net, WHITE)
        if st == BLACK:
            return
        if st == GRAY:
            raise MorphCompileError(
                f"Combinational cycle detected involving cell '{raw_nodes[net][0]}' (net {net})"
            )
        color[net] = GRAY
        for inp in raw_nodes[net][1]:
            check_cycle(resolve_alias(inp))
        color[net] = BLACK

    for nid in list(raw_nodes.keys()):
        check_cycle(nid)

    # Convert combinational DAG in topological order with constant/alias simplification
    luts: Dict[int, LutNode] = {}
    net_to_sig: Dict[int, SigRef] = {}
    net_to_lut: Dict[int, int] = {}
    next_lut_id = 0

    def resolve_sig(raw_net: Any, trace_name: str = "port") -> SigRef:
        nonlocal next_lut_id
        net = resolve_alias(raw_net)
        if not isinstance(net, int):
            cval = _net_is_const(net)
            assert cval is not None
            return ("const", cval)
        if net in gbus_nets:
            return ("gbus", gbus_nets[net])
        if net in net_to_sig:
            return net_to_sig[net]
        if seen_clk_net is not None and net == seen_clk_net:
            raise MorphCompileError(f"Clock signal 'clk' cannot be used as combinational data (in {trace_name})")
        if rst_n_net is not None and net == rst_n_net:
            raise MorphCompileError(
                f"Reset signal 'rst_n' is not on GBUS and cannot be used in combinational logic (in {trace_name}); "
                "use async `always @(posedge clk or negedge rst_n)` for flip-flop reset"
            )
        if net in reserved_in_nets:
            raise MorphCompileError(
                f"Reserved pin '{reserved_in_nets[net]}' cannot be used in MorphFabric logic (in {trace_name})"
            )
        if net not in raw_nodes:
            raise MorphCompileError(f"Undriven net {net} referenced by {trace_name}")

        cname, in_nets, tt = raw_nodes[net]
        in_sigs = [resolve_sig(inp, cname) for inp in in_nets]
        simp_inputs, simp_tt = _simplify_tt(in_sigs, tt)

        if len(simp_inputs) == 0:
            sig: SigRef = ("const", simp_tt & 1)
        elif len(simp_inputs) == 1 and simp_tt == 0b10:
            sig = simp_inputs[0]
        else:
            lid = next_lut_id
            next_lut_id += 1
            depth = 1 + max((luts[s[1]].depth if s[0] == "lut" else 0) for s in simp_inputs)
            node = LutNode(
                node_id=lid,
                name=cname,
                inputs=simp_inputs,
                truth_table=simp_tt,
                depth=depth,
            )
            luts[lid] = node
            net_to_lut[net] = lid
            sig = ("lut", lid)

            # Collapse synthetic DFF enable/sync-reset wrapper if its Boolean cone fits in <=4 inputs
            if net in synth_dff_mux_nets and depth > 1:
                sig = _try_collapse_synth_mux(sig, cname)

        net_to_sig[net] = sig
        return sig

    def _collect_frontier(sig: SigRef, stop_at_depth1: bool) -> Optional[List[SigRef]]:
        found: List[SigRef] = []
        seen_sigs: Set[SigRef] = set()

        def walk(s: SigRef) -> bool:
            if s[0] == "const":
                return True
            if s[0] == "gbus" or (stop_at_depth1 and s[0] == "lut" and luts[s[1]].depth <= 1):
                if s not in seen_sigs:
                    seen_sigs.add(s)
                    found.append(s)
                return len(found) <= 4
            assert s[0] == "lut"
            for inp in luts[s[1]].inputs:
                if not walk(inp):
                    return False
            return True

        return found if walk(sig) and len(found) <= 4 else None

    def _eval_sig_over_frontier(sig: SigRef, frontier_vals: Dict[SigRef, int]) -> int:
        if sig[0] == "const":
            return sig[1]
        if sig in frontier_vals:
            return frontier_vals[sig]
        assert sig[0] == "lut"
        node = luts[sig[1]]
        idx = 0
        for j, inp in enumerate(node.inputs):
            idx |= _eval_sig_over_frontier(inp, frontier_vals) << j
        return (node.truth_table >> idx) & 1

    def _try_collapse_synth_mux(sig: SigRef, cname: str) -> SigRef:
        nonlocal next_lut_id
        for stop_d1 in (False, True):
            frontier = _collect_frontier(sig, stop_at_depth1=stop_d1)
            if frontier is None:
                continue
            new_tt = 0
            for m in range(1 << len(frontier)):
                fvals = {f: (m >> j) & 1 for j, f in enumerate(frontier)}
                if _eval_sig_over_frontier(sig, fvals):
                    new_tt |= 1 << m
            c_inputs, c_tt = _simplify_tt(frontier, new_tt)
            if len(c_inputs) == 0:
                return ("const", c_tt & 1)
            if len(c_inputs) == 1 and c_tt == 0b10:
                return c_inputs[0]
            lid = next_lut_id
            next_lut_id += 1
            c_depth = 1 + max((luts[s[1]].depth if s[0] == "lut" else 0) for s in c_inputs)
            luts[lid] = LutNode(
                node_id=lid,
                name=cname,
                inputs=c_inputs,
                truth_table=c_tt,
                depth=c_depth,
            )
            return ("lut", lid)
        return sig

    # Resolve all DFF D-inputs and all output ports
    dffs: List[DffSpec] = []
    for cname, cur_d, q_net, slot in dff_raw_d:
        dsig = resolve_sig(cur_d, cname)
        dffs.append(DffSpec(name=cname, d_sig=dsig, q_net=q_net, slot=slot, explicit=False))

    # Resolve all output ports
    resolved_outputs: Dict[str, SigRef] = {}
    for oname, raw_net in output_ports.items():
        resolved_outputs[oname] = resolve_sig(raw_net, oname)

    resolved_l1_d: Dict[int, SigRef] = {}
    for k, raw_net in explicit_l1_d.items():
        resolved_l1_d[k] = resolve_sig(raw_net, f"l1_d[{k}]")
        q_net = explicit_l1_q.get(k, -1000 - k)
        dffs.append(DffSpec(name=f"l1_d[{k}]", d_sig=resolved_l1_d[k], q_net=q_net, slot=k, explicit=True))

    # Validate depth <= 2 across all LUTs reachable from outputs and DFF D-inputs
    visited_luts: Set[int] = set()

    def check_depth(sig: SigRef) -> None:
        if sig[0] != "lut" or sig[1] in visited_luts:
            return
        visited_luts.add(sig[1])
        node = luts[sig[1]]
        if node.depth > 2:
            raise MorphCompileError(
                f"Combinational LUT depth {node.depth} exceeds maximum allowed depth 2 at '{node.name}'"
            )
        for inp in node.inputs:
            check_depth(inp)

    for osig in resolved_outputs.values():
        check_depth(osig)
    for dff in dffs:
        check_depth(dff.d_sig)

    return ParsedNetlist(
        module_name=mod_name,
        gbus_nets=gbus_nets,
        clk_net=seen_clk_net,
        rst_n_net=rst_n_net,
        reserved_in_nets=reserved_in_nets,
        output_ports=resolved_outputs,
        explicit_l1_d=resolved_l1_d,
        explicit_l1_q=explicit_l1_q,
        luts=luts,
        dffs=dffs,
        net_aliases=net_aliases,
        net_to_lut=net_to_lut,
    )


# ---------------------------------------------------------------------------
# Peripheral Config Parser (`--config`)
# ---------------------------------------------------------------------------

def _pack_config_words(
    config: Optional[Union[Dict[str, Any], str, Path]],
) -> Tuple[Dict[int, int], int, int, Dict[int, int], Dict[str, int], Optional[int]]:
    """Parse optional peripheral config JSON.

    Returns (periph_words: {57..63: val}, l1_xor_en_mask: 12-bit, xor_src: 0/1,
             extra_word_overrides: {51..56: val}, obus_overrides: {name: 0..15},
             l1_ff_en_override: Optional[12-bit]).
    """
    words = dict(DEFAULT_PERIPHERAL_WORDS)
    extra_words: Dict[int, int] = {}
    obus_overrides: Dict[str, int] = {}
    l1_ff_en_override: Optional[int] = None
    l1_xor_en_mask = 0
    if config is None:
        return words, l1_xor_en_mask, 0, extra_words, obus_overrides, l1_ff_en_override

    if isinstance(config, (str, Path)):
        with Path(config).open("r", encoding="utf-8") as fh:
            cfg = json.load(fh)
    elif isinstance(config, dict):
        cfg = config
    else:
        raise MorphCompileError(f"Unsupported config type: {type(config)}")

    if not isinstance(cfg, dict):
        raise MorphCompileError("Config JSON root must be an object")

    # Flatten optional named sections into a lookup dict
    flat: Dict[str, Any] = {}
    for k, v in cfg.items():
        if isinstance(v, dict) and k in ("morph_ctrl", "pret0", "pret1", "pret_cfg", "serial", "serial_cfg", "crc", "crc_cfg", "words", "obus_selectors"):
            if k == "words":
                for wk, wv in v.items():
                    wi = int(wk)
                    if 51 <= wi <= 56:
                        extra_words[wi] = _parse_int_param(wv) & 0xFFFF
                    elif 57 <= wi <= 63:
                        words[wi] = _parse_int_param(wv) & 0xFFFF
                    else:
                        raise MorphCompileError(f"Config word override W[{wi}] out of supported range 51..63")
            elif k == "obus_selectors":
                for oname, osel in v.items():
                    if oname not in OBUS_OUTPUT_NAMES:
                        raise MorphCompileError(f"Unknown OBUS selector '{oname}'")
                    sel_val = _parse_int_param(osel)
                    if not (0 <= sel_val <= 15):
                        raise MorphCompileError(f"OBUS selector '{oname}'={sel_val} out of 4-bit range [0..15]")
                    obus_overrides[oname] = sel_val
            else:
                flat.update(v)
        else:
            flat[k] = v

    def get_field(name: str, default: int, bits: int) -> int:
        if name not in flat:
            return default
        val = _parse_int_param(flat[name])
        max_v = (1 << bits) - 1
        if val < 0 or val > max_v:
            raise MorphCompileError(f"Config field '{name}'={val} out of {bits}-bit range [0..{max_v}]")
        return val

    # Direct word aliases W51..W63
    for widx in range(51, 57):
        for key in (f"W{widx}", f"w{widx}", f"W[{widx}]"):
            if key in flat:
                extra_words[widx] = _parse_int_param(flat[key]) & 0xFFFF
    for widx in range(57, 64):
        for key in (f"W{widx}", f"w{widx}", f"W[{widx}]"):
            if key in flat:
                words[widx] = _parse_int_param(flat[key]) & 0xFFFF

    # W[57]: {tm_period[7:0], xor_src, preserve_state, morph_cond[1:0], tm_mode_en, auto_prefetch, next_ctx[1:0]}
    w57 = words[57]
    next_ctx = get_field("next_ctx", w57 & 0x3, 2)
    auto_prefetch = get_field("auto_prefetch", (w57 >> 2) & 0x1, 1)
    tm_mode_en = get_field("tm_mode_en", (w57 >> 3) & 0x1, 1)
    morph_cond = get_field("morph_cond", (w57 >> 4) & 0x3, 2)
    preserve_state = get_field("preserve_state", (w57 >> 6) & 0x1, 1)
    xor_src = get_field("xor_src", (w57 >> 7) & 0x1, 1)
    tm_period = get_field("tm_period", (w57 >> 8) & 0xFF, 8)
    words[57] = (
        (tm_period << 8)
        | (xor_src << 7)
        | (preserve_state << 6)
        | (morph_cond << 4)
        | (tm_mode_en << 3)
        | (auto_prefetch << 2)
        | next_ctx
    )

    # W[58]: pret0_period[15:0]
    if "pret0_period" in flat:
        words[58] = get_field("pret0_period", words[58], 16)

    # W[59]: {p1_wd_action[1:0], p1_mode[1:0], p1_prescale[3:0], p0_edge_src[1:0], p0_mode[1:0], p0_prescale[3:0]}
    w59 = words[59]
    p0_prescale = get_field("p0_prescale", w59 & 0xF, 4)
    p0_mode = get_field("p0_mode", (w59 >> 4) & 0x3, 2)
    p0_edge_src = get_field("p0_edge_src", (w59 >> 6) & 0x3, 2)
    p1_prescale = get_field("p1_prescale", (w59 >> 8) & 0xF, 4)
    p1_mode = get_field("p1_mode", (w59 >> 12) & 0x3, 2)
    p1_wd_action = get_field("p1_wd_action", (w59 >> 14) & 0x3, 2)
    words[59] = (
        (p1_wd_action << 14)
        | (p1_mode << 12)
        | (p1_prescale << 8)
        | (p0_edge_src << 6)
        | (p0_mode << 4)
        | p0_prescale
    )

    # W[60]: pret1_period[15:0]
    if "pret1_period" in flat:
        words[60] = get_field("pret1_period", words[60], 16)

    # W[61]: {stuff_thresh[2:0], stuff_en, rx_auto, tx_auto, rx_lsb, tx_lsb, rx_len_m1[3:0], tx_len_m1[3:0]}
    w61 = words[61]
    if "tx_len" in flat and "tx_len_m1" not in flat:
        tx_len = _parse_int_param(flat["tx_len"])
        if not (1 <= tx_len <= 16):
            raise MorphCompileError(f"tx_len={tx_len} must be in 1..16")
        flat["tx_len_m1"] = tx_len - 1
    if "rx_len" in flat and "rx_len_m1" not in flat:
        rx_len = _parse_int_param(flat["rx_len"])
        if not (1 <= rx_len <= 16):
            raise MorphCompileError(f"rx_len={rx_len} must be in 1..16")
        flat["rx_len_m1"] = rx_len - 1
    tx_len_m1 = get_field("tx_len_m1", w61 & 0xF, 4)
    rx_len_m1 = get_field("rx_len_m1", (w61 >> 4) & 0xF, 4)
    tx_lsb = get_field("tx_lsb", (w61 >> 8) & 0x1, 1)
    rx_lsb = get_field("rx_lsb", (w61 >> 9) & 0x1, 1)
    tx_auto = get_field("tx_auto", (w61 >> 10) & 0x1, 1)
    rx_auto = get_field("rx_auto", (w61 >> 11) & 0x1, 1)
    stuff_en = get_field("stuff_en", (w61 >> 12) & 0x1, 1)
    stuff_thresh = get_field("stuff_thresh", (w61 >> 13) & 0x7, 3)
    words[61] = (
        (stuff_thresh << 13)
        | (stuff_en << 12)
        | (rx_auto << 11)
        | (tx_auto << 10)
        | (rx_lsb << 9)
        | (tx_lsb << 8)
        | (rx_len_m1 << 4)
        | tx_len_m1
    )

    # W[62]: crc_poly[15:0]
    if "crc_poly" in flat:
        words[62] = get_field("crc_poly", words[62], 16)

    # W[63]: {debug_mux[3:0], sync_bypass[1:0], lfsr_mode, src_tx, reflect, xor_out, init_1, crc_width[4:0]}
    w63 = words[63]
    crc_width = get_field("crc_width", w63 & 0x1F, 5)
    init_1 = get_field("init_1", (w63 >> 5) & 0x1, 1)
    xor_out = get_field("xor_out", (w63 >> 6) & 0x1, 1)
    reflect = get_field("reflect", (w63 >> 7) & 0x1, 1)
    src_tx = get_field("src_tx", (w63 >> 8) & 0x1, 1)
    lfsr_mode = get_field("lfsr_mode", (w63 >> 9) & 0x1, 1)
    sync_bypass = get_field("sync_bypass", (w63 >> 10) & 0x3, 2)
    debug_mux = get_field("debug_mux", (w63 >> 12) & 0xF, 4)
    words[63] = (
        (debug_mux << 12)
        | (sync_bypass << 10)
        | (lfsr_mode << 9)
        | (src_tx << 8)
        | (reflect << 7)
        | (xor_out << 6)
        | (init_1 << 5)
        | crc_width
    )

    if "l1_xor_en" in flat:
        l1_xor_en_mask = get_field("l1_xor_en", 0, 12)
    if "l1_ff_en" in flat:
        l1_ff_en_override = get_field("l1_ff_en", 0, 12)

    return words, l1_xor_en_mask, xor_src, extra_words, obus_overrides, l1_ff_en_override


# ---------------------------------------------------------------------------
# L0 / L1 Allocation & Context Word Packing
# ---------------------------------------------------------------------------

def pack_yosys_json(
    yosys_json: Union[Dict[str, Any], str, Path],
    config: Optional[Union[Dict[str, Any], str, Path]] = None,
    top: Optional[str] = None,
) -> List[int]:
    """Compile a Yosys JSON netlist into 64 16-bit MorphFabric context words."""
    return compile_yosys_json(yosys_json, config=config, top=top).words


def compile_yosys_json(
    yosys_json: Union[Dict[str, Any], str, Path],
    config: Optional[Union[Dict[str, Any], str, Path]] = None,
    top: Optional[str] = None,
) -> CompileResult:
    """Compile a Yosys JSON netlist into a full CompileResult (64 words + mapping info)."""
    data = _load_yosys_json(yosys_json)
    nl = _extract_netlist(data, top=top)
    periph_words, l1_xor_en_mask, _, extra_words, obus_overrides, l1_ff_en_override = _pack_config_words(config)

    # Step 1: Identify L1 slot allocations
    # Map explicit/inferred DFF slots first
    l1_target_sig: Dict[int, SigRef] = {}
    l1_ff_en = [0] * NUM_L1
    l1_desc: Dict[int, str] = {}
    dff_slots: Dict[str, int] = {}

    explicit_q_gbus_to_slot: Dict[int, int] = {}
    inferred_q_gbus_to_slot: Dict[int, int] = {}

    for dff in nl.dffs:
        k = dff.slot
        if k in l1_target_sig:
            raise MorphCompileError(f"Duplicate assignment to L1[{k}]")
        l1_target_sig[k] = dff.d_sig
        dff_slots[dff.name] = k
        if dff.explicit:
            explicit_q_gbus_to_slot[12 + k] = k
            # Check if l1_q[k] is directly used on an OBUS output vs l1_d[k]
            q_used_on_obus = any(
                s == ("gbus", 12 + k) for s in nl.output_ports.values()
            )
            d_used_on_obus = any(
                s == dff.d_sig for s in nl.output_ports.values()
            )
            if q_used_on_obus:
                l1_ff_en[k] = 1
                l1_desc[k] = f"{dff.name} (ff=1)"
            elif d_used_on_obus:
                l1_ff_en[k] = 0
                l1_desc[k] = f"{dff.name} (ff=0, comb OBUS + FF)"
            else:
                l1_ff_en[k] = 1
                l1_desc[k] = f"{dff.name} (ff=1)"
        else:
            inferred_q_gbus_to_slot[12 + k] = k
            l1_ff_en[k] = 1
            l1_desc[k] = f"{dff.name} (ff=1)"

    # Map OBUS output ports -> direct OBUS[12..15], existing L1 slot, or new combinational L1 slot
    obus_selectors: Dict[str, int] = {name: OBUS_CONST_ZERO for name in OBUS_OUTPUT_NAMES}
    comb_sig_to_slot: Dict[SigRef, int] = {}

    # Any DFF slot with l1_ff_en==0 already exposes d_sig on OBUS[k]
    for k, d_sig in l1_target_sig.items():
        if l1_ff_en[k] == 0:
            comb_sig_to_slot.setdefault(d_sig, k)

    free_l1_slots = [k for k in range(NUM_L1) if k not in l1_target_sig]

    def alloc_comb_l1(sig: SigRef, label: str) -> int:
        if sig in comb_sig_to_slot:
            return comb_sig_to_slot[sig]
        if not free_l1_slots:
            raise MorphCompileError(
                f"Required more than {NUM_L1} L1 macrocells while mapping output '{label}'"
            )
        k = free_l1_slots.pop(0)
        l1_target_sig[k] = sig
        l1_ff_en[k] = 0
        l1_desc[k] = f"{label} (ff=0)"
        comb_sig_to_slot[sig] = k
        return k

    # Deterministic order across OBUS output ports
    for out_name in OBUS_OUTPUT_NAMES:
        if out_name not in nl.output_ports:
            continue
        sig: SigRef = nl.output_ports[out_name]
        kind, val = sig
        if kind == "const":
            obus_selectors[out_name] = OBUS_CONST_ONE if val else OBUS_CONST_ZERO
        elif kind == "gbus" and val == 27:  # tx_bit_out
            obus_selectors[out_name] = OBUS_TX_BIT_OUT
        elif kind == "gbus" and val == 26:  # pret0_half
            obus_selectors[out_name] = OBUS_PRET0_HALF
        elif kind == "gbus" and val in inferred_q_gbus_to_slot:
            obus_selectors[out_name] = inferred_q_gbus_to_slot[val]
        elif kind == "gbus" and val in explicit_q_gbus_to_slot and l1_ff_en[explicit_q_gbus_to_slot[val]] == 1:
            obus_selectors[out_name] = explicit_q_gbus_to_slot[val]
        else:
            obus_selectors[out_name] = alloc_comb_l1(sig, out_name)

    # Step 2: Analyze L0 requirements & optimally place depth-1 LUTs
    mandatory_l0_luts: Set[int] = set()
    mandatory_l0_gbus: Set[int] = set()
    flexible_depth1_luts: Set[int] = set()
    l1_direct_depth2_slots: Set[int] = set()

    for k, sig in l1_target_sig.items():
        kind, val = sig
        if kind == "const":
            continue
        if kind == "gbus":
            if val not in GBUS_TO_MBUS_DIRECT:
                mandatory_l0_gbus.add(val)
        elif kind == "lut":
            node = nl.luts[val]
            if node.depth == 2:
                l1_direct_depth2_slots.add(k)
                for ikind, ival in node.inputs:
                    if ikind == "lut":
                        assert nl.luts[ival].depth == 1
                        mandatory_l0_luts.add(ival)
                    elif ikind == "gbus":
                        if ival not in GBUS_TO_MBUS_DIRECT:
                            mandatory_l0_gbus.add(ival)
            elif node.depth == 1:
                flexible_depth1_luts.add(val)

    # A depth-1 LUT already required in L0 for a depth-2 consumer is not flexible
    flexible_depth1_luts -= mandatory_l0_luts

    # Precompute non-MBUS GBUS requirements for each flexible depth-1 LUT
    flex_list = sorted(flexible_depth1_luts)
    flex_gbus_req: Dict[int, Set[int]] = {}
    for lid in flex_list:
        reqs = {
            ival
            for ikind, ival in nl.luts[lid].inputs
            if ikind == "gbus" and ival not in GBUS_TO_MBUS_DIRECT
        }
        flex_gbus_req[lid] = reqs

    # Prune obviously optimal choices before bitmask search:
    # - If flex_gbus_req[lid] <= mandatory_l0_gbus -> put in L1 direct (0 extra L0)
    # - If flex_gbus_req[lid] has >=1 private GBUS input not shared with any other flex LUT -> put in L0 (cost 1 <= cost >=1)
    gbus_freq: Dict[int, int] = {}
    for lid in flex_list:
        for g in flex_gbus_req[lid] - mandatory_l0_gbus:
            gbus_freq[g] = gbus_freq.get(g, 0) + 1

    branch_flex: List[int] = []
    chosen_l0_luts: Set[int] = set(mandatory_l0_luts)
    chosen_l0_gbus: Set[int] = set(mandatory_l0_gbus)

    for lid in flex_list:
        extra = flex_gbus_req[lid] - mandatory_l0_gbus
        if not extra:
            # L1 direct costs 0 extra L0!
            continue
        if any(gbus_freq[g] == 1 for g in extra):
            # Has a unique GBUS signal not shared by any other flexible LUT -> placing in L0 costs 1
            chosen_l0_luts.add(lid)
        else:
            branch_flex.append(lid)

    # Exact bitmask search over remaining branch_flex (at most 12 nodes)
    best_mask = 0
    best_cost = 10**9
    n_branch = len(branch_flex)
    for mask in range(1 << n_branch):
        l0_count = len(chosen_l0_luts)
        extra_gbus: Set[int] = set()
        for bi in range(n_branch):
            lid = branch_flex[bi]
            if (mask >> bi) & 1:
                l0_count += 1
            else:
                extra_gbus |= flex_gbus_req[lid]
        total_cost = l0_count + len(chosen_l0_gbus | extra_gbus)
        if total_cost < best_cost:
            best_cost = total_cost
            best_mask = mask

    for bi in range(n_branch):
        lid = branch_flex[bi]
        if (best_mask >> bi) & 1:
            chosen_l0_luts.add(lid)
        else:
            chosen_l0_gbus |= flex_gbus_req[lid]

    total_l0_needed = len(chosen_l0_luts) + len(chosen_l0_gbus)
    if total_l0_needed > NUM_L0:
        raise MorphCompileError(
            f"Required {total_l0_needed} L0 LUTs ({len(chosen_l0_luts)} logic + "
            f"{len(chosen_l0_gbus)} GBUS pass-throughs), exceeding maximum {NUM_L0}"
        )

    # Step 3: Allocate concrete L0[0..11] slots
    l0_lut_words = [0] * NUM_L0
    l0_sel: List[List[int]] = [[0, 0, 0, 0] for _ in range(NUM_L0)]
    l0_assignments: Dict[int, str] = {}
    lut_to_mbus: Dict[int, int] = {}
    gbus_to_mbus: Dict[int, int] = dict(GBUS_TO_MBUS_DIRECT)

    l0_idx = 0
    # Allocate logic LUTs first
    for lid in sorted(chosen_l0_luts):
        node = nl.luts[lid]
        assert len(node.inputs) <= 4
        for j, (ikind, ival) in enumerate(node.inputs):
            assert ikind == "gbus", "L0 LUT inputs must be GBUS signals"
            l0_sel[l0_idx][j] = ival
        l0_lut_words[l0_idx] = _expand_tt_to_4(node.truth_table, len(node.inputs))
        l0_assignments[l0_idx] = f"LUT {node.name} (width={len(node.inputs)})"
        lut_to_mbus[lid] = l0_idx
        l0_idx += 1

    # Allocate deduplicated GBUS pass-throughs
    for g in sorted(chosen_l0_gbus):
        l0_sel[l0_idx][0] = g
        l0_lut_words[l0_idx] = 0xAAAA  # out = in0
        l0_assignments[l0_idx] = f"PASS {GBUS_NAMES[g]} (GBUS[{g}])"
        gbus_to_mbus[g] = l0_idx
        l0_idx += 1

    l0_used = l0_idx

    # Step 4: Pack L1[0..11] LUTs & XBARs
    l1_lut_words = [0] * NUM_L1
    l1_sel: List[List[int]] = [[0, 0, 0, 0] for _ in range(NUM_L1)]

    def sig_to_mbus(s: SigRef) -> int:
        sk, sv = s
        if sk == "lut":
            return lut_to_mbus[sv]
        if sk == "gbus":
            return gbus_to_mbus[sv]
        raise MorphCompileError(f"Unexpected signal in L1 input: {s!r}")

    for k, sig in sorted(l1_target_sig.items()):
        sk, sv = sig
        if sk == "const":
            l1_lut_words[k] = 0xFFFF if sv else 0x0000
        elif sk == "gbus":
            l1_sel[k][0] = gbus_to_mbus[sv]
            l1_lut_words[k] = 0xAAAA  # BUF(in0)
        elif sk == "lut":
            if sv in lut_to_mbus:
                # L1 acts as pass-through from L0[m]
                l1_sel[k][0] = lut_to_mbus[sv]
                l1_lut_words[k] = 0xAAAA
            else:
                node = nl.luts[sv]
                for j, inp_sig in enumerate(node.inputs):
                    l1_sel[k][j] = sig_to_mbus(inp_sig)
                l1_lut_words[k] = _expand_tt_to_4(node.truth_table, len(node.inputs))

    # Apply optional explicit OBUS selector overrides from config JSON
    for oname, osel in obus_overrides.items():
        obus_selectors[oname] = osel

    # Apply optional explicit l1_ff_en mask override from config JSON
    if l1_ff_en_override is not None:
        for k in range(NUM_L1):
            l1_ff_en[k] = (l1_ff_en_override >> k) & 1

    # Step 5: Emit exact 64 x 16-bit context words
    words = [0] * NUM_WORDS

    # W[0..11]: L0_LUT[0..11]
    for k in range(NUM_L0):
        words[k] = l0_lut_words[k] & 0xFFFF

    # W[12..23]: L1_LUT[0..11]
    for k in range(NUM_L1):
        words[12 + k] = l1_lut_words[k] & 0xFFFF

    # W[24..38]: L0_XBAR[239:0] contiguous
    l0_xbar_bits = 0
    for k in range(NUM_L0):
        for j in range(4):
            sel_val = l0_sel[k][j] & 0x1F
            l0_xbar_bits |= sel_val << (k * 20 + j * 5)
    for m in range(15):
        words[24 + m] = (l0_xbar_bits >> (16 * m)) & 0xFFFF

    # W[39..50]: L1_XBAR[0..11]
    for k in range(NUM_L1):
        words[39 + k] = (
            ((l1_sel[k][3] & 0xF) << 12)
            | ((l1_sel[k][2] & 0xF) << 8)
            | ((l1_sel[k][1] & 0xF) << 4)
            | (l1_sel[k][0] & 0xF)
        )

    # W[51]: {l1_xor_en[3:0], l1_ff_en[11:0]}
    ff_en_mask = sum((bit & 1) << k for k, bit in enumerate(l1_ff_en))
    words[51] = ((l1_xor_en_mask & 0xF) << 12) | (ff_en_mask & 0xFFF)

    # W[52]: {uo_out1_sel[3:0], uo_out0_sel[3:0], l1_xor_en[11:4]}
    words[52] = (
        ((obus_selectors["uo_out1"] & 0xF) << 12)
        | ((obus_selectors["uo_out0"] & 0xF) << 8)
        | ((l1_xor_en_mask >> 4) & 0xFF)
    )

    # W[53]: {uio_out3_sel, uio_out2_sel, uio_out1_sel, uio_out0_sel}
    words[53] = (
        ((obus_selectors["uio_out3"] & 0xF) << 12)
        | ((obus_selectors["uio_out2"] & 0xF) << 8)
        | ((obus_selectors["uio_out1"] & 0xF) << 4)
        | (obus_selectors["uio_out0"] & 0xF)
    )

    # W[54]: {uio_oe3_sel, uio_oe2_sel, uio_oe1_sel, uio_oe0_sel}
    words[54] = (
        ((obus_selectors["uio_oe3"] & 0xF) << 12)
        | ((obus_selectors["uio_oe2"] & 0xF) << 8)
        | ((obus_selectors["uio_oe1"] & 0xF) << 4)
        | (obus_selectors["uio_oe0"] & 0xF)
    )

    # W[55]: {crc_step_en, rx_sample_bit, rx_shift_en, tx_shift_en}
    words[55] = (
        ((obus_selectors["crc_step_en"] & 0xF) << 12)
        | ((obus_selectors["rx_sample_bit"] & 0xF) << 8)
        | ((obus_selectors["rx_shift_en"] & 0xF) << 4)
        | (obus_selectors["tx_shift_en"] & 0xF)
    )

    # W[56]: {fifo_evt, morph_req, pret1_sync, pret0_sync}
    words[56] = (
        ((obus_selectors["fifo_evt"] & 0xF) << 12)
        | ((obus_selectors["morph_req"] & 0xF) << 8)
        | ((obus_selectors["pret1_sync"] & 0xF) << 4)
        | (obus_selectors["pret0_sync"] & 0xF)
    )

    # W[57..63]: peripheral config
    for widx in range(57, 64):
        words[widx] = periph_words[widx] & 0xFFFF

    # Optional explicit raw overrides for W[51..56] (if provided in config JSON)
    for widx, wval in extra_words.items():
        words[widx] = wval & 0xFFFF
    if extra_words:
        # Keep reported obus_selectors synchronized with overridden W[52..56]
        dec_ov = unpack_context(words)
        obus_selectors = dec_ov["obus_selectors"]

    return CompileResult(
        words=words,
        module_name=nl.module_name,
        l0_used=l0_used,
        l1_used=len(l1_target_sig),
        l0_assignments=l0_assignments,
        l1_assignments=l1_desc,
        obus_selectors=obus_selectors,
        dff_slots=dff_slots,
        unpacked=unpack_context(words),
    )


# ---------------------------------------------------------------------------
# Unpacker & Hardware Equivalence Simulator
# ---------------------------------------------------------------------------

def unpack_context(words: Sequence[int]) -> Dict[str, Any]:
    """Decode a 64 x 16-bit context word array into all architectural fields."""
    if len(words) != NUM_WORDS:
        raise ValueError(f"Expected {NUM_WORDS} words, got {len(words)}")
    w = [int(x) & 0xFFFF for x in words]
    for i, x in enumerate(words):
        if int(x) < 0 or int(x) > 0xFFFF:
            raise ValueError(f"Word W[{i}]={x} out of 16-bit unsigned range")

    l0_lut = w[0:12]
    l1_lut = w[12:24]

    l0_xbar_bits = 0
    for m in range(15):
        l0_xbar_bits |= w[24 + m] << (16 * m)
    l0_xbar = [
        [(l0_xbar_bits >> (k * 20 + j * 5)) & 0x1F for j in range(4)]
        for k in range(NUM_L0)
    ]

    l1_xbar = [
        [(w[39 + k] >> (j * 4)) & 0xF for j in range(4)]
        for k in range(NUM_L1)
    ]

    l1_ff_en = [(w[51] >> k) & 1 for k in range(NUM_L1)]
    l1_xor_mask = ((w[52] & 0xFF) << 4) | ((w[51] >> 12) & 0xF)
    l1_xor_en = [(l1_xor_mask >> k) & 1 for k in range(NUM_L1)]

    obus_selectors = {
        "uo_out0": (w[52] >> 8) & 0xF,
        "uo_out1": (w[52] >> 12) & 0xF,
        "uio_out0": (w[53] >> 0) & 0xF,
        "uio_out1": (w[53] >> 4) & 0xF,
        "uio_out2": (w[53] >> 8) & 0xF,
        "uio_out3": (w[53] >> 12) & 0xF,
        "uio_oe0": (w[54] >> 0) & 0xF,
        "uio_oe1": (w[54] >> 4) & 0xF,
        "uio_oe2": (w[54] >> 8) & 0xF,
        "uio_oe3": (w[54] >> 12) & 0xF,
        "tx_shift_en": (w[55] >> 0) & 0xF,
        "rx_shift_en": (w[55] >> 4) & 0xF,
        "rx_sample_bit": (w[55] >> 8) & 0xF,
        "crc_step_en": (w[55] >> 12) & 0xF,
        "pret0_sync": (w[56] >> 0) & 0xF,
        "pret1_sync": (w[56] >> 4) & 0xF,
        "morph_req": (w[56] >> 8) & 0xF,
        "fifo_evt": (w[56] >> 12) & 0xF,
    }

    morph_ctrl = {
        "next_ctx": w[57] & 0x3,
        "auto_prefetch": (w[57] >> 2) & 0x1,
        "tm_mode_en": (w[57] >> 3) & 0x1,
        "morph_cond": (w[57] >> 4) & 0x3,
        "preserve_state": (w[57] >> 6) & 0x1,
        "xor_src": (w[57] >> 7) & 0x1,
        "tm_period": (w[57] >> 8) & 0xFF,
    }

    pret_cfg = {
        "pret0_period": w[58],
        "p0_prescale": w[59] & 0xF,
        "p0_mode": (w[59] >> 4) & 0x3,
        "p0_edge_src": (w[59] >> 6) & 0x3,
        "p1_prescale": (w[59] >> 8) & 0xF,
        "p1_mode": (w[59] >> 12) & 0x3,
        "p1_wd_action": (w[59] >> 14) & 0x3,
        "pret1_period": w[60],
    }

    serial_cfg = {
        "tx_len_m1": w[61] & 0xF,
        "rx_len_m1": (w[61] >> 4) & 0xF,
        "tx_lsb": (w[61] >> 8) & 0x1,
        "rx_lsb": (w[61] >> 9) & 0x1,
        "tx_auto": (w[61] >> 10) & 0x1,
        "rx_auto": (w[61] >> 11) & 0x1,
        "stuff_en": (w[61] >> 12) & 0x1,
        "stuff_thresh": (w[61] >> 13) & 0x7,
    }

    crc_cfg = {
        "crc_poly": w[62],
        "crc_width": w[63] & 0x1F,
        "init_1": (w[63] >> 5) & 0x1,
        "xor_out": (w[63] >> 6) & 0x1,
        "reflect": (w[63] >> 7) & 0x1,
        "src_tx": (w[63] >> 8) & 0x1,
        "lfsr_mode": (w[63] >> 9) & 0x1,
        "sync_bypass": (w[63] >> 10) & 0x3,
        "debug_mux": (w[63] >> 12) & 0xF,
    }

    return {
        "l0_lut": l0_lut,
        "l1_lut": l1_lut,
        "l0_xbar": l0_xbar,
        "l1_xbar": l1_xbar,
        "l1_ff_en": l1_ff_en,
        "l1_xor_en": l1_xor_en,
        "obus_selectors": obus_selectors,
        "morph_ctrl": morph_ctrl,
        "pret_cfg": pret_cfg,
        "serial_cfg": serial_cfg,
        "crc_cfg": crc_cfg,
    }


def eval_unpacked_context(unpacked: Dict[str, Any], gbus: int) -> Tuple[Dict[str, int], List[int]]:
    """Simulate 1 combinational cycle of the unpacked 64-word hardware on a 32-bit GBUS."""
    l0_lut = unpacked["l0_lut"]
    l1_lut = unpacked["l1_lut"]
    l0_xbar = unpacked["l0_xbar"]
    l1_xbar = unpacked["l1_xbar"]
    l1_ff_en = unpacked["l1_ff_en"]
    l1_xor_en = unpacked["l1_xor_en"]
    xor_src = unpacked["morph_ctrl"]["xor_src"]
    obus_sel = unpacked["obus_selectors"]

    # L0 evaluation
    l0_out = [0] * NUM_L0
    for k in range(NUM_L0):
        idx = 0
        for j in range(4):
            bit = (gbus >> l0_xbar[k][j]) & 1
            idx |= bit << j
        l0_out[k] = (l0_lut[k] >> idx) & 1

    # MBUS[15:0] = {tx_bit_out, pret0_hit, uio_in_sync[1:0], l0_out[11:0]}
    mbus = [
        *l0_out,
        (gbus >> 8) & 1,   # MBUS[12] = uio_in_sync[0]
        (gbus >> 9) & 1,   # MBUS[13] = uio_in_sync[1]
        (gbus >> 24) & 1,  # MBUS[14] = pret0_hit
        (gbus >> 27) & 1,  # MBUS[15] = tx_bit_out
    ]

    # L1 evaluation
    pret0_half = (gbus >> 26) & 1
    l1_q = [(gbus >> (12 + k)) & 1 for k in range(NUM_L1)]
    l1_post_xor = [0] * NUM_L1
    l1_out = [0] * NUM_L1
    for k in range(NUM_L1):
        idx = 0
        for j in range(4):
            bit = mbus[l1_xbar[k][j]]
            idx |= bit << j
        lut_out = (l1_lut[k] >> idx) & 1
        if l1_xor_en[k]:
            xor_in = l0_out[k ^ 1] if xor_src else pret0_half
            post_xor = lut_out ^ xor_in
        else:
            post_xor = lut_out
        l1_post_xor[k] = post_xor
        l1_out[k] = l1_q[k] if l1_ff_en[k] else post_xor

    # OBUS[15:0] = {pret0_half, tx_bit_out, 1'b1, 1'b0, l1_out[11:0]}
    tx_bit_out = (gbus >> 27) & 1
    obus = [*l1_out, 0, 1, tx_bit_out, pret0_half]

    outputs = {name: obus[sel] for name, sel in obus_sel.items()}
    return outputs, l1_post_xor


def _build_raw_yosys_evaluator(data: Dict[str, Any], top: Optional[str] = None) -> Dict[str, Any]:
    """Build an independent raw-cell evaluator directly from Yosys JSON (no compiler passes)."""
    _, mod = _select_top_module(data, top=top)
    ports = mod.get("ports", {})
    cells = mod.get("cells", {})

    raw_gbus_inputs: Dict[int, int] = {}
    raw_outputs: Dict[str, Any] = {}
    raw_l1_d: Dict[int, Any] = {}
    explicit_l1_q: Dict[int, int] = {}

    for pname, pobj in ports.items():
        direction = pobj.get("direction")
        is_vector = len(pobj.get("bits", [])) > 1 or "offset" in pobj or "upto" in pobj
        if direction == "input":
            for bit_idx, net in _iter_port_bits(pobj):
                cat, val = _resolve_input_pin(pname, bit_idx, is_vector)
                if cat == "gbus" and isinstance(net, int):
                    assert val is not None
                    raw_gbus_inputs[net] = val
                    if 12 <= val < 24:
                        explicit_l1_q[val - 12] = net
        elif direction == "output":
            for bit_idx, net in _iter_port_bits(pobj):
                if net == "x":
                    continue
                cat, val = _resolve_output_pin(pname, bit_idx, is_vector)
                if cat == "obus":
                    assert isinstance(val, str)
                    raw_outputs[val] = net
                elif cat == "l1_d":
                    assert isinstance(val, int)
                    raw_l1_d[val] = net

    comb_drivers: Dict[int, Tuple[str, List[Any], int]] = {}
    raw_dffs: List[Tuple[str, Any, Any, Optional[Tuple[Any, int]], Optional[Tuple[Any, int, int]]]] = []

    GATE_SPECS: Dict[str, Tuple[List[str], int]] = {
        "$_NOT_": (["A"], 0b01),
        "$_BUF_": (["A"], 0b10),
        "$_AND_": (["A", "B"], 0b1000),
        "$_NAND_": (["A", "B"], 0b0111),
        "$_OR_": (["A", "B"], 0b1110),
        "$_NOR_": (["A", "B"], 0b0001),
        "$_XOR_": (["A", "B"], 0b0110),
        "$_XNOR_": (["A", "B"], 0b1001),
        "$_ANDNOT_": (["A", "B"], 0b0010),
        "$_ORNOT_": (["A", "B"], 0b1011),
        "$_MUX_": (["A", "B", "S"], 0b11011000),
    }

    for cname, cell in sorted(cells.items(), key=lambda x: x[0]):
        ctype = cell["type"]
        params = cell.get("parameters", {})
        conns = cell.get("connections", {})

        if ctype == "$buf":
            for a_net, y_net in zip(conns["A"], conns["Y"]):
                if isinstance(y_net, int):
                    comb_drivers[y_net] = ("$lut", [a_net], 0b10)
        elif ctype == "$lut":
            width = _parse_int_param(params.get("WIDTH"), len(conns.get("A", [])))
            tt = _parse_lut_param(params.get("LUT"), width)
            y_net = conns["Y"][0]
            if isinstance(y_net, int):
                comb_drivers[y_net] = ("$lut", list(conns.get("A", [])), tt)
        elif ctype in GATE_SPECS:
            order, tt = GATE_SPECS[ctype]
            in_nets = [conns[p][0] for p in order]
            y_net = conns["Y"][0]
            if isinstance(y_net, int):
                comb_drivers[y_net] = ("$lut", in_nets, tt)
        elif ctype in ("$_DFF_P_", "$_DFF_PN0_", "$_DFF_PP0_"):
            raw_dffs.append((cname, conns["D"][0], conns["Q"][0], None, None))
        elif ctype in ("$_DFFE_PP_", "$_DFFE_PN_", "$_DFFE_PN0P_", "$_DFFE_PN0N_"):
            pol = 1 if ctype.endswith("P_") else 0
            raw_dffs.append((cname, conns["D"][0], conns["Q"][0], (conns["E"][0], pol), None))
        elif ctype in ("$_SDFF_PN0_", "$_SDFF_PP0_"):
            pol = 0 if "PN0" in ctype else 1
            raw_dffs.append((cname, conns["D"][0], conns["Q"][0], None, (conns["R"][0], pol, 0)))
        elif ctype in ("$dff", "$adff", "$dffe", "$sdff"):
            width = _parse_int_param(params.get("WIDTH"), len(conns.get("Q", [])))
            en_info = None
            if ctype == "$dffe":
                en_info = (conns["EN"][0], _parse_int_param(params.get("EN_POLARITY"), 1))
            srst_pol = _parse_int_param(params.get("SRST_POLARITY"), 0)
            srst_val_all = _parse_int_param(params.get("SRST_VALUE"), 0)
            for b in range(width):
                srst_info = (
                    (conns["SRST"][0], srst_pol, (srst_val_all >> b) & 1)
                    if ctype == "$sdff"
                    else None
                )
                raw_dffs.append((f"{cname}[{b}]", conns["D"][b], conns["Q"][b], en_info, srst_info))

    # Assign nominal slots matching compiler reservation rules
    reserved_slots: Set[int] = set(raw_l1_d.keys())
    nominal_slots: List[int] = []
    next_slot = 0
    for _ in raw_dffs:
        while next_slot < NUM_L1 and next_slot in reserved_slots:
            next_slot += 1
        if next_slot >= NUM_L1:
            raise MorphCompileError("Raw netlist has >12 DFFs during equivalence check")
        nominal_slots.append(next_slot)
        reserved_slots.add(next_slot)
        next_slot += 1

    return {
        "gbus_inputs": raw_gbus_inputs,
        "outputs": raw_outputs,
        "l1_d": raw_l1_d,
        "comb_drivers": comb_drivers,
        "dffs": raw_dffs,
        "nominal_slots": nominal_slots,
    }


def _eval_raw_yosys_with_mapping(
    raw: Dict[str, Any],
    unpacked: Dict[str, Any],
    dff_slots: Sequence[int],
    vectors: Sequence[int],
) -> bool:
    comb_drivers = raw["comb_drivers"]
    gbus_inputs = dict(raw["gbus_inputs"])
    dffs = raw["dffs"]
    for idx, (_, _, q_net, _, _) in enumerate(dffs):
        if isinstance(q_net, int):
            gbus_inputs[q_net] = 12 + dff_slots[idx]

    def eval_net(net: Any, gbus: int, cache: Dict[int, int]) -> int:
        if net == "0":
            return 0
        if net == "1":
            return 1
        if not isinstance(net, int):
            raise MorphCompileError(f"Invalid net {net!r} in simulation")
        if net in gbus_inputs:
            return (gbus >> gbus_inputs[net]) & 1
        if net in cache:
            return cache[net]
        if net not in comb_drivers:
            raise MorphCompileError(f"Undriven net {net} during raw Yosys simulation")
        _, in_nets, tt = comb_drivers[net]
        idx = 0
        for j, inp in enumerate(in_nets):
            idx |= eval_net(inp, gbus, cache) << j
        val = (tt >> idx) & 1
        cache[net] = val
        return val

    for gbus in vectors:
        hw_out, hw_d = eval_unpacked_context(unpacked, gbus)
        cache: Dict[int, int] = {}

        for oname, onet in raw["outputs"].items():
            if hw_out[oname] != eval_net(onet, gbus, cache):
                return False

        for k, dnet in raw["l1_d"].items():
            if hw_d[k] != eval_net(dnet, gbus, cache):
                return False

        for idx, (_, d_net, q_net, en_info, srst_info) in enumerate(dffs):
            slot = dff_slots[idx]
            d_val = eval_net(d_net, gbus, cache)
            if en_info is not None:
                e_net, pol = en_info
                e_val = eval_net(e_net, gbus, cache)
                active = (e_val == pol)
                if not active:
                    d_val = eval_net(q_net, gbus, cache)
            if srst_info is not None:
                r_net, pol, rst_val = srst_info
                r_val = eval_net(r_net, gbus, cache)
                if r_val == pol:
                    d_val = rst_val
            if hw_d[slot] != d_val:
                return False

    return True


def verify_equivalence(
    yosys_json: Union[Dict[str, Any], str, Path],
    words: Sequence[int],
    vectors: int = 1000,
    seed: int = 0x5EED2026,
    top: Optional[str] = None,
) -> bool:
    """Verify bit-exact equivalence between raw Yosys LUT netlist and unpacked 64-word hardware.

    Independently simulates raw Yosys JSON cells against ``unpack_context(words)``
    across ``vectors`` random 32-bit GBUS vectors (checking both combinational OBUS
    outputs and DFF D-inputs / ``l1_d``). Returns True if all vectors match.
    """
    data = _load_yosys_json(yosys_json)
    raw = _build_raw_yosys_evaluator(data, top=top)
    unpacked = unpack_context(words)

    rng = random.Random(seed)
    test_vecs = [rng.getrandbits(32) for _ in range(vectors)]
    if not test_vecs:
        return True

    nominal = raw["nominal_slots"]
    if _eval_raw_yosys_with_mapping(raw, unpacked, nominal, test_vecs[:min(16, len(test_vecs))]):
        return _eval_raw_yosys_with_mapping(raw, unpacked, nominal, test_vecs)

    # Fallback: recover slot permutation if words came from a different L1 DFF slot order
    dffs = raw["dffs"]
    ff_en_slots = {k for k in range(NUM_L1) if unpacked["l1_ff_en"][k] == 1}
    reserved_explicit = set(raw["l1_d"].keys())
    obus_sel = unpacked["obus_selectors"]

    pinned: Dict[int, int] = {}
    used: Set[int] = set(reserved_explicit)
    for idx, (_, _, q_net, _, _) in enumerate(dffs):
        for oname, onet in raw["outputs"].items():
            if onet == q_net and oname in obus_sel:
                sel = obus_sel[oname]
                if sel in ff_en_slots and sel not in used:
                    pinned[idx] = sel
                    used.add(sel)
                    break

    unpinned = [i for i in range(len(dffs)) if i not in pinned]
    avail = sorted(ff_en_slots - used)
    if len(unpinned) == 0 or len(unpinned) > len(avail) or len(unpinned) > 5:
        return False

    for perm in itertools.permutations(avail, len(unpinned)):
        cand = [0] * len(dffs)
        for i, s in pinned.items():
            cand[i] = s
        for i, s in zip(unpinned, perm):
            cand[i] = s
        if _eval_raw_yosys_with_mapping(raw, unpacked, cand, test_vecs[:min(16, len(test_vecs))]):
            return _eval_raw_yosys_with_mapping(raw, unpacked, cand, test_vecs)

    return False


# ---------------------------------------------------------------------------
# Direct Verilog Flow (yowasp-yosys) & Multi-Context SRAM Merge
# ---------------------------------------------------------------------------

def find_yosys_executable(yosys_exe: Optional[Union[str, Path]] = None) -> str:
    if yosys_exe is not None:
        return str(yosys_exe)
    py_dir = Path(sys.executable).resolve().parent
    for cand_name in ("yowasp-yosys.exe", "yowasp-yosys"):
        cand = py_dir / cand_name
        if cand.exists():
            return str(cand)
    which = shutil.which("yowasp-yosys") or shutil.which("yosys")
    if which:
        return which
    raise MorphCompileError("Could not find yowasp-yosys executable; pass --yosys <path>")


def verilog_to_yosys_json(
    verilog_path: Union[str, Path],
    top: Optional[str] = None,
    yosys_exe: Optional[Union[str, Path]] = None,
) -> Dict[str, Any]:
    """Synthesize Verilog via yowasp-yosys (`synth -flatten -lut 4` + DFF legalization) to JSON."""
    vpath = Path(verilog_path).resolve()
    if not vpath.exists():
        raise MorphCompileError(f"Verilog file not found: {vpath}")

    yosys_bin = find_yosys_executable(yosys_exe)
    top_opt = f"-top {top}" if top else "-auto-top"

    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)
        local_v = tmp / vpath.name
        local_v.write_text(vpath.read_text(encoding="utf-8"), encoding="utf-8")
        out_json = tmp / "synth.json"
        script = (
            f"read_verilog {local_v.name}; "
            f"hierarchy -check {top_opt}; "
            f"synth -flatten -noabc; "
            f"dfflegalize -cell $_DFF_P_ 0 -cell $_DFF_PN0_ 0; "
            f"opt -nodffe -nosdff -fast; "
            f"abc -lut 4; "
            f"clean; "
            f"write_json {out_json.name}"
        )
        proc = subprocess.run(
            [yosys_bin, "-q", "-p", script],
            cwd=str(tmp),
            capture_output=True,
            text=True,
        )
        if proc.returncode != 0 or not out_json.exists():
            raise MorphCompileError(
                f"Yosys synthesis failed for {vpath.name} (rc={proc.returncode}):\n"
                f"{proc.stderr.strip() or proc.stdout.strip()}"
            )
        return json.loads(out_json.read_text(encoding="utf-8"))


def compile_verilog(
    verilog_path: Union[str, Path],
    config: Optional[Union[Dict[str, Any], str, Path]] = None,
    top: Optional[str] = None,
    yosys_exe: Optional[Union[str, Path]] = None,
) -> Tuple[CompileResult, Dict[str, Any]]:
    """Compile a Verilog file directly via yowasp-yosys, returning (CompileResult, yosys_json)."""
    yjson = verilog_to_yosys_json(verilog_path, top=top, yosys_exe=yosys_exe)
    res = compile_yosys_json(yjson, config=config, top=top)
    return res, yjson


def build_spi_write_transactions(
    words: Sequence[int],
    base_addr: int = 0,
    max_words_per_tx: int = NUM_WORDS,
) -> List[Dict[str, Any]]:
    """Build ready-to-load Host SPI Mode 0 write transactions (cmd 0x01, Big-Endian).

    Each transaction encodes: [0x01, start_addr, hi0, lo0, hi1, lo1, ...].
    """
    if not (0 <= base_addr < SRAM_WORDS):
        raise MorphCompileError(f"base_addr={base_addr} out of SRAM range 0..{SRAM_WORDS - 1}")
    if max_words_per_tx <= 0:
        raise MorphCompileError(f"max_words_per_tx must be > 0, got {max_words_per_tx}")
    if base_addr + len(words) > SRAM_WORDS:
        raise MorphCompileError(
            f"Transaction spans past SRAM end: base_addr={base_addr}, len={len(words)} > {SRAM_WORDS}"
        )

    txs: List[Dict[str, Any]] = []
    offset = 0
    total = len(words)
    while offset < total:
        chunk = [int(w) & 0xFFFF for w in words[offset : offset + max_words_per_tx]]
        addr = base_addr + offset
        mosi_bytes = [0x01, addr]
        for w in chunk:
            mosi_bytes.append((w >> 8) & 0xFF)
            mosi_bytes.append(w & 0xFF)
        txs.append(
            {
                "cmd": 0x01,
                "start_addr": addr,
                "word_count": len(chunk),
                "mosi_bytes": mosi_bytes,
                "mosi_hex": "".join(f"{b:02x}" for b in mosi_bytes),
            }
        )
        offset += len(chunk)
    return txs


def format_spi_transactions_json(
    words: Sequence[int],
    base_addr: int = 0,
    max_words_per_tx: int = NUM_WORDS,
    label: str = "morphfabric",
) -> Dict[str, Any]:
    """Return a standalone JSON-serializable bundle of SPI 0x01 write transactions."""
    txs = build_spi_write_transactions(words, base_addr=base_addr, max_words_per_tx=max_words_per_tx)
    return {
        "label": label,
        "cmd": "0x01",
        "base_addr": base_addr,
        "total_words": len(words),
        "transaction_count": len(txs),
        "spi_transactions": txs,
    }


def make_default_nop_context() -> List[int]:
    """Return a safe 64-word idle context (all OBUS outputs/OE = 0 via sel=12)."""
    words = [0] * NUM_WORDS
    words[52] = 0xCC00
    words[53] = 0xCCCC
    words[54] = 0xCCCC
    words[55] = 0xCCCC
    words[56] = 0xCCCC
    for widx, val in DEFAULT_PERIPHERAL_WORDS.items():
        words[widx] = val
    return words


def merge_contexts(contexts: Sequence[Sequence[int]]) -> List[int]:
    """Merge 1..4 64-word contexts into a 256-word (4,096-bit) SRAM image."""
    if not (1 <= len(contexts) <= MAX_CONTEXTS):
        raise ValueError(f"merge_contexts expects 1..{MAX_CONTEXTS} contexts, got {len(contexts)}")
    image: List[int] = []
    for idx in range(MAX_CONTEXTS):
        if idx < len(contexts):
            ctx = [int(w) & 0xFFFF for w in contexts[idx]]
            if len(ctx) != NUM_WORDS:
                raise ValueError(f"Context {idx} has {len(ctx)} words (expected {NUM_WORDS})")
            image.extend(ctx)
        else:
            image.extend(make_default_nop_context())
    assert len(image) == SRAM_WORDS
    return image


# ---------------------------------------------------------------------------
# File I/O Helpers (.hex / .mem / .json)
# ---------------------------------------------------------------------------

def load_context_words(path: Union[str, Path]) -> List[int]:
    p = Path(path)
    text = p.read_text(encoding="utf-8").strip()
    if p.suffix.lower() == ".json" or text.startswith("{") or text.startswith("["):
        obj = json.loads(text)
        raw = obj["words"] if isinstance(obj, dict) else obj
        words = [int(x, 16) if isinstance(x, str) else int(x) for x in raw]
    else:
        words = []
        for line in text.splitlines():
            clean = line.split("//")[0].split("#")[0].strip()
            if not clean or clean.startswith("@"):
                continue
            for tok in clean.split():
                words.append(int(tok, 16))
    if len(words) != NUM_WORDS:
        raise ValueError(f"Context file '{p}' has {len(words)} words (expected {NUM_WORDS})")
    return [w & 0xFFFF for w in words]


def write_output(
    out_path: Union[str, Path],
    words: Sequence[int],
    fmt: Optional[str] = None,
    metadata: Optional[Dict[str, Any]] = None,
) -> None:
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    if fmt is None:
        ext = p.suffix.lower()
        if ext in (".mem", ".hex"):
            fmt = ext.lstrip(".")
        elif ext == ".json":
            fmt = "json"
        else:
            fmt = "hex"

    if fmt in ("hex", "mem"):
        p.write_text("\n".join(f"{w & 0xFFFF:04x}" for w in words) + "\n", encoding="utf-8")
    elif fmt == "json":
        payload: Dict[str, Any] = {
            "word_count": len(words),
            "words": [w & 0xFFFF for w in words],
            "words_hex": [f"0x{w & 0xFFFF:04x}" for w in words],
        }
        if metadata:
            payload.update(metadata)
        p.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    else:
        raise ValueError(f"Unsupported output format '{fmt}' (use hex, mem, or json)")


# ---------------------------------------------------------------------------
# CLI Entrypoint
# ---------------------------------------------------------------------------

def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="MorphFabric Gate 0 Compiler Packer (Yosys LUT4 / Verilog -> 64x16b context)",
    )
    src_group = parser.add_mutually_exclusive_group(required=True)
    src_group.add_argument("--json", type=Path, help="Input Yosys JSON netlist (`synth -lut 4; write_json`)")
    src_group.add_argument("--verilog", type=Path, help="Input Verilog file (compiled via yowasp-yosys)")
    src_group.add_argument(
        "--merge",
        nargs="+",
        metavar="CTX",
        help="Merge 1..4 context files (.hex/.mem/.json) into a 256-word SRAM image",
    )

    parser.add_argument("--config", type=Path, help="Optional peripheral configuration JSON (W[51..63], obus_selectors)")
    parser.add_argument("--top", type=str, default=None, help="Top module name (default: auto-detect)")
    parser.add_argument("--yosys", type=Path, default=None, help="Path to yowasp-yosys executable")
    parser.add_argument("--ctx-id", type=int, choices=(0, 1, 2, 3), default=0, help="Target SRAM context slot (0..3) for SPI 0x01 transactions")
    parser.add_argument("--spi-out", type=Path, default=None, help="Optional output path for standalone SPI 0x01 transaction JSON")
    parser.add_argument("--out", type=Path, required=True, help="Output file (.hex, .mem, or .json)")
    parser.add_argument("--format", choices=("hex", "mem", "json"), default=None, help="Override output format")
    parser.add_argument("--vectors", type=int, default=1000, help="Equivalence simulation vector count (default: 1000)")
    parser.add_argument("--no-verify", action="store_true", help="Skip post-pack equivalence verification")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    try:
        if args.merge:
            if len(args.merge) > MAX_CONTEXTS:
                raise MorphCompileError(f"--merge accepts at most {MAX_CONTEXTS} contexts")
            ctx_list: List[Optional[List[int]]] = [None] * MAX_CONTEXTS
            next_slot = 0
            for item in args.merge:
                if ":" in item and not Path(item).exists() and item.split(":", 1)[0].isdigit():
                    slot_str, path_str = item.split(":", 1)
                    slot = int(slot_str)
                    if not (0 <= slot < MAX_CONTEXTS):
                        raise MorphCompileError(f"Context slot {slot} out of range 0..3")
                    ctx_list[slot] = load_context_words(path_str)
                else:
                    while next_slot < MAX_CONTEXTS and ctx_list[next_slot] is not None:
                        next_slot += 1
                    if next_slot >= MAX_CONTEXTS:
                        raise MorphCompileError("Context slots exhausted (max 4)")
                    ctx_list[next_slot] = load_context_words(item)
                    next_slot += 1
            merged: List[int] = []
            for slot in range(MAX_CONTEXTS):
                merged.extend(ctx_list[slot] if ctx_list[slot] is not None else make_default_nop_context())
            spi_txs = build_spi_write_transactions(merged, base_addr=0, max_words_per_tx=NUM_WORDS)
            write_output(
                args.out,
                merged,
                fmt=args.format,
                metadata={"mode": "sram_256x16", "spi_transactions": spi_txs},
            )
            if args.spi_out is not None:
                args.spi_out.parent.mkdir(parents=True, exist_ok=True)
                args.spi_out.write_text(
                    json.dumps(
                        format_spi_transactions_json(
                            merged, base_addr=0, max_words_per_tx=NUM_WORDS, label=args.out.stem
                        ),
                        indent=2,
                    )
                    + "\n",
                    encoding="utf-8",
                )
            print(f"[morph_pack] Merged {len(args.merge)} context(s) -> {args.out} (256 words)")
            return 0

        if args.verilog:
            result, yjson = compile_verilog(
                args.verilog, config=args.config, top=args.top, yosys_exe=args.yosys
            )
        else:
            yjson = _load_yosys_json(args.json)
            result = compile_yosys_json(yjson, config=args.config, top=args.top)

        if not args.no_verify:
            ok = verify_equivalence(yjson, result.words, vectors=args.vectors, top=args.top)
            if not ok:
                raise MorphCompileError("Equivalence verification FAILED against Yosys netlist!")

        base_addr = args.ctx_id * NUM_WORDS
        spi_txs = build_spi_write_transactions(result.words, base_addr=base_addr, max_words_per_tx=NUM_WORDS)
        meta = {
            "module": result.module_name,
            "ctx_id": args.ctx_id,
            "base_addr": base_addr,
            "l0_used": result.l0_used,
            "l1_used": result.l1_used,
            "l0_assignments": result.l0_assignments,
            "l1_assignments": result.l1_assignments,
            "obus_selectors": result.obus_selectors,
            "dff_slots": result.dff_slots,
            "unpacked": result.unpacked,
            "spi_transactions": spi_txs,
        }
        write_output(args.out, result.words, fmt=args.format, metadata=meta)
        if args.spi_out is not None:
            args.spi_out.parent.mkdir(parents=True, exist_ok=True)
            args.spi_out.write_text(
                json.dumps(
                    format_spi_transactions_json(
                        result.words,
                        base_addr=base_addr,
                        max_words_per_tx=NUM_WORDS,
                        label=result.module_name,
                    ),
                    indent=2,
                )
                + "\n",
                encoding="utf-8",
            )
        print(
            f"[morph_pack] Packed '{result.module_name}': "
            f"L0={result.l0_used}/12, L1={result.l1_used}/12, "
            f"verified={not args.no_verify} ({args.vectors} vecs) -> {args.out}"
        )
        return 0
    except MorphCompileError as exc:
        print(f"[morph_pack] ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
