#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: scripts/gate_check.sh [--gate0 | --gate1 | --full]

Options:
  --gate0    Run Gate 0 verification checks (file structure, hygiene, Verilator
             lint, Yosys zero-latch/zero-loop synthesis, manifest/docs check,
             local cocotb RTL simulation, and compiler pytest suite).
  --gate1    Run Gate 1 verification checks (file structure, hygiene, lint &
             Yosys 0-latch/0-SCC, manifest/docs check, compiler + Golden Model
             pytest suites, examples bitstream integrity, and
             test/LOCKED_TESTS.sha256 integrity).
  --full     Run all --gate1 checks plus Yosys ihp-sg13cmos5l cell-count check,
             locked cocotb RTL simulations under both Icarus Verilog and
             Verilator (+verilator+rand+reset+2), and cycle-by-cycle RTL vs.
             Golden Model lockstep verification.
EOF
}

if [[ $# -ne 1 ]]; then
    usage >&2
    exit 2
fi

case "$1" in
    --gate0)
        MODE="gate0"
        ;;
    --gate1)
        MODE="gate1"
        ;;
    --full)
        MODE="full"
        ;;
    *)
        echo "Error: unknown argument '$1'" >&2
        usage >&2
        exit 2
        ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$SCRIPT_DIR"

for pdir in "/root/tt-venv/bin" "/usr/local/bin"; do
    if [[ -d "$pdir" ]]; then
        export PATH="$pdir:$PATH"
    fi
done

TMP_DIR="$(mktemp -d)"
cleanup() {
    rm -rf "$TMP_DIR"
}
trap cleanup EXIT

FAILURES=0

pass() {
    echo "[PASS] $*"
}

fail() {
    echo "[FAIL] $*"
    FAILURES=$((FAILURES + 1))
}

RTL_SOURCES=(
    "src/morph_spi_host.v"
    "src/morph_dma_pingpong.v"
    "src/morph_fabric.v"
    "src/morph_periph.v"
    "src/tt_um_morphfabric.v"
)

echo "=== MorphFabric Verification (mode: --${MODE}, root: ${SCRIPT_DIR}) ==="

# ------------------------------------------------------------------------------
# Check 1 — File Structure & Zero-Trust Hygiene
# ------------------------------------------------------------------------------
check1_ok=1

REQUIRED_FILES=(
    "SPEC.md"
    "info.yaml"
    "docs/info.md"
    "src/config.json"
    "src/pdn_cfg.tcl"
    "src/sram_bb.v"
    "src/morph_spi_host.v"
    "src/morph_dma_pingpong.v"
    "src/morph_fabric.v"
    "src/morph_periph.v"
    "src/tt_um_morphfabric.v"
    "librelane_plugin_sram_pdn.py"
    "odb_stripes.py"
    "trim_sram_lef.py"
    "test/Makefile"
    "test/tb.v"
    "test/test.py"
    ".github/workflows/gds.yaml"
    ".github/workflows/test.yaml"
    ".github/workflows/docs.yaml"
)

if [[ "$MODE" == "gate1" || "$MODE" == "full" ]]; then
    REQUIRED_FILES+=(
        "sim/golden_model.py"
        "sim/test_golden_protocols.py"
        "sim/rtl_lockstep_cocotb.py"
        "test/LOCKED_TESTS.sha256"
        "examples/uart/uart_tx.hex"
        "examples/uart/uart_rx.hex"
        "examples/uart/uart_sram.hex"
        "examples/uart/uart_spi_cmds.json"
        "examples/spi/spi_master.hex"
        "examples/spi/spi_slave.hex"
        "examples/spi/spi_sram.hex"
        "examples/spi/spi_spi_cmds.json"
        "examples/i2c/i2c_master.hex"
        "examples/i2c/i2c_sram.hex"
        "examples/i2c/i2c_spi_cmds.json"
        "examples/morph_demo/phase0_preamble.hex"
        "examples/morph_demo/phase1_payload.hex"
        "examples/morph_demo/morph_demo_sram.hex"
        "examples/morph_demo/morph_demo_spi_cmds.json"
    )
fi

for req_file in "${REQUIRED_FILES[@]}"; do
    if [[ ! -f "$req_file" ]]; then
        echo "  Missing required file: $req_file"
        check1_ok=0
    fi
done

if [[ -d "src" ]]; then
    hygiene_rc=0
    hygiene_hits="$(grep -rnE 'TODO|FIXME|\binitial\b|#[0-9]|\$display' src/ 2>&1)" || hygiene_rc=$?
    if [[ "$hygiene_rc" -eq 0 ]]; then
        echo "  Forbidden pattern (TODO/FIXME/initial/#delay/\$display) found in src/:"
        printf '%s\n' "$hygiene_hits"
        check1_ok=0
    elif [[ "$hygiene_rc" -ne 1 ]]; then
        echo "  Error scanning src/ for hygiene violations:"
        printf '%s\n' "$hygiene_hits"
        check1_ok=0
    fi
fi

lut32_targets=()
for target in "SPEC.md" "docs" "src" "info.yaml" "README.md" "compiler" "sim" "examples"; do
    if [[ -e "$target" ]]; then
        lut32_targets+=("$target")
    fi
done

if [[ "${#lut32_targets[@]}" -gt 0 ]]; then
    lut32_rc=0
    lut32_hits="$(grep -rniE --exclude-dir=__pycache__ '32[[:space:]-]*LUT4?' "${lut32_targets[@]}" 2>&1)" || lut32_rc=$?
    if [[ "$lut32_rc" -eq 0 ]]; then
        echo "  Obsolete '32 LUT4' reference found:"
        printf '%s\n' "$lut32_hits"
        check1_ok=0
    elif [[ "$lut32_rc" -ne 1 ]]; then
        echo "  Error scanning for obsolete '32 LUT4' references:"
        printf '%s\n' "$lut32_hits"
        check1_ok=0
    fi
fi

if [[ -f "src/tt_um_morphfabric.v" ]]; then
    if ! grep -qE '\bRM_IHPSG13_1P_256x16_c2_bm_bist\b' src/tt_um_morphfabric.v; then
        echo "  src/tt_um_morphfabric.v does not instantiate RM_IHPSG13_1P_256x16_c2_bm_bist"
        check1_ok=0
    fi
    if ! grep -qE '\.A_DLY[[:space:]]*\([[:space:]]*1'\''b1[[:space:]]*\)' src/tt_um_morphfabric.v; then
        echo "  src/tt_um_morphfabric.v missing .A_DLY(1'b1) tie-off"
        check1_ok=0
    fi
    if ! grep -qE '\.A_BIST_EN[[:space:]]*\([[:space:]]*1'\''b0[[:space:]]*\)' src/tt_um_morphfabric.v; then
        echo "  src/tt_um_morphfabric.v missing .A_BIST_EN(1'b0) tie-off"
        check1_ok=0
    fi
    if ! grep -qE '\.A_BIST_CLK[[:space:]]*\([[:space:]]*1'\''b0[[:space:]]*\)' src/tt_um_morphfabric.v; then
        echo "  src/tt_um_morphfabric.v missing .A_BIST_CLK(1'b0) tie-off"
        check1_ok=0
    fi
fi

if [[ "$check1_ok" -eq 1 ]]; then
    pass "Check 1 — File Structure & Zero-Trust Hygiene"
else
    fail "Check 1 — File Structure & Zero-Trust Hygiene"
fi

# ------------------------------------------------------------------------------
# Check 2 — Verilator Strict Lint (-Wall; warnings are fatal by default)
# ------------------------------------------------------------------------------
if ! command -v verilator >/dev/null 2>&1; then
    echo "  verilator not found in PATH"
    fail "Check 2 — Verilator Strict Lint (-Wall)"
elif [[ ! -f "src/tt_um_morphfabric.v" || ! -f "src/sram_bb.v" ]]; then
    echo "  Missing RTL sources for Verilator lint"
    fail "Check 2 — Verilator Strict Lint (-Wall)"
else
    verilator_rc=0
    verilator_out="$(verilator --lint-only -Wall --top-module tt_um_morphfabric -v src/sram_bb.v "${RTL_SOURCES[@]}" 2>&1)" || verilator_rc=$?
    if [[ "$verilator_rc" -eq 0 ]] && ! printf '%s\n' "$verilator_out" | grep -qE '^%(Warning|Error)'; then
        vver="$(verilator --version | head -n 1)"
        pass "Check 2 — Verilator Strict Lint (-Wall, 0 warnings, ${vver})"
    else
        printf '%s\n' "$verilator_out"
        fail "Check 2 — Verilator Strict Lint (-Wall)"
    fi
fi

# ------------------------------------------------------------------------------
# Check 3 — Yosys Zero-Latch, Zero-Loop & ihp-sg13cmos5l Cell-Count Check
# ------------------------------------------------------------------------------
if ! command -v yosys >/dev/null 2>&1; then
    echo "  yosys not found in PATH"
    fail "Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check"
elif [[ ! -f "src/tt_um_morphfabric.v" || ! -f "src/sram_bb.v" ]]; then
    echo "  Missing RTL sources for Yosys synthesis check"
    fail "Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check"
else
    yosys_log="$TMP_DIR/yosys.log"
    yosys_rc=0
    LIB_FILE=""
    for cand in \
        "/root/ihp-sg13cmos5l-lib/sg13cmos5l_stdcell_slow_1p08V_125C.lib" \
        "${PDK_ROOT:-/nonexistent}/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_slow_1p08V_125C.lib"; do
        if [[ -f "$cand" ]]; then
            LIB_FILE="$cand"
            break
        fi
    done

    YS_SCRIPT="read_verilog src/sram_bb.v ${RTL_SOURCES[*]}; hierarchy -check -top tt_um_morphfabric; proc; opt; check -assert; scc -expect 0; synth -top tt_um_morphfabric -flatten; scc -expect 0; stat"
    if [[ -n "$LIB_FILE" ]]; then
        YS_SCRIPT="read_verilog src/sram_bb.v ${RTL_SOURCES[*]}; hierarchy -check -top tt_um_morphfabric; proc; opt; check -assert; scc -expect 0; synth -top tt_um_morphfabric -flatten; dfflibmap -liberty ${LIB_FILE}; abc -D 16670 -liberty ${LIB_FILE}; opt_clean -purge; scc -expect 0; stat -liberty ${LIB_FILE}"
    fi

    yosys -p "$YS_SCRIPT" >"$yosys_log" 2>&1 || yosys_rc=$?
    if [[ "$yosys_rc" -ne 0 ]]; then
        tail -n 60 "$yosys_log" || true
        fail "Check 3 — Yosys Synthesis Check (yosys exited $yosys_rc)"
    elif ! grep -q "Found and expected 0 SCCs" "$yosys_log"; then
        tail -n 60 "$yosys_log" || true
        fail "Check 3 — Yosys Synthesis Check (missing 'Found and expected 0 SCCs')"
    else
        stats_rc=0
        stats_summary="$(python3 - "$yosys_log" "$LIB_FILE" <<'PY' 2>&1
import re, sys
log_text = open(sys.argv[1], "r", encoding="utf-8", errors="replace").read()
lib_used = bool(sys.argv[2])

# Extract final tt_um_morphfabric statistics block
idx = log_text.rfind("=== tt_um_morphfabric ===")
if idx == -1:
    raise AssertionError("Missing '=== tt_um_morphfabric ===' stat block")
blk = log_text[idx:]

# Verify zero latch cells in the final synthesized netlist (handles Yosys 0.33 and 0.71 formats)
latch_hits = re.findall(r"^\s*(?:\d+\s+\S+\s+(\$dlatch|\$adlatch|\$_DLATCH_|sg13cmos5l_dl\S*)|(\$dlatch|\$adlatch|\$_DLATCH_|sg13cmos5l_dl\S*)\s+\d+)\s*$", blk, re.M)
assert not latch_hits, f"Latch cell(s) present in final netlist: {latch_hits}"

m_sram = re.search(r"^\s*(\d+)\s+\S+\s+RM_IHPSG13_1P_256x16_c2_bm_bist\s*$", blk, re.M)
if not m_sram:
    m_sram = re.search(r"^\s*RM_IHPSG13_1P_256x16_c2_bm_bist\s+(\d+)\s*$", blk, re.M)
assert m_sram and int(m_sram.group(1)) == 1, f"Expected 1 SRAM macro, got {m_sram.group(1) if m_sram else '0'}"

m_cells = re.search(r"^\s*(\d+)\s+\S+\s+cells\s*$", blk, re.M)
if not m_cells:
    m_cells = re.search(r"Number of cells:\s+(\d+)", blk)
total_cells = int(m_cells.group(1)) if m_cells else -1
std_cells = total_cells - 1 if total_cells > 0 else -1

m_area = re.search(r"Chip area for module '\\tt_um_morphfabric':\s+([0-9.]+)", blk)
area_str = f", area={float(m_area.group(1)):.1f} um^2" if m_area else ""

if lib_used:
    assert 0 < std_cells < 18000, f"Standard-cell budget exceeded: {std_cells} >= 18000"
    print(f"0 SCCs, 0 latches, {std_cells} std cells + 1 SRAM macro{area_str} (ihp-sg13cmos5l)")
else:
    print(f"0 SCCs, 0 latches, {std_cells} generic cells + 1 SRAM macro (no .lib found)")
PY
)" || stats_rc=$?
        if [[ "$stats_rc" -eq 0 ]]; then
            pass "Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (${stats_summary})"
        else
            printf '%s\n' "$stats_summary"
            tail -n 40 "$yosys_log" || true
            fail "Check 3 — Yosys Synthesis Check (stats/budget failed)"
        fi
    fi
fi

# ------------------------------------------------------------------------------
# Check 4 — Tiny Tapeout Docs & Manifest Check
# ------------------------------------------------------------------------------
check4_ok=1
TT_TOOL=""
if [[ -f "./tt/tt_tool.py" ]]; then
    TT_TOOL="./tt/tt_tool.py"
elif [[ -f "/root/tt-support-tools/tt_tool.py" ]]; then
    TT_TOOL="/root/tt-support-tools/tt_tool.py"
elif [[ -f "/tmp/tt-support-tools/tt_tool.py" ]]; then
    TT_TOOL="/tmp/tt-support-tools/tt_tool.py"
fi

if ! command -v python3 >/dev/null 2>&1; then
    echo "  python3 not found in PATH"
    check4_ok=0
else
    if [[ -n "$TT_TOOL" ]]; then
        tt_rc=0
        tt_out="$(python3 "$TT_TOOL" --pdk ihp-sg13cmos5l --check-docs 2>&1)" || tt_rc=$?
        if [[ "$tt_rc" -ne 0 ]]; then
            echo "  tt_tool.py --check-docs failed:"
            printf '%s\n' "$tt_out"
            check4_ok=0
        fi
    else
        echo "  [INFO] tt_tool.py not found; skipping --check-docs"
    fi

    if [[ ! -f "info.yaml" ]]; then
        echo "  Missing info.yaml"
        check4_ok=0
    else
        yaml_rc=0
        yaml_out="$(python3 - <<'PY' 2>&1
import yaml

with open("info.yaml", "r", encoding="utf-8") as f:
    data = yaml.safe_load(f)

if not isinstance(data, dict) or "project" not in data or not isinstance(data["project"], dict):
    raise AssertionError("info.yaml missing top-level 'project' mapping")

proj = data["project"]
assert proj.get("tiles") == "8x4", f"expected tiles == '8x4', got {proj.get('tiles')!r}"
assert proj.get("top_module") == "tt_um_morphfabric", (
    f"expected top_module == 'tt_um_morphfabric', got {proj.get('top_module')!r}"
)
expected_sources = [
    "tt_um_morphfabric.v",
    "morph_spi_host.v",
    "morph_dma_pingpong.v",
    "morph_fabric.v",
    "morph_periph.v",
    "sram_bb.v",
]
assert proj.get("source_files") == expected_sources, (
    f"expected source_files == {expected_sources!r}, got {proj.get('source_files')!r}"
)
PY
)" || yaml_rc=$?
        if [[ "$yaml_rc" -ne 0 ]]; then
            echo "  info.yaml manifest validation failed:"
            printf '%s\n' "$yaml_out"
            check4_ok=0
        fi
    fi
fi

if [[ "$check4_ok" -eq 1 ]]; then
    pass "Check 4 — Tiny Tapeout Docs & Manifest Check"
else
    fail "Check 4 — Tiny Tapeout Docs & Manifest Check"
fi

# ------------------------------------------------------------------------------
# Check 5 — Local cocotb RTL Simulation
# ------------------------------------------------------------------------------
run_cocotb_sim() {
    local sim_name="$1"
    local extra_args="${2:-}"
    local log_file="$TMP_DIR/cocotb_${sim_name}_${extra_args//[^a-zA-Z0-9]/_}.log"
    local sim_rc=0
    if [[ -n "$extra_args" ]]; then
        (make -C test clean SIM="$sim_name" && PYTHONPATH="$SCRIPT_DIR" make -C test SIM="$sim_name" $extra_args) >"$log_file" 2>&1 || sim_rc=$?
    else
        (make -C test clean SIM="$sim_name" && make -C test SIM="$sim_name") >"$log_file" 2>&1 || sim_rc=$?
    fi
    if [[ "$sim_rc" -ne 0 ]]; then
        tail -n 60 "$log_file" || true
        return 1
    fi
    if [[ ! -f "test/results.xml" ]]; then
        tail -n 40 "$log_file" || true
        return 1
    fi
    if ! python3 -m cocotb_tools.check_results test/results.xml >"$TMP_DIR/chk_${sim_name}.log" 2>&1; then
        tail -n 40 "$log_file" || true
        cat "$TMP_DIR/chk_${sim_name}.log" || true
        return 1
    fi
    return 0
}

if [[ "$MODE" == "gate1" ]]; then
    echo "[INFO] Check 5 — cocotb RTL Simulation skipped (--gate1 mode)"
elif [[ "$MODE" == "gate0" ]]; then
    if ! command -v iverilog >/dev/null 2>&1 || ! command -v cocotb-config >/dev/null 2>&1; then
        fail "Check 5 — Local cocotb RTL Simulation (missing iverilog/cocotb-config)"
    elif run_cocotb_sim "icarus"; then
        pass "Check 5 — Local cocotb RTL Simulation (icarus)"
    else
        fail "Check 5 — Local cocotb RTL Simulation (icarus)"
    fi
else
    # --full: Run BOTH Icarus Verilog AND Verilator (+verilator+rand+reset+2)
    sim_ok=1
    if ! command -v iverilog >/dev/null 2>&1 || ! command -v cocotb-config >/dev/null 2>&1; then
        echo "  Missing iverilog and/or cocotb-config"
        sim_ok=0
    elif ! run_cocotb_sim "icarus"; then
        echo "  cocotb SIM=icarus failed"
        sim_ok=0
    fi
    if ! command -v verilator >/dev/null 2>&1; then
        echo "  Missing verilator"
        sim_ok=0
    elif ! run_cocotb_sim "verilator"; then
        echo "  cocotb SIM=verilator (+verilator+rand+reset+2) failed"
        sim_ok=0
    fi
    if [[ "$sim_ok" -eq 1 ]]; then
        pass "Check 5 — Local cocotb RTL Simulation (icarus + verilator +verilator+rand+reset+2)"
    else
        fail "Check 5 — Local cocotb RTL Simulation (icarus + verilator)"
    fi
fi

# ------------------------------------------------------------------------------
# Check 6 — Python Verification Suites (compiler/tests + Golden Model)
# ------------------------------------------------------------------------------
check6_ok=1
if command -v python3 >/dev/null 2>&1 && python3 -m pytest --version >/dev/null 2>&1; then
    if [[ -d "compiler/tests" ]]; then
        comp_log="$TMP_DIR/pytest_compiler.log"
        if python3 -m pytest compiler/tests -v >"$comp_log" 2>&1; then
            comp_sum="$(tail -n 1 "$comp_log")"
            pass "Check 6a — Compiler Regression Tests (${comp_sum})"
        else
            tail -n 40 "$comp_log" || true
            fail "Check 6a — Compiler Regression Tests"
            check6_ok=0
        fi
    fi

    if [[ "$MODE" == "gate1" || "$MODE" == "full" ]]; then
        gold_log="$TMP_DIR/pytest_golden.log"
        if python3 -m pytest sim/test_golden_protocols.py -v >"$gold_log" 2>&1; then
            gold_sum="$(tail -n 1 "$gold_log")"
            pass "Check 6b — Golden Model Protocol Tests (${gold_sum})"
        else
            tail -n 50 "$gold_log" || true
            fail "Check 6b — Golden Model Protocol Tests"
            check6_ok=0
        fi
    fi
else
    echo "  pytest not found in PATH"
    fail "Check 6 — Python Verification Suites (pytest missing)"
    check6_ok=0
fi

# ------------------------------------------------------------------------------
# Check 7 — Examples Bitstream Integrity (--gate1 and --full)
# ------------------------------------------------------------------------------
if [[ "$MODE" == "gate1" || "$MODE" == "full" ]]; then
    ex_rc=0
    ex_out="$(python3 - <<'PY' 2>&1
import json
from pathlib import Path

ctx_files = [
    "examples/uart/uart_tx",
    "examples/uart/uart_rx",
    "examples/spi/spi_master",
    "examples/spi/spi_slave",
    "examples/i2c/i2c_master",
    "examples/morph_demo/phase0_preamble",
    "examples/morph_demo/phase1_payload",
]
for stem in ctx_files:
    hp = Path(f"{stem}.hex")
    jp = Path(f"{stem}.json")
    hwords = [int(ln.strip(), 16) for ln in hp.read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert len(hwords) == 64, f"{hp}: expected 64 words, got {len(hwords)}"
    assert all(0 <= w <= 0xFFFF for w in hwords), f"{hp}: word out of 16-bit range"
    jobj = json.loads(jp.read_text(encoding="utf-8"))
    assert jobj["word_count"] == 64 and jobj["words"] == hwords, f"{jp}: mismatch with {hp}"
    assert jobj["l0_used"] <= 12 and jobj["l1_used"] <= 12, f"{jp}: LUT overflow"

sram_suites = [
    ("examples/uart/uart_sram", "examples/uart/uart_spi_cmds.json"),
    ("examples/spi/spi_sram", "examples/spi/spi_spi_cmds.json"),
    ("examples/i2c/i2c_sram", "examples/i2c/i2c_spi_cmds.json"),
    ("examples/morph_demo/morph_demo_sram", "examples/morph_demo/morph_demo_spi_cmds.json"),
]
for stem, spi_path in sram_suites:
    hp = Path(f"{stem}.hex")
    jp = Path(f"{stem}.json")
    sp = Path(spi_path)
    hwords = [int(ln.strip(), 16) for ln in hp.read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert len(hwords) == 256, f"{hp}: expected 256 words, got {len(hwords)}"
    jobj = json.loads(jp.read_text(encoding="utf-8"))
    assert jobj["word_count"] == 256 and jobj["words"] == hwords, f"{jp}: mismatch with {hp}"
    sobj = json.loads(sp.read_text(encoding="utf-8"))
    txs = sobj["spi_transactions"]
    assert len(txs) == 4, f"{sp}: expected 4 burst transactions, got {len(txs)}"
    reconstructed = []
    for tx in txs:
        mb = tx["mosi_bytes"]
        assert mb[0] == 0x01 and tx["cmd"] == 0x01
        wc = tx["word_count"]
        assert len(mb) == 2 + 2 * wc
        for i in range(wc):
            reconstructed.append((mb[2 + 2 * i] << 8) | mb[3 + 2 * i])
    assert reconstructed == hwords, f"{sp}: SPI 0x01 payload mismatch with {hp}"

print("Verified 7x 64-word contexts, 4x 256-word SRAM images, and 4x SPI 0x01 bundles.")
PY
)" || ex_rc=$?
    if [[ "$ex_rc" -eq 0 ]]; then
        pass "Check 7 — Examples Bitstream Integrity (${ex_out})"
    else
        printf '%s\n' "$ex_out"
        fail "Check 7 — Examples Bitstream Integrity"
    fi
else
    echo "[INFO] Check 7 — Examples Bitstream Integrity skipped (--gate0 mode)"
fi

# ------------------------------------------------------------------------------
# Check 8 — Test-Lock Integrity (`test/LOCKED_TESTS.sha256`, --gate1 and --full)
# ------------------------------------------------------------------------------
if [[ "$MODE" == "gate1" || "$MODE" == "full" ]]; then
    if [[ ! -f "test/LOCKED_TESTS.sha256" ]]; then
        echo "  Missing test/LOCKED_TESTS.sha256"
        fail "Check 8 — Test-Lock Integrity"
    elif ! command -v sha256sum >/dev/null 2>&1; then
        echo "  sha256sum not found in PATH"
        fail "Check 8 — Test-Lock Integrity"
    else
        lock_ok=1
        sha_rc=0
        sha_out="$(sha256sum -c test/LOCKED_TESTS.sha256 2>&1)" || sha_rc=$?
        if [[ "$sha_rc" -ne 0 ]]; then
            printf '%s\n' "$sha_out"
            lock_ok=0
        fi
        expected_list="$TMP_DIR/expected_locked.txt"
        {
            echo "sim/golden_model.py"
            find test -type f \
                ! -name 'LOCKED_TESTS.sha256' \
                ! -name 'results.xml' \
                ! -name '*.fst' \
                ! -name '*.pyc' \
                ! -path 'test/sim_build/*' \
                ! -path 'test/__pycache__/*'
        } | LC_ALL=C sort >"$expected_list"
        actual_list="$TMP_DIR/actual_locked.txt"
        awk '{print $2}' test/LOCKED_TESTS.sha256 | LC_ALL=C sort >"$actual_list"
        if ! diff -u "$expected_list" "$actual_list" >"$TMP_DIR/lock_diff.txt"; then
            echo "  LOCKED_TESTS.sha256 file list mismatch:"
            cat "$TMP_DIR/lock_diff.txt"
            lock_ok=0
        fi
        if [[ "$lock_ok" -eq 1 ]]; then
            nlocked="$(wc -l <"$actual_list" | tr -d ' ')"
            pass "Check 8 — Test-Lock Integrity (${nlocked} files verified)"
        else
            fail "Check 8 — Test-Lock Integrity"
        fi
    fi
else
    echo "[INFO] Check 8 — Test-Lock Integrity skipped (--gate0 mode)"
fi

# ------------------------------------------------------------------------------
# Check 9 — Bit-Exact Cycle-by-Cycle RTL vs Golden Model Lockstep (--full)
# ------------------------------------------------------------------------------
if [[ "$MODE" == "full" ]]; then
    if run_cocotb_sim "icarus" "COCOTB_TEST_MODULES=sim.rtl_lockstep_cocotb"; then
        pass "Check 9 — Bit-Exact RTL vs Golden Model Lockstep (uart, spi, i2c, morph_demo)"
    else
        fail "Check 9 — Bit-Exact RTL vs Golden Model Lockstep"
    fi
    rm -rf test/sim_build test/results.xml test/*.fst test/__pycache__ sim/__pycache__
else
    echo "[INFO] Check 9 — RTL vs Golden Model Lockstep skipped (--${MODE} mode)"
fi

echo "================================================================================"
if [[ "$FAILURES" -eq 0 ]]; then
    echo "[PASS] MorphFabric verification succeeded (--${MODE})"
    exit 0
else
    echo "[FAIL] MorphFabric verification failed with ${FAILURES} failing check(s) (--${MODE})"
    exit 1
fi
