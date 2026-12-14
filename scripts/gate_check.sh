#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: scripts/gate_check.sh [--gate0 | --full]

Options:
  --gate0    Run Gate 0 verification checks (file structure, hygiene, Verilator
             lint, Yosys zero-latch/zero-loop synthesis, manifest/docs check,
             local cocotb RTL simulation, and compiler pytest suite).
  --full     Run all --gate0 checks plus test-lock integrity verification
             against test/LOCKED_TESTS.sha256.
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

if [[ -d "/root/tt-venv/bin" ]]; then
    export PATH="/root/tt-venv/bin:$PATH"
fi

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

for req_file in "${REQUIRED_FILES[@]}"; do
    if [[ ! -f "$req_file" ]]; then
        echo "  Missing required file: $req_file"
        check1_ok=0
    fi
done

if [[ -d "src" ]]; then
    hygiene_rc=0
    hygiene_hits="$(grep -rnE 'TODO|FIXME|\binitial\b|#[0-9]' src/ 2>&1)" || hygiene_rc=$?
    if [[ "$hygiene_rc" -eq 0 ]]; then
        echo "  Forbidden pattern (TODO/FIXME/initial/#delay) found in src/:"
        printf '%s\n' "$hygiene_hits"
        check1_ok=0
    elif [[ "$hygiene_rc" -ne 1 ]]; then
        echo "  Error scanning src/ for hygiene violations:"
        printf '%s\n' "$hygiene_hits"
        check1_ok=0
    fi
fi

lut32_targets=()
for target in "SPEC.md" "docs" "src" "info.yaml" "README.md" "compiler"; do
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
# Check 2 — Verilator Strict Lint (-Wall, warnings are fatal by default)
# ------------------------------------------------------------------------------
if ! command -v verilator >/dev/null 2>&1; then
    echo "  verilator not found in PATH"
    fail "Check 2 — Verilator Strict Lint (-Wall)"
elif [[ ! -f "src/tt_um_morphfabric.v" || ! -f "src/sram_bb.v" ]]; then
    echo "  Missing RTL sources for Verilator lint"
    fail "Check 2 — Verilator Strict Lint (-Wall)"
else
    verilator_rc=0
    verilator_out="$(verilator --lint-only -Wall --top-module tt_um_morphfabric -v src/sram_bb.v src/tt_um_morphfabric.v 2>&1)" || verilator_rc=$?
    if [[ "$verilator_rc" -eq 0 ]]; then
        pass "Check 2 — Verilator Strict Lint (-Wall)"
    else
        printf '%s\n' "$verilator_out"
        fail "Check 2 — Verilator Strict Lint (-Wall)"
    fi
fi

# ------------------------------------------------------------------------------
# Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check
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
    yosys -p "read_verilog src/tt_um_morphfabric.v src/sram_bb.v; hierarchy -check -top tt_um_morphfabric; proc; opt; check -assert; scc -expect 0; synth -top tt_um_morphfabric; stat" >"$yosys_log" 2>&1 || yosys_rc=$?
    if [[ "$yosys_rc" -ne 0 ]]; then
        tail -n 60 "$yosys_log" || true
        fail "Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (yosys exited $yosys_rc)"
    elif ! grep -q "Found and expected 0 SCCs" "$yosys_log"; then
        tail -n 60 "$yosys_log" || true
        fail "Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (missing 'Found and expected 0 SCCs')"
    elif grep -qE '(\$dlatch|\$adlatch|\$_DLATCH_)' "$yosys_log"; then
        echo "  Latch cell(s) detected in Yosys synthesis:"
        grep -nE '(\$dlatch|\$adlatch|\$_DLATCH_)' "$yosys_log" || true
        fail "Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (latch detected)"
    else
        pass "Check 3 — Yosys Zero-Latch, Zero-Loop & Synthesis Check (0 SCCs, 0 latches)"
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
        echo "  [INFO] tt_tool.py not found at ./tt/tt_tool.py, /root/tt-support-tools/tt_tool.py, or /tmp/tt-support-tools/tt_tool.py; skipping --check-docs"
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
expected_sources = ["tt_um_morphfabric.v", "sram_bb.v"]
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
if ! command -v iverilog >/dev/null 2>&1 || ! command -v cocotb-config >/dev/null 2>&1; then
    echo "  Missing required RTL simulation tools: iverilog and/or cocotb-config"
    fail "Check 5 — Local cocotb RTL Simulation"
elif ! command -v make >/dev/null 2>&1 || ! command -v python3 >/dev/null 2>&1; then
    echo "  Missing required build/verification tools: make and/or python3"
    fail "Check 5 — Local cocotb RTL Simulation"
elif [[ ! -f "test/Makefile" ]]; then
    echo "  Missing test/Makefile"
    fail "Check 5 — Local cocotb RTL Simulation"
else
    sim_log="$TMP_DIR/cocotb.log"
    sim_rc=0
    (make -C test clean && make -C test) >"$sim_log" 2>&1 || sim_rc=$?
    if [[ "$sim_rc" -ne 0 ]]; then
        cat "$sim_log"
        fail "Check 5 — Local cocotb RTL Simulation (make failed with exit $sim_rc)"
    elif [[ ! -f "test/results.xml" ]]; then
        cat "$sim_log"
        fail "Check 5 — Local cocotb RTL Simulation (test/results.xml missing)"
    else
        chk_rc=0
        chk_out="$(python3 -m cocotb_tools.check_results test/results.xml 2>&1)" || chk_rc=$?
        if [[ "$chk_rc" -eq 0 ]]; then
            pass "Check 5 — Local cocotb RTL Simulation"
        else
            cat "$sim_log"
            printf '%s\n' "$chk_out"
            fail "Check 5 — Local cocotb RTL Simulation (check_results failed)"
        fi
    fi
fi

# ------------------------------------------------------------------------------
# Check 6 — Compiler Regression Tests
# ------------------------------------------------------------------------------
if [[ -d "compiler/tests" ]]; then
    if command -v python3 >/dev/null 2>&1 && python3 -m pytest --version >/dev/null 2>&1; then
        pytest_rc=0
        pytest_out="$(python3 -m pytest compiler/tests -q 2>&1)" || pytest_rc=$?
        if [[ "$pytest_rc" -eq 0 ]]; then
            summary_line="$(printf '%s\n' "$pytest_out" | tail -n 1)"
            pass "Check 6 — Compiler Regression Tests (${summary_line})"
        else
            printf '%s\n' "$pytest_out"
            fail "Check 6 — Compiler Regression Tests"
        fi
    else
        echo "  [INFO] pytest not available; skipping compiler/tests"
        pass "Check 6 — Compiler Regression Tests (skipped: pytest unavailable)"
    fi
else
    echo "  [INFO] compiler/tests not found; skipping"
    pass "Check 6 — Compiler Regression Tests (skipped: compiler/tests absent)"
fi

# ------------------------------------------------------------------------------
# Check 7 — --full Mode Test-Lock Integrity
# ------------------------------------------------------------------------------
if [[ "$MODE" == "full" ]]; then
    if [[ ! -f "test/LOCKED_TESTS.sha256" ]]; then
        echo "  Missing test/LOCKED_TESTS.sha256"
        fail "Check 7 — Test-Lock Integrity"
    elif ! command -v sha256sum >/dev/null 2>&1; then
        echo "  sha256sum not found in PATH"
        fail "Check 7 — Test-Lock Integrity"
    else
        sha_rc=0
        sha_out="$(sha256sum -c test/LOCKED_TESTS.sha256 2>&1)" || sha_rc=$?
        if [[ "$sha_rc" -eq 0 ]]; then
            pass "Check 7 — Test-Lock Integrity"
        else
            printf '%s\n' "$sha_out"
            fail "Check 7 — Test-Lock Integrity"
        fi
    fi
else
    echo "[INFO] Check 7 — Test-Lock Integrity skipped (--gate0 mode)"
fi

echo "================================================================================"
if [[ "$FAILURES" -eq 0 ]]; then
    echo "[PASS] MorphFabric verification succeeded (--${MODE})"
    exit 0
else
    echo "[FAIL] MorphFabric verification failed with ${FAILURES} failing check(s) (--${MODE})"
    exit 1
fi
