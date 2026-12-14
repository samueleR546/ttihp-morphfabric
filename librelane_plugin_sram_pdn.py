"""
LibreLane plugin: extend the tile's Metal4 power stripes over the IHP SRAM
macro (see odb_stripes.py), repair netgen LVS JSON escapes on IHP SRAM supply
pin names, and provide the SramClassic flow that trims Metal4 OBS column gaps
in runtime LEF copies so OpenROAD 26Q4 IRDropReport does not misreport
full-height VPWR stripes crossing VDD!/VDDARRAY! gaps as PSM-0043 shorts.

Based on Ken Pettit's librelane_plugin_prism_pdn.py and trim_sram_lef.py from
https://github.com/kdp1965/ihp-um-janestreet-prism.

LibreLane loads this file automatically, as it imports any librelane_plugin_*
module from the directory it runs in (the repository root). The "meta" block
in src/config.json selects "flow": "SramClassic" and inserts
Project.ExtendPowerStripes right after OpenROAD.GeneratePDN.
"""
import dataclasses
import importlib.util
import json as _json
import os
import re as _re
import types as _types
from decimal import Decimal

import librelane.steps.netgen as _netgen
from librelane.config import Variable
from librelane.flows import Flow
from librelane.flows.classic import Classic
from librelane.logging import info
from librelane.steps import Step
from librelane.steps.odb import OdbpyStep

HERE = os.path.dirname(os.path.abspath(__file__))


@Step.factory.register()
class ExtendPowerStripes(OdbpyStep):
    id = "Project.ExtendPowerStripes"
    name = "Extend Power Stripes Over the IHP SRAM"

    config_vars = [
        Variable(
            "EXTEND_STRIPES_LAYER",
            str,
            "The tile's vertical single-layer PDN layer, which is also the layer of the IHP SRAM's power columns.",
            default="Metal4",
        ),
        Variable(
            "EXTEND_STRIPES_CLEARANCE",
            Decimal,
            "Spacing kept between a drawn stripe and the tile's signal pins on the stripe layer.",
            units="µm",
            default=Decimal("0.24"),
        ),
        Variable(
            "EXTEND_STRIPES_PIN_FACE_MARGIN",
            Decimal,
            "No rail via stack within this distance of a macro edge that carries pins (the stack would block the pins' escape); 0 leaves pdngen's stacks alone.",
            units="µm",
            default=Decimal("3"),
        ),
        Variable(
            "EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER",
            bool,
            "In each bit-cell array of an IHP SRAM, add a VPWR/VGND stripe pair on every other available pair position (the grid's pairs stay; the macro's standard-cell band is left as the grid gives it).",
            default=False,
        ),
    ]

    def get_script_path(self):
        return os.path.join(HERE, "odb_stripes.py")

    def get_command(self):
        cmd = super().get_command() + [
            "--layer",
            self.config["EXTEND_STRIPES_LAYER"],
            "--clearance",
            str(self.config["EXTEND_STRIPES_CLEARANCE"]),
            "--pin-face-margin",
            str(self.config["EXTEND_STRIPES_PIN_FACE_MARGIN"]),
        ]
        if self.config["EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER"]:
            cmd += ["--sram-array-every-other"]
        return cmd


# netgen writes IHP SRAM power pin names (VDD!, VSS!, VDDARRAY!) into its
# LVS JSON with a stray backslash ("\VDD!"), which is not a valid JSON escape
# and causes librelane.steps.netgen.LVS to raise JSONDecodeError before the
# LVS checker runs. Repair unescaped backslashes before parsing.
_BAD_ESCAPE = _re.compile(r'\\(\\|[^"\\/bfnrtu])')


def _repair_escapes(s):
    return _BAD_ESCAPE.sub(
        lambda m: "\\\\" if m.group(1) == "\\" else "\\\\" + m.group(1),
        s,
    )


def _loads_repairing_escapes(s, *args, **kwargs):
    try:
        return _json.loads(s, *args, **kwargs)
    except _json.JSONDecodeError:
        return _json.loads(_repair_escapes(s), *args, **kwargs)


_netgen.json = _types.SimpleNamespace(
    loads=_loads_repairing_escapes,
    load=_json.load,
    dumps=_json.dumps,
    dump=_json.dump,
    JSONDecodeError=_json.JSONDecodeError,
)


_spec = importlib.util.spec_from_file_location(
    "trim_sram_lef", os.path.join(HERE, "trim_sram_lef.py")
)
trim_sram_lef = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(trim_sram_lef)


@Flow.factory.register()
class SramClassic(Classic):
    """LibreLane's Classic flow, with every macro LEF that has an obstruction
    standing in for a gap between two segments of a power pin column (the IHP
    SRAMs' Metal4 band between VDD! and VDDARRAY!) replaced by a trimmed copy in
    <run dir>/trimmed_lef/ before the first step reads the LEFs; the PIN
    sections are byte-identical."""

    def run(self, initial_state, **kwargs):
        from librelane.common import Path

        layer = self.config.get("EXTEND_STRIPES_LAYER") or "Metal4"
        out_dir = os.path.join(self.run_dir, "trimmed_lef")
        macros = dict(self.config.get("MACROS") or {})
        changed = False
        for name, macro in list(macros.items()):
            lefs = []
            macro_changed = False
            for lef in macro.lef:
                with open(str(lef), encoding="utf8") as f:
                    text = f.read()
                trimmed, report = trim_sram_lef.trim(text, layer)
                if trimmed == text:
                    lefs.append(lef)
                    continue
                os.makedirs(out_dir, exist_ok=True)
                out = os.path.join(out_dir, os.path.basename(str(lef)))
                with open(out, "w", encoding="utf8") as f:
                    f.write(trimmed)
                info(f"[SramClassic] {name}: {report[0].split(': ', 1)[1]}; using {out}")
                for line in report[1:]:
                    info(f"[SramClassic]     {line}")
                lefs.append(Path(out))
                macro_changed = True
                changed = True
            if macro_changed:
                macros[name] = dataclasses.replace(macro, lef=lefs)
        if changed:
            self.config = self.config.copy(MACROS=macros)
            if getattr(self, "config_resolved_path", None):
                with open(self.config_resolved_path, "w", encoding="utf8") as f:
                    f.write(self.config.dumps())
        return super().run(initial_state, **kwargs)
