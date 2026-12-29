#!/usr/bin/env python3
"""Check configuration and build-file consistency without building firmware."""

from __future__ import annotations

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
errors: list[str] = []


def check(condition: bool, message: str) -> None:
    if not condition:
        errors.append(message)


ioc = (ROOT / "flydragon.ioc").read_text(encoding="utf-8", errors="replace")
tim_c = (ROOT / "Core/Src/tim.c").read_text(encoding="utf-8", errors="replace")
check("TIM2.Prescaler=179" in ioc, "flydragon.ioc TIM2.Prescaler is not 179")
check("htim2.Init.Prescaler = 179" in tim_c, "Core/Src/tim.c TIM2 prescaler is not 179")
check((ROOT / "App/fc_config.h").is_file(), "App/fc_config.h is missing")

for path in ROOT.rglob("*"):
    if path.is_file() and path.suffix in {".c", ".h", ".md", ".txt"}:
        if "local-artifacts" in path.parts or ".git" in path.parts:
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for stale in ("flight_config.h", '"control.h"', '"flight_state.h"',
                      '"protocol.h"'):
            check(
                stale not in text,
                f"stale {stale} reference in {path.relative_to(ROOT)}",
            )

keil_project = ROOT / "MDK-ARM/flydragon.uvprojx"
keil_root = ET.parse(keil_project).getroot()
keil_c_sources: set[str] = set()
for element in keil_root.iter("FilePath"):
    raw = (element.text or "").strip()
    if not raw:
        continue
    normalized = raw.replace("\\", "/")
    resolved = (keil_project.parent / normalized).resolve()
    check(resolved.is_file(), f"Keil file does not exist: {raw}")
    if normalized.endswith(".c"):
        keil_c_sources.add(str(resolved.relative_to(ROOT.resolve())))

makefile = (ROOT / "Makefile").read_text(encoding="utf-8")
make_c_sources = set(re.findall(r"(?m)^\s*((?:Algo|App|BSP|Core|Drivers|Drivers_Custom|ThirdParty)/[^\s\\]+\.c)\s*\\?$", makefile))
check(
    make_c_sources == keil_c_sources,
    "Makefile/Keil C source mismatch: "
    f"only Makefile={sorted(make_c_sources - keil_c_sources)}, "
    f"only Keil={sorted(keil_c_sources - make_c_sources)}",
)

if errors:
    for error in errors:
        print(f"ERROR: {error}", file=sys.stderr)
    raise SystemExit(1)

print(
    "project check passed: "
    f"TIM2 prescaler=179, Keil paths exist, {len(keil_c_sources)} C sources in parity"
)
