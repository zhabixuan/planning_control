#!/usr/bin/env python3
"""Compatibility wrapper for the packaged DOCX renderer on this host."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

RENDERER = Path(
    "/home/xuan/.codex/plugins/cache/openai-primary-runtime/documents/"
    "26.1020.11127/skills/documents/render_docx.py"
)

spec = importlib.util.spec_from_file_location("codex_render_docx", RENDERER)
if spec is None or spec.loader is None:
    raise RuntimeError("Unable to load the packaged DOCX renderer")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
module._resolve_soffice = lambda: "/usr/bin/soffice"
module.main()
