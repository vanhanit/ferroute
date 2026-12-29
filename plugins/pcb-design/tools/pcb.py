#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Command line of the PCB design skills. `python3 pcb.py help` lists the commands."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pcbkit.cli import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
