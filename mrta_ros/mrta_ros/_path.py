"""Make the pure-Python `mrta` package importable from the ROS package.

Order: already importable (PYTHONPATH) -> $MRTA_ROOT -> walk up from this file (works with
`colcon build --symlink-install`).
"""
from __future__ import annotations

import os
import sys
from pathlib import Path


def ensure_mrta_importable() -> None:
    try:
        import mrta  # noqa: F401
        return
    except ImportError:
        pass
    candidates = []
    if os.environ.get("MRTA_ROOT"):
        candidates.append(Path(os.environ["MRTA_ROOT"]))
    candidates += list(Path(__file__).resolve().parents)
    for root in candidates:
        if (root / "mrta" / "__init__.py").is_file():
            sys.path.insert(0, str(root))
            return
    raise ImportError(
        "cannot find the `mrta` package. From the repository root run "
        "`export PYTHONPATH=$PWD:$PYTHONPATH` (or set MRTA_ROOT) before launching.")
