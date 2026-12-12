"""Test bootstrap for the standalone cad-to-gazebo repository.

The suite runs **without FreeCAD** and **without the maritime_ws workspace**:

* the repository root is mounted as the ``cad`` package (mirroring how
  maritime_ws consumes this repo as the ``src/cad`` submodule), so that
  ``from cad import ...`` resolves even when the repo directory is not
  literally named ``cad``;
* the package imports without the maritime_ws workspace: the library never
  imports it (``ws`` is an explicit argument).

Nothing here imports FreeCAD: only pure-Python units are exercised.
"""

import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# ``cad`` package == repository root.
if "cad" not in sys.modules:
    _pkg = types.ModuleType("cad")
    _pkg.__path__ = [str(ROOT)]
    _pkg.__file__ = str(ROOT / "__init__.py")
    sys.modules["cad"] = _pkg
