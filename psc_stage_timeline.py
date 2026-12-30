"""兼容 shim：实现已迁至 bridgestudio/result/psc_stage_timeline.py（2026-12-30，B-6a）。

外部导入方无需改动；新代码请直接 ``import bridgestudio.result.psc_stage_timeline``。
"""
import sys as _sys
from pathlib import Path as _Path

_ROOT = _Path(__file__).resolve().parent
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))

from bridgestudio.result.psc_stage_timeline import *  # noqa: F401,F403
from bridgestudio.result import psc_stage_timeline as _impl

for _k in dir(_impl):
    if _k.startswith("__") and _k.endswith("__"):
        continue
    if _k not in globals():
        globals()[_k] = getattr(_impl, _k)

del _sys, _Path, _ROOT, _impl, _k
