"""兼容 shim：实现已迁至 bridgestudio/solve/action_combinations_3d.py（2026-12-28，B3c-2）。

外部导入方无需改动；新代码请直接 ``import bridgestudio.solve.action_combinations_3d``。
本 shim 计划随阶段 B 核心分层完成后删除。
"""
import sys as _sys
from pathlib import Path as _Path

_ROOT = _Path(__file__).resolve().parent
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))

from bridgestudio.solve.action_combinations_3d import *  # noqa: F401,F403
from bridgestudio.solve import action_combinations_3d as _impl

for _k in dir(_impl):
    if _k.startswith("__") and _k.endswith("__"):
        continue
    if _k not in globals():
        globals()[_k] = getattr(_impl, _k)

del _sys, _Path, _ROOT, _impl, _k
