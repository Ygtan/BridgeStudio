"""兼容 shim：实现已迁至 bridgestudio/interop/midas_moving_load_transfer.py（2026-12-28，B3b）。

外部导入方无需改动；新代码请直接 ``import bridgestudio.interop.midas_moving_load_transfer``。
本 shim 计划随阶段 B 核心分层完成后删除。
"""
import sys as _sys
from pathlib import Path as _Path

_ROOT = _Path(__file__).resolve().parent
if str(_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_ROOT))

from bridgestudio.interop.midas_moving_load_transfer import *  # noqa: F401,F403
from bridgestudio.interop import midas_moving_load_transfer as _impl

for _k in dir(_impl):
    if _k.startswith("__") and _k.endswith("__"):
        continue
    if _k not in globals():
        globals()[_k] = getattr(_impl, _k)

_impl_all = getattr(_impl, "__all__", None)
if _impl_all is not None:
    __all__ = _impl_all

del _sys, _Path, _ROOT, _k, _impl, _impl_all
