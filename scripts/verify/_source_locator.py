"""守卫读取实现源码的统一入口。

BridgeStudio 根目录的 B3 兼容 shim 只导出符号不含实现文本；FEM-Eigen 拆分后
一个源契约也可能落在多个主题头中。守卫统一用本模块读取实现，避免文件名
迁移后出现正数误报或负数假绿。
"""

from __future__ import annotations

import re
from pathlib import Path

_MIGRATED_RE = re.compile(r"实现已迁至\s+`?([^`（）\s]+)`?")


def read_studio_source(path: Path) -> str:
    """读取 BridgeStudio 文件；若为 B3 shim 则跟随其实现路径。"""
    path = path.resolve()
    text = path.read_text(encoding="utf-8", errors="replace")
    if "兼容 shim" not in text[:600]:
        return text
    match = _MIGRATED_RE.search(text[:600])
    if match is None:
        return text
    root = path.parent
    target = (root / match.group(1)).resolve()
    try:
        target.relative_to(root)
    except ValueError:
        return text
    return target.read_text(encoding="utf-8", errors="replace") if target.is_file() else text


def read_fem_headers(fe_root: Path) -> str:
    """聚合读取 FEM-Eigen 的 3D 主题头，适配头文件拆分后的符号分布。"""
    header_dir = fe_root / "include" / "fem"
    paths = sorted(set(header_dir.glob("*.hpp")) | set(header_dir.glob("*.h")))
    return "\n".join(p.read_text(encoding="utf-8", errors="replace") for p in paths)
