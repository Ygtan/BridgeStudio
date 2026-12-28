#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MCT 工程 JSON 刚域 / 单向连接语义持久化守卫。

验证 ``ImportedProject`` 的顶层 ``mct_semantics`` 能保存并恢复
``Element3D.source``、``ConstraintEquation3D.source``、
``mct_tenscomp_links`` 与 ``dof_placeholder`` 角色，同时保持
``model_dump()`` 与 ``.dat`` 逐位不变；损坏引用默认拒绝，TENS/COMP 与
``*STAGE`` 冲突显式标记。
"""
from __future__ import annotations

import json
import pathlib
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))


def _model(with_stage: bool = False):
    from model_spec_3d import (
        Boundary3D, ConstraintEquation3D, ConstraintEquationTerm3D,
        Element3D, ElemTypeDef3D, Material3D, ModelSpec3D, Node3D, RealConst3D)

    e = Element3D(id=1, etype=1, n1=1, n2=2,
                  source={"mct_offset": {"node": 1, "dx": 0.25}})
    e.role = "dof_placeholder"
    ce = ConstraintEquation3D(
        id=1, constant=0.0,
        terms=[ConstraintEquationTerm3D(node=1, dof=1, coef=1.0)])
    ce.source = {"mct_rigidlink": {"master": 1, "slaves": [2], "dofs": "111111"}}
    m = ModelSpec3D(
        title="sem",
        nodes=[Node3D(id=1, x=0.0, y=0.0, z=0.0),
               Node3D(id=2, x=10.0, y=0.0, z=0.0)],
        materials=[Material3D(id=1, E=2.0e11)],
        reals=[RealConst3D(id=1, A=0.01, IY=1e-4, J=1e-5)],
        etypes=[ElemTypeDef3D(id=1, mat=1, real=1, kind="BEAM")],
        elements=[e],
        boundaries=[Boundary3D(node=1, dofs=(1, 3)),
                    Boundary3D(node=2, dofs=(2, 2))],
        ces=[ce],
        mct_tenscomp_links=[{
            "node_i": 1, "node_j": 2, "link": "TENS",
            "stiffness": [0.0, 0.0, 1000.0, 0.0, 0.0, 0.0],
            "rigid": [False] * 6,
        }],
    )
    if with_stage:
        from model_spec_3d import Stage3D
        m.stages = [Stage3D(id=1, TIME=1.0)]
    return m


def main() -> int:
    from imported_project import ImportedProject
    import mct_semantics

    m = _model()
    proj = ImportedProject.from_model(m, source_format="mct", source_name="s.mct",
                                      source_bytes=b"*NODE\n")
    sem = proj.mct_semantics or {}
    check("采集到刚域/单向连接/占位语义",
          sem.get("status") == "captured"
          and len(sem.get("element_sources") or []) == 1
          and len(sem.get("ce_sources") or []) == 1
          and len(sem.get("mct_tenscomp_links") or []) == 1
          and sem.get("placeholder_element_ids") == [1])
    check("model_dump() 仍不含 exclude=True 的语义字段",
          "mct_tenscomp_links" not in m.model_dump(mode="json")
          and "source" not in m.model_dump(mode="json")["elements"][0]
          and "source" not in m.model_dump(mode="json")["ces"][0])
    with tempfile.TemporaryDirectory() as td:
        p = pathlib.Path(td) / "s.bridge-import.json"
        proj.save(p)
        raw = json.loads(p.read_text(encoding="utf-8"))
        check("工程 JSON 顶层带 mct_semantics 且版本为 1",
              raw.get("mct_semantics", {}).get("schema_version") == 1
              and "content_sha256" in raw)
        restored = ImportedProject.load(p)
        rm = restored.model
        check("刚域来源随工程 JSON 恢复",
              rm.elements[0].source == m.elements[0].source
              and rm.ces[0].source == m.ces[0].source)
        check("TENS/COMP 与占位角色随工程 JSON 恢复",
              rm.mct_tenscomp_links == m.mct_tenscomp_links
              and rm.elements[0].role == "dof_placeholder")
        check("恢复后模型 JSON 与内容哈希逐位一致",
              rm.model_dump(mode="json") == m.model_dump(mode="json")
              and restored.content_sha256 == proj.content_sha256)
        dat_rejected = False
        try:
            rm.to_dat()
        except ValueError:
            dat_rejected = True
        check("TENS/COMP 模型仍拒绝直接导出线性 .dat（走活动集）",
              dat_rejected)

        # 篡改语义引用默认拒绝
        bad = json.loads(p.read_text(encoding="utf-8"))
        bad["mct_semantics"]["element_sources"][0]["element_id"] = 999
        bad["mct_semantics"]["ce_sources"][0]["ce_id"] = 999
        rejected = False
        try:
            ImportedProject.from_dict(bad)
        except ValueError:
            rejected = True
        check("语义引用不存在节点/单元时默认拒绝", rejected)

        # 版本不匹配拒绝
        bad_ver = json.loads(p.read_text(encoding="utf-8"))
        bad_ver["mct_semantics"]["schema_version"] = 9
        ver_rejected = False
        try:
            ImportedProject.from_dict(bad_ver, verify_integrity=False)
        except ValueError:
            ver_rejected = True
        check("语义版本不匹配拒绝", ver_rejected)

    ms = _model(with_stage=True)
    conflict = mct_semantics.capture(ms)
    check("TENS/COMP 与 *STAGE 冲突显式标记",
          conflict.get("status") == "unsupported_with_stage"
          and conflict.get("stage_conflict") is True
          and "不可同用" in conflict.get("note", ""))
    src = (ROOT / "ui_3d.py").read_text(encoding="utf-8")
    if src.startswith('"""兼容 shim：'):
        # B3c-3：根目录 shim → bridgestudio/{result,report,ui}/ 实现文件
        _target = src.split("实现已迁至 ", 1)[1].split("（", 1)[0].strip()
        _impl = ROOT / _target
        if _impl.is_file():
            src = _impl.read_text(encoding="utf-8")
    check("界面不再声称工程 JSON 不保存连接元数据",
          "工程 JSON 已通过顶层 mct_semantics 持久化" in src)

    n = len(CHECKS)
    failed = [c for c in CHECKS if not c[1]]
    print(f"\n{n - len(failed)}/{n} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
