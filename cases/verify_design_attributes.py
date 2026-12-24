#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""2D 配筋与材料牌号工程文件持久化守卫。

验证 ``ModelDoc`` 的 ``design_attributes`` 随工程 JSON 保存/打开往返不丢，
``content_sha256`` 与 v2 工程契约不受影响，且 ``_apply_design_attributes``
能把配筋/牌号挂回 BridgeSpec，使保存再打开后承载力验算条件保持一致。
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


def main() -> int:
    from model_doc import ModelDoc
    from bridge_spec import BridgeSpec, ElemTypeDef, MaterialDef, RebarSpec2D

    rebar = {
        "1": {"h": 1200, "b": 600, "As": 4000, "bf": 600, "hf": 120,
              "as_": 60, "Asp": 0, "asp": 40, "Asv": 200, "sv": 150,
              "grade_rebar": "HRB400", "grade_stirrup": "HRB400"},
    }
    raw_cfg = json.dumps(rebar, ensure_ascii=False)
    doc = ModelDoc("beam_bridge", {"span": 30.0},
                   design_attributes={"rebar_2d_json": raw_cfg, "grade": "C40"})
    with tempfile.TemporaryDirectory() as td:
        p = pathlib.Path(td) / "project.json"
        doc.save(p)
        obj = json.loads(p.read_text(encoding="utf-8"))
        check("工程 JSON 带 design_attributes 且 schema_version 保持 2",
              obj.get("schema_version") == 2
              and obj.get("design_attributes", {}).get("grade") == "C40"
              and "rebar_2d_json" in obj.get("design_attributes", {}))
        loaded = ModelDoc.load(p)
        check("保存再打开 design_attributes 逐字段一致",
              loaded.design_attributes == doc.design_attributes)
        check("数值模型内容哈希不受设计属性影响",
              loaded.content_sha256 == doc.content_sha256)

        spec = BridgeSpec(title="t",
                          materials=[MaterialDef(id=1, grade="", kind="")],
                          elem_types=[ElemTypeDef(id=1, kind="BEAM", A=0.4, I=0.02)])
        loaded._model = spec
        loaded._apply_design_attributes()
        check("配筋挂回 BridgeSpec 对应实常数类型",
              spec.elem_types[0].rebar is not None
              and isinstance(spec.elem_types[0].rebar, RebarSpec2D)
              and spec.elem_types[0].rebar.As == 4000)
        check("显式牌号覆盖写入材料而非猜测",
              spec.materials[0].grade == "C40" and spec.materials[0].kind == "concrete")

        bad = ModelDoc("beam_bridge", {"span": 30.0},
                       design_attributes={"rebar_2d_json": '{"9": {}}'})
        bad._model = BridgeSpec(title="t", elem_types=[
            ElemTypeDef(id=1, kind="BEAM", A=0.4, I=0.02, grade="C30")])
        rejected = False
        try:
            bad._apply_design_attributes()
        except ValueError:
            rejected = True
        check("无效配筋引用不 silently 丢弃而是报错", rejected)

        obj["design_attributes"] = []
        p.write_text(json.dumps(obj), encoding="utf-8")
        bad_type = False
        try:
            ModelDoc.load(p)
        except ValueError:
            bad_type = True
        check("design_attributes 非对象时拒绝", bad_type)

    src = pathlib.Path(ROOT / "app.py").read_text(encoding="utf-8")
    check("界面配筋控件从工程文件恢复并写回",
          'doc.design_attributes.get("rebar_2d_json"' in src
          and 'doc.design_attributes["rebar_2d_json"] = _capacity2d_cfg' in src)
    check("界面牌号控件随工程文件保存",
          'doc.design_attributes["grade"] = _design_grade.strip()' in src)

    n = len(CHECKS)
    failed = [c for c in CHECKS if not c[1]]
    print(f"\n{n - len(failed)}/{n} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
