"""Streamlit AppTest 用的最小离散机构渲染脚本。

由 `cases/verify_discrete_ui.py` 通过 AppTest 执行；也可手动
`streamlit run cases/discrete_ui_smoke.py` 看界面。不点求解，故不依赖内核。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import streamlit as st  # noqa: E402

from model_doc import ModelDoc  # noqa: E402
import ui_discrete  # noqa: E402

doc, source, _ = ModelDoc.from_text(
    "主质量 100kg，弹簧刚度 2000N/m，阻尼器 5N·s/m，X 向")
doc.build()
st.caption(f"解析来源：{source}")
ui_discrete.render(doc)
