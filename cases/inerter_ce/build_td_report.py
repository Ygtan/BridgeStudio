"""把时程对拍结果组装成自包含 HTML 报告（内嵌曲线数据 + 误差表）。"""
from __future__ import annotations

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
TD = HERE / "timehistory"
REPORT = HERE / "inerter_timehistory_report.html"


def load_curves() -> dict:
    """四方式按共同时刻抽样（每 4 点），降低前端体积。"""
    import sys
    sys.path.insert(0, str(HERE))
    from compare_td import read_fem, read_ansys, TD as TD_DIR
    series = {
        "FEM PORT（原生 INERTER）": read_fem(TD_DIR / "td_fem_port_a4.csv"),
        "FEM MASS（等效质量）": read_fem(TD_DIR / "td_fem_mass_a4.csv"),
        "ANSYS CE（质量放大）": read_ansys(TD_DIR / "td_ce_a4.csv"),
        "ANSYS EQMASS（等效质量）": read_ansys(TD_DIR / "td_eqmass.csv"),
    }
    maps = [{round(t, 6): u for t, u in r} for r in series.values()]
    common = sorted(set.intersection(*[set(m) for m in maps]))
    out = {}
    for name, mp in zip(series, maps):
        out[name] = [[t, round(mp[t], 9)] for i, t in enumerate(common) if i % 4 == 0]
    return out


def main() -> None:
    curves = load_curves()
    errors = (HERE / "compare_td_report.txt").read_text(encoding="utf-8")
    curves_json = json.dumps(curves, ensure_ascii=False)
    colors = ["#185FA5", "#1D9E75", "#BA7517", "#A32D2D"]

    html = f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>惯容两种模拟方式 · 正弦力位移时程对拍</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.1/chart.umd.js"></script>
<style>
body{{font-family:-apple-system,'Segoe UI',sans-serif;color:#222;max-width:1080px;margin:2rem auto;padding:0 1.5rem;line-height:1.6}}
h1{{font-size:22px;font-weight:600}} h2{{font-size:16px;font-weight:600;margin-top:2rem;border-bottom:1px solid #ddd;padding-bottom:6px}}
table{{border-collapse:collapse;width:100%;font-size:13px;margin:1rem 0}}
td,th{{border:1px solid #ddd;padding:6px 10px;text-align:right}} th{{background:#f4f4f4;text-align:center}}
pre{{background:#f7f7f7;border:1px solid #e0e0e0;padding:14px;border-radius:8px;overflow-x:auto;font-size:12px;white-space:pre-wrap}}
.card{{background:#fff;border:1px solid #e0e0e0;border-radius:10px;padding:16px 20px;margin:1rem 0}}
.legend{{display:flex;flex-wrap:wrap;gap:18px;font-size:13px;margin:10px 0}}
.dot{{display:inline-block;width:11px;height:11px;border-radius:2px;margin-right:5px;vertical-align:middle}}
.kv{{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin:1rem 0}}
.kv div{{background:#f4f6f9;border-radius:8px;padding:12px}} .kv b{{display:block;font-size:19px}}
.kv span{{font-size:12px;color:#666}}
</style></head><body>
<h1>惯容两种模拟方式 · 正弦力位移时程对拍</h1>
<p>固定端口惯容 b=α²m₂=800 kg，α=2/4/8。对比 FEM-Eigen 两种端口表达（原生 INERTER / 等效质量 MASS）
与 ANSYS 两种方式（CE 质量放大 / 等效质量 MASS21）在同一正弦力下的主节点位移时程。</p>
<div class="kv">
<div><span>端口惯容 b</span><b>800 kg</b></div>
<div><span>端口自振频率</span><b>1.1863 Hz</b></div>
<div><span>激励</span><b>2 Hz × 3 周期</b></div>
<div><span>跨求解器最大相对差</span><b>5.0×10⁻⁴</b></div>
</div>
<h2>α=4 位移时程曲线（四方式重合）</h2>
<div class="card">
<div class="legend">
<span><i class="dot" style="background:{colors[0]}"></i>FEM PORT（原生 INERTER）</span>
<span><i class="dot" style="background:{colors[1]}"></i>FEM MASS（等效质量）</span>
<span><i class="dot" style="background:{colors[2]}"></i>ANSYS CE（质量放大）</span>
<span><i class="dot" style="background:{colors[3]}"></i>ANSYS EQMASS（等效质量）</span>
</div>
<div style="position:relative;width:100%;height:380px">
<canvas id="chart" role="img" aria-label="四种模拟方式在正弦力下的位移时程曲线对比，四者几乎完全重合">四种方式位移时程曲线对比</canvas></div>
</div>
<h2>误差量化（全对比矩阵）</h2>
<pre>{errors}</pre>
<h2>结论</h2>
<div class="card">
<p><b>1. 同一求解器内，四方式端口时程完全一致。</b>FEM PORT 与 FEM MASS 逐点差 0（同一质量阵/刚度阵，
INERTER 的非对角质量与直接附加质量等价）；跨 α=2/4/8 逐点差 0。ANSYS CE 跨 α 差 0，
CE 与等效质量差 ≈1×10⁻¹²（数值舍入）。</p>
<p><b>2. 跨求解器最大相对差 5.0×10⁻⁴（0.05%），与 α 无关。</b>残余来自两家 Newmark 实现与时间步取整，
非物理差异。放大系数 α 只改内部状态（辅助行程 u₂=αu₁、辅助受力 F₂=(b/α)a₁），不改端口时程。</p>
<p><b>3. 端口等效 ≠ 内部物理等效。</b>原生 INERTER / 等效质量只有端口本构 F=b·a，无内部质量与行程概念；
ANSYS CE 机构真实质量 m₂=800/α² 随 α 变（200/50/12.5 kg），行程与受力各异，但端口不可区分。</p>
</div>
<script>
const C={curves_json};
const keys=Object.keys(C);
const labels=C[keys[0]].map(p=>p[0]);
const ds=keys.map((k,i)=>({{label:k,data:C[k].map(p=>p[1]),borderColor:'{colors}'.split(',')[i],
  borderWidth:i===0?2.2:1.4,pointRadius:0,tension:0,borderDash:i>=2?[6,3]:[]}}));
new Chart(document.getElementById('chart'),{{
  type:'line',data:{{labels,datasets:ds}},
  options:{{responsive:true,maintainAspectRatio:false,animation:false,
    plugins:{{legend:{{display:false}}}},
    scales:{{x:{{title:{{display:true,text:'t (s)'}},ticks:{{maxTicksLimit:12}}}},
      y:{{title:{{display:true,text:'u₁ (m)'}}}}}}}}
}});
</script>
</body></html>"""
    REPORT.write_text(html, encoding="utf-8")
    print(f"报告 -> {REPORT}  ({len(html)} bytes)")


if __name__ == "__main__":
    main()
