"""生成无需联网的批次报告。"""
from html import escape


def render(folder, manifest, stats, rows, tolerance):
    cards = ""
    for title, key in [("场景通过", "all_cases"), ("泊车通过", "parking"), ("阻挡停车通过", "hold")]:
        a = stats[key]
        cards += f'<div>{title}<strong>{a["passed"]} / {a["total"]}</strong></div>'
    cards += f'<div>运行异常<strong>{stats["errors"]}</strong></div>'
    if "reject" in stats:
        a = stats["reject"]
        cards += f'<div>占用拒绝<strong>{a["passed"]} / {a["total"]}</strong></div>'
    columns = {
        "id": "场景",
        "status": "结果",
        "outcome": "终态",
        "reference": "车位",
        "seconds": "耗时 s",
        "path_m": "行程 m",
        "response_s": "触发至停 s",
        "position_m": "跟踪误差 m",
        "axis_deg": "车位角差 °",
        "margin_m": "标线余量 m",
        "planning_ms": "最慢规划 ms",
        "collisions": "碰撞记录",
    }
    if any("requested" in row for row in rows):
        columns.update(
            mode="选位模式",
            requested="指定目标",
            shifts="换挡",
            shift_entry_mps="入挡前 m/s",
            min_gap_m="最小车距 m",
            max_other_m2="最大单邻位侵占 ㎡",
            entered="越线车位",
        )
    head = "".join(f"<th>{title}</th>" for title in columns.values())
    body = ""
    for row in rows:
        key = row["id"]
        cells = ""
        for field in columns:
            value = row.get(field, "—")
            label = f"{value:.3f}" if isinstance(value, float) else escape(str(value))
            cells += f"<td>{label}</td>"
        links = " ".join(
            f'<a href="{key}/{file}">{title}</a>'
            for file, title in [
                ("online.mp4", "回放"),
                ("hold.mp4", "回放"),
                ("parked.png", "终点"),
                ("summary.json", "事件"),
                ("scenario.json", "配置"),
                ("failure.txt", "异常"),
                ("decisions.json", "筛选理由"),
                ("selection.json", "目标锁定"),
                ("parked_actors.json", "布设"),
                ("replay.json", "离线复核"),
            ]
            if (folder / key / file).exists()
        )
        body += f'<tr class="{row["status"]}">{cells}<td>{links}</td></tr>'
        if row["reason"]:
            body += f'<tr><td colspan="{len(columns)+1}" class="note">{escape(row["reason"])}</td></tr>'
    css = """body{margin:5vw;background:#f4f6fa;color:#19324a;font:15px system-ui}main{max-width:1450px;margin:auto}header,section{display:flex;gap:16px;flex-wrap:wrap}header{justify-content:space-between}section div{background:white;border-top:3px solid #197a76;padding:18px;flex:1}strong{display:block;font-size:31px}article{overflow:auto}table{border-collapse:collapse;width:100%;white-space:nowrap;background:white;font-variant-numeric:tabular-nums;font-size:14px}td,th{padding:14px 9px;border-bottom:1px solid #dee5ed;text-align:right}td:first-child,.note{text-align:left}th{background:#19324a;color:white}td:nth-child(2),.note{color:#b6401e;font-weight:bold}.PASS td:nth-child(2),a{color:#007468}p{line-height:1.8}a{margin-right:7px}"""
    replay = (
        '<a href="maneuvers.html">交互式车身回放</a>'
        if "reject" in stats or any("requested" in row for row in rows)
        else ""
    )
    page = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>APA · 批量评测</title><style>{css}</style><main>
    <header><b>APA &nbsp; / &nbsp; CARLA {escape(manifest["server"])}</b><span>{replay}<a href="scores.csv">下载 CSV</a><a href="scores.json">完整指标</a><a href="inputs.json">输入快照</a></span></header>
    <h1>{escape(manifest["suite"])} · 自动泊车评测</h1>
    <p>{escape(str(rows[0].get("map","")))}　已执行 {len(rows)} / {stats["planned"]}　碰撞记录非空 {stats["collision_runs"]} 次，具备碰撞数据 {stats["collision_observed"]} 次</p>
    <section>{cards}</section><h2>逐次结果</h2><article><table><thead><tr>{head}<th>证据</th></tr></thead><tbody>{body}</tbody></table></article>
    <p>跟踪误差衡量后轴终点与规划目标的距离。标线余量取车身四角到参考车位边界的最小有符号距离，负值表示越界。参考标注容差约 {tolerance*100:g} cm，接近阈值的判断需人工复核。</p>
    <p>耗时按仿真帧计算，规划耗时取单次调用最大墙钟时间。横穿要求停车后重规划并入位，持续阻挡要求保持停车。缺测或不适用用 — 表示。分母为已执行次数。</p></main></html>"""
    (folder / "report.html").write_text(page, encoding="utf8")
