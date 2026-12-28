"""按计划分母汇总，未完成与已失败分开。"""
import csv
from html import escape
from statistics import median
from apa.storage import experiment, write_json
from apa.evaluation.acceptance import category


def verdict(row):
    if not row.get("valid") or not row.get("checks"):
        return "未完成"
    return "符合" if all(row["checks"].values()) else "不符合"


def summarize(schedule, rows):
    by_id = {r["id"]: r for r in rows}
    if (
        len(by_id) != len(rows)
        or set(by_id) - set(schedule)
        or len(set(schedule)) != len(schedule)
    ):
        raise ValueError("执行编号重复或超出计划")
    details = []
    for rid in schedule:
        r = by_id.get(rid, dict(id=rid, reason="未执行"))
        score = r.get("score", {})
        metrics = r.get("metrics", {})
        failures = [k for k, v in r.get("checks", {}).items() if not v]
        details.append(
            dict(
                id=rid,
                category=category(rid[:3]),
                verdict=verdict(r),
                task=score.get("status"),
                outcome=score.get("outcome"),
                safety=score.get("safety")
                or (
                    "停车已核实"
                    if r.get("checks", {}).get("stable")
                    and r["checks"].get("collision_free")
                    else "未确认"
                ),
                collisions=score.get("collisions"),
                response_s=metrics.get("response_s", score.get("response_s")),
                position_m=score.get("position_m"),
                peak_m=metrics.get("peak_m"),
                peak_frame=metrics.get("peak_frame"),
                first_exceed_frame=metrics.get("first_exceed_frame"),
                margin_m=score.get("margin_m"),
                detected_margin_m=score.get("margin_detected_m"),
                margin_ceiling_m=metrics.get("margin_ceiling_m"),
                gap_m=metrics.get("min_gap_m"),
                planning_ms=score.get("planning_ms"),
                replans=score.get("replans"),
                reason=", ".join(failures) or r.get("reason", ""),
                raw_reason=score.get("reason", ""),
            )
        )

    def stats(group):
        return dict(
            planned=len(group),
            passed=sum(x["verdict"] == "符合" for x in group),
            failed=sum(x["verdict"] == "不符合" for x in group),
            pending=sum(x["verdict"] == "未完成" for x in group),
        )

    totals = stats(details)
    totals.update(executed=len(rows), valid=sum(bool(r.get("valid")) for r in rows))
    groups = {
        g: stats([x for x in details if x["category"] == g])
        for g in sorted({x["category"] for x in details})
    }
    cases = {}
    for k in sorted({x["id"][:3] for x in details}):
        group = [x for x in details if x["id"][:3] == k]
        cases[k] = stats(group)
        for field in ("position_m", "peak_m", "gap_m", "planning_ms"):
            values = [x[field] for x in group if x[field] is not None]
            if values:
                cases[k][field] = dict(
                    median=median(values),
                    worst=(min if field == "gap_m" else max)(values),
                )
    return dict(totals=totals, groups=groups, cases=cases, details=details)


def publish(root, manifest, rows):
    data = summarize(manifest["schedule"], rows)
    paths = {r["id"]: r.get("path", r["id"]) for r in rows}
    data["totals"]["attempts"] = len(rows) + sum(
        len(a) for a in manifest.get("retries", {}).values()
    )
    t = data["totals"]
    title = "正式在线矩阵" if manifest["formal"] else "开发验证 · 不计正式验收"
    if manifest.get("profile") == "representative":
        title = "V1.0 八场景复现 · 独立运行"
    heading = f"{title}　计划 {t['planned']}　符合 {t['passed']}　不符合 {t['failed']}　未完成 {t['pending']}"
    note = (
        "本次使用脚本输入复现八个代表场景，不计入原正式验收。"
        if manifest.get("profile") == "representative"
        else "任务状态沿用原评分。符合性按预设行为单独判断。完整交付还需离线复核及可见界面走查。"
    )
    with experiment(root / "report") as out:
        write_json(out / "report.json", dict(**data, runs=rows, manifest=manifest))
        records = data["details"]
        with (out / "runs.csv").open("w", encoding="utf-8-sig", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)
        html = [
            '<!doctype html><meta charset="utf-8"><title>APA</title><style>body{font:15px system-ui;padding:24px;color:#163247}td,th{padding:9px;border-bottom:1px solid #ddd;text-align:left}th{background:#e7f2fa}a{color:#126390}</style>',
            f"<h2>{heading}</h2>",
            f"<p>{note}</p>",
        ]
        for table in ([dict(group=g, **v) for g, v in data["groups"].items()], records):
            html.append(
                "<table><tr>" + "".join(f"<th>{k}</th>" for k in table[0]) + "</tr>"
            )
            for row in table:
                html.append("<tr>")
                for k, v in row.items():
                    value = escape(
                        f"{v:.5f}"
                        if isinstance(v, float)
                        else str(v if v is not None else "—")
                    )
                    if k == "id" and (root / paths.get(v, v) / "run.json").exists():
                        value = f'<a href="../{escape(paths.get(v,v))}/run.json">{value}</a>'
                    html.append(f"<td>{value}</td>")
                html.append("</tr>")
            html.append("</table><br>")
        (out / "index.html").write_text("".join(html), encoding="utf8")
    return data
