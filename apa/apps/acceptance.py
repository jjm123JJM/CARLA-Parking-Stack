"""默认仅列举。开发验证和正式在线批次使用隔离的目录。"""
import argparse
from apa.scenarios.catalog import check_name
from apa.storage import ROOT, write_json
from apa.runtime.keyframes import provenance
from apa.scenarios.acceptance import CASES, REPRESENTATIVE, schedule
from apa.diagnostics.acceptance import capture, prepare
from apa.evaluation.benchmark import load
from apa.evaluation.acceptance import assess
from apa.evaluation.acceptance_report import publish, verdict


def folder(root, rid, plan):
    attempt = len(plan.get("retries", {}).get(rid, []))
    return root / rid if not attempt else root / "supplements" / str(attempt) / rid


def simulator_timeout(entry, row):
    # 仅识别 CARLA RPC 超时且已独立确认停车、零碰撞的中断，仍需人工核实外因。
    import re

    return bool(
        re.fullmatch(
            r"RuntimeError: time-out of [0-9]+ms while waiting for the simulator, make sure the simulator is ready and connected to 127\.0\.0\.1:2000",
            entry.get("error") or "",
        )
        and entry.get("clean")
        and entry.get("final_collisions") == []
        and row["score"].get("safety") == "STOPPED"
        and row["score"].get("collisions") == 0
    )


def evaluate(root, manifest, prior=()):
    rows = list(prior)
    known = {r["id"] for r in rows}
    sessions = {r.get("session") for r in rows}
    for rid in manifest["schedule"]:
        d = folder(root, rid, manifest)
        if rid in known:
            continue
        if not (d / "run.json").exists():
            if d.exists():
                rows.append(dict(id=rid, valid=False, reason="缺少运行记录"))
            continue
        try:
            entry = load(d / "run.json")
            if (
                entry["provenance"] != manifest["source"]
                or not entry.get("session")
                or entry["session"] in sessions
            ):
                raise ValueError(entry.get("error") or "版本或会话不一致")
            sessions.add(entry["session"])
            if (manifest["formal"] or manifest.get("profile") == "representative") and (
                not all(entry[x].startswith("0.9.16") for x in ("client", "server"))
                or "final_collisions" not in entry
            ):
                raise ValueError("仿真器版本或终态碰撞证据缺失")
            row = assess(d, rid[:3], *prepare(rid[:3]))
            if (
                row.get("score", {}).get("status") == "ERROR"
                and entry["error"]
                and entry.get("session")
                and entry["clean"]
                and rid[:3] != "D15"
            ):
                if simulator_timeout(entry, row):
                    row.update(valid=False, reason=entry["error"])
                else:
                    row["valid"] = True
                    row["checks"]["runtime"] = False
            row["session"] = entry["session"]
        except Exception as exc:
            row = dict(id=rid, valid=False, reason=f"{type(exc).__name__}: {exc}")
        row["path"] = d.relative_to(root).as_posix()
        rows.append(row)
    return rows


def run(root, ids, rounds, formal, action, retry=None, reason=None, *, reproduce=False):
    source = provenance()
    if formal and (
        source["dirty"] is not False
        or not source["head"]
        or ids != list(CASES)
        or rounds != 3
    ):
        raise ValueError("正式批次需要干净提交、全部条件和三轮")
    plan = dict(formal=formal, source=source, schedule=schedule(ids, rounds))
    if reproduce:
        if formal or tuple(ids) != REPRESENTATIVE or rounds != 1 or retry:
            raise ValueError("八场景复现只允许独立单轮")
        plan["profile"] = "representative"
    path = root / "manifest.json"
    if action == "start":
        root.mkdir(parents=True, exist_ok=False)
        write_json(path, plan)
    else:
        saved = load(path)
        # 开发数据允许用新评分器离线复核，原采集身份保持不变。
        if action == "rescore" and not formal and not reproduce:
            plan["source"] = saved["source"]
        if {k: v for k, v in saved.items() if k != "retries"} != plan:
            raise ValueError("批次条件、轮次或运行版本有变化，禁止混合")
        plan = saved
        if action == "rescore" and not formal and not reproduce:
            plan = dict(plan, scorer=source)
    rows = evaluate(root, plan)
    if retry:
        previous = next((r for r in rows if r["id"] == retry), None)
        if (
            action != "resume"
            or not reason
            or not reason.strip()
            or not previous
            or verdict(previous) != "未完成"
            or dangerous(previous)
        ):
            raise ValueError("仅可为核实的外部中断补测，须指定原因并保留原记录")
        plan.setdefault("retries", {}).setdefault(retry, []).append(
            dict(reason=reason, prior=previous)
        )
        write_json(path, plan)
        rows = evaluate(root, plan)
    if action != "rescore":
        completed = {r["id"] for r in rows}
        for rid in plan["schedule"]:
            if rid in completed:
                continue
            if any(verdict(r) == "未完成" or dangerous(r) for r in rows):
                break
            dest = folder(root, rid, plan)
            if dest.exists() or provenance() != source:
                raise RuntimeError("记录冲突或版本变化，已中止")
            print("BEGIN", rid, flush=True)
            try:
                capture(dest, rid, source)
            except Exception as exc:
                if dest.exists():
                    raise
                dest.mkdir(parents=True)
                write_json(
                    dest / "run.json",
                    dict(error=str(exc), provenance=source, session=None),
                )

            rows = evaluate(root, plan, rows)
            print(
                "END", rid, verdict(next(r for r in rows if r["id"] == rid)), flush=True
            )
            publish(root, plan, rows)
    return publish(root, plan, rows)


def dangerous(row):
    return (
        any(
            not ok
            for k, ok in row.get("checks", {}).items()
            if k
            in (
                "collision_free",
                "target",
                "clearance",
                "line",
                "stable",
                "braked",
                "shift",
                "sweep",
                "health",
                "runtime",
                "response",
                "unknown",
                "recovery",
                "driver",
            )
            or k.startswith("candidate_")
        )
        or row.get("score", {}).get("safety") == "UNCONFIRMED"
    )


def representative(action, name):
    """复用原评分器和停止条件，用户复现绝不写入正式目录。"""
    check_name(name)
    ids = list(REPRESENTATIVE)
    root = ROOT / "results/reproduction" / name
    for key in ids:
        prepare(key)
    if action == "list":
        for key in ids:
            print(key, CASES[key])
        return
    if action == "start" and root.exists():
        raise ValueError("复现目录已存在，请使用 --name 新名称或 evaluate resume")
    if action != "start" and not (root / "manifest.json").is_file():
        raise ValueError("找不到指定复现批次，请先运行 evaluate")
    if action != "rescore":
        from apa.apps.check import server_status

        server_status()
    result = run(root, ids, 1, False, action, reproduce=True)
    print(result["totals"], root / "report/index.html")
    if result["totals"]["pending"] or result["totals"]["failed"]:
        raise SystemExit(1)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "action",
        nargs="?",
        choices=("list", "start", "resume", "rescore"),
        default="list",
    )
    p.add_argument("--cases", nargs="+", choices=CASES)
    p.add_argument("--rounds", type=int, choices=(1, 2, 3))
    p.add_argument("--formal", action="store_true")
    p.add_argument("--batch", help="开发批次名")
    p.add_argument("--retry")
    p.add_argument("--reason")
    a = p.parse_args(argv)
    if a.batch is not None:
        if a.formal:
            p.error("正式目录固定")
        check_name(a.batch)
    if (a.retry or a.reason) and (a.action != "resume" or not a.retry or not a.reason):
        p.error("补测需使用 resume 并同时指定 --retry 和 --reason")
    ids = a.cases or list(CASES)
    rounds = a.rounds or (3 if a.formal else 1)
    if a.action == "list":
        for k in ids:
            prepare(k)
            print(k, CASES[k])
        print(len(schedule(ids, rounds)))
        return
    if not a.formal and not a.cases:
        p.error("开发验证必须显式选择条件")
    root = ROOT / "results" / ("acceptance" if a.formal else "preparation/rounds")
    if a.batch:
        root = root.parent / "batches" / a.batch
    result = run(root, ids, rounds, a.formal, a.action, a.retry, a.reason)
    print(result["totals"])
    if result["totals"]["pending"] or result["totals"]["failed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
