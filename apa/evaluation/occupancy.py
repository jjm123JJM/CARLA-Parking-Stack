"""仅在匹配的人工标注上计算占用状态。未命中与未知分别计数。"""
from apa.evaluation.slots import evaluate


def score(rows, results, grid, refs, threshold):
    detection, matched = evaluate(rows, results, grid, refs, threshold)
    counts = {
        r["id"]: dict(expected=r["occupancy_manual"], free=0, occupied=0, unknown=0)
        for r in refs
    }
    correct = false_free = known = 0
    for pred, m in zip(results, matched, strict=True):
        states = {s["track_id"]: s["occupancy"] for s in pred["slots"]}
        for name, tid in m["matches"].items():
            state = states[tid]
            c = counts[name]
            c[state] += 1
            known += int(state != "unknown")
            correct += int(state == c["expected"])
            false_free += int(state == "free" and c["expected"] == "occupied")
    return dict(
        detection=detection,
        states=counts,
        known=known,
        correct=correct,
        false_free=false_free,
        unknown=detection["hits"] - known,
        missed=detection["eligible"] - detection["hits"],
    )
