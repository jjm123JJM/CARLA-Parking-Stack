"""对首轮采集建立一次性内容清单，后续只读校验。"""
import hashlib
import json
from apa.storage import ROOT


def main(argv=None):
    if argv:
        raise ValueError("无参数")
    root = ROOT / "results"
    index = root / "field/report/index.jsonl"
    sessions = set()
    for line in index.read_text(encoding="utf8").splitlines():
        sessions.add(json.loads(line)["session"])
    if len(sessions) != 48:
        raise ValueError("采集会话异常")
    paths = [
        root / "benchmarks" / k
        for k in ("native", "native-robust", "offsets", "offsets-robust")
    ]
    if {
        r["session"]
        for d in paths
        for r in json.loads((d / "manifest.json").read_text(encoding="utf8"))["runs"]
    } != sessions:
        raise ValueError("索引与基准不一致")
    data = {}
    for folder in paths:
        for f in sorted(folder.rglob("*")):
            if f.is_file():
                h = hashlib.sha256()
                with f.open("rb") as stream:
                    for block in iter(lambda: stream.read(1024**2), b""):
                        h.update(block)
                data[f.relative_to(root).as_posix()] = h.hexdigest()
    target = root / "field/baseline.sha256.json"
    if not target.exists():
        with target.open("x", encoding="utf8") as stream:
            json.dump(data, stream, indent=2)
    if json.loads(target.read_text(encoding="utf8")) != data:
        raise ValueError("基准文件变化")
    print("verified", len(sessions), len(data))
