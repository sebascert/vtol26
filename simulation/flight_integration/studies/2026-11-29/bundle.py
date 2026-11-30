"""Package all completed-run evidence for review, without build caches and third-party runtime installations."""

import hashlib, json, sys, zipfile
from pathlib import Path


def bundle(out):
    out = out.resolve()
    verification = json.loads((out / "verification.json").read_text())
    assert len(verification["ledger_ids"]) == 52
    from provenance import snapshot

    runtime = snapshot(out)
    paths = {f for f in runtime.rglob("*") if f.is_file()}
    for sub in (
        "review",
        "comparisons",
        "heading-ab",
        "heading-default-regression",
        "history",
        "matched",
        "reverse-flow",
        "physics",
        "offline",
        "transitions",
        "acquisition-sources",
        "before-passage-fix",
        "matched-perturbations",
        "guidance-replay",
    ):
        paths.update(
            p
            for p in (out / sub).rglob("*")
            if p.is_file()
            and p.suffix
            in (".csv", ".md", ".svg", ".json", ".pdf", ".py", ".cpp", ".txt", ".m")
        )
    for pat in (
        "*.csv",
        "*plan.json",
        "*.log",
        "*hashes.txt",
        "*sha256.*",
        "verification.json",
    ):
        paths.update(out.glob(pat))
    # A paused flight has a trace but no final outcome. Preserve it outside the scored cases.
    pause = out / "pause"
    for pat in ("*.md", "*.json", "*.txt", "plans/*.json", "logs/*.log"):
        paths.update(pause.glob(pat))
    flights = [d for d in (out / "flights").iterdir() if (d / "outcome.json").is_file()]
    for d in [*flights, *sorted((pause / "interrupted-flights").glob("*"))]:
        for pat in (
            "*.csv",
            "*.json",
            "*.jsonl",
            "*.log",
            "*.stderr",
            "*.txt",
            "world/*.txt",
            "world/*.sdf",
            "world/models/*/model.sdf",
            "world/models/*/model.config",
            "world/*.csv",
            "world/*.json",
            "world/*.log",
            "rootfs-*/log/*/*.ulg",
        ):
            paths.update(d.glob(pat))
    # Publish actual run sources and flags. Skip compiler products and extracted dependencies.
    paths = {
        p for p in paths if not p.name.startswith("._") and "__pycache__" not in p.parts
    }
    target = out / "flight-study-evidence.zip"
    temp = target.with_suffix(".partial")
    with zipfile.ZipFile(
        temp, "w", zipfile.ZIP_DEFLATED, compresslevel=3, allowZip64=True
    ) as z:
        for p in sorted(paths):
            z.write(p, p.relative_to(out))
    with zipfile.ZipFile(temp) as z:
        err = z.testzip()
        if err:
            raise ValueError("CRC failed for " + err)
        n = len(z.infolist())
    temp.replace(target)
    h = hashlib.sha256()
    with target.open("rb") as f:
        for block in iter(lambda: f.read(1048576), b""):
            h.update(block)
    manifest = {
        "file": target.name,
        "bytes": target.stat().st_size,
        "entries": n,
        "sha256": h.hexdigest(),
    }
    (out / "bundle.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(manifest), flush=True)


if __name__ == "__main__":
    bundle(Path(sys.argv[1]))
