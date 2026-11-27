"""Restore pinned DriveSignalLab assets into the local simulation workspace."""
import hashlib
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[1]


def git(*args, cwd):
    return subprocess.check_output(["git", *args], cwd=cwd)


def checked_write(path, content, expected):
    if hashlib.sha256(content).hexdigest() != expected:
        raise ValueError(f"Unexpected upstream content for {path.name}")
    if path.exists():
        if path.read_bytes() != content:
            raise ValueError(f"Local file differs from the pinned version at {path}")
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(content)


def main():
    manifest = json.loads((ROOT / "configs" / "upstream.json").read_text(encoding="utf-8"))
    maps, evaluation = manifest["maps"], manifest["evaluation"]
    for upstream in (maps, evaluation):
        revision = upstream["commit"]
        exists = subprocess.run(["git", "cat-file", "-e", revision + "^{commit}"],
                                cwd=ROOT, capture_output=True)
        if exists.returncode:
            git("fetch", "origin", "refs/heads/" + upstream["branch"], cwd=ROOT)

    for name, files in maps["maps"].items():
        for file, checksum in files.items():
            content = git("show", f"{maps['commit']}:maps/MapDataset/{name}/{file}", cwd=ROOT)
            checked_write(ROOT / "maps" / "baselines" / name / file, content, checksum)

    content = git("show", f"{evaluation['commit']}:{evaluation['path']}", cwd=ROOT)
    with TemporaryDirectory() as folder:
        patched = Path(folder) / "traffic_efficiency.py"
        patched.write_bytes(content.replace(b"\r\n", b"\n"))
        git("apply", "--whitespace=nowarn", str(ROOT / "tools" / "traffic_efficiency.patch"),
            cwd=folder)
        checked_write(ROOT / "src/traffic_demand/runtime" / patched.name, patched.read_bytes().replace(b"\r\n", b"\n"),
                      evaluation["sha256"])
    print(f"Restored {len(maps['maps'])} pinned maps and the traffic efficiency evaluator.")


if __name__ == "__main__":
    main()
