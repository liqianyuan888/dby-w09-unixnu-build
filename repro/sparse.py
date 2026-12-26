"""Use exact commits for the Linux and FreeBSD sparse trees, including moving release branches."""
from pathlib import Path
import json
import subprocess
import sys

wifi = Path(sys.argv[1])
lock = json.loads((wifi / "tools/source-lock.json").read_text())
for name in ("linux", "freebsd"):
    src = lock[name]
    path = wifi / "deps" / name

    def git(*args, **options):
        return subprocess.run(["git", "-C", path, *args], check=True, **options)

    if not path.exists():
        path.mkdir(parents=True)
        git("init", "-q")
        git("remote", "add", "origin", src["url"])
    if not (path / ".git").is_dir():
        sys.exit(f"Expected dependency checkout at {path}")
    if subprocess.run(["git", "-C", path, "rev-parse", "--verify", "HEAD"],
                      capture_output=True).returncode:
        git("sparse-checkout", "set", "--no-cone", "--stdin",
            text=True, input="\n".join(src["paths"]) + "\n")
        git("fetch", "--depth=1", "--filter=blob:none", "origin", src["commit"])
        git("checkout", "--detach", "FETCH_HEAD")
    if git("rev-parse", "HEAD", capture_output=True, text=True).stdout.strip() != src["commit"]:
        sys.exit(f"Wrong {name} revision in {path}. Select a fresh DBY_WORK.")
