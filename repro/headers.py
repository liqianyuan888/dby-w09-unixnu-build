"""Prime the lists consumed by UniXNU. The device patch already carries the 26 headers."""
import json
import sys
from pathlib import Path

cache = Path(sys.argv[1]) / "tree/.cache/sources"
cache.mkdir(parents=True, exist_ok=True)
for filename, entries in json.loads(Path(__file__).with_name("headers.json").read_text()).items():
    (cache / filename).write_text(json.dumps(entries))
