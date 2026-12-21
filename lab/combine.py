"""Combine all bundled runs into a single portable HTML page."""

from pathlib import Path
import json
import shutil
import tempfile
from report import summarize

if __name__ == "__main__":
    root = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        results = []
        for name in ("verified", "slots", "gentle"):
            source = root / name
            for row in json.loads((source / "results.json").read_text()):
                filename = "{policy}-{task}-{seed}.json".format(**row)
                shutil.copyfile(source / filename, folder / filename)
                results.append(row)
        summarize(folder, results)
        shutil.copyfile(folder / "index.html", root / "index.html")
