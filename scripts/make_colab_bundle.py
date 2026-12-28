"""Zip the project's code and data definitions for a Colab run (no datasets, no third-party models).

Colab receives this bundle instead of a clone, so local changes that are not pushed yet run there too.
Contents: every file git tracks or would track (``git ls-files -co --exclude-standard``), minus third_party/.
Output: build/colab/biohand_bundle.zip (gitignored) and its SHA-256 next to it.
Usage: .venv/Scripts/python.exe scripts/make_colab_bundle.py
"""

from __future__ import annotations

import hashlib
import subprocess
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build" / "colab" / "biohand_bundle.zip"
EXCLUDE_PREFIXES = ("third_party/", "build/", "godot_app/local_assets/")
EXCLUDE_SUFFIXES = (".mat",)


def files() -> list[str]:
    out = subprocess.run(["git", "ls-files", "-co", "--exclude-standard"], cwd=ROOT, check=True,
                         capture_output=True, text=True).stdout.splitlines()
    return sorted(f for f in out if not f.startswith(EXCLUDE_PREFIXES) and not f.endswith(EXCLUDE_SUFFIXES)
                  and (ROOT / f).is_file())


def main() -> None:
    OUT.parent.mkdir(parents=True, exist_ok=True)
    names = files()
    with zipfile.ZipFile(OUT, "w", zipfile.ZIP_DEFLATED) as z:
        for f in names:
            z.write(ROOT / f, f"BioHand-Twin/{f}")
    digest = hashlib.sha256(OUT.read_bytes()).hexdigest()
    OUT.with_suffix(".sha256").write_text(f"{digest}  {OUT.name}\n", encoding="utf-8")
    print(f"{OUT.relative_to(ROOT)}: {len(names)} files, {OUT.stat().st_size / 1e6:.1f} MB, sha256 {digest}")


if __name__ == "__main__":
    main()
