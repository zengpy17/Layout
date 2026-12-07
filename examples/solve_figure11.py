"""Solve the 16 Figure 11 scenes with the C++ executable and collect their layouts."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
from tempfile import NamedTemporaryFile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path, help="path to layout-opt")
    parser.add_argument("-o", "--output", type=Path, required=True, help="destination JSON")
    args = parser.parse_args()
    cases = []
    for width in (1, 2, 4, 8):
        for length in (1, 2, 4, 8):
            print(f"Solving {length} x {width} m", file=sys.stderr, flush=True)
            run = subprocess.run(
                [str(args.executable.resolve()), "--figure11", str(length), str(width)],
                stdout=subprocess.PIPE, check=True, text=True,
            )
            cases.extend(json.loads(run.stdout)["cases"])
    staging = NamedTemporaryFile(dir=args.output.parent, delete=False, mode="w", encoding="utf-8")
    pending = Path(staging.name)
    try:
        with staging as stream:
            json.dump({"cases": cases}, stream, indent=2)
            stream.write("\n")
        pending.replace(args.output)
    finally:
        pending.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
