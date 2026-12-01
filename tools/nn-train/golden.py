# SPDX-License-Identifier: BSD-3-Clause
"""Write models/<name>/golden.json from models/<name>/model.json (ADR-0054).

A reference forward pass of the `oxipilot-mlp-1` format in double
precision, with the Python standard library only, so it shares no code
with `core-nn`: `nngen` then checks the Rust model against it. A model
exported from a trainer should prefer the trainer's own outputs for the
golden file; this script is for a model written by other means, and for
the example.

    python tools/nn-train/golden.py models/<name> [--count 32] [--seed 1]

The inputs are the corners of each input's training range (all at min,
all at max, all at mean) and `count - 3` points drawn uniformly inside
it with a fixed seed.
"""

import argparse
import json
import random
import sys
from pathlib import Path


def act(name, v):
    if name == "relu":
        return v if v > 0.0 else 0.0
    if name == "hardtanh":
        return -1.0 if v < -1.0 else (1.0 if v > 1.0 else v)
    if name == "identity":
        return v
    sys.exit(f"activation {name!r} unknown")


def forward(model, x):
    h = []
    for i, spec in enumerate(model["inputs"]):
        v = min(max(x[i], spec["min"]), spec["max"])
        h.append((v - spec["mean"]) * spec["scale"])
    for layer in model["layers"]:
        h = [act(layer["activation"], b + sum(w * v for w, v in zip(row, h)))
             for row, b in zip(layer["weights"], layer["bias"])]
    return [v * o["scale"] + o["offset"] for v, o in zip(h, model["outputs"])]


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("folder", type=Path)
    p.add_argument("--count", type=int, default=32)
    p.add_argument("--seed", type=int, default=1)
    a = p.parse_args()
    model = json.loads((a.folder / "model.json").read_text(encoding="utf-8"))
    rng = random.Random(a.seed)
    ins = model["inputs"]
    xs = [[s["min"] for s in ins], [s["max"] for s in ins], [s["mean"] for s in ins]]
    while len(xs) < a.count:
        xs.append([round(rng.uniform(s["min"], s["max"]), 6) for s in ins])
    ys = [forward(model, x) for x in xs]

    def rows(vs):
        return ",\n".join("  " + json.dumps(v) for v in vs)

    text = '{\n "inputs": [\n' + rows(xs) + '\n ],\n "outputs": [\n' + rows(ys) + "\n ]\n}\n"
    out = a.folder / "golden.json"
    out.write_text(text, encoding="utf-8", newline="\n")
    print(f"golden.py: wrote {out} ({len(xs)} vectors)")


if __name__ == "__main__":
    main()
