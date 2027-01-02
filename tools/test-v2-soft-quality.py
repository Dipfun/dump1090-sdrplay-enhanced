#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Dipfun
"""Check that --v2-soft-quality filters V2 multi-bit repairs, on signals with known content."""
import collections
import concurrent.futures
import json
import subprocess
import sys
import tempfile
from pathlib import Path

BENCH = Path(__file__).with_name("bench-v2-truth.py")
SEARCHES = ("mitm", "hdr")      # the repair methods the threshold applies to


def repairs(binary, quality):
    """Return accepted mitm and hdr repairs by bit count, and the number of exact messages."""
    option = [] if quality is None else ["--option=--v2-soft-quality", "--option=%d" % quality]
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "counts.json"
        subprocess.run([sys.executable, str(BENCH), binary, "--scenario", "overlap", "--scenario", "dense", "--runs", "1",
                        "--seconds", "6", "--aircraft", "40", "--jobs", "1", "--json", str(out), *option],
                       check=True, stdout=subprocess.DEVNULL)
        rows = [row for run in json.loads(out.read_text()) for row in run["counts"]]
    bits = collections.Counter()
    for row in rows:
        if row["method"] in SEARCHES:
            bits[row["bits"]] += row["count"]
    return bits, sum(row["count"] for row in rows if row["verdict"] == "exact")


def main():
    binary = sys.argv[1] if len(sys.argv) > 1 else "./dump1090"
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        (default, exact), (same, _), (off, exact_off), (most, _) = pool.map(
            lambda q: repairs(binary, q), (None, 600, 0, 1000))
    print("accepted repairs by bit count: off %s, default %s, strictest %s" % (
        *(dict(sorted(c.items())) for c in (off, default, most)),))

    assert default == same, "the default is not 600"
    # The threshold rises with the bit count, so 5-bit repairs must lose the largest share.
    assert off[5] >= 20, "the test signal needs more 5-bit repairs"
    assert 0 < default[5] < 0.85 * off[5], "the default must refuse a clear share of 5-bit repairs, not all"
    assert default[3] > 0.95 * off[3], "the default must keep nearly all 3-bit repairs"
    assert most[5] == 0, "no 5-bit repair can reach the strictest threshold"
    assert sum(most.values()) < sum(default.values()) < sum(off.values())
    assert exact > 0.995 * exact_off, "the default must not cost a visible share of exact messages"
    print("PASS: --v2-soft-quality filters V2 multi-bit repairs")


if __name__ == "__main__":
    main()
