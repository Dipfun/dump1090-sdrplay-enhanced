#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Dipfun
"""End-to-end SC16 overlap regression. Use --strict to reject adjacent peak duplicates."""
import argparse
import json
import os
import random
import struct
import subprocess
import tempfile
import threading
from pathlib import Path

BLOCK = 131072
PREFIX = 1088
WORD = bytes.fromhex("8d40621d58c382d690c8ac2863a7")


def frame(word=WORD, amp=11000):
    data = bytearray((64 + 64*len(word)) * 4)
    def pulse(start):
        for k in range(start, start + 4):
            struct.pack_into("<hh", data, 4*k, amp, 0)
    for pos in (0, 8, 28, 36):
        pulse(pos)
    for k in range(8*len(word)):
        bit = word[k // 8] & (128 >> (k % 8))
        pulse(64 + 8*k + (0 if bit else 4))
    return data


def make_buffer(nsamples, realistic_rf=False):
    if not realistic_rf:
        return bytearray(nsamples * 4)
    rng = random.Random(42)
    tile = struct.pack("<" + "h"*2048, *[rng.randint(-60, 60) for _ in range(2048)])
    return bytearray((tile * ((nsamples * 4 // len(tile)) + 1))[:nsamples * 4])


def inject_frame(buf, start, word=WORD, realistic_rf=False):
    if not realistic_rf:
        encoded = frame(word, amp=11000)
        end = min(len(buf), 4 * start + len(encoded))
        buf[4 * start:end] = encoded[:end - 4 * start]
        return
    amp = 800
    def pulse(p):
        for k in range(p, p + 4):
            off = 4 * (start + k)
            if 0 <= off and off + 4 <= len(buf):
                i, q = struct.unpack_from("<hh", buf, off)
                struct.pack_into("<hh", buf, off, i + amp, q)
    for pos in (0, 8, 28, 36):
        pulse(pos)
    for k in range(8*len(word)):
        bit = word[k // 8] & (128 >> (k % 8))
        pulse(64 + 8*k + (0 if bit else 4))


def run(binary, path, data, kind, weak_detect=None, demod=None):
    cmd = [binary, "--ifile", "-" if kind == "stdin" else str(path),
           "--iformat", "SC16", "--oversample", "--fix", "--raw", "--mlat"]
    if demod:
        cmd.extend(["--demod", demod])
    if weak_detect:
        cmd.extend(["--weak-detect", weak_detect])
    if kind != "fifo":
        if kind == "file":
            path.write_bytes(data)
        return subprocess.check_output(cmd, timeout=15, stderr=subprocess.PIPE,
                                       input=data if kind == "stdin" else None)
    os.mkfifo(path)
    errors = []
    def write():
        try:
            with path.open("wb", buffering=0) as stream:
                view = memoryview(data)
                while view:
                    for n in (1, 3, 131, 4099, 65537):
                        if view:
                            view = view[stream.write(view[:n]):]
        except OSError as exc:
            errors.append(exc)
    writer = threading.Thread(target=write, daemon=True)
    writer.start()
    output = subprocess.check_output(cmd, timeout=15, stderr=subprocess.PIPE)
    writer.join(5)
    if errors or writer.is_alive():
        raise RuntimeError("FIFO writer failed: %r" % errors)
    return output


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary")
    parser.add_argument("--strict", action="store_true")
    parser.add_argument("--weak-detect", default=None)
    parser.add_argument("--demod", default=None)
    args = parser.parse_args()
    is_v1 = (args.demod == "v1") or (args.weak_detect == "p5_iq_hybrid" and args.demod != "v2")
    realistic_rf = not is_v1
    offsets = [-20000, -2177, -2176, -2112, -2048, -1216, -1090, -1089,
               -1088, -1087, -1024, -960, -959, -896, -512, -64, -1, 0, 1, 512]
    # One occurrence per boundary, plus an empty block and a partial final read.
    data = make_buffer((len(offsets)+1)*BLOCK + 4097, realistic_rf=realistic_rf)
    starts = [(k+1)*BLOCK + o for k, o in enumerate(offsets)]
    for pos in starts:
        inject_frame(data, pos, WORD, realistic_rf=realistic_rf)
    with tempfile.TemporaryDirectory() as td:
        outputs = [run(args.binary, Path(td)/kind, data, kind, args.weak_detect, args.demod)
                   for kind in ("file", "stdin", "fifo")]
        # Last complete frame can fall entirely in the unscanned overlap.
        # Cover an exact block, a short block and a one-sample final read.
        short = bytes.fromhex("5d40621d4f94d0")
        for word in (WORD, short):
            flen = 64 + 64 * len(word)
            for size in (BLOCK, BLOCK + 1, BLOCK + 4097):
                for remaining in (0, 50, -1, -8):
                    start = size - flen - remaining
                    buf = make_buffer(size, realistic_rf=realistic_rf)
                    inject_frame(buf, start, word, realistic_rf=realistic_rf)
                    for kind in ("file", "stdin", "fifo"):
                        path = Path(td) / ("%s-%d-%d-%d" % (kind, size, remaining, len(word)))
                        out = run(args.binary, path, buf, kind, args.weak_detect, args.demod)
                        expect = ("@%012X%s;\n" % ((start+PREFIX)*3//2, word.hex())).encode()
                        if remaining < 0:
                            expect = b""
                        if out != expect:
                            raise AssertionError((kind, size, remaining, out, expect))
        cmd = [args.binary, "--ifile", "-", "--iformat", "SC16", "--oversample",
               "--quiet", "--stats", "--write-json", td]
        if args.demod:
            cmd.extend(["--demod", args.demod])
        if args.weak_detect:
            cmd.extend(["--weak-detect", args.weak_detect])
        count_buf = make_buffer(BLOCK + 960, realistic_rf=realistic_rf)
        inject_frame(count_buf, BLOCK, WORD, realistic_rf=realistic_rf)
        subprocess.run(cmd, input=bytes(count_buf), capture_output=True,
                       timeout=15, check=True)
        stats = json.loads((Path(td) / "stats.json").read_text())["total"]["local"]
        if stats["samples_processed"] != BLOCK + 960 or stats["samples_dropped"] != 0:
            raise AssertionError(stats)
    print("PASS: complete final DF11/DF17 once, truncation and sample counts")
    if len(set(outputs)) != 1:
        raise AssertionError("Different output by input transport")
    matches = [[] for _ in offsets]
    for line in outputs[0].decode().splitlines():
        if not line.startswith("@") or line[13:] != WORD.hex() + ";":
            raise AssertionError("Unexpected message " + line)
        tick = int(line[1:13], 16)
        k = min(range(len(starts)), key=lambda i: abs(tick-(starts[i]+PREFIX)*3//2))
        delta = tick - (starts[k]+PREFIX)*3//2
        if abs(delta) > 2:
            raise AssertionError("Misplaced message at offset %d, delta %d ticks" %
                                 (offsets[k], delta))
        matches[k].append(delta)
    missing = [o for o, hits in zip(offsets, matches) if not hits]
    duplicate = [o for o, hits in zip(offsets, matches) if len(hits) > 1]
    print("SC16 file/stdin/FIFO: missing", missing, "adjacent duplicates", duplicate)
    if missing or any(len(hits) > 2 for hits in matches):
        raise AssertionError("Wrong number of messages")
    if duplicate and (args.strict or not set(duplicate) <= {-1089, -1088}):
        raise AssertionError("Unexpected duplicate")
    if duplicate:
        print("KNOWN LIMIT: adjacent peaks at scan boundary, run --strict to reject")


if __name__ == "__main__":
    main()
