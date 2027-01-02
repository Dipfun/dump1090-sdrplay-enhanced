#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Dipfun
"""Measure how often V2 messages are exact, by corrected bit count and repair method.

Synthetic 8 MHz SC16 signals with known content are piped into dump1090. Each
message in the --v2-frame-log output is compared with what was transmitted:

  exact    same content as a frame transmitted at that time
  altered  a frame was transmitted at that time, with different content
  iid      DF11 whose address is right but whose interrogator code is not; the
           protocol leaves these 7 bits unprotected, so this is not counted as wrong
  ghost    no frame was transmitted at that time

Requires numpy. The channel model is simple (no multipath, white noise), so the
rates compare repair methods; they do not predict the error rate of a station.
"""
import argparse
import collections
import concurrent.futures
import json
import math
import os
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

FS = 8_000_000
SUB = 32                # waveform points per 0.5 us chip (64 MHz)
STEP = 8                # waveform points per 8 MHz sample
PREFIX = 1088           # samples dump1090 prepends before its first timestamp
NOISE = 40.0            # noise standard deviation on I and on Q, in LSB
MATCH_TICKS = 60        # 5 us at 12 MHz
WARMUP_SNR = 28.0
SCENARIOS = ("noise", "weak", "overlap", "dense")
MAX_TAIL = 2048         # longer than any transmission, in samples


def crc24(data):
    rem = 0
    for byte in data:
        rem ^= byte << 16
        for _ in range(8):
            rem = ((rem << 1) ^ 0xFFF409 if rem & 0x800000 else rem << 1) & 0xFFFFFF
    return rem


def message(rng, df, addr):
    """Build one valid message of the given downlink format."""
    if df == 17:
        tc = int(rng.choice([1, 3, 4, 9, 11, 12, 13, 15, 18, 19, 28, 29, 31],
                            p=[.01, .02, .06, .05, .3, .05, .05, .05, .01, .3, .02, .05, .03]))
        sub = {19: 1, 28: 1, 29: int(rng.integers(0, 4)), 31: 0}.get(tc, int(rng.integers(0, 8)))
        body = bytes([17 << 3 | 5]) + addr.to_bytes(3, "big") + bytes([tc << 3 | sub]) + rng.bytes(6)
        overlay = 0
    elif df == 11:
        body = bytes([11 << 3 | 5]) + addr.to_bytes(3, "big")
        overlay = int(rng.integers(1, 16)) if rng.random() < 0.5 else 0
    else:
        body = bytes([df << 3]) + rng.bytes(3)
        if df >= 16:
            body += rng.bytes(7)
        overlay = addr
    return body + (crc24(body) ^ overlay).to_bytes(3, "big")


def smooth(wave):
    """Apply roughly 0.1 us rise and fall times."""
    return np.convolve(wave, np.full(7, 1 / 7, np.float32)).astype(np.float32)


def mode_s_wave(msg):
    bits = np.unpackbits(np.frombuffer(msg, np.uint8))
    chips = np.zeros(16 + 2 * len(bits), np.float32)
    chips[[0, 2, 7, 9]] = 1
    chips[16::2] = bits
    chips[17::2] = 1 - bits
    return smooth(np.repeat(chips, SUB))


def mode_ac_wave(rng):
    wave = np.zeros(15 * 93, np.float32)
    for k in range(15):                       # F1 to F2, 1.45 us apart, 0.45 us wide
        if k in (0, 14) or (k != 7 and rng.random() < 0.5):
            wave[93 * k:93 * k + 29] = 1
    return smooth(wave)


def schedule(rng, name, seconds, naircraft):
    """Return transmissions (start in samples, message or None, SNR in dB, aircraft) and warm-up end."""
    total = int(seconds * FS)
    addrs = rng.choice(np.arange(0x380000, 0x4D0000), naircraft, replace=False)
    tx = []
    pos = 4000.0
    # Strong clean squitters first, so that every address is known to the decoder.
    for _ in range(2):
        for k, addr in enumerate(addrs):
            tx.append((pos + rng.random(), message(rng, 17, int(addr)), WARMUP_SNR, k))
            pos += 1600
    warm_end = pos

    def one(start, snr, k=None):
        k = int(rng.integers(naircraft)) if k is None else k
        df = int(rng.choice([17, 11, 0, 4, 5, 16, 20, 21],
                            p=[.35, .25, .12, .08, .04, .04, .08, .04]))
        tx.append((start, message(rng, df, int(addrs[k])), snr, k))

    if name == "weak":
        while pos < total - 4000:
            one(pos + 400 * rng.random(), rng.uniform(2, 14))
            pos += 1600
    elif name == "overlap":
        while pos < total - 6000:
            snr = rng.uniform(10, 30)
            start = pos + 1000 + 400 * rng.random()
            one(start, snr)
            one(start + rng.uniform(-900, 900), snr - rng.uniform(0, 15))
            pos += 3800
    elif name == "dense":
        level = rng.uniform(3, 32, naircraft)
        for start in np.sort(rng.uniform(pos, total - 4000, rng.poisson(3000 * (total - pos) / FS))):
            k = int(rng.integers(naircraft))
            one(float(start), level[k] + rng.normal(0, 2), k)
        for start in rng.uniform(pos, total - 4000, rng.poisson(6000 * (total - pos) / FS)):
            tx.append((float(start), None, rng.uniform(3, 32), -1))
    tx.sort(key=lambda item: item[0])
    return tx, warm_end, total, {int(a) for a in addrs}


def generate(rng, tx, total, naircraft):
    """Yield the signal as SC16 bytes, one quarter of a second at a time."""
    carrier = np.clip(rng.normal(0, 250e3, naircraft), -900e3, 900e3)
    size = FS // 4
    tail = np.zeros(MAX_TAIL, np.complex64)
    nxt = 0
    for base in range(0, total, size):
        n = min(size, total - base)
        buf = np.zeros(n + MAX_TAIL, np.complex64)
        buf[:MAX_TAIL] = tail
        while nxt < len(tx) and tx[nxt][0] < base + n:
            start, msg, snr, k = tx[nxt]
            nxt += 1
            wave = mode_ac_wave(rng) if msg is None else mode_s_wave(msg)
            freq = rng.uniform(-2e6, 2e6) if msg is None else carrier[k] + rng.normal(0, 2e3)
            first = math.ceil(start)
            env = wave[int((first - start) * STEP)::STEP]
            amp = math.sqrt(2) * NOISE * 10 ** (snr / 20)
            phase = 2 * np.pi * (freq / FS * np.arange(len(env)) + rng.random())
            at = first - base
            buf[at:at + len(env)] += (amp * env * np.exp(1j * phase)).astype(np.complex64)
        tail = buf[n:].copy()
        out = np.empty((n, 2), np.float32)
        out[:, 0] = buf[:n].real
        out[:, 1] = buf[:n].imag
        out += NOISE * rng.standard_normal((n, 2), np.float32)
        yield np.clip(np.rint(out), -32767, 32767).astype("<i2").tobytes()


def classify(tx, log, warm_end, known):
    """Compare logged messages with transmissions. Warm-up is counted separately."""
    truth = [(1.5 * (start + PREFIX), msg.hex()) for start, msg, _, _ in tx if msg is not None]
    times = np.array([t for t, _ in truth])
    warm_tick = 1.5 * (warm_end + PREFIX) - MATCH_TICKS
    used = set()
    counts = collections.Counter()
    warm = collections.Counter()
    errors = []
    for line in log:
        if line.startswith("#"):
            continue
        ts, msg, bits, method, sic = line.split()
        ts, bits = int(ts), int(bits)
        lo = int(np.searchsorted(times, ts - MATCH_TICKS))
        hi = int(np.searchsorted(times, ts + MATCH_TICKS, side="right"))
        same = [k for k in range(lo, hi) if truth[k][1] == msg]
        if same:
            fresh = [k for k in same if k not in used]
            used.update(fresh[:1])
            verdict = "exact" if fresh else "repeat"
        else:
            verdict = "altered" if hi > lo else "ghost"
            if msg[:2] == "5d" and any(
                    len(truth[k][1]) == 14 and (int(truth[k][1], 16) ^ int(msg, 16)) < 128 for k in range(lo, hi)):
                verdict = "iid"
        if ts < warm_tick:
            warm[verdict] += 1
            continue
        df = int(msg[:2], 16) >> 3
        counts[(df, bits, method, int(sic), verdict)] += 1
        if verdict in ("altered", "ghost"):
            raw = bytes.fromhex(msg)
            addr = int(msg[2:8], 16) if df in (11, 17, 18) else crc24(raw[:-3]) ^ int(msg[-6:], 16)
            errors.append({"ts12": ts, "msg": msg, "bits": bits, "method": method, "verdict": verdict,
                           "known_address": addr in known,
                           "sent": [truth[k][1] for k in range(lo, hi)]})
    sent = int(np.count_nonzero(times >= warm_tick))
    return counts, warm, sent, errors


def run_one(job):
    binary, wrapper, scenario, seed, seconds, naircraft, options = job
    rng = np.random.default_rng([SCENARIOS.index(scenario), seed])
    tx, warm_end, total, known = schedule(rng, scenario, seconds, naircraft)
    with tempfile.TemporaryDirectory() as tmp:
        log = Path(tmp) / "frames"
        err = Path(tmp) / "stderr"
        with err.open("wb") as stderr:
            proc = subprocess.Popen([*wrapper, binary, "--ifile", "-", "--iformat", "SC16", "--oversample", "--quiet",
                                     "--stats", "--write-json", tmp, "--v2-frame-log", str(log), *options],
                                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=stderr)
            try:
                for block in generate(rng, tx, total, naircraft):
                    proc.stdin.write(block)
                proc.stdin.close()
            except BrokenPipeError:
                pass
            code = proc.wait()
        if code:
            raise RuntimeError("dump1090 failed (%d): %s" % (code, err.read_text()[-500:]))
        lines = log.read_text().splitlines()
        stats = json.loads((Path(tmp) / "stats.json").read_text())["total"]["local"]
    logged = collections.Counter(int(x.split()[2]) for x in lines if x[0] != "#")
    if [logged[k] for k in range(6)] != stats["v2_corrected"]:
        raise RuntimeError("frame log and stats.json disagree: %r %r" % (logged, stats["v2_corrected"]))
    if stats["samples_dropped"]:
        raise RuntimeError("samples dropped during playback")
    counts, warm, sent, errors = classify(tx, lines, warm_end, known)
    if warm["exact"] != 2 * naircraft:
        raise RuntimeError("only %d of %d strong warm-up frames decoded" % (warm["exact"], 2 * naircraft))
    return scenario, seed, counts, sent, errors


def wilson(bad, n, z=1.96):
    if not n:
        return 0.0, 1.0
    p = bad / n
    mid = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z / (1 + z * z / n) * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return max(0.0, mid - half), min(1.0, mid + half)


def table(title, counts, key):
    rows = collections.defaultdict(collections.Counter)
    for item, n in counts.items():
        rows[key(item)][item[4]] += n
    print("\n" + title)
    print("  %-22s %9s %8s %7s %7s %7s %10s  %s" % ("", "exact", "altered", "ghost", "iid", "repeat", "wrong", "95% interval"))
    for name in sorted(rows):
        r = rows[name]
        bad = r["altered"] + r["ghost"]
        n = bad + r["exact"] + r["iid"]
        lo, hi = wilson(bad, n)
        print("  %-22s %9d %8d %7d %7d %7d %9.3f%%  %.3f%% - %.3f%%" % (
            name, r["exact"], r["altered"], r["ghost"], r["iid"], r["repeat"], 100 * bad / n if n else 0, 100 * lo, 100 * hi))


def family(df):
    return "DF%d" % df if df in (11, 17, 18) else "DF0/4/5/16/20/21"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("binary", nargs="?", default="./dump1090")
    parser.add_argument("--scenario", choices=SCENARIOS, action="append", help="repeatable (default: all)")
    parser.add_argument("--seconds", type=float, default=10, help="signal length of each run")
    parser.add_argument("--runs", type=int, default=4, help="runs per scenario, one seed each")
    parser.add_argument("--seed", type=int, default=1, help="first seed")
    parser.add_argument("--aircraft", type=int, default=80, help="addresses known to the decoder")
    parser.add_argument("--jobs", type=int, default=os.cpu_count())
    parser.add_argument("--json", type=Path, help="also write counts and every wrong message")
    parser.add_argument("--option", action="append", default=[],
                        help="extra dump1090 option, e.g. --option=--v2-no-soft")
    parser.add_argument("--wrapper", default="",
                        help="command to run dump1090 under, e.g. 'valgrind -q --error-exitcode=9'")
    args = parser.parse_args()
    if 2 * args.aircraft * 1600 + 20000 > args.seconds * FS:
        parser.error("--seconds is too short for this many aircraft")

    binary = str(Path(args.binary).resolve())
    scenarios = args.scenario or list(SCENARIOS)
    jobs = [(binary, shlex.split(args.wrapper), s, args.seed + k, args.seconds, args.aircraft, args.option)
            for s in scenarios for k in range(args.runs)]
    with concurrent.futures.ProcessPoolExecutor(args.jobs) as pool:
        results = list(pool.map(run_one, jobs))

    for scenario in scenarios:
        mine = [r for r in results if r[0] == scenario]
        counts = sum((r[2] for r in mine), collections.Counter())
        sent = sum(r[3] for r in mine)
        exact = sum(n for k, n in counts.items() if k[4] == "exact")
        print("\n=== %s: %d frames sent, %d decoded exactly (%.1f%%), %g s of signal" % (
            scenario, sent, exact, 100 * exact / sent if sent else 0, args.seconds * args.runs))
        table("By corrected bits", counts, lambda k: "%d bit" % k[1])
        table("By format and method", counts, lambda k: "%s %s" % (family(k[0]), k[2]))
        table("DF17/18 by method and bits", {k: n for k, n in counts.items() if k[0] in (17, 18)},
              lambda k: "%s %d" % (k[2], k[1]))
        known = [e["known_address"] for r in mine for e in r[4]]
        if known:
            print("\n  %d of %d wrong messages carry the address of a tracked aircraft" % (sum(known), len(known)))
    if args.json:
        args.json.write_text(json.dumps([{
            "scenario": s, "seed": seed, "sent": sent, "errors": errors,
            "counts": [dict(zip(("df", "bits", "method", "sic", "verdict", "count"), (*k, n)))
                       for k, n in sorted(c.items())]} for s, seed, c, sent, errors in results], indent=1))


if __name__ == "__main__":
    sys.exit(main())
