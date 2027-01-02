#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2026 Dipfun
set -euo pipefail

echo "==> Running CPR unit tests"
./cprtests

echo "==> Running CRC syndrome table tests"
./crctests 1 1

echo "==> Running 8 MHz demodulator & RSSI alignment tests"
./demod8000tests
./demod8000tests --preamble-single

echo "==> Running SDRplay config resolution & null-safety tests"
./sdrplaytests

echo "==> Running tracking hash table & dynamic icao_filter tests"
./tracktests

echo "==> Testing the consistency check on network output"
./sendfiltertests
python3 tools/test-send-filter.py ./dump1090

echo "==> Testing that the V2 demodulator forgets departed aircraft"
./demodv2tests

echo "==> Testing altitude reporting and map updates"
./altitudetests
if command -v node >/dev/null 2>&1; then
  node tools/test-plane-altitude.js
else
  echo "SKIP: install Node.js to run the map altitude test"
fi

echo "==> Running stats.json dynamic buffer test (>4096 bytes)"
python3 - <<'PY'
import json, subprocess

raw = subprocess.check_output(["./statsjsontests"], text=True)
assert len(raw) > 4096, f"Expected >4096 bytes, got {len(raw)}"
data = json.loads(raw)

for section in ("latest", "last1min", "last5min", "last15min", "total"):
    sec = data[section]
    for key in ("start", "end", "local", "remote", "http_requests", "cpr", "altitude_suppressed", "cpu", "tracks", "messages"):
        assert key in sec, (section, key)
    loc = sec["local"]
    for key in ("samples_processed", "samples_dropped", "modeac", "modes", "bad", "unknown_icao", "accepted", "v2_corrected", "signal", "noise", "peak_signal", "strong_signals"):
        assert key in loc, (section, "local", key)
    assert len(loc["accepted"]) >= 2, (section, loc["accepted"])
    rem = sec["remote"]
    for key in ("modeac", "modes", "bad", "unknown_icao", "accepted"):
        assert key in rem, (section, "remote", key)
    assert len(rem["accepted"]) >= 2, (section, rem["accepted"])
    out = sec["net_output"]
    assert out["send_all"] is False and all(len(out[k]) == 6 for k in ("sent", "unverifiable", "inconsistent")), (section, out)
    cpr = sec["cpr"]
    for key in ("surface", "airborne", "global_ok", "global_bad", "global_range", "global_speed", "global_skipped", "local_ok", "local_aircraft_relative", "local_receiver_relative", "local_skipped", "local_range", "local_speed", "filtered", "soft2_rejected"):
        assert key in cpr, (section, "cpr", key)
    assert set(sec["cpu"].keys()) == {"demod", "reader", "background"}
    assert set(sec["tracks"].keys()) == {"all", "single_message"}

assert data["preamble_contrast_8000"] == {
    "configured": 150,
    "effective": 200,
    "adaptive_enabled": True,
    "shedding_active": True,
    "shedding_events": 18446744073709551615,
}, data["preamble_contrast_8000"]
assert data["latest"]["local"]["samples_processed"] == 18000000000000000000
print(f"PASS [statsjsontests]: valid JSON, {len(raw)} bytes (>4096), all legacy and contrast fields verified")
PY

echo "==> Testing V2 frame log against synthetic signals with known content"
if python3 -c "import numpy" >/dev/null 2>&1; then
  python3 tools/bench-v2-truth.py --scenario weak --scenario dense --runs 1 --seconds 1 --aircraft 40 >/dev/null
  echo "PASS: strong frames exact, frame log matches v2_corrected in stats.json"
  python3 tools/test-v2-soft-quality.py ./dump1090
  if command -v valgrind >/dev/null 2>&1; then
    python3 tools/bench-v2-truth.py --scenario overlap --scenario dense --runs 1 --seconds 0.15 --aircraft 20 \
      --wrapper "valgrind -q --error-exitcode=9" >/dev/null
    echo "PASS: V2 demodulator reads no uninitialized memory"
  else
    echo "SKIP: install valgrind to check V2 for uninitialized memory"
  fi
else
  echo "SKIP: install numpy to run the V2 ground-truth test"
fi
set +e
./dump1090 --v2-frame-log /nonexistent/log --ifile testfiles/modes1.bin --quiet >/dev/null 2>&1
frame_log_rc=$?
set -e
test "$frame_log_rc" -ne 0
echo "PASS: unwritable --v2-frame-log returns non-zero"
for bad_val in -1 1001 abc ""; do
  set +e
  sq_bad="$(./dump1090 --v2-soft-quality "$bad_val" --ifile testfiles/modes1.bin --quiet 2>&1)"
  sq_rc=$?
  set -e
  test "$sq_rc" -ne 0
  echo "$sq_bad" | grep -q "Invalid value '$bad_val' for --v2-soft-quality"
done
echo "PASS: --v2-soft-quality rejects invalid values"

echo "==> Running offline Mode-S decoding test (testfiles/modes1.bin)"
stats_out="$(./dump1090 --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
echo "$stats_out" | grep -q "259 total usable messages"
echo "$stats_out" | grep -q "1 unique aircraft tracks"
echo "$stats_out" | grep -q "Normal exit."
echo "PASS: modes1.bin decoded 259 usable messages (default --fix) and 1 aircraft track"

echo "==> Testing CRC CLI flags (--no-fix, default/--fix, --fix --fix-soft2, contradictory)"
help_out="$(./dump1090 --help-all 2>&1 || true)"
echo "$help_out" | grep -q -- "--fix-soft2"
echo "$help_out" | grep -q -- "--no-fix-soft2"
echo "$help_out" | grep -q -- "--soft1-guard"
echo "$help_out" | grep -q -- "--no-soft1-guard"
echo "$help_out" | grep -q -- "phys6"
# The short help must stay short: no testing option there.
short_help="$(./dump1090 --help 2>&1)"
[[ "$short_help" == *"--interactive"* && "$short_help" != *"--soft1-guard"* ]]
nofix_out="$(./dump1090 --no-fix --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
echo "$nofix_out" | grep -q "256 total usable messages"
echo "$nofix_out" | grep -q "Normal exit."
for flags in "--fix" "--fix --no-fix-soft2" "--fix --fix-soft2" "--fix --fix-soft2 --no-fix-soft2"; do
  # shellcheck disable=SC2086
  flag_out="$(./dump1090 $flags --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
  echo "$flag_out" | grep -q "259 total usable messages"
  echo "$flag_out" | grep -q "Normal exit."
done
for flags in "--fix-soft2 --no-fix" "--no-fix --fix-soft2"; do
  # shellcheck disable=SC2086
  flag_out="$(./dump1090 $flags --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
  echo "$flag_out" | grep -q "256 total usable messages"
  echo "$flag_out" | grep -q "Normal exit."
done
echo "PASS: CRC CLI flags on modes1.bin (--no-fix=256, --fix=259, contradictory safe)"

echo "==> Testing --preamble-contrast CLI guards"
echo "$help_out" | grep -q -- "--preamble-contrast"
set +e
pt_miss="$(./dump1090 --preamble-contrast 2>&1)"
pt_miss_rc=$?
set -e
test "$pt_miss_rc" -ne 0
echo "$pt_miss" | grep -q "Unknown or not enough arguments for option '--preamble-contrast'"

for bad_val in 0 109 301 abc ""; do
  set +e
  pt_bad="$(./dump1090 --preamble-contrast "$bad_val" 2>&1)"
  pt_bad_rc=$?
  set -e
  test "$pt_bad_rc" -ne 0
  echo "$pt_bad" | grep -q "Invalid value '$bad_val' for --preamble-contrast"
done

for ok_val in 110 150 200 300; do
  pt_ok="$(./dump1090 --preamble-contrast "$ok_val" --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
  echo "$pt_ok" | grep -q "Normal exit."
done
echo "$help_out" | grep -q -- "--preamble-contrast-adaptive"
echo "$help_out" | grep -q -- "--no-preamble-contrast-adaptive"
echo "$help_out" | grep -q -- "--position-confirm"
python3 - <<'PY'
import json, os, subprocess, tempfile

with tempfile.TemporaryDirectory() as tmp:
    cases = [
        ("default_quiet", [], {"configured": 150, "effective": 150, "adaptive_enabled": True, "shedding_active": False, "shedding_events": 0}),
        ("fixed_200_quiet", ["--preamble-contrast", "200", "--no-preamble-contrast-adaptive"], {"configured": 200, "effective": 200, "adaptive_enabled": False, "shedding_active": False, "shedding_events": 0}),
        ("adaptive_toggle_quiet", ["--preamble-contrast", "160", "--no-preamble-contrast-adaptive", "--preamble-contrast-adaptive"], {"configured": 160, "effective": 160, "adaptive_enabled": True, "shedding_active": False, "shedding_events": 0}),
    ]
    for name, flags, expected in cases:
        jdir = os.path.join(tmp, name)
        os.makedirs(jdir, exist_ok=True)
        subprocess.run(
            ["./dump1090", *flags, "--ifile", "testfiles/modes1.bin", "--quiet", "--stats", "--write-json", jdir],
            check=True, capture_output=True, text=True,
        )
        with open(os.path.join(jdir, "stats.json"), encoding="utf-8") as f:
            data = json.load(f)
        got = data["preamble_contrast_8000"]
        assert got == expected, (name, got, expected)
print("PASS: stats.json preamble_contrast_8000 fields verified in --quiet mode")
PY
echo "PASS: --preamble-contrast CLI validation works safely"

echo "==> Testing --weak-detect CLI guards, UC8 option equivalence, and P5_iq_hybrid"
echo "$help_out" | grep -q -- "--weak-detect"
echo "$help_out" | grep -q -- "p5_iq_hybrid"
set +e
wd_miss="$(./dump1090 --weak-detect 2>&1)"
wd_miss_rc=$?
set -e
test "$wd_miss_rc" -ne 0
echo "$wd_miss" | grep -q "Unknown or not enough arguments for option '--weak-detect'"

for bad_wd in p4_hybrid bad 1 ""; do
  set +e
  wd_bad="$(./dump1090 --weak-detect "$bad_wd" 2>&1)"
  wd_bad_rc=$?
  set -e
  test "$wd_bad_rc" -ne 0
  echo "$wd_bad" | grep -q "Invalid value '$bad_wd' for --weak-detect"
done

wd_def="$(./dump1090 --ifile testfiles/modes1.bin --raw --mlat 2>/dev/null)"
wd_none="$(./dump1090 --weak-detect none --ifile testfiles/modes1.bin --raw --mlat 2>/dev/null)"
wd_override="$(./dump1090 --weak-detect p5_iq_hybrid --weak-detect none --ifile testfiles/modes1.bin --raw --mlat 2>/dev/null)"
test "$wd_def" = "$wd_none"
test "$wd_def" = "$wd_override"
./callback_overlap_test
timeout --foreground -k 1 5 ./input_failure_test thread
echo "PASS: failed reader creation exits with an input error"

echo "==> Testing V2 demodulator CLI guards (--demod, --v2-arch, --v2-stats) and 8 MHz default"
echo "$help_out" | grep -q -- "--demod"
echo "$help_out" | grep -q -- "--v2-arch"
echo "$help_out" | grep -q -- "--v2-stats"
for opt in --demod --v2-arch; do
  set +e
  v2_miss="$(./dump1090 "$opt" 2>&1)"
  v2_miss_rc=$?
  set -e
  test "$v2_miss_rc" -ne 0
  echo "$v2_miss" | grep -q "Unknown or not enough arguments for option '$opt'"
done
for bad_dm in v3 a5 "" V2; do
  set +e
  v2_bad="$(./dump1090 --demod "$bad_dm" 2>&1)"
  v2_bad_rc=$?
  set -e
  test "$v2_bad_rc" -ne 0
  echo "$v2_bad" | grep -q "Invalid value '$bad_dm' for --demod"
done
for bad_arch in a0 a7 v2 "" A5; do
  set +e
  v2_bad="$(./dump1090 --v2-arch "$bad_arch" 2>&1)"
  v2_bad_rc=$?
  set -e
  test "$v2_bad_rc" -ne 0
  echo "$v2_bad" | grep -q "Invalid value '$bad_arch' for --v2-arch"
done
v2_def_log="$(./dump1090 --ifile /dev/null --iformat SC16 --oversample --quiet --stats --v2-stats 2>&1)"
echo "$v2_def_log" | grep -q "Using V2 demodulator: A5 (8.0 MHz native I/Q)"
echo "$v2_def_log" | grep -q "V2 stats (arch=A5 rate=8.0M)"
v1_fb_log="$(./dump1090 --demod v1 --ifile /dev/null --iformat SC16 --oversample --quiet --stats 2>&1)"
echo "$v1_fb_log" | grep -q "Using sample converter: SC16"
echo "PASS: V2-A5 default 8 MHz selection, --demod v1 fallback, and CLI guards verified"

python3 tools/test-sc16-overlap.py --strict ./dump1090
python3 tools/test-sc16-overlap.py --strict --demod v1 ./dump1090
python3 tools/test-sc16-overlap.py --strict --demod v1 --weak-detect p5_iq_hybrid ./dump1090
echo "PASS: V2-A5 default, V1, and V1 P5_iq_hybrid strict SC16 overlap (file/stdin/FIFO) verified"

if echo "$help_out" | grep -q -- "--adsbMode"; then
  # Mock the SDK in the test binary. Verify the error status and the exact
  # sequence of resource acquisitions and releases, including a bad answer at selection.
  ./input_failure_test I OVLDUC <<< "abc"
  # Two receivers and nobody to answer: the first one is selected (2S then fails on purpose).
  for pair in O:O V:OVC 2S:OVLDSUC S:OVLDSUC P:OVLDSUPRC A:OVLDSUPARC F:OVLDSUPAFXRC; do
    timeout --foreground -k 1 5 ./input_failure_test "${pair%:*}" "${pair#*:}" </dev/null
  done
  echo "PASS: SDRplay initialization failures and cleanup order"
  echo "==> Testing SDRplay --adsbMode CLI guards (SDRPLAY=1)"
  set +e
  miss_out="$(./dump1090 --adsbMode 2>&1)"
  miss_rc=$?
  set -e
  test "$miss_rc" -ne 0
  echo "$miss_out" | grep -q "Unknown or not enough arguments for option '--adsbMode'"

  for bad_val in -1 4 abc ""; do
    set +e
    bad_out="$(./dump1090 --adsbMode "$bad_val" 2>&1)"
    bad_rc=$?
    set -e
    test "$bad_rc" -ne 0
    echo "$bad_out" | grep -q "Invalid value '$bad_val' for --adsbMode"
  done

  ok_out="$(./dump1090 --adsbMode 2 --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
  echo "$ok_out" | grep -q "Normal exit."
  echo "PASS: --adsbMode CLI validation works safely"

  echo "==> Testing SDRplay manual gain CLI guards (SDRPLAY=1)"
  for opt in --rsp-lna-state --rsp-ifgr --rsp-gain-mode; do
    set +e
    miss_out="$(./dump1090 "$opt" 2>&1)"
    miss_rc=$?
    set -e
    test "$miss_rc" -ne 0
    echo "$miss_out" | grep -q "Unknown or not enough arguments for option '$opt'"
  done

  echo "$help_out" | grep -q "RSP1B: 0..8 at 1090 MHz"
  echo "$help_out" | grep -q "default: 20"

  for bad_val in -1 19 28 abc ""; do
    set +e
    bad_out="$(./dump1090 --rsp-lna-state "$bad_val" 2>&1)"
    bad_rc=$?
    set -e
    test "$bad_rc" -ne 0
    echo "$bad_out" | grep -q "Invalid value '$bad_val' for --rsp-lna-state"
  done

  for bad_val in 19 60 abc ""; do
    set +e
    bad_out="$(./dump1090 --rsp-ifgr "$bad_val" 2>&1)"
    bad_rc=$?
    set -e
    test "$bad_rc" -ne 0
    echo "$bad_out" | grep -q "Invalid value '$bad_val' for --rsp-ifgr"
  done

  for bad_val in fixed 1 "" AUTO; do
    set +e
    bad_out="$(./dump1090 --rsp-gain-mode "$bad_val" 2>&1)"
    bad_rc=$?
    set -e
    test "$bad_rc" -ne 0
    echo "$bad_out" | grep -q "Invalid value '$bad_val' for --rsp-gain-mode"
  done

  echo "$help_out" | grep -q "auto-dynamic"
  ok_out="$(./dump1090 --rsp-lna-state 3 --rsp-ifgr 35 --rsp-gain-mode manual --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
  echo "$ok_out" | grep -q "Normal exit."
  ok_out="$(./dump1090 --rsp-gain-mode auto --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
  echo "$ok_out" | grep -q "Normal exit."
  ok_out="$(./dump1090 --rsp-lna-state 2 --rsp-ifgr 35 --rsp-gain-mode auto-dynamic --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
  echo "$ok_out" | grep -q "Normal exit."
  echo "PASS: --rsp-lna-state, --rsp-ifgr, --rsp-gain-mode CLI validation works safely"
fi

echo "==> Testing 8 MHz SC16 2-bit soft-decision & console/JSON stats export"
python3 - <<'PY'
import json, os, struct, subprocess, tempfile

def modes_crc(msg_bytes):
    poly = 0xfff409
    crc = 0
    for b in msg_bytes[:-3]:
        crc ^= b << 16
        for _ in range(8):
            if crc & 0x800000:
                crc = ((crc << 1) ^ poly) & 0xffffff
            else:
                crc = (crc << 1) & 0xffffff
    return crc

def build_df17():
    msg = bytearray([0x8D, 0x48, 0x40, 0xD6, 0x20, 0x2C, 0xC3, 0x71, 0xC3, 0x2C, 0xE0, 0x00, 0x00, 0x00])
    crc = modes_crc(msg)
    msg[11] ^= (crc >> 16) & 0xff
    msg[12] ^= (crc >> 8) & 0xff
    msg[13] ^= crc & 0xff
    return bytes(msg)

def encode_frame(buf, msg_start, msg, hi, lo, weak_ok=(), weak_bad=()):
    pre = msg_start - 64
    for p in (0, 8, 28, 36):
        for s in range(4):
            buf[(pre + p + s) * 2] = hi
    for bit in range(112):
        val = (msg[bit // 8] >> (7 - (bit % 8))) & 1
        bhi, blo = hi, lo
        if bit in weak_ok:
            bhi, blo = 2520, 2500
        elif bit in weak_bad:
            bhi, blo = 2520, 2500
            val ^= 1
        first, second = (bhi, blo) if val else (blo, bhi)
        base = msg_start + bit * 8
        for s in range(4):
            buf[(base + s) * 2] = first
            buf[(base + 4 + s) * 2] = second

msg = build_df17()
nsamples = 16384
buf = [0] * (nsamples * 2)
# Fill background with I=2500 (mag ~5000 after SC16 x2 scaling)
for i in range(nsamples):
    buf[i * 2] = 2500
# Frame 1: clean DF17 at 2048 so ICAO 4840D6 is learned
encode_frame(buf, 2048, msg, 7500, 2500)
# Frame 2: weak 2-bit corrupted DF17 at 6144 (only recoverable with --fix --fix-soft2)
encode_frame(buf, 6144, msg, 7500, 2500, weak_ok=(19, 84), weak_bad=(38, 74))

with tempfile.TemporaryDirectory() as tmp:
    iq_path = os.path.join(tmp, "soft2_8m.sc16")
    with open(iq_path, "wb") as f:
        f.write(struct.pack("<" + "h" * len(buf), *buf))

    replay = ["./dump1090", "--demod", "v1", "--ifile", iq_path, "--iformat", "SC16", "--oversample",
              "--fix", "--fix-soft2"]
    for args in (["--soft2-8m"], ["--soft2-8m", "shape7"], ["--soft2-8m", "margin3"],
                 ["--phase-8m"], ["--filter-8m"], ["--filter-8m", "bad"], ["--phase-8m", "3"]):
        assert subprocess.run(replay + args, capture_output=True).returncode != 0
    default = subprocess.check_output(replay + ["--raw"], stderr=subprocess.DEVNULL)
    # Frozen stdout from V1.1.0-rc.1 (84530f67caed206bb18ffcd3d2ef07a45d3fea1c).
    # Both clean and soft2 messages, including their exact 12 MHz timestamps.
    golden = (b"@0000000012008d4840d6202cc371c32ce0576098;\n"
              b"@000000002A008d4840d6202cc371c32ce0576098;\n")
    for opts in ([], ["--weak-detect", "none"],
                 ["--weak-detect", "p5_iq_hybrid", "--weak-detect", "none"]):
        got = subprocess.check_output(replay + ["--raw", "--mlat"] + opts, stderr=subprocess.PIPE)
        assert got == golden, (opts, got)
    print("PASS: SC16 8 MHz V1 vs V1.1.0 frozen raw/MLAT output, default, none and override")
    explicit = subprocess.check_output(replay + ["--raw", "--filter-8m", "uniform", "--phase-8m", "1"],
                                       stderr=subprocess.DEVNULL)
    assert default and default == explicit
    for mode in ("legacy", "margin4", "margin5", "margin6", "shape4", "shape5", "shape6",
                 "overlap4", "overlap5", "overlap6", "phys6"):
        assert default == subprocess.check_output(replay + ["--raw", "--soft2-8m", mode],
                                                  stderr=subprocess.DEVNULL), mode
    assert default == subprocess.check_output(replay + ["--raw", "--soft2-8m", "phys6", "--soft1-guard"],
                                              stderr=subprocess.DEVNULL)
    assert default == subprocess.check_output(replay + ["--raw", "--soft2-8m", "phys6", "--soft1-guard", "--no-soft1-guard"],
                                              stderr=subprocess.DEVNULL)
    for weight in ("uniform", "center2", "center3"):
        for radius in ("1", "2"):
            out = subprocess.check_output(replay + ["--quiet", "--stats", "--stats-8m",
                                                    "--filter-8m", weight, "--phase-8m", radius],
                                          stderr=subprocess.STDOUT, text=True)
            assert "df17_clean=1 df17_fix1=0 df17_fix2=1" in out, (weight, radius, out)

    cases = [
        ("default",               [],                                     [1, 0]),
        ("--no-fix",              ["--no-fix"],                           [1]),
        ("--fix",                 ["--fix"],                              [1, 0]),
        ("shape6 alone", ["--soft2-8m", "shape6"], [1, 0]),
        ("phys6 alone",  ["--soft2-8m", "phys6"],  [1, 0]),
        ("shape6 nofix", ["--no-fix", "--fix-soft2", "--soft2-8m", "shape6"], [1]),
        ("phys6 nofix",  ["--no-fix", "--fix-soft2", "--soft2-8m", "phys6"],  [1]),
        ("--fix --no-fix-soft2",  ["--fix", "--no-fix-soft2"],            [1, 0]),
        ("--no-fix --fix-soft2",  ["--no-fix", "--fix-soft2"],            [1]),
        ("--fix-soft2 --no-fix",  ["--fix-soft2", "--no-fix"],            [1]),
        ("--fix --fix-soft2",     ["--fix", "--fix-soft2"],               [1, 0, 1]),
        ("--fix --fix-soft2 phys6", ["--fix", "--fix-soft2", "--soft2-8m", "phys6"], [1, 0, 1]),
    ]
    for label, flags, exp_accepted in cases:
        jdir = os.path.join(tmp, label.replace(" ", "_").replace("-", "") or "def")
        os.makedirs(jdir, exist_ok=True)
        cmd = ["./dump1090", "--demod", "v1", *flags, "--ifile", iq_path, "--iformat", "SC16",
               "--oversample", "--quiet", "--stats", "--write-json", jdir]
        res = subprocess.run(cmd, capture_output=True, text=True, check=True)
        out = res.stdout + res.stderr
        if len(exp_accepted) == 3:
            assert "1 accepted with 2-bit error repaired" in out, (label, out)
        else:
            assert "accepted with 2-bit error repaired" not in out, (label, out)
        with open(os.path.join(jdir, "stats.json"), encoding="utf-8") as f:
            st = json.load(f)
        acc = st["total"]["local"]["accepted"]
        assert acc == exp_accepted, (label, acc, exp_accepted)
        assert sum(acc) == (2 if len(exp_accepted) == 3 else 1), (label, acc)

    # Two inverted payload bits with both halves occupied. The margin
    # (4500 vs a typical 12000) exceeds the legacy 25% threshold.
    encode_frame(buf, 6144, msg, 30000, 5000)
    for k in range(112):
        bit = (msg[k//8] >> (7 - k%8)) & 1
        damaged = k in (38, 74)
        base = 6144 + 8*k
        for i in range(8):
            buf[2*(base+i)] = 5000
        if damaged:
            buf[2*(base+1)] += 10000
            buf[2*(base+5)] += 10000
            bit ^= 1
        buf[2*(base+(1 if bit else 5))] += 4500 if damaged else 12000
    with open(iq_path, "wb") as f:
        f.write(struct.pack("<" + "h" * len(buf), *buf))
    for mode in ("legacy", "margin6", "shape6", "overlap4", "overlap5", "overlap6"):
        frames = subprocess.check_output(replay + ["--raw", "--soft2-8m", mode],
                                         text=True, stderr=subprocess.DEVNULL).splitlines()
        assert frames == ["*" + msg.hex() + ";"] * (2 if mode.startswith("overlap") else 1), (mode, frames)

    # Re-modulate a clean word from testfiles/modes1.bin and inject one
    # DF error at a time. The first damaged word precedes ICAO acquisition.
    clean = bytes.fromhex("8f4d2023587f345e35837e2218b2")
    buf = [2500, 0] * nsamples
    for i, mask in enumerate((128, 0, 128, 64, 32, 16, 8)):
        word = bytes([clean[0] ^ mask]) + clean[1:]
        encode_frame(buf, 1024 + i * 2048, word, 7500, 2500)
    with open(iq_path, "wb") as f:
        f.write(struct.pack("<" + "h" * len(buf), *buf))
    for label, flags, expected in cases:
        cmd = ["./dump1090", "--demod", "v1", *flags, "--ifile", iq_path, "--iformat", "SC16",
               "--oversample", "--raw"]
        frames = subprocess.check_output(cmd, text=True).splitlines()
        count = 1 if len(expected) == 1 else 6
        assert frames == ["*" + clean.hex() + ";"] * count, (label, frames)
print("PASS: 8 MHz SC16 DF17 header recovery across all 9 flag combinations")
print("PASS: 8 MHz SC16 2-bit recovery & console/JSON stats export verified across all 9 flag combinations")
PY

echo "==> Testing clean SIGINT shutdown (--net-only)"
# Signal the child once. A second SIGINT to its process group can arrive
# after the real handler has restored SIG_DFL and interrupt shutdown.
sigint_out="$(timeout --foreground --preserve-status -s INT 1 ./dump1090 --net-only --net-http-port 0 --net-ro-port 0 --net-ri-port 0 --net-sbs-port 0 --net-bi-port 0 --net-bo-port 0 2>&1)"
echo "$sigint_out" | grep -q "Normal exit."
echo "PASS: SIGINT triggered clean shutdown without crash"

echo "==> Testing built-in HTTP server (MIME types, JSON API, path traversal guard)"
http_port=18089
./dump1090 --net --net-only --net-http-port "$http_port" --net-ro-port 0 --net-ri-port 0 --net-sbs-port 0 --net-bi-port 0 --net-bo-port 0 >/dev/null 2>&1 &
srv_pid=$!
cleanup() {
  kill -TERM "$srv_pid" 2>/dev/null || true
  wait "$srv_pid" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 20); do
  if curl -fsS "http://127.0.0.1:${http_port}/data/aircraft.json" >/dev/null 2>&1; then
    break
  fi
  sleep 0.1
done

html_hdr="$(curl -fsSI "http://127.0.0.1:${http_port}/")"
echo "$html_hdr" | grep -qi "Content-Type: text/html"

png_hdr="$(curl -fsSI "http://127.0.0.1:${http_port}/flags-tiny/France.png")"
echo "$png_hdr" | grep -qi "Content-Type: image/png"

json_body="$(curl -fsS "http://127.0.0.1:${http_port}/data/aircraft.json")"
echo "$json_body" | python3 -c "import json,sys; d=json.load(sys.stdin); assert 'aircraft' in d and 'now' in d"

trav_status="$(curl -s -o /dev/null -w '%{http_code}' --path-as-is "http://127.0.0.1:${http_port}/../Makefile")"
if [ "$trav_status" != "404" ]; then
  echo "FAIL: expected 404 for path traversal attempt, got $trav_status" >&2
  exit 1
fi
echo "PASS: HTTP server serves HTML, PNG, JSON correctly and blocks path traversal"

echo "==> Testing Python 3 VRS database converter"
python3 - <<'PY'
import json, os, sqlite3, subprocess, tempfile

with tempfile.TemporaryDirectory() as tmp:
    db_path = os.path.join(tmp, "test.sqb")
    out_dir = os.path.join(tmp, "db")
    conn = sqlite3.connect(db_path)
    conn.execute("CREATE TABLE Model (ModelID INTEGER PRIMARY KEY, Icao TEXT)")
    conn.execute("CREATE TABLE Aircraft (Icao TEXT, Registration TEXT, ModelID INTEGER)")
    conn.execute("INSERT INTO Model VALUES (1, 'A320')")
    conn.execute("INSERT INTO Aircraft VALUES ('3944EF', 'F-GKXO', 1)")
    conn.commit()
    conn.close()

    subprocess.run(["python3", "tools/vrs-basicaircraft-to-json.py", db_path, out_dir], check=True)
    with open(os.path.join(out_dir, "3.json"), encoding="utf-8") as f:
        data = json.load(f)
    assert data["944EF"] == {"r": "F-GKXO", "t": "A320"}, data
print("PASS: vrs-basicaircraft-to-json.py works under Python 3")
PY

echo "==> Testing reliability regressions (shutdown, I/O errors, SC16 truncation, JSON dir, CLI options, --help)"
python3 - <<'PY'
import json, os, re, signal, subprocess, tempfile, time

# A2: SIGINT / SIGTERM on an open pipe that sends 1024 bytes and then stays silent.
# Keep the write end explicitly open until after dump1090 exits (do not call
# Popen.communicate(), which closes stdin immediately before waiting).
for mode_label, extra_flags in (("2MHz", []), ("8MHz-V2", ["--oversample"])):
    for sig_name, sig in (("SIGINT", signal.SIGINT), ("SIGTERM", signal.SIGTERM)):
        r_fd, w_fd = os.pipe()
        with tempfile.TemporaryFile() as out_f, tempfile.TemporaryFile() as err_f:
            proc = subprocess.Popen(
                ["./dump1090", "--ifile", "-", "--iformat", "SC16", *extra_flags, "--quiet", "--stats"],
                stdin=r_fd, stdout=out_f, stderr=err_f,
            )
            os.close(r_fd)
            try:
                os.write(w_fd, b"\x00" * 1024)
                time.sleep(0.2)
                assert proc.poll() is None, f"{mode_label}/{sig_name}: dump1090 exited before signal was sent"
                t0 = time.monotonic()
                proc.send_signal(sig)
                try:
                    rc = proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                    raise AssertionError(f"{mode_label}/{sig_name} hung on silent open pipe")
                elapsed_ms = (time.monotonic() - t0) * 1000.0
            finally:
                os.close(w_fd)
            out_f.seek(0)
            err_f.seek(0)
            combined = (out_f.read() + err_f.read()).decode("utf-8", errors="replace")
        assert rc == 0, (mode_label, sig_name, rc, combined)
        assert "Normal exit." in combined, (mode_label, sig_name, combined)
        if mode_label == "8MHz-V2":
            assert "Using V2 demodulator: A5 (8.0 MHz native I/Q)" in combined, combined
        print(f"PASS: {sig_name} cleanly stopped dump1090 ({mode_label}) on silent open pipe in {elapsed_ms:.0f} ms")

with tempfile.TemporaryDirectory() as tmp:
    # A3a: Reading a directory as --ifile must fail loudly
    res = subprocess.run(
        ["./dump1090", "--ifile", tmp, "--quiet", "--stats"],
        capture_output=True, text=True,
    )
    assert res.returncode != 0, ("EISDIR should fail", res.returncode, res.stderr)
    assert "Error reading input data" in res.stderr, res.stderr
    assert "Normal exit." not in (res.stdout + res.stderr), res.stderr + res.stdout
    print("PASS: directory passed to --ifile returns non-zero with diagnostic")

    # A3b: SC16 lengths 0..7 must count floor(bytes / 4) and reject/warn on partial tails
    for n in range(8):
        iq_path = os.path.join(tmp, f"len_{n}.sc16")
        jdir = os.path.join(tmp, f"json_{n}")
        os.makedirs(jdir, exist_ok=True)
        with open(iq_path, "wb") as f:
            f.write(b"\x00" * n)
        res = subprocess.run(
            ["./dump1090", "--ifile", iq_path, "--iformat", "SC16", "--quiet", "--stats", "--write-json", jdir],
            capture_output=True, text=True,
        )
        with open(os.path.join(jdir, "stats.json"), encoding="utf-8") as f:
            st = json.load(f)
        got_samples = st["total"]["local"]["samples_processed"]
        expected_samples = n // 4
        assert got_samples == expected_samples, (n, got_samples, expected_samples)
        if n % 4 == 0:
            assert res.returncode == 0, (n, res.returncode, res.stderr)
            assert "truncated input" not in res.stderr, (n, res.stderr)
        else:
            assert res.returncode != 0, (n, res.returncode, res.stderr)
            assert "truncated input" in res.stderr, (n, res.stderr)
    print("PASS: SC16 lengths 0..7 count floor(bytes/4) and reject partial tails")

    # A4: Missing --write-json directory must fail loudly
    missing_dir = os.path.join(tmp, "does-not-exist", "json")
    res = subprocess.run(
        ["./dump1090", "--ifile", "testfiles/modes1.bin", "--quiet", "--stats", "--write-json", missing_dir],
        capture_output=True, text=True,
    )
    assert res.returncode != 0, ("missing json dir should fail", res.returncode, res.stderr)
    assert "Error creating temporary JSON file" in res.stderr, res.stderr
    print("PASS: missing --write-json directory returns non-zero with diagnostic")

    # A6: Repeated --device-index and --ifile must succeed (and leak-free under LSan)
    res = subprocess.run(
        ["./dump1090", "--device-index", "0", "--device-index", "1",
         "--ifile", "testfiles/modes1.bin", "--ifile", "testfiles/modes1.bin",
         "--quiet", "--stats"],
        capture_output=True, text=True,
    )
    assert res.returncode == 0, (res.returncode, res.stderr)
    assert "Normal exit." in (res.stdout + res.stderr), res.stdout + res.stderr
    print("PASS: repeated --device-index and --ifile succeed cleanly")

    # A7: Every --iformat listed in --help-all must be accepted; SC16int must not be advertised
    help_res = subprocess.run(["./dump1090", "--help-all"], capture_output=True, text=True)
    help_text = help_res.stdout + help_res.stderr
    m = re.search(r"--iformat <format>\s+Sample format for --ifile:\s*(.+)", help_text)
    assert m, f"--iformat line not found in --help-all:\n{help_text}"
    line = m.group(1)
    assert "SC16int" not in line, line
    formats = re.findall(r"\b(UC8|SC16|SC16Q11|SC16int)\b", line)
    assert set(formats) == {"UC8", "SC16", "SC16Q11"}, (line, formats)
    sample4 = os.path.join(tmp, "sample4.iq")
    with open(sample4, "wb") as f:
        f.write(b"\x00" * 4)
    for fmt in formats:
        res = subprocess.run(
            ["./dump1090", "--ifile", sample4, "--iformat", fmt, "--quiet", "--stats"],
            capture_output=True, text=True,
        )
        assert res.returncode == 0, (fmt, res.returncode, res.stderr)
    print(f"PASS: --help-all --iformat formats ({', '.join(formats)}) match parser")
PY

echo "All tests passed!"
