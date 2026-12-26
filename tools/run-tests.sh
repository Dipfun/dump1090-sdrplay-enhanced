#!/usr/bin/env bash
# Modified for dump1090-sdrplay-enhanced on 2026-12-25 (AI-assisted development, maintained by Dipfun). See README.md and LICENSE.
set -euo pipefail

echo "==> Running CPR unit tests"
./cprtests

echo "==> Running CRC syndrome table tests"
./crctests 1 1

echo "==> Running 8 MHz demodulator & RSSI alignment tests"
./demod8000tests

echo "==> Running offline Mode-S decoding test (testfiles/modes1.bin)"
stats_out="$(./dump1090 --ifile testfiles/modes1.bin --quiet --stats 2>&1)"
echo "$stats_out" | grep -q "256 total usable messages"
echo "$stats_out" | grep -q "1 unique aircraft tracks"
echo "$stats_out" | grep -q "Normal exit."
echo "PASS: modes1.bin decoded 256 usable messages and 1 aircraft track"

echo "==> Testing clean SIGINT shutdown (--net-only)"
sigint_out="$(timeout --preserve-status -s INT 1 ./dump1090 --net-only --net-http-port 0 --net-ro-port 0 --net-ri-port 0 --net-sbs-port 0 --net-bi-port 0 --net-bo-port 0 2>&1 || true)"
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

echo "All tests passed!"
