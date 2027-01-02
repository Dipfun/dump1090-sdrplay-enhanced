#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (C) 2027 Dipfun
"""Check the raw, Beast and SBS outputs of a running dump1090 against a repaired message.

Messages are sent to the raw input: an aircraft is made known, then one of its messages
arrives with one damaged bit, then an address never heard undamaged does the same.
"""
import socket
import subprocess
import sys
import time


def crc(data):
    reg = 0
    for byte in data:
        reg ^= byte << 16
        for _ in range(8):
            reg = ((reg << 1) ^ (0xFFF409 if reg & 0x800000 else 0)) & 0xFFFFFF
    return reg


def message(body):
    return body + crc(body).to_bytes(3, "big")


def free_ports(count):
    socks = [socket.socket() for _ in range(count)]
    for s in socks:
        s.bind(("127.0.0.1", 0))
    ports = [s.getsockname()[1] for s in socks]
    for s in socks:
        s.close()
    return ports


def connect(port):
    for _ in range(100):
        try:
            return socket.create_connection(("127.0.0.1", port), timeout=5)
        except OSError:
            time.sleep(0.05)
    raise SystemExit("FAIL: cannot connect to dump1090")


def read_all(sock):
    sock.settimeout(1.0)
    data = b""
    try:
        while True:
            chunk = sock.recv(65536)
            if not chunk:
                break
            data += chunk
    except socket.timeout:
        pass
    return data


def run(binary, options):
    ri, ro, bi, bo, sbs, http = free_ports(6)
    proc = subprocess.Popen(
        [binary, "--net-only", "--quiet", "--net-bind-address", "127.0.0.1", "--net-heartbeat", "0",
         "--net-ri-port", str(ri), "--net-ro-port", str(ro), "--net-bi-port", str(bi),
         "--net-bo-port", str(bo), "--net-sbs-port", str(sbs), "--net-http-port", str(http)] + options,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        outputs = [connect(p) for p in (ro, bo, sbs)]
        source = connect(ri)
        time.sleep(0.3)
        for msg in MESSAGES:
            source.sendall(b"*" + msg.hex().encode() + b";\n")
            time.sleep(0.05)
        raw, beast, basestation = [read_all(s) for s in outputs]
        web = connect(http)
        web.sendall(b"GET /data/stats.json HTTP/1.0\r\n\r\n")
        stats = read_all(web)
        return raw.upper(), beast.replace(b"\x1a\x1a", b"\x1a"), basestation.decode(), stats.decode()
    finally:
        proc.terminate()
        proc.wait(10)


def flip(msg, bit):
    out = bytearray(msg)
    out[bit // 8] ^= 0x80 >> (bit % 8)
    return bytes(out)


KNOWN = message(bytes.fromhex("8D3C6444200464B1CB3820"))     # identification
OTHER = message(bytes.fromhex("8D3C6555200464B1CB3820"))     # address never heard undamaged
MESSAGES = [KNOWN, KNOWN, flip(KNOWN, 60), flip(OTHER, 60), flip(OTHER, 61)]


def main():
    binary = sys.argv[1] if len(sys.argv) > 1 else "./dump1090"
    for options in ([], ["--net-verbatim"], ["--net-send-all"]):
        raw, beast, basestation, stats = run(binary, options)
        send_all = "--net-send-all" in options
        other = b"3C6555"
        assert raw.count(b"3C6444") == 3, (options, raw)
        assert beast.count(bytes.fromhex("3C6444")) == 3, (options, beast)
        assert basestation.count("3C6444") == 3, (options, basestation)
        expected = 2 if send_all else 0
        assert raw.count(other) == expected, (options, raw)
        assert beast.count(bytes.fromhex("3C6555")) == expected, (options, beast)
        assert basestation.count("3C6555") == expected, (options, basestation)
        total = stats[stats.index('"total"'):]
        sent = "[2,3," if send_all else "[2,1,"
        flag = "true" if send_all else "false"
        assert '"net_output":{"send_all":%s,"sent":%s' % (flag, sent) in total, (options, total)
        assert '"unverifiable":[0,2,0,0,0,0],"inconsistent":[0,0,0,0,0,0]' in total, (options, total)
    print("PASS: unconfirmed messages stay out of the raw, Beast and SBS outputs, unless --net-send-all")


if __name__ == "__main__":
    main()
