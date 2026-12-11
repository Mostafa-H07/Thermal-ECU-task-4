#!/usr/bin/env python3
"""Fake Task 4 board: speaks the diagnostic-stream UART protocol on a pseudo-terminal.

    python3 tools/fake_board.py            # prints e.g. /dev/pts/7
    ./build/diag_tool /dev/pts/7           # or: ./build/diag_tool /dev/pts/7 pause

A model of the firmware, good enough to try the tool without the board:
blocks of 64 samples at 4 kHz (8 kHz during DIAG BURST), each with a sequence
number. DiagProc puts one record per block in a 16-slot ring (drop-newest on
overflow: ovf). Telemetry wakes every 5 ms, drains the ring and sends one
D line per record, and one S line per second. DIAG PAUSE <ms> stops Telemetry
for that long; DIAG SLOW <ms> makes DiagProc take <ms> per block, so blocks
that arrive while it is busy are skipped (skip). Output is paced at 115200 baud.

Standard library only. --glitch adds a repeated record and a cut line every
7 s, to see the tool's repeat and broken-line handling.
"""

import argparse
import collections
import os
import pty
import random
import select
import signal
import sys
import time
import tty

BYTES_PER_SECOND = 11520        # 115200 baud, 8N1
RING_SLOTS = 16
TELEMETRY_PERIOD = 0.005
BURST_SECONDS = 10.0


class FakeBoard:
    def __init__(self, glitch):
        self.glitch = glitch
        self.start = time.monotonic()
        self.rate = 4000
        self.burst_until = 0.0
        self.pause_until = 0.0
        self.slow_ms = 0
        self.busy_until = 0.0
        self.next_block = self.start + 64 / self.rate
        self.last_block = None
        self.ring = collections.deque()
        self.prod = self.cons = 0
        self.prod_at_status = 0
        self.hw = self.ovf = self.skip = self.miss = self.dup = 0
        self.age_max = 0
        self.gap_min = self.gap_max = None
        self.next_glitch = self.start + 7.0
        self.last_sent = None

    def handle(self, line, now):
        words = line.split()
        if not words or words[0] == "SENSOR":
            return []
        if words[0] != "DIAG" or len(words) < 2:
            return ["ERR " + line]
        command = words[1]
        if command == "BURST" and len(words) == 2:
            self.rate = 8000
            self.burst_until = now + BURST_SECONDS
            return ["ACK DIAG BURST"]
        if command in ("PAUSE", "SLOW") and len(words) == 3 and words[2].isdigit():
            ms = int(words[2])
            if command == "PAUSE":
                if ms > 5000:
                    return ["ERR DIAG PAUSE range 0..5000"]
                self.pause_until = now + ms / 1000
            else:
                self.slow_ms = ms
            return ["ACK DIAG %s %d" % (command, ms)]
        if command in ("ON", "OFF", "SPIN") and len(words) == 2:
            return ["ACK DIAG " + command]
        return ["ERR DIAG " + " ".join(words[1:])]

    def blocks(self, now):
        """DMA callbacks due by now: DiagProc makes a record or skips the block."""
        while now >= self.next_block:
            t = self.next_block
            if self.rate == 8000 and t >= self.burst_until:
                self.rate = 4000
            if self.last_block is not None:
                gap = (t - self.last_block) * 1e6 + random.uniform(-6, 6)
                self.gap_min = gap if self.gap_min is None else min(self.gap_min, gap)
                self.gap_max = gap if self.gap_max is None else max(self.gap_max, gap)
            self.last_block = t
            self.next_block += 64 / self.rate
            self.prod += 1
            if t < self.busy_until:
                self.skip += 1                  # DiagProc still busy: block lost
                continue
            self.busy_until = t + self.slow_ms / 1000
            if len(self.ring) == RING_SLOTS:
                self.ovf += 1                   # drop-newest
                continue
            base = 2000 + int(80 * random.random())
            self.ring.append((self.prod, base - 30, base + 40, base + 5, self.rate, t))
            self.hw = max(self.hw, len(self.ring))

    def telemetry(self, now):
        """Records Telemetry sends now (empty while paused)."""
        if now < self.pause_until:
            return []
        lines = []
        while self.ring:
            seq, mn, mx, avg, rate, ready = self.ring.popleft()
            if seq > self.cons + 1:
                self.miss += seq - self.cons - 1
            self.cons = seq
            age = int((now - ready) * 1e6)
            self.age_max = max(self.age_max, age)
            lines.append("D,%d,%d,%d,%d,%d,%d" % (seq, mn, mx, avg, rate, age))
        if self.glitch and lines and now >= self.next_glitch:
            self.next_glitch = now + 7.0
            self.dup += 1
            lines.append(lines[-1])             # the same record twice
            lines.append(lines[-1][:12])        # and a cut line
        return lines

    def status(self):
        gap_min = int(self.gap_min or 0)
        gap_max = int(self.gap_max or 0)
        self.gap_min = self.gap_max = None      # spread per second
        meas = (self.prod - self.prod_at_status) * 64     # samples in the last second
        self.prod_at_status = self.prod
        return ("S pipeline clk=HSE rate=%d prod=%d cons=%d occ=%d hw=%d ovf=%d dmaovr=0 "
                "disc=0 skip=%d own=0 miss=%d dup=%d age=%d cb=%d lat=%d proc=%d meas=%d "
                "gapmin=%d gapmax=%d" % (
                    self.rate, self.prod, self.cons, len(self.ring), self.hw, self.ovf,
                    self.skip, self.miss, self.dup, self.age_max, random.randint(3, 5),
                    random.randint(8, 15), 35 + self.slow_ms * 1000, meas, gap_min, gap_max))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--glitch", action="store_true",
                        help="add a repeated record and a cut line every 7 s")
    parser.add_argument("--quiet", action="store_true", help="do not echo commands to stderr")
    options = parser.parse_args()

    master, slave = pty.openpty()
    tty.setraw(slave)                   # no echo, no CR/LF translation
    os.set_blocking(master, False)
    print(os.ttyname(slave), flush=True)
    # Keep `slave` open so the pty survives the tool closing and reopening it.

    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    board = FakeBoard(options.glitch)
    out = bytearray()
    rx = bytearray()
    credit = 0.0
    last = time.monotonic()
    next_telemetry = last + TELEMETRY_PERIOD
    next_status = last + 1.0

    def send(line):
        out.extend(line.encode("ascii") + b"\r\n")
        if not options.quiet and not line.startswith(("D,", "S ")):
            print("BOARD> " + line, file=sys.stderr, flush=True)

    while True:
        now = time.monotonic()
        timeout = max(0.0, min(next_telemetry - now, 0.002 if out else 0.005))
        readable, _, _ = select.select([master], [], [], timeout)
        now = time.monotonic()
        if readable:
            try:
                data = os.read(master, 1024)
            except OSError:
                data = b""
            for byte in data:
                if byte in (0x0D, 0x0A):
                    if rx:
                        line = rx.decode("ascii", "replace")
                        rx.clear()
                        if not options.quiet and not line.startswith("SENSOR"):
                            print("PC   > " + line, file=sys.stderr, flush=True)
                        for reply in board.handle(line, now):
                            send(reply)
                else:
                    rx.append(byte)
        board.blocks(now)
        if now >= next_telemetry:
            next_telemetry += TELEMETRY_PERIOD
            if next_telemetry < now:
                next_telemetry = now + TELEMETRY_PERIOD
            for line in board.telemetry(now):
                send(line)
        if now >= next_status:
            next_status += 1.0
            send(board.status())
        # Drain the output at 115200 baud.
        credit = min(credit + (now - last) * BYTES_PER_SECOND, 64.0)
        last = now
        count = min(int(credit), len(out))
        if count:
            try:
                written = os.write(master, out[:count])
            except BlockingIOError:
                written = 0
            except OSError:
                written = count             # nobody has the port open: drop it
            del out[:written]
            credit -= written


if __name__ == "__main__":
    main()
