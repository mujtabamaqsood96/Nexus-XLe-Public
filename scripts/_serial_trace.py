"""Read digital transitions and group the reconstructed UART bytes."""

import bisect
import csv

PACKET_GAP = 40e-6


def load(path):
    with open(path, newline="") as fh:
        rows = [r for r in csv.reader(fh) if r and r[0].strip()]
    header, body = rows[0], rows[1:]
    t, cols = [], []
    for r in body:
        try:
            t.append(float(r[0]))
        except ValueError:
            continue
        cols.append([int(v) for v in r[1:] if v.strip() != ""])
    return header, t, cols


class Trace(object):
    """Step function over a transition list, with O(log n) level lookup."""

    def __init__(self, times, cols, idx):
        self.t = times
        self.v = [row[idx] for row in cols]

    def level(self, when):
        i = bisect.bisect_right(self.t, when) - 1
        if i < 0:
            i = 0
        return self.v[i]

    def falling(self):
        out = []
        for i in range(1, len(self.v)):
            if self.v[i] == 0 and self.v[i - 1] == 1:
                out.append(self.t[i])
        return out

    def edges(self):
        return [self.t[i] for i in range(1, len(self.v)) if self.v[i] != self.v[i - 1]]


def decode_byte(tr, start, bit):
    """Sample one UART frame beginning at a start-bit falling edge.

    Returns (value, framing_ok). Samples mid-bit, which is the whole reason for
    working from timestamps: the sample point is exact rather than quantised to
    whatever the analyser chose.
    """
    val = 0
    for n in range(8):
        if tr.level(start + bit * (1.5 + n)):
            val |= (1 << n)
    stop_ok = tr.level(start + bit * 9.5) == 1
    return val, stop_ok


def decode_stream(tr, baud):
    """Decode every UART byte on the trace. Returns [(t_start, value, ok)]."""
    bit = 1.0 / baud
    out = []
    next_free = -1.0
    for e in tr.falling():
        if e < next_free:
            continue                      # inside a frame already decoded
        val, ok = decode_byte(tr, e, bit)
        out.append((e, val, ok))
        next_free = e + bit * 9.5
    return out


def group(bytes_):
    packets, cur = [], []
    for b in bytes_:
        if cur and (b[0] - cur[-1][0]) > PACKET_GAP:
            packets.append(cur)
            cur = []
        cur.append(b)
    if cur:
        packets.append(cur)
    return packets
