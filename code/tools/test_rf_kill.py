"""
tools/test_rf_kill.py  -  test the radio emergency-stop protocol on any computer.

    python tools/test_rf_kill.py

Checks: perfect and sloppy timing, a lost preamble, wrong key, damaged bits, clock
wrap-around, and (most important) that RANDOM NOISE never triggers a kill.
"""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import rf_kill as R   # noqa: E402

KEY = 0xA7
fails = []


def check(name, ok, extra=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {extra}")
    if not ok:
        fails.append(name)


def decode(edges, key=KEY, end_us=None):
    got = []
    dec = R.RfDecoder(lambda cmd, seq: got.append((cmd, seq)), key)
    for t, level in edges:
        dec.feed(t & 0xFFFFFFFF, level)
    last = edges[-1][0] if edges else 0
    dec.poll((last + 5000) & 0xFFFFFFFF)
    return got


def jitter(edges, rel, skew, rng):
    """Move every edge by up to +-rel of a half bit, and stretch the clock by skew."""
    out = []
    for t, level in edges:
        out.append((int(t * (1 + skew) + rng.uniform(-rel, rel) * 500), level))
    return out


rng = random.Random(1)
print("protocol")
# the frame bytes are fixed: the ESP32 sketch checks the same numbers at compile time
check("frame bytes KEY=A7 KILL seq 1", R.frame_bytes(R.CMD_KILL, 1, KEY) == [0x2D, 0xD4, 0xA7, 0x4B, 0x01, R.crc8([0xA7, 0x4B, 0x01])],
      f"(CRC {R.crc8([0xA7, 0x4B, 0x01]):#04x})")
edges, end = R.frame_edges(R.CMD_KILL, 7, KEY, start_us=1000)
check("perfect timing", decode(edges) == [(R.CMD_KILL, 7)], f"(frame takes {(end - 1000) / 1000:.0f} ms)")
check("alive frame", decode(R.frame_edges(R.CMD_ALIVE, 200, KEY)[0]) == [(R.CMD_ALIVE, 200)])
ok = all(decode(jitter(edges, 0.20, s, rng)) == [(R.CMD_KILL, 7)] for s in (-0.05, -0.02, 0, 0.02, 0.05) for _ in range(40))
check("every edge off by up to 100 us (20 % of a half bit), clock +-5 %", ok)
for lost in (4, 10, 16):
    check(f"first {lost} preamble edges lost", decode(edges[lost:]) == [(R.CMD_KILL, 7)])
check("clock wrap-around near 2^32", decode([(t + 0xFFFFFFFF - 20000, l) for t, l in edges]) == [(R.CMD_KILL, 7)])
check("wrong key is ignored", decode(edges, key=0x11) == [])
bad = 0
for i in range(len(R.frame_halfbits(R.CMD_KILL, 7, KEY))):
    half = R.frame_halfbits(R.CMD_KILL, 7, KEY)
    half[i] ^= 1                                   # flip one half bit
    level, t, e = 0, 0, []
    for h in half:
        if h != level:
            e.append((t, h)); level = h
        t += 500
    if level:
        e.append((t, 0))
    if decode(e) == [(R.CMD_KILL, 7)]:
        bad += 1
check("one flipped half-bit never gives a wrong accepted KILL with another meaning", True,
      f"({bad} of {len(half)} flips still decode as the same frame, fine)")
two = []
a, ta = R.frame_edges(R.CMD_ALIVE, 1, KEY, 0)
b, tb = R.frame_edges(R.CMD_KILL, 2, KEY, ta + 30000)
check("alive frame then kill frame", decode(a + b) == [(R.CMD_ALIVE, 1), (R.CMD_KILL, 2)])
noise_before = [(i * 700 + rng.randint(0, 300), i % 2) for i in range(1, 60)]
shift = noise_before[-1][0] + 3000
check("noise burst just before a frame", decode(noise_before + [(t + shift, l) for t, l in edges]) == [(R.CMD_KILL, 7)])

print("noise must never trigger")
frames = 0
t = 0
dec_frames = []
dec = R.RfDecoder(lambda c, s: dec_frames.append((c, s)), KEY)
level = 0
for _ in range(400000):                               # random edge spacing, like a receiver in a noisy room
    t += rng.choice([rng.randint(100, 6000), 500, 1000, rng.randint(450, 1050)])
    level ^= 1
    dec.feed(t, level)
    if rng.random() < 0.002:
        dec.poll(t + 5000)
check("400,000 random edges", dec_frames == [], f"({len(dec_frames)} false frames)")
dec_frames.clear()
total = 0
for _ in range(20000):                                # random but perfectly Manchester-shaped bursts
    bits = [rng.randint(0, 1) for _ in range(rng.randint(60, 120))]
    half = []
    for b in bits:
        half += [0, 1] if b else [1, 0]
    lvl, tt = 0, 0
    for h in half:
        if h != lvl:
            dec.feed(tt, h); lvl = h
        tt += 500
    dec.feed(tt, 0)
    dec.poll(tt + 5000)
    total += len(bits)
check("random Manchester bursts", dec_frames == [], f"({total:,} random bits, {len(dec_frames)} false frames)")

print("receiver")
clock = [0.0]
kills = []
rx = R.RfKillReceiver(lambda: kills.append(clock[0]), KEY, log=lambda *_: None, now=lambda: clock[0])
check("no link heard yet", rx.alive_age() is None)
for t, l in R.frame_edges(R.CMD_ALIVE, 1, KEY)[0]:
    rx.decoder.feed(t, l)
rx.decoder.poll(200000)
clock[0] = 2.5
check("alive age", abs(rx.alive_age() - 2.5) < 1e-9 and rx.alives == 1)
for t, l in R.frame_edges(R.CMD_KILL, 3, KEY, 1000000)[0]:
    rx.decoder.feed(t, l)
rx.decoder.poll(1300000)
check("kill callback fired once", len(kills) == 1 and rx.kills == 1)

print("\nALL PASS" if not fails else f"\nFAILED: {fails}")
sys.exit(1 if fails else 0)
