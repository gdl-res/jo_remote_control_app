#!/usr/bin/env python3
"""Synthesizes the soundtrack for the architecture video: ambient pad, soft arpeggio, whooshes on scene cuts.

  python3 docs/video/make_audio.py   # needs numpy -> docs/video/soundtrack.wav
"""
import os
import wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SR, DUR = 48000, 120.0
CUTS = [8.0, 18.0, 30.0, 46.0, 62.0, 76.0, 92.0, 108.0, 116.5]
rng = np.random.default_rng(7)
t = np.arange(int(SR * DUR)) / SR


def midi(n):
    return 440.0 * 2 ** ((n - 69) / 12)


# A minor - F - C - G, 8 s per chord
CHORDS = [[57, 60, 64, 69], [53, 57, 60, 65], [48, 55, 60, 64], [55, 59, 62, 67]]
BASS = [45, 41, 48, 43]
CH = 8.0

pad = np.zeros_like(t)
for i in range(int(DUR / CH) + 1):
    c = CHORDS[i % 4]
    t0 = i * CH
    env = np.clip((t - t0 + 1.5) / 1.5, 0, 1) * np.clip((t0 + CH + 1.5 - t) / 1.5, 0, 1)
    m = env > 0
    tt = t[m]
    sig = np.zeros_like(tt)
    for n in c:
        f = midi(n)
        for det in (-0.12, 0.12):
            ff = f * 2 ** (det / 12)
            for h, amp in ((1, 1.0), (2, 0.35), (3, 0.12)):
                sig += amp * np.sin(2 * np.pi * ff * h * tt + rng.uniform(0, 6.28))
    fb = midi(BASS[i % 4])
    sig += 1.6 * np.sin(2 * np.pi * fb * tt) + 0.4 * np.sin(2 * np.pi * fb * 2 * tt)
    pad[m] += sig * env[m]
pad *= (0.8 + 0.2 * np.sin(2 * np.pi * t / 6.0))  # slow swell
pad /= np.max(np.abs(pad))

# arpeggio: 16th-ish notes at 100 bpm (0.15 s), from 8 s on
arpL = np.zeros_like(t)
arpR = np.zeros_like(t)
step = 0.3
pattern = [0, 1, 2, 3, 2, 1, 3, 2]
k = 0
x = 8.0
while x < DUR - 3.0:
    c = CHORDS[int(x / CH) % 4]
    n = c[pattern[k % 8]] + 12
    f = midi(n)
    i0 = int(x * SR)
    ln = int(1.2 * SR)
    tt = np.arange(ln) / SR
    note = (np.sin(2 * np.pi * f * tt) + 0.25 * np.sin(2 * np.pi * 2 * f * tt)) * np.exp(-tt * 5.5)
    note *= np.clip(tt / 0.004, 0, 1)
    vel = 0.75 + 0.25 * (k % 4 == 0)
    seg = slice(i0, min(i0 + ln, len(t)))
    pan = 0.5 + 0.35 * np.sin(k * 0.9)
    arpL[seg] += note[: seg.stop - seg.start] * vel * (1 - pan)
    arpR[seg] += note[: seg.stop - seg.start] * vel * pan
    k += 1
    x += step
arp_env = np.clip((t - 8.0) / 4.0, 0, 1)
arpL *= arp_env
arpR *= arp_env

# soft kick on every beat (0.6 s) from 30 s, pulse feel
kick = np.zeros_like(t)
x = 30.0
while x < DUR - 4.0:
    i0 = int(x * SR)
    ln = int(0.35 * SR)
    tt = np.arange(ln) / SR
    fr = 50 + 70 * np.exp(-tt * 30)
    ph = 2 * np.pi * np.cumsum(fr) / SR
    seg = slice(i0, min(i0 + ln, len(t)))
    kick[seg] += (np.sin(ph) * np.exp(-tt * 9))[: seg.stop - seg.start]
    x += 0.6
kick *= np.clip((t - 30) / 6, 0, 1) * np.clip((112 - t) / 4, 0.25, 1)

# whooshes into each cut
wh = np.zeros_like(t)
noise = rng.standard_normal(len(t))
# crude band-limited noise: moving-average low-pass
kern = np.ones(24) / 24
lp = np.convolve(noise, kern, mode='same')
for c in CUTS:
    env = np.exp(-((t - c + 0.15) / 0.35) ** 2)
    wh += lp * env

# reverb via FFT convolution with a decaying-noise impulse
ir_t = np.arange(int(2.2 * SR)) / SR
ir = rng.standard_normal(len(ir_t)) * np.exp(-ir_t * 2.6)
ir[0] = 0
ir /= np.sqrt(np.sum(ir ** 2))


def reverb(x, wet):
    n = len(x) + len(ir) - 1
    nf = 1 << (n - 1).bit_length()
    y = np.fft.irfft(np.fft.rfft(x, nf) * np.fft.rfft(ir, nf), nf)[: len(x)]
    return x * (1 - wet) + y * wet


L = 0.32 * pad + 0.16 * arpL + 0.22 * kick + 0.10 * wh
R = 0.32 * pad + 0.16 * arpR + 0.22 * kick + 0.10 * wh
L, R = reverb(L, 0.35), reverb(R, 0.35)
master = np.clip(t / 1.5, 0, 1) * np.clip((DUR - t) / 3.0, 0, 1)
L *= master
R *= master
peak = max(np.max(np.abs(L)), np.max(np.abs(R)))
L, R = L / peak * 0.5, R / peak * 0.5  # about -6 dBFS peak
out = np.stack([L, R], axis=1)
pcm = (out * 32767).astype(np.int16)
path = os.path.join(HERE, 'soundtrack.wav')
with wave.open(path, 'wb') as w:
    w.setnchannels(2)
    w.setsampwidth(2)
    w.setframerate(SR)
    w.writeframes(pcm.tobytes())
print(path)
