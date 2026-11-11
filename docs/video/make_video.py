#!/usr/bin/env python3
"""Renders the 2-minute architecture video (1920x1080, 30 fps) with Cairo, piped into ffmpeg.

  /usr/bin/python3 docs/video/make_video.py            # full render -> docs/video/jo_operator_architecture_silent.mp4
  /usr/bin/python3 docs/video/make_video.py --still 50 # one frame at t=50 s -> /tmp-style PNG next to the script

Needs the system python (python3-cairo), the Fira Sans / Fira Mono fonts and ffmpeg. Content follows docs/ARCHITECTURE.md.
"""

from __future__ import annotations

import math
import os
import subprocess
import sys
from multiprocessing import Pool

import cairo
import re

HERE = os.path.dirname(os.path.abspath(__file__))
W, H, FPS = 1920, 1080, 30
DURATION = 120.0


def hexc(h):
    h = h.lstrip('#')
    return tuple(int(h[i:i + 2], 16) / 255 for i in (0, 2, 4))


BG0, BG1 = hexc('#131D24'), hexc('#090E12')
PANEL = hexc('#18232C')
INK = hexc('#E9EFF3')
MUTED = hexc('#8C9DA9')
DIM = hexc('#4A5A66')
ACC = hexc('#F57C12')
STOP = hexc('#EE4B3E')
OK = hexc('#3CC47C')
BLUE = hexc('#3E8EF0')
YEL = hexc('#F6C343')
ASPH = hexc('#2B343B')
GRASS = hexc('#1D3326')

SANS, MONO = 'Fira Sans', 'Fira Mono'


# ------------------------------------------------------------------ easing / timing
def clamp(x, a=0.0, b=1.0):
    return max(a, min(b, x))


def ease(x):
    x = clamp(x)
    return 4 * x ** 3 if x < 0.5 else 1 - (-2 * x + 2) ** 3 / 2


def ease_out(x):
    x = clamp(x)
    return 1 - (1 - x) ** 3


def back_out(x):
    x = clamp(x)
    c1 = 1.70158
    c3 = c1 + 1
    return 1 + c3 * (x - 1) ** 3 + c1 * (x - 1) ** 2


def p(t, a, d=0.6):
    """Eased progress of an animation that starts at a and lasts d."""
    return ease_out((t - a) / d) if d > 0 else float(t >= a)


def lerp(a, b, f):
    return a + (b - a) * f


def mix(c1, c2, f):
    return tuple(lerp(a, b, f) for a, b in zip(c1, c2))


# ------------------------------------------------------------------ drawing primitives
def rgba(cr, c, a=1.0):
    cr.set_source_rgba(c[0], c[1], c[2], a)


def rrect(cr, x, y, w, h, r):
    r = min(r, w / 2, h / 2)
    cr.new_sub_path()
    cr.arc(x + w - r, y + r, r, -math.pi / 2, 0)
    cr.arc(x + w - r, y + h - r, r, 0, math.pi / 2)
    cr.arc(x + r, y + h - r, r, math.pi / 2, math.pi)
    cr.arc(x + r, y + r, r, math.pi, 1.5 * math.pi)
    cr.close_path()


_ENT = (('&amp;', '&'), ('&lt;', '<'), ('&gt;', '>'))


def _unesc(s):
    for a, b in _ENT:
        s = s.replace(a, b)
    return s


def _runs(s, markup):
    """[(text, bold, mono)] from a tiny markup subset: <b>, <tt>."""
    if not markup:
        return [(s, False, False)]
    out, bold, mono = [], False, False
    for tok in re.split(r'(</?b>|</?tt>)', s):
        if tok == '<b>':
            bold = True
        elif tok == '</b>':
            bold = False
        elif tok == '<tt>':
            mono = True
        elif tok == '</tt>':
            mono = False
        elif tok:
            out.append((_unesc(tok), bold, mono))
    return out


def _set_font(cr, font, weight, size, bold=False, mono=False):
    fam = MONO if mono else font
    w = 'Bold' if bold else weight
    cw = cairo.FONT_WEIGHT_NORMAL
    if w == 'Bold':
        cw = cairo.FONT_WEIGHT_BOLD
        name = fam
    elif w == 'Regular' or fam == MONO:
        name = fam
        if fam == MONO and w in ('SemiBold', 'Medium'):
            name = 'Fira Mono Medium'
    else:
        name = f'{fam} {w}'
    cr.select_font_face(name, cairo.FONT_SLANT_NORMAL, cw)
    cr.set_font_size(size)


def _run_width(cr, s, spacing):
    if spacing:
        return sum(cr.text_extents(ch).x_advance + spacing for ch in s) - spacing
    return cr.text_extents(s).x_advance


def _layout(cr, s, size, weight, font, markup, width, spacing):
    """Returns lines: list of (list of (text, bold, mono, w)), line widths, line height, ascent."""
    runs = _runs(s, markup)
    _set_font(cr, font, weight, size)
    fe = cr.font_extents()
    asc, lh = fe[0], size * 1.25
    pieces = []
    for txt, b, m in runs:
        for part in re.split(r'( )', txt):
            if part:
                _set_font(cr, font, weight, size, b, m)
                pieces.append((part, b, m, _run_width(cr, part, spacing)))
    lines, cur, cw = [], [], 0.0
    for pc in pieces:
        if width and cw + pc[3] > width and cur and pc[0] != ' ':
            while cur and cur[-1][0] == ' ':
                cw -= cur.pop()[3]
            lines.append((cur, cw))
            cur, cw = [], 0.0
            if pc[0] == ' ':
                continue
        cur.append(pc)
        cw += pc[3]
    lines.append((cur, cw))
    return lines, lh, asc


def text(cr, s, x, y, size=28, color=INK, a=1.0, weight='Regular', font=SANS, anchor='l', valign='t',
         markup=False, width=None, spacing=0, line_spacing=None):
    if a <= 0.003:
        return 0, 0
    lines, lh, asc = _layout(cr, s, size, weight, font, markup, width, spacing)
    tw = max(w for _, w in lines)
    th = lh * len(lines)
    dy = {'t': 0, 'm': th / 2, 'b': th}[valign]
    rgba(cr, color, a)
    for li, (pcs, lw) in enumerate(lines):
        dx = {'l': 0, 'c': lw / 2, 'r': lw}[anchor]
        cx = x - dx
        by = y - dy + li * lh + (lh - size * 1.25) / 2 + asc + size * 0.06
        for txt, b, m, w in pcs:
            _set_font(cr, font, weight, size, b, m)
            if spacing:
                for ch in txt:
                    cr.move_to(cx, by)
                    cr.show_text(ch)
                    cx += cr.text_extents(ch).x_advance + spacing
                cx -= 0
            else:
                cr.move_to(cx, by)
                cr.show_text(txt)
                cx += w
    cr.new_path()
    return tw, th


def glow_rrect(cr, x, y, w, h, r, c, strength=1.0):
    for i, (wd, al) in enumerate(((22, 0.05), (14, 0.08), (7, 0.14))):
        rrect(cr, x, y, w, h, r)
        rgba(cr, c, al * strength)
        cr.set_line_width(wd)
        cr.stroke()


def box(cr, x, y, w, h, title, lines=(), c=INK, a=1.0, title_size=26, line_size=19, glow=0.0, fill=None,
        mono_lines=False, align='c', title_font=SANS, r=14, line_color=None):
    if a <= 0.003:
        return
    cr.save()
    if glow > 0:
        glow_rrect(cr, x, y, w, h, r, c, glow * a)
    rrect(cr, x, y, w, h, r)
    if fill is None:
        rgba(cr, PANEL, 0.92 * a)
        cr.fill_preserve()
        rgba(cr, c, (0.10 if c != INK else 0.03) * a)
    else:
        rgba(cr, fill, a)
    cr.fill_preserve()
    rgba(cr, c, (0.9 if c != INK else 0.35) * a)
    cr.set_line_width(2)
    cr.stroke()
    n = len(lines)
    block = title_size * 1.25 + n * line_size * 1.45
    ty = y + (h - block) / 2
    tx = x + w / 2 if align == 'c' else x + 22
    text(cr, title, tx, ty, title_size, c if c != INK else INK, a, 'SemiBold', title_font, anchor=align)
    for i, ln in enumerate(lines):
        text(cr, ln, tx, ty + title_size * 1.3 + i * line_size * 1.45, line_size, line_color or MUTED, a,
             'Regular', MONO if mono_lines else SANS, anchor=align)
    cr.restore()


def poly_len(pts):
    return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def poly_at(pts, f):
    """Point and heading at fraction f of a polyline."""
    total = poly_len(pts)
    target = clamp(f) * total
    acc = 0
    for i in range(len(pts) - 1):
        seg = math.dist(pts[i], pts[i + 1])
        if acc + seg >= target or i == len(pts) - 2:
            u = 0 if seg == 0 else (target - acc) / seg
            u = clamp(u)
            x = lerp(pts[i][0], pts[i + 1][0], u)
            y = lerp(pts[i][1], pts[i + 1][1], u)
            ang = math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])
            return x, y, ang
        acc += seg
    return pts[-1][0], pts[-1][1], 0


def arrow(cr, pts, prog=1.0, c=INK, a=1.0, width=2.5, dashed=False, head=True, both=False, ca=None):
    if prog <= 0.003 or a <= 0.003:
        return
    total = poly_len(pts)
    target = total * clamp(prog)
    cr.save()
    rgba(cr, c, (ca if ca is not None else 0.75) * a)
    cr.set_line_width(width)
    cr.set_line_cap(cairo.LINE_CAP_ROUND)
    cr.set_line_join(cairo.LINE_JOIN_ROUND)
    if dashed:
        cr.set_dash([10, 8])
    cr.move_to(*pts[0])
    acc = 0
    tip = pts[0]
    ang = 0
    for i in range(len(pts) - 1):
        seg = math.dist(pts[i], pts[i + 1])
        ang = math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])
        if acc + seg >= target:
            u = (target - acc) / seg if seg else 0
            tip = (lerp(pts[i][0], pts[i + 1][0], u), lerp(pts[i][1], pts[i + 1][1], u))
            cr.line_to(*tip)
            break
        cr.line_to(*pts[i + 1])
        tip = pts[i + 1]
        acc += seg
    cr.stroke()
    cr.set_dash([])
    if head:
        _head(cr, tip, ang, c, a, width)
    if both and prog >= 0.999:
        a0 = math.atan2(pts[0][1] - pts[1][1], pts[0][0] - pts[1][0])
        _head(cr, pts[0], a0, c, a, width)
    cr.restore()


def _head(cr, tip, ang, c, a, width):
    s = 7 + width * 2.2
    cr.save()
    cr.translate(*tip)
    cr.rotate(ang)
    cr.move_to(0, 0)
    cr.line_to(-s, -s * 0.55)
    cr.line_to(-s * 0.75, 0)
    cr.line_to(-s, s * 0.55)
    cr.close_path()
    rgba(cr, c, a)
    cr.fill()
    cr.restore()


def dot(cr, x, y, r, c, a=1.0, glow=True):
    if a <= 0.003:
        return
    if glow:
        g = cairo.RadialGradient(x, y, 0, x, y, r * 4)
        g.add_color_stop_rgba(0, c[0], c[1], c[2], 0.55 * a)
        g.add_color_stop_rgba(1, c[0], c[1], c[2], 0)
        cr.set_source(g)
        cr.arc(x, y, r * 4, 0, 2 * math.pi)
        cr.fill()
    rgba(cr, mix(c, (1, 1, 1), 0.35), a)
    cr.arc(x, y, r, 0, 2 * math.pi)
    cr.fill()


def packets(cr, pts, t, c, period=1.2, n=3, a=1.0, r=6, label=None):
    for k in range(n):
        f = ((t / period) + k / n) % 1.0
        fade = clamp(f / 0.08) * clamp((1 - f) / 0.08)
        x, y, _ = poly_at(pts, f)
        dot(cr, x, y, r, c, a * fade)


def chip(cr, x, y, s, c, a=1.0, size=22, filled=False, pad=16, h=None, glow=0.0, font=SANS, weight='SemiBold',
         anchor='l'):
    if a <= 0.003:
        return 0
    layout_w, _ = measure(cr, s, size, weight, font)
    hh = h or size * 1.9
    w = layout_w + pad * 2
    if anchor == 'c':
        x -= w / 2
    if glow:
        glow_rrect(cr, x, y, w, hh, hh / 2, c, glow * a)
    rrect(cr, x, y, w, hh, hh / 2)
    rgba(cr, c, (1.0 if filled else 0.14) * a)
    cr.fill_preserve()
    rgba(cr, c, 0.95 * a)
    cr.set_line_width(2)
    cr.stroke()
    text(cr, s, x + w / 2, y + hh / 2, size, (0.06, 0.08, 0.1) if filled else mix(c, INK, 0.35), a, weight, font,
         anchor='c', valign='m')
    return w


def measure(cr, s, size, weight='Regular', font=SANS, markup=False):
    lines, lh, _ = _layout(cr, s, size, weight, font, markup, None, 0)
    return max(w for _, w in lines), lh * len(lines)


def check_mark(cr, x, y, s, c, a=1.0, prog=1.0):
    cr.save()
    rgba(cr, c, a)
    cr.set_line_width(s * 0.18)
    cr.set_line_cap(cairo.LINE_CAP_ROUND)
    cr.set_line_join(cairo.LINE_JOIN_ROUND)
    pts = [(x - s * 0.4, y), (x - s * 0.1, y + s * 0.3), (x + s * 0.45, y - s * 0.35)]
    cr.move_to(*pts[0])
    if prog < 0.4:
        f = prog / 0.4
        cr.line_to(lerp(pts[0][0], pts[1][0], f), lerp(pts[0][1], pts[1][1], f))
    else:
        cr.line_to(*pts[1])
        f = (prog - 0.4) / 0.6
        cr.line_to(lerp(pts[1][0], pts[2][0], f), lerp(pts[1][1], pts[2][1], f))
    cr.stroke()
    cr.restore()


# ------------------------------------------------------------------ icons
def robot_icon(cr, x, y, ang=0.0, s=1.0, a=1.0, sign_on=True, t=0.0):
    """Top view of the tracked Bunker with the signalling panel. Forward = +x."""
    if a <= 0.003:
        return
    cr.save()
    cr.translate(x, y)
    cr.rotate(ang)
    cr.scale(s, s)
    # shadow
    rrect(cr, -50, -38, 104, 82, 12)
    rgba(cr, (0, 0, 0), 0.35 * a)
    cr.fill()
    # tracks
    for ty in (-40, 26):
        rrect(cr, -52, ty, 104, 16, 7)
        rgba(cr, hexc('#11161A'), a)
        cr.fill()
        rgba(cr, hexc('#3A444B'), a)
        cr.set_line_width(1.5)
        off = (t * 60) % 10
        for k in range(11):
            xx = -50 + k * 10 - off
            if -50 < xx < 50:
                cr.move_to(xx, ty + 2)
                cr.line_to(xx, ty + 14)
        cr.stroke()
    # body
    rrect(cr, -44, -26, 88, 52, 8)
    rgba(cr, hexc('#C9D2D8'), a)
    cr.fill()
    rrect(cr, -44, -26, 88, 52, 8)
    rgba(cr, hexc('#7B8891'), a)
    cr.set_line_width(2)
    cr.stroke()
    # sign panel (rear) with chevron arrow
    rrect(cr, -40, -22, 40, 44, 5)
    rgba(cr, ACC, a)
    cr.fill()
    if sign_on:
        blink = 0.55 + 0.45 * (math.sin(t * 7) > 0)
        rgba(cr, YEL, a * blink)
        for cy in (-15, 15):
            cr.arc(-34, cy, 4, 0, 2 * math.pi)
            cr.fill()
    rgba(cr, (1, 1, 1), 0.95 * a)
    cr.set_line_width(4)
    cr.move_to(-28, -10)
    cr.line_to(-16, 0)
    cr.line_to(-28, 10)
    cr.stroke()
    # sensor head
    cr.arc(26, 0, 9, 0, 2 * math.pi)
    rgba(cr, hexc('#1E262C'), a)
    cr.fill()
    cr.arc(26, 0, 4, 0, 2 * math.pi)
    rgba(cr, BLUE, a)
    cr.fill()
    cr.restore()


def mower_icon(cr, x, y, s=1.0, a=1.0, t=0.0):
    cr.save()
    cr.translate(x, y)
    cr.scale(s, s)
    rrect(cr, -60, -40, 130, 86, 12)
    rgba(cr, (0, 0, 0), 0.35 * a)
    cr.fill()
    # wheels
    for wx, wy, ww, wh in ((-48, -42, 34, 14), (-48, 30, 34, 14), (22, -38, 26, 10), (22, 30, 26, 10)):
        rrect(cr, wx, wy, ww, wh, 4)
        rgba(cr, hexc('#101418'), a)
        cr.fill()
    rrect(cr, -52, -30, 100, 62, 10)
    rgba(cr, hexc('#3E9A52'), a)
    cr.fill()
    rrect(cr, -40, -20, 36, 40, 6)
    rgba(cr, hexc('#B9E3C3'), 0.8 * a)
    cr.fill()
    # mower arm to the side (verge, -y)
    rgba(cr, hexc('#8A949B'), a)
    cr.set_line_width(6)
    cr.move_to(0, -30)
    cr.line_to(10, -70)
    cr.stroke()
    cr.save()
    cr.translate(10, -86)
    cr.rotate(t * 9)
    rgba(cr, hexc('#C6CDD1'), a)
    for k in range(3):
        cr.rotate(2 * math.pi / 3)
        cr.rectangle(-2, 0, 4, 18)
        cr.fill()
    cr.restore()
    cr.arc(10, -86, 20, 0, 2 * math.pi)
    rgba(cr, hexc('#C6CDD1'), 0.5 * a)
    cr.set_line_width(2)
    cr.stroke()
    # beacon
    rgba(cr, YEL, a * (0.5 + 0.5 * (math.sin(t * 6) > 0)))
    cr.arc(10, 0, 5, 0, 2 * math.pi)
    cr.fill()
    cr.restore()


def car_icon(cr, x, y, color, s=1.0, a=1.0, flip=False):
    cr.save()
    cr.translate(x, y)
    if flip:
        cr.scale(-s, s)
    else:
        cr.scale(s, s)
    rrect(cr, -50, -24, 104, 52, 12)
    rgba(cr, (0, 0, 0), 0.35 * a)
    cr.fill()
    rrect(cr, -50, -24, 100, 48, 12)
    rgba(cr, color, a)
    cr.fill()
    rrect(cr, -18, -18, 40, 36, 7)
    rgba(cr, hexc('#1A2228'), 0.9 * a)
    cr.fill()
    rgba(cr, hexc('#FFF4C2'), a)
    for yy in (-14, 14):
        cr.arc(47, yy, 4, 0, 2 * math.pi)
        cr.fill()
    cr.restore()


def tablet_icon(cr, x, y, s=1.0, a=1.0, screen_c=ACC, t=0.0):
    cr.save()
    cr.translate(x, y)
    cr.scale(s, s)
    rrect(cr, -48, -70, 96, 140, 14)
    rgba(cr, hexc('#0B1014'), a)
    cr.fill_preserve()
    rgba(cr, MUTED, 0.8 * a)
    cr.set_line_width(2.5)
    cr.stroke()
    rrect(cr, -40, -58, 80, 112, 6)
    rgba(cr, hexc('#1B2833'), a)
    cr.fill()
    # tiny ui
    rrect(cr, -32, -50, 44, 12, 6)
    rgba(cr, screen_c, a)
    cr.fill()
    for k, wbar in enumerate((60, 48, 54)):
        rrect(cr, -32, -30 + k * 14, wbar, 7, 3)
        rgba(cr, MUTED, 0.5 * a)
        cr.fill()
    rrect(cr, -32, 26, 64, 20, 6)
    rgba(cr, STOP, a)
    cr.fill()
    cr.restore()


def router_icon(cr, x, y, s=1.0, a=1.0, t=0.0):
    cr.save()
    cr.translate(x, y)
    cr.scale(s, s)
    rgba(cr, MUTED, a)
    cr.set_line_width(5)
    cr.set_line_cap(cairo.LINE_CAP_ROUND)
    for ax in (-30, 30):
        cr.move_to(ax, -10)
        cr.line_to(ax * 1.15, -55)
        cr.stroke()
    rrect(cr, -60, -14, 120, 44, 10)
    rgba(cr, hexc('#22303A'), a)
    cr.fill_preserve()
    rgba(cr, MUTED, 0.8 * a)
    cr.set_line_width(2)
    cr.stroke()
    for k in range(4):
        on = (math.sin(t * 8 + k * 1.7) > 0)
        rgba(cr, OK if on else DIM, a)
        cr.arc(-36 + k * 18, 8, 4, 0, 2 * math.pi)
        cr.fill()
    # waves
    for k in range(3):
        ph = (t * 0.9 + k / 3) % 1
        rgba(cr, BLUE, a * (1 - ph) * 0.8)
        cr.set_line_width(3)
        cr.arc(0, -40, 12 + ph * 40, math.pi * 1.2, math.pi * 1.8)
        cr.stroke()
    cr.restore()


def cloud_icon(cr, x, y, s=1.0, a=1.0):
    cr.save()
    cr.translate(x, y)
    cr.scale(s, s)
    cr.new_path()
    for cx, cy, r in ((-40, 6, 26), (-10, -12, 34), (28, -2, 30), (50, 12, 20), (0, 14, 26)):
        cr.new_sub_path()
        cr.arc(cx, cy, r, 0, 2 * math.pi)
    rgba(cr, hexc('#22313C'), a)
    cr.fill()
    cr.restore()


def estop_icon(cr, x, y, s=1.0, a=1.0, pulse=0.0):
    cr.save()
    cr.translate(x, y)
    cr.scale(s, s)
    if pulse > 0:
        rgba(cr, STOP, 0.35 * pulse * a)
        cr.arc(0, 0, 44 + 14 * pulse, 0, 2 * math.pi)
        cr.fill()
    cr.arc(0, 0, 38, 0, 2 * math.pi)
    rgba(cr, YEL, a)
    cr.fill()
    cr.arc(0, 0, 25, 0, 2 * math.pi)
    rgba(cr, STOP, a)
    cr.fill()
    cr.arc(-6, -6, 9, 0, 2 * math.pi)
    rgba(cr, (1, 1, 1), 0.25 * a)
    cr.fill()
    cr.restore()


def rc_icon(cr, x, y, s=1.0, a=1.0):
    cr.save()
    cr.translate(x, y)
    cr.scale(s, s)
    rrect(cr, -46, -26, 92, 52, 18)
    rgba(cr, hexc('#2A3640'), a)
    cr.fill_preserve()
    rgba(cr, MUTED, a)
    cr.set_line_width(2)
    cr.stroke()
    for sx in (-22, 22):
        cr.arc(sx, 0, 11, 0, 2 * math.pi)
        rgba(cr, hexc('#11171B'), a)
        cr.fill()
        cr.arc(sx, 0, 5, 0, 2 * math.pi)
        rgba(cr, MUTED, a)
        cr.fill()
    rgba(cr, MUTED, a)
    cr.set_line_width(3)
    cr.move_to(-30, -26)
    cr.line_to(-34, -50)
    cr.stroke()
    cr.restore()


def phone_frame(cr, x, y, w, h, img, a=1.0, img2=None, f2=0.0):
    cr.save()
    rrect(cr, x - 16, y - 16, w + 32, h + 32, 46)
    rgba(cr, hexc('#05080A'), a)
    cr.fill_preserve()
    rgba(cr, hexc('#5A6872'), a)
    cr.set_line_width(3)
    cr.stroke()
    rrect(cr, x, y, w, h, 32)
    cr.clip()
    for im, al in ((img, 1.0), (img2, f2)):
        if im is None or al <= 0:
            continue
        cr.save()
        cr.translate(x, y)
        cr.scale(w / im.get_width(), h / im.get_height())
        cr.set_source_surface(im, 0, 0)
        cr.paint_with_alpha(a * al)
        cr.restore()
    cr.restore()
    # notch
    rrect(cr, x + w / 2 - 50, y - 4, 100, 22, 11)
    rgba(cr, hexc('#05080A'), a)
    cr.fill()


# ------------------------------------------------------------------ backgrounds & chrome
def background(cr, T):
    g = cairo.RadialGradient(W * 0.55, H * 0.35, 100, W * 0.5, H * 0.5, W * 0.85)
    g.add_color_stop_rgb(0, *BG0)
    g.add_color_stop_rgb(1, *BG1)
    cr.set_source(g)
    cr.paint()
    # drifting dot grid
    sp = 48
    off = (T * 6) % sp
    rgba(cr, INK, 0.045)
    for gx in range(-1, W // sp + 2):
        for gy in range(-1, H // sp + 2):
            cr.rectangle(gx * sp + off, gy * sp + off * 0.5, 2, 2)
    cr.fill()


def header(cr, t, num, kicker, title, sub=None, x=120, y=78):
    f = p(t, 0.1, 0.7)
    a = f
    oy = (1 - f) * 24
    rgba(cr, ACC, a)
    rrect(cr, x, y + 4 + oy, 6 * f + 0.01, 30, 3)
    rrect(cr, x, y + 4 + oy, 6, 30, 3)
    cr.fill()
    text(cr, f'{num}', x + 22, y + 2 + oy, 24, ACC, a, 'Bold', MONO)
    text(cr, kicker.upper(), x + 72, y + 5 + oy, 20, MUTED, a, 'SemiBold', spacing=3)
    f2 = p(t, 0.25, 0.8)
    text(cr, title, x, y + 46 + (1 - f2) * 30, 54, INK, f2, 'Bold')
    if sub:
        f3 = p(t, 0.5, 0.8)
        text(cr, sub, x, y + 122 + (1 - f3) * 20, 26, MUTED, f3, 'Light')


def caption(cr, t, a0, s, y=985, c=INK, size=30, x=W / 2, d=0.6, out=None, markup=True):
    a = p(t, a0, d)
    if out is not None:
        a *= 1 - p(t, out, 0.4)
    if a <= 0.003:
        return
    tw, th = measure(cr, s, size, 'Regular', markup=markup)
    pad = 26
    rrect(cr, x - tw / 2 - pad, y - th / 2 - 12 + (1 - a) * 12, tw + pad * 2, th + 24, (th + 24) / 2)
    rgba(cr, hexc('#0B1115'), 0.82 * a)
    cr.fill_preserve()
    rgba(cr, ACC, 0.45 * a)
    cr.set_line_width(1.5)
    cr.stroke()
    text(cr, s, x, y + (1 - a) * 12, size, c, a, 'Regular', anchor='c', valign='m', markup=markup)


def _strip(s):
    import re
    out = re.sub(r'<[^>]+>', '', s)
    return out.replace('&amp;', '&').replace('&lt;', '<').replace('&gt;', '>')


CHAPTERS = []  # filled after the scene list


def chapter_bar(cr, T):
    y = H - 6
    rgba(cr, INK, 0.08)
    cr.rectangle(0, y, W, 6)
    cr.fill()
    rgba(cr, ACC, 0.9)
    cr.rectangle(0, y, W * T / DURATION, 6)
    cr.fill()
    rgba(cr, BG1, 1)
    for s0 in CHAPTERS[1:]:
        cr.rectangle(W * s0 / DURATION - 1.5, y, 3, 6)
    cr.fill()


# ------------------------------------------------------------------ road helpers
def straight_road(cr, y0, y1, scroll, a=1.0, verge_top=True):
    rgba(cr, GRASS, a)
    if verge_top:
        cr.rectangle(0, y0 - 120, W, 120)
    cr.fill()
    # grass texture
    rgba(cr, hexc('#2A4A35'), 0.6 * a)
    for k in range(70):
        gx = (k * 137.0 - scroll * 0.999) % (W + 40) - 20
        gy = y0 - 110 + (k * 53) % 100
        cr.rectangle(gx, gy, 14, 3)
    cr.fill()
    rgba(cr, ASPH, a)
    cr.rectangle(0, y0, W, y1 - y0)
    cr.fill()
    rgba(cr, hexc('#DDE3E6'), 0.85 * a)
    cr.rectangle(0, y0 + 8, W, 5)
    cr.rectangle(0, y1 - 13, W, 5)
    cr.fill()
    mid = (y0 + y1) / 2
    off = scroll % 120
    rgba(cr, hexc('#DDE3E6'), 0.7 * a)
    for k in range(-1, W // 120 + 2):
        cr.rectangle(k * 120 - off, mid - 3, 60, 6)
    cr.fill()
    rgba(cr, GRASS, a)
    cr.rectangle(0, y1, W, 60)
    cr.fill()


# ================================================================== SCENES
IMGS = {}


def img(name):
    if name not in IMGS:
        IMGS[name] = cairo.ImageSurface.create_from_png(os.path.join(HERE, 'assets', name + '.png'))
    return IMGS[name]


# 1 -------------------------------------------------------------- title
def s_title(cr, t, d):
    scroll = t * 260
    straight_road(cr, 760, 1000, scroll * 0.0 + t * 90)
    rx = lerp(-200, 1420, ease_out(t / 4.0))
    robot_icon(cr, rx, 930, 0, 1.6, 1.0, t=t)
    mower_icon(cr, lerp(2100, 1720, ease_out((t - 0.5) / 4.0)), 935, 1.4, 1.0, t)
    # traffic in the far lane
    for k, (col, sp) in enumerate(((BLUE, 520), (hexc('#C0C7CC'), 480), (hexc('#A23B3B'), 560))):
        cx = (W + 300) - ((t * sp + k * 700) % (W + 600))
        car_icon(cr, cx, 820, col, 1.1, 1.0, flip=True)
    f = p(t, 0.4, 1.0)
    text(cr, 'ARCHITECTURE OVERVIEW', 140, 210 + (1 - f) * 20, 24, ACC, f, 'SemiBold', spacing=6)
    f = p(t, 0.7, 1.1)
    text(cr, 'JO Operator', 132, 250 + (1 - f) * 40, 150, INK, f, 'Bold')
    f = p(t, 1.4, 1.0)
    text(cr, 'A phone app that lets anyone drive a road-works signalling robot, safely.', 140, 450 + (1 - f) * 20,
         36, MUTED, f, 'Light')
    f = p(t, 2.2, 0.8)
    x = 140
    for i, s in enumerate(('AgileX Bunker Pro', 'ROS 2 Jazzy', 'Nav2', 'FastAPI', 'PWA')):
        fi = p(t, 2.2 + i * 0.15, 0.6)
        x += chip(cr, x, 540 + (1 - fi) * 14, s, BLUE if i else ACC, fi, 22) + 14


# 2 -------------------------------------------------------------- worksite
def s_worksite(cr, t, d):
    header(cr, t, '01', 'The mission', 'Tail vehicle of a mobile mowing worksite')
    road_y0, road_y1 = 560, 840
    scroll = t * 140
    straight_road(cr, road_y0, road_y1, scroll)
    conv = ease_out(t / 2.0)
    mx = lerp(2100, 1450, conv)
    rx = lerp(-300, 760, ease_out((t - 0.4) / 2.4))
    mower_icon(cr, mx + math.sin(t * 2) * 3, 770, 1.35, 1.0, t)
    robot_icon(cr, rx, 772, 0, 1.45, 1.0, t=t)
    # opposite lane traffic
    for k, col in enumerate((hexc('#A23B3B'), BLUE, hexc('#C0C7CC'), hexc('#5C6B75'))):
        cx = (W + 300) - ((t * 430 + k * 560) % (W + 600))
        car_icon(cr, cx, 632, col, 1.1, 1.0, flip=True)
    fa = p(t, 2.2, 0.6)
    text(cr, 'mowing crew', mx, 850, 22, OK, fa, 'SemiBold', anchor='c')
    text(cr, 'JO robot · warning signs', rx, 850, 22, ACC, fa, 'SemiBold', anchor='c')
    text(cr, 'live traffic', 120, 520, 22, MUTED, fa, 'SemiBold')
    bullets = [
        ('Carries the warning signs behind the crew', 3.2),
        ('Moves along a surveyed corridor, a few metres at a time', 4.2),
        ('Stops safely on any anomaly', 5.2),
    ]
    for i, (s, a0) in enumerate(bullets):
        f = p(t, a0, 0.6)
        y = 245 + i * 60
        dot(cr, 135, y + 18, 6, STOP if i == 2 else ACC, f)
        text(cr, s, 160 + (1 - f) * 20, y, 32, INK, f)
    f = p(t, 6.6, 0.7)
    if f > 0:
        caption(cr, t, 6.6, 'Missing piece: an <b>operator app</b> that someone with <b>no robotics training</b> can use.',
                y=975)


# 3 -------------------------------------------------------------- app + constraints
def s_app(cr, t, d):
    px, py, pw, ph = 170, 140, 380, 784
    f = back_out((t - 0.1) / 0.9)
    shots = ['2_controlli', '4_avanzamento', '6_fermo_sicurezza']
    k = int(clamp(t / 4.0, 0, 2.999))
    fk = clamp((t - 4.0 * (k + 1) + 0.6) / 0.6) if k < 2 else 0
    cr.save()
    cr.translate(0, (1 - f) * 300)
    phone_frame(cr, px, py, pw, ph, img(shots[k]), clamp(f * 1.5), img(shots[min(k + 1, 2)]), fk)
    cr.restore()
    labels = ['Pre-departure checks', 'Advancing', 'Safety stop']
    lab = labels[k] if fk < 0.5 else labels[min(k + 1, 2)]
    text(cr, lab, px + pw / 2, py + ph + 30, 24, MUTED, p(t, 0.8), 'SemiBold', anchor='c')

    header(cr, t, '02', 'The app', 'A few big buttons, one STOP', x=700)
    flow = ['checks', 'authorize', 'AVANZA 5 / 10 / 20 m', 'end']
    x = 700
    for i, s in enumerate(flow):
        fi = p(t, 1.0 + i * 0.25, 0.5)
        w = chip(cr, x, 230 + (1 - fi) * 14, s, ACC if i == 2 else BLUE, fi, 24)
        if i < len(flow) - 1:
            arrow(cr, [(x + w + 6, 253), (x + w + 34, 253)], fi, MUTED, fi, 2.5)
        x += w + 44
    fi = p(t, 2.1, 0.5)
    chip(cr, 700, 300 + (1 - fi) * 14, 'STOP · always visible, on every device', STOP, fi, 24, filled=True,
         glow=0.6 + 0.4 * math.sin(t * 4))

    text(cr, 'CONSTRAINT', 700, 410, 18, MUTED, p(t, 2.6), 'SemiBold', spacing=3)
    text(cr, 'DESIGN DECISION', 1210, 410, 18, MUTED, p(t, 2.6), 'SemiBold', spacing=3)
    rows = [
        ('Operators are untrained', 'Few states, Italian UI, every refusal explained'),
        ('Works next to live traffic', 'No autonomous recovery manoeuvres'),
        ('Tablets drop Wi-Fi, sleep, die', 'All logic runs on the robot'),
        ('Robot software maintained by others', 'Reuse as is: one patch, one mount'),
        ('MVP, short timeline', 'Web app (no APK), one Python process'),
    ]
    for i, (c1, c2) in enumerate(rows):
        a0 = 2.9 + i * 0.75
        f1 = p(t, a0, 0.5)
        f2 = p(t, a0 + 0.3, 0.5)
        y = 450 + i * 98
        box(cr, 700 + (1 - f1) * -30, y, 440, 80, c1, (), INK, f1, 24, align='l')
        arrow(cr, [(1150, y + 40), (1200, y + 40)], f2, ACC, f2, 3)
        box(cr, 1210 + (1 - f2) * 30, y, 590, 80, c2, (), ACC, f2, 24, align='l')


# 4 -------------------------------------------------------------- deployment
def s_deploy(cr, t, d):
    header(cr, t, '03', 'Deployment', 'Everything that matters runs on the robot')
    A = lambda a0: p(t, a0, 0.6)  # noqa: E731
    # tablet(s)
    tablet_icon(cr, 210, 540, 1.25, A(0.6), ACC, t)
    text(cr, 'Tablet / phone', 210, 640, 24, INK, A(0.6), 'SemiBold', anchor='c')
    text(cr, 'PWA in the browser', 210, 674, 20, MUTED, A(0.6), anchor='c')
    tablet_icon(cr, 120, 790, 0.7, A(1.0) * 0.8, BLUE, t)
    tablet_icon(cr, 300, 790, 0.7, A(1.1) * 0.8, BLUE, t)
    text(cr, 'other devices: view + STOP', 210, 862, 19, MUTED, A(1.1), anchor='c')
    # router + cloud
    cloud_icon(cr, 590, 330, 1.3, A(1.6))
    text(cr, 'Internet', 590, 318, 22, INK, A(1.6), 'SemiBold', anchor='c', valign='m')
    text(cr, 'NTRIP corrections · map tiles', 590, 395, 19, MUTED, A(1.6), anchor='c')
    router_icon(cr, 590, 540, 1.15, A(1.2), t)
    text(cr, '4G/5G router', 590, 600, 24, INK, A(1.2), 'SemiBold', anchor='c')
    text(cr, 'Wi-Fi WPA2 · fixed lease', 590, 634, 20, MUTED, A(1.2), anchor='c')
    arrow(cr, [(590, 480), (590, 415)], A(1.8), MUTED, A(1.8), 2, dashed=True, both=True)
    # zotac frame
    fz = A(2.0)
    if fz > 0:
        rrect(cr, 830, 250, 690, 640, 22)
        rgba(cr, INK, 0.03 * fz)
        cr.fill_preserve()
        rgba(cr, INK, 0.3 * fz)
        cr.set_line_width(2)
        cr.set_dash([10, 7])
        cr.stroke()
        cr.set_dash([])
        text(cr, 'Zotac PC  ·  Docker jo-zotac  ·  ROS 2 Jazzy, CycloneDDS', 856, 268, 21, MUTED, fz, 'SemiBold')
    rows = [
        ('Drivers', 'cameras · GNSS · IMU · lidar · Bunker base', INK),
        ('Localization', 'GLIM + 2 EKFs + navsat_transform', INK),
        ('Navigation', 'Nav2 (jo_navigation, unchanged)', INK),
        ('jo_operator', 'FastAPI + rclpy, one process (this project)', ACC),
    ]
    for i, (ti, li, c) in enumerate(rows):
        fa = A(2.3 + i * 0.3)
        y = 320 + i * 138
        box(cr, 860, y, 630, 112, ti, (li,), c, fa, 28, 20, glow=0.8 if c == ACC else 0, align='l')
    # bunker
    fb = A(3.6)
    box(cr, 1590, 330, 250, 130, 'Bunker Pro', ('tracks · battery',), INK, fb, 28, 20)
    arrow(cr, [(1490, 376), (1590, 376)], A(3.8), MUTED, A(3.8), 2.5, both=True)
    text(cr, 'CAN', 1555, 362, 18, MUTED, A(3.8), 'SemiBold', anchor='c', valign='b')
    # estop + rc
    fe = A(4.2)
    pulse = (0.5 + 0.5 * math.sin(t * 5)) * p(t, 8.5, 0.5)
    estop_icon(cr, 1655, 620, 1.0, fe, pulse)
    rc_icon(cr, 1785, 625, 0.95, fe)
    text(cr, 'E-STOP + RC remote', 1715, 690, 22, STOP, fe, 'SemiBold', anchor='c')
    text(cr, 'act on the Bunker directly,', 1715, 722, 19, MUTED, fe, anchor='c')
    text(cr, 'outside the software', 1715, 748, 19, MUTED, fe, anchor='c')
    arrow(cr, [(1715, 570), (1715, 470)], A(4.5), STOP, A(4.5), 3)
    # data flow
    path = [(275, 540), (520, 540), (660, 540), (760, 540), (760, 790), (860, 790)]
    arrow(cr, path, A(5.0) if t < 7 else 1, ACC, A(5.0), 3, ca=0.55)
    ret = [(860, 820), (735, 820), (735, 565), (275, 565)]
    arrow(cr, ret, p(t, 5.5, 1.0), BLUE, A(5.5), 3, ca=0.45)
    if t > 6.0:
        fa = p(t, 6.0, 0.5)
        packets(cr, path, t, ACC, 1.1, 3, fa)
        packets(cr, ret, t + 0.3, BLUE, 0.8, 4, fa, 5)
        text(cr, 'commands + heartbeat 2 Hz', 405, 504, 19, ACC, fa, 'SemiBold', anchor='c')
        text(cr, 'status 5×/s', 405, 578, 19, BLUE, fa, 'SemiBold', anchor='c')
    caption(cr, t, 7.0, 'Tablets talk <b>only</b> to jo_operator. Losing the tablet <b>stops the robot</b>.', out=11.2)
    caption(cr, t, 11.6, 'The software STOP is <b>not</b> an emergency stop: the hardware E-STOP stays primary.',
            c=INK)


# 5 -------------------------------------------------------------- inside jo_operator
def s_inside(cr, t, d):
    header(cr, t, '04', 'Inside jo_operator', 'One process, a pure-Python core',
           'The state machine never imports ROS, so it runs against ROS, a simulator and unit tests.')
    A = lambda a0: p(t, a0, 0.6)  # noqa: E731
    box(cr, 120, 330, 380, 96, 'Tablet browser', ('index.html · app.js · Leaflet',), BLUE, A(0.8), 24, 19)
    box(cr, 640, 320, 640, 116, 'server.py  ·  FastAPI', ('POST /api/command   WS /ws   GET /api/camera.jpg',),
        INK, A(1.1), 26, 19, mono_lines=True)
    arrow(cr, [(500, 378), (640, 378)], A(1.3), BLUE, A(1.3), 3, both=True)
    ctrl_glow = 0.6 + 0.3 * math.sin(t * 3)
    box(cr, 560, 500, 800, 150, 'controller.py',
        ('state machine · control ownership · heartbeat watchdog', 'anomaly checks · progress s and cross-track'),
        ACC, A(1.6), 34, 21, glow=ctrl_glow)
    arrow(cr, [(960, 436), (960, 500)], A(1.8), MUTED, A(1.8), 3, both=True)
    text(cr, 'one lock · 10 Hz tick', 980, 455, 18, MUTED, A(1.8), anchor='l')
    box(cr, 120, 520, 340, 110, 'mission.py', ('YAML → corridor polyline', 'project · slice · pose_at'), INK, A(2.0),
        24, 19)
    arrow(cr, [(460, 575), (560, 575)], A(2.2), MUTED, A(2.2), 3)
    box(cr, 1460, 520, 340, 110, 'operator.yaml', ('every threshold and', 'speed in one file'), INK, A(2.2), 24, 19)
    arrow(cr, [(1460, 575), (1360, 575)], A(2.4), MUTED, A(2.4), 3)
    # actions interface
    fa = A(2.8)
    rrect(cr, 560, 712, 800, 70, 35)
    rgba(cr, ACC, 0.13 * fa)
    cr.fill_preserve()
    rgba(cr, ACC, 0.9 * fa)
    cr.set_line_width(2)
    cr.set_dash([9, 6])
    cr.stroke()
    cr.set_dash([])
    text(cr, 'Actions interface', 960, 722, 20, ACC, fa, 'Bold', anchor='c')
    text(cr, 'navigate_to · navigate_through · cancel_navigation · stop_robot', 960, 752, 18, INK, fa, font=MONO,
         anchor='c')
    arrow(cr, [(960, 650), (960, 712)], A(3.0), ACC, A(3.0), 3)
    backs = [
        ('ros_backend.py', ('rclpy · Nav2 actions · /fromLL',), 330, BLUE),
        ('sim_backend.py', ('kinematic robot · fault injection',), 770, OK),
        ('unit tests', ('22 controller + mission tests',), 1210, YEL),
    ]
    cyc = (t - 6.0) / 1.6
    active = int(cyc) % 3 if t > 6.0 else -1
    for i, (ti, li, x, c) in enumerate(backs):
        fa = A(3.4 + i * 0.3)
        on = (i == active)
        box(cr, x, 860, 380, 100, ti, li, c, fa, 26, 19, glow=1.0 if on else 0.0)
        pts = [(960, 782), (960, 820), (x + 190, 820), (x + 190, 860)]
        arrow(cr, pts, A(3.6 + i * 0.3), c if on else MUTED, fa, 4 if on else 2, ca=0.9 if on else 0.4)
        if on:
            packets(cr, pts, t, c, 0.7, 2, 1.0, 6)


# 6 -------------------------------------------------------------- ROS interfaces
def s_ros(cr, t, d):
    header(cr, t, '05', 'ROS 2 interfaces', 'Reads four topics, drives Nav2')
    A = lambda a0: p(t, a0, 0.6)  # noqa: E731
    cx, cy, cw, ch = 760, 330, 400, 360
    box(cr, cx, cy, cw, ch, 'jo_operator', ('ros_backend.py', '', 'rclpy node', 'MultiThreadedExecutor'), ACC,
        A(0.6), 40, 21, glow=0.7 + 0.3 * math.sin(t * 2.5))
    ins = [
        ('/odometry/global', 'pose → progress s, cross-track', 'stale > 1 s'),
        ('/gnss', 'fix status and age', 'stale > 2 s'),
        ('/bunker_status', 'battery voltage, error code', 'stale > 2 s'),
        ('/back_camera/…/compressed', 'served as /api/camera.jpg', ''),
    ]
    outs = [
        ('navigate_to_pose', 'action · approach to the corridor start'),
        ('navigate_through_poses', 'action · every advance, the exit path'),
        ('/speed_limit', '0.3 m/s approach · 0.5 m/s work, every 0.5 s'),
        ('/cmd_vel', 'zero only, for 1 s after STOP'),
    ]
    for i, (topic, use, stale) in enumerate(ins):
        fa = A(1.2 + i * 0.25)
        y = 300 + i * 112
        box(cr, 120, y, 500, 92, topic, (use,), INK, fa, 23, 18, title_font=MONO, align='l')
        if stale:
            chip(cr, 470, y + 12, stale, STOP, fa, 15, h=28, pad=10)
        pts = [(620, y + 46), (690, y + 46), (690, cy + 90 + i * 60), (cx, cy + 90 + i * 60)]
        arrow(cr, pts, A(1.6 + i * 0.25), MUTED, fa, 2.5, ca=0.5)
        if t > 3.0:
            packets(cr, pts, t + i * 0.37, BLUE, 1.0 + i * 0.13, 2, p(t, 3.0, 0.5), 5)
    for i, (name, use) in enumerate(outs):
        fa = A(2.4 + i * 0.25)
        y = 300 + i * 112
        c = STOP if name == '/cmd_vel' else INK
        box(cr, 1300, y, 520, 92, name, (use,), c, fa, 23, 18, title_font=MONO, align='l')
        pts = [(cx + cw, cy + 90 + i * 60), (1230, cy + 90 + i * 60), (1230, y + 46), (1300, y + 46)]
        arrow(cr, pts, A(2.8 + i * 0.25), MUTED, fa, 2.5, ca=0.5)
        if t > 3.6 and name != '/cmd_vel':
            packets(cr, pts, t + i * 0.29, ACC, 1.1 + i * 0.1, 2, p(t, 3.6, 0.5), 5)
    fa = A(4.0)
    box(cr, 760, 770, 400, 92, '/fromLL', ('service · mission lat/lon → map x/y',), INK, fa, 23, 18, title_font=MONO)
    arrow(cr, [(960, 690), (960, 770)], A(4.2), MUTED, fa, 2.5, both=True)
    caption(cr, t, 5.2, 'Nav2 goals use custom behaviour trees: <b>plan + follow only</b>, no spin or back-up recoveries.',
            y=960, out=9.6)
    caption(cr, t, 10.0, 'Every goal carries a <b>token</b>: a late result from a cancelled goal is ignored.', y=960)


# 7 -------------------------------------------------------------- advance along the corridor
def corridor_pts():
    pts = []
    for k in range(0, 141):
        xm = k * 0.5
        pts.append((xm, 5.5 * math.sin(xm / 12.0 + 0.4) - 2.0 * math.sin(xm / 5.5)))
    return pts


CORR = corridor_pts()
SC = 23.0


def to_screen(xm, ym):
    return 150 + xm * SC, 640 + ym * SC


def s_advance(cr, t, d):
    header(cr, t, '06', 'One advance', 'AVANZA 10 m, then 20 m')
    pts = [to_screen(*q) for q in CORR]
    total_m = poly_len(CORR)
    fa = p(t, 0.3, 0.8)
    # road
    cr.save()
    cr.set_line_join(cairo.LINE_JOIN_ROUND)
    cr.set_line_cap(cairo.LINE_CAP_BUTT)
    for wd, col, al in ((160, GRASS, 1.0), (118, hexc('#DDE3E6'), 0.85), (106, ASPH, 1.0)):
        cr.move_to(*pts[0])
        for q in pts[1:]:
            cr.line_to(*q)
        rgba(cr, col, al * fa)
        cr.set_line_width(wd)
        cr.stroke()
    cr.restore()
    # surveyed corridor (dashed) + waypoints
    arrow(cr, pts, p(t, 0.6, 1.4), YEL, fa, 2.5, dashed=True, head=False, ca=0.7)
    for k in range(0, len(CORR), 24):
        x, y = pts[k]
        dot(cr, x, y, 5, YEL, p(t, 0.8 + k / 140, 0.4), glow=False)
    text(cr, 'surveyed GPS corridor (mission YAML → /fromLL → map polyline)', 150, 860, 21, YEL, p(t, 1.5), 'Regular')

    # robot motion plan
    s0, s1, s2 = 6.0, 16.0, 36.0
    press1, go1, arr1 = 2.4, 3.6, 7.6
    press2, go2, arr2 = 8.8, 9.8, 14.0
    if t < go1:
        s = s0
    elif t < arr1:
        s = lerp(s0, s1, ease((t - go1) / (arr1 - go1)))
    elif t < go2:
        s = s1
    elif t < arr2:
        s = lerp(s1, s2, ease((t - go2) / (arr2 - go2)))
    else:
        s = s2
    moving = (go1 < t < arr1) or (go2 < t < arr2)

    def at(sm):
        x, y, ang = poly_at(pts, sm / total_m)
        return x, y, ang

    # target + slice poses
    for (pr, go, arr, a_s, b_s) in ((press1, go1, arr1, s0, s1), (press2, go2, arr2, s1, s2)):
        if pr < t < arr + 0.8:
            out = 1 - p(t, arr, 0.8)
            tx, ty, _ = at(b_s)
            ft = p(t, pr + 0.2, 0.4) * out
            # flag
            rgba(cr, ACC, ft)
            cr.set_line_width(3)
            cr.move_to(tx, ty)
            cr.line_to(tx, ty - 90)
            cr.stroke()
            cr.move_to(tx, ty - 90)
            cr.line_to(tx + 44, ty - 78)
            cr.line_to(tx, ty - 66)
            cr.close_path()
            cr.fill()
            text(cr, f'target s = {b_s:.0f} m', tx + 8, ty - 124, 20, ACC, ft, 'SemiBold', anchor='c')
            n = int(round((b_s - a_s) / 2))
            for j in range(1, n + 1):
                sj = a_s + j * 2
                fj = p(t, pr + 0.4 + j * 0.06, 0.25) * out
                if s > sj + 0.3:
                    fj *= 0.25
                x, y, ang = at(sj)
                cr.save()
                cr.translate(x, y)
                cr.rotate(ang)
                rgba(cr, ACC, fj)
                cr.move_to(9, 0)
                cr.line_to(-6, -7)
                cr.line_to(-3, 0)
                cr.line_to(-6, 7)
                cr.close_path()
                cr.fill()
                cr.restore()
    rx, ry, rang = at(s)
    robot_icon(cr, rx, ry, rang, 0.62, p(t, 0.5), t=t if moving else 0)

    # control panel (top right)
    fp = p(t, 1.0, 0.6)
    px, py = 1260, 92
    rrect(cr, px, py, 560, 190, 22)
    rgba(cr, hexc('#0E151A'), 0.9 * fp)
    cr.fill_preserve()
    rgba(cr, INK, 0.2 * fp)
    cr.set_line_width(1.5)
    cr.stroke()
    label = 'In posizione' if not moving else 'Avanzamento in corso'
    chip(cr, px + 22, py + 18, label, ACC if moving else OK, fp, 20, filled=True)
    for i, m in enumerate((5, 10, 20)):
        pressed = (m == 10 and press1 < t < go1 + 0.3) or (m == 20 and press2 < t < go2 + 0.3)
        bx = px + 22 + i * 132
        dim = 0.35 if moving else 1.0
        rrect(cr, bx, py + 78, 118, 50, 12)
        rgba(cr, BLUE, (0.95 if pressed else 0.22) * fp * (1 if pressed else dim))
        cr.fill()
        if pressed:
            glow_rrect(cr, bx, py + 78, 118, 50, 12, BLUE, fp)
        text(cr, f'{m} m', bx + 59, py + 103, 22, INK, fp * (1 if pressed or not moving else 0.5), 'Bold',
             anchor='c', valign='m')
    rrect(cr, px + 420, py + 78, 118, 50, 12)
    rgba(cr, STOP, fp)
    cr.fill()
    text(cr, 'STOP', px + 479, py + 103, 22, INK, fp, 'Bold', anchor='c', valign='m')
    # progress
    L = 182
    text(cr, f'Percorso {s:4.1f} / {L} m   ·   scostamento 0.1 m', px + 22, py + 145, 19, MUTED, fp, font=MONO)
    # heartbeat + watchdog
    fh = p(t, 1.4, 0.5)
    hb = (t * 2) % 1
    dot(cr, 1290, 330, 7, OK, fh * (1 - hb * 0.7))
    text(cr, 'heartbeat 2 Hz', 1310, 318, 19, MUTED, fh)
    tick = int(t * 10) % 10
    for k in range(10):
        rgba(cr, ACC if k == tick else DIM, fh)
        cr.rectangle(1490 + k * 14, 324, 9, 12)
    cr.fill()
    text(cr, 'watchdog 10 Hz', 1640, 318, 19, MUTED, fh)

    caption(cr, t, press1, 'target = s + N   (capped at 30 m and at the corridor end)', y=975, out=go1 + 0.6)
    caption(cr, t, go1 + 1.0, '<tt>slice(s, target, 2 m)</tt> → poses every 2 m → <b>one</b> NavigateThroughPoses',
            y=975, out=press2 - 0.2)
    caption(cr, t, press2 + 0.3, 'The robot follows the <b>road shape</b>, not a straight line. Then it holds.',
            y=975)


# 8 -------------------------------------------------------------- state machine + safety
SM = {
    'IDLE': (110, 300, 170),
    'PRECHECK': (330, 300, 200),
    'READY': (580, 300, 170),
    'GOING_TO_START': (800, 300, 290),
    'HOLD': (855, 520, 180),
    'ADVANCING': (520, 520, 230),
    'GOING_TO_EXIT': (800, 740, 290),
    'DONE': (520, 740, 170),
    'SAFE_STOP': (130, 620, 250),
}
MOVING = {'GOING_TO_START', 'ADVANCING', 'GOING_TO_EXIT'}


def node_c(n):
    x, y, w = SM[n]
    return x + w / 2, y + 36


def s_states(cr, t, d):
    header(cr, t, '07', 'State machine & safety', 'Fail to stopped. A human resumes.')
    walk = [('IDLE', 2.0), ('PRECHECK', 2.6), ('READY', 3.2), ('GOING_TO_START', 3.8), ('HOLD', 4.5),
            ('ADVANCING', 5.2), ('SAFE_STOP', 7.4), ('HOLD', 11.2)]
    cur = None
    prev = None
    t_enter = 0
    for n, ts in walk:
        if t >= ts:
            prev, cur, t_enter = cur, n, ts
    alarm = p(t, 7.4, 0.2) * (1 - p(t, 11.2, 0.6))
    # red flash
    if 7.4 < t < 9.0:
        fl = (1 - (t - 7.4) / 1.6) * 0.18
        rgba(cr, STOP, fl)
        cr.paint()
    edges = [
        ('IDLE', 'PRECHECK', 'h'), ('PRECHECK', 'READY', 'h'), ('READY', 'GOING_TO_START', 'h'),
        ('GOING_TO_START', 'HOLD', 'v'), ('HOLD', 'ADVANCING', 'hu'), ('ADVANCING', 'HOLD', 'hd'),
        ('HOLD', 'GOING_TO_EXIT', 'v'), ('GOING_TO_EXIT', 'DONE', 'h'),
    ]

    def epts(a, b, kind):
        ax, ay, aw = SM[a]
        bx, by, bw = SM[b]
        if kind == 'h':
            if bx > ax:
                return [(ax + aw, ay + 36), (bx, by + 36)]
            return [(ax, ay + 36), (bx + bw, by + 36)]
        if kind == 'v':
            cxa = ax + aw / 2
            cxb = bx + bw / 2
            xm = (max(ax, bx) + min(ax + aw, bx + bw)) / 2
            return [(xm, ay + 72), (xm, by)] if by > ay else [(xm, ay), (xm, by + 72)]
        if kind == 'hu':
            return [(ax, ay + 22), (bx + bw, by + 22)]
        if kind == 'hd':
            return [(ax + aw, ay + 50), (bx, by + 50)]

    for i, (a, b, k) in enumerate(edges):
        fe = p(t, 0.6 + i * 0.12, 0.5)
        arrow(cr, epts(a, b, k), fe, MUTED, fe, 2.5, ca=0.55)
    # anomaly arrows into SAFE_STOP
    sx, sy, sw = SM['SAFE_STOP']
    reds = [
        [(SM['ADVANCING'][0], 556), (sx + sw, 640)],
        [(SM['GOING_TO_EXIT'][0] + 40, 740), (sx + sw - 40, 692)],
        [(SM['GOING_TO_START'][0] + 30, 372), (SM['GOING_TO_START'][0] + 30, 430), (sx + sw - 60, 430),
         (sx + sw - 60, 620)],
    ]
    for i, pts in enumerate(reds):
        fr = p(t, 1.6 + i * 0.15, 0.6)
        arrow(cr, pts, fr, STOP, fr * (0.55 + 0.45 * alarm), 2.2 + 1.5 * alarm, dashed=True, ca=0.8)
    text(cr, 'any anomaly', 462, 612, 19, STOP, p(t, 2.0), 'SemiBold')
    # resume / abort
    fr = p(t, 10.2, 0.6)
    res = [(sx + sw / 2, 620), (sx + sw / 2, 475), (SM['HOLD'][0] + 90, 475), (SM['HOLD'][0] + 90, 520)]
    arrow(cr, [(sx + sw / 2, 692), (sx + sw / 2, 776), (SM['DONE'][0], 776)], p(t, 2.2, 0.6), MUTED,
          p(t, 2.2), 2, dashed=True, ca=0.5)
    text(cr, 'abort', sx + sw / 2 + 14, 735, 18, MUTED, p(t, 2.2))
    arrow(cr, res, fr, OK, fr, 3.5, ca=0.9)
    text(cr, 'resume · a human, no active anomaly', 520, 446, 19, OK, fr, 'SemiBold', anchor='c')

    for n, (x, y, w) in SM.items():
        order = list(SM).index(n)
        fn = back_out((t - 0.3 - order * 0.08) / 0.6)
        if fn <= 0:
            continue
        c = STOP if n == 'SAFE_STOP' else (ACC if n in MOVING else INK)
        active = (n == cur)
        g = 0.0
        if active:
            g = 1.0 if n != 'SAFE_STOP' else 0.7 + 0.6 * abs(math.sin(t * 5))
        cr.save()
        cx, cy = x + w / 2, y + 36
        cr.translate(cx, cy)
        sc = lerp(0.6, 1.0, clamp(fn, 0, 1.2))
        if active:
            sc *= 1 + 0.05 * math.exp(-(t - t_enter) * 6)
        cr.scale(sc, sc)
        cr.translate(-cx, -cy)
        box(cr, x, y, w, 72, n, (), c, clamp(fn), 21, title_font=MONO, glow=g,
            fill=mix(PANEL, c, 0.35) if active else None)
        cr.restore()
    if n == 'SAFE_STOP' and cur == 'SAFE_STOP':
        pass
    # rings on safe stop
    if cur == 'SAFE_STOP':
        cx, cy = node_c('SAFE_STOP')
        for k in range(3):
            ph = ((t - 7.4) * 0.9 + k / 3) % 1
            rgba(cr, STOP, (1 - ph) * 0.6)
            cr.set_line_width(3)
            rrect(cr, cx - 125 - ph * 60, cy - 36 - ph * 40, 250 + ph * 120, 72 + ph * 80, 14 + ph * 30)
            cr.stroke()
    # token traveling between states
    if prev and t - t_enter < 0.45:
        f = (t - t_enter) / 0.45
        ax, ay = node_c(prev)
        bx, by = node_c(cur)
        dot(cr, lerp(ax, bx, ease(f)), lerp(ay, by, ease(f)), 8, STOP if cur == 'SAFE_STOP' else ACC)
    # event popup
    fpop = p(t, 6.6, 0.4) * (1 - p(t, 10.0, 0.5))
    if fpop > 0:
        bx, by = 470, 860
        rrect(cr, bx, by + (1 - fpop) * 20, 560, 74, 16)
        rgba(cr, hexc('#2A1210'), 0.95 * fpop)
        cr.fill_preserve()
        rgba(cr, STOP, fpop)
        cr.set_line_width(2)
        cr.stroke()
        ty0 = by + 18 + (1 - fpop) * 20
        cr.move_to(bx + 40, ty0)
        cr.line_to(bx + 60, ty0 + 36)
        cr.line_to(bx + 20, ty0 + 36)
        cr.close_path()
        rgba(cr, YEL, fpop)
        cr.fill()
        text(cr, '!', bx + 40, ty0 + 10, 22, (0.1, 0.1, 0.1), fpop, 'Bold', anchor='c')
        text(cr, 'Tablet heartbeat lost > 2 s', bx + 74, by + 12 + (1 - fpop) * 20, 24, INK, fpop, 'SemiBold')
        text(cr, "cancel goal · zero /cmd_vel for 1 s · wait for a human", bx + 74, by + 44 + (1 - fpop) * 20, 18,
             MUTED, fpop)
    # legend
    fl = p(t, 2.4)
    rgba(cr, ACC, fl)
    rrect(cr, 120, 880, 22, 22, 5)
    cr.fill()
    text(cr, 'robot moves', 152, 878, 19, MUTED, fl)
    if fpop <= 0.01:
        rgba(cr, STOP, fl)
        rrect(cr, 300, 880, 22, 22, 5)
        cr.fill()
        text(cr, 'only a human leaves', 332, 878, 19, MUTED, fl)

    # triggers panel
    fp = p(t, 7.8, 0.6)
    if fp > 0:
        px, py, pw = 1240, 250, 590
        rrect(cr, px + (1 - fp) * 40, py, pw, 690, 22)
        rgba(cr, hexc('#0E151A'), 0.92 * fp)
        cr.fill_preserve()
        rgba(cr, STOP, 0.5 * fp)
        cr.set_line_width(1.5)
        cr.stroke()
        text(cr, 'EVERY ONE OF THESE → SAFE_STOP', px + 30, py + 26, 19, STOP, fp, 'Bold', spacing=2)
        trig = [
            'STOP button, from any device',
            'No heartbeat from the controlling device > 2 s',
            'Odometry > 1 s old, GNSS > 2 s old or poor fix',
            'Bunker status stale, battery low',
            'Nav2 action servers unavailable',
            'Cross-track error > 1.5 m',
            'Nav2 goal aborted or rejected',
            'Robot > 3 m past the advance target',
            'Forced takeover while moving',
        ]
        for i, s in enumerate(trig):
            fi = p(t, 8.1 + i * 0.28, 0.4)
            y = py + 78 + i * 66
            dot(cr, px + 42, y + 15, 6, STOP, fi, glow=False)
            text(cr, s, px + 64 + (1 - fi) * 20, y, 22, INK, fi, width=pw - 90)
    caption(cr, t, 13.6, 'No automatic restart · no recovery manoeuvres · E-STOP and RC remain primary', y=995,
            size=27)


# 9 -------------------------------------------------------------- simulation + verification
def s_sim(cr, t, d):
    header(cr, t, '08', 'Simulation & tests', 'Same app, three robots')
    cols = [
        ('Robot', ('real sensors + drivers', 'Bunker over CAN'), INK),
        ('Gazebo  (sim/)', ('jo_sim tracked vehicle', 'lidar · RGB-D · IMU', 'faults via ROS services'), BLUE),
        ('In-process  (--sim)', ('kinematic point on the corridor', 'fault panel in the UI', 'runs anywhere in seconds'),
         OK),
    ]
    for i, (ti, li, c) in enumerate(cols):
        fa = p(t, 0.5 + i * 0.3, 0.6)
        box(cr, 120, 290 + i * 170, 520, 145, ti, li, c, fa, 28, 19, align='l')
    fb = p(t, 1.6, 0.6)
    rrect(cr, 680, 290, 70, 485, 18)
    rgba(cr, ACC, 0.18 * fb)
    cr.fill_preserve()
    rgba(cr, ACC, 0.9 * fb)
    cr.set_line_width(2)
    cr.stroke()
    cr.save()
    cr.translate(715, 532)
    cr.rotate(-math.pi / 2)
    text(cr, 'same topics · same jo_navigation · same jo_operator', 0, 0, 17, ACC, fb, 'SemiBold', anchor='c',
         valign='m')
    cr.restore()
    for i in range(3):
        arrow(cr, [(640, 362 + i * 170), (680, 362 + i * 170)], fb, ACC, fb, 2.5)

    fv = p(t, 2.4, 0.6)
    text(cr, 'VERIFICATION', 860, 290, 19, MUTED, fv, 'SemiBold', spacing=3)
    checks = [
        ('22 controller + mission unit tests', True),
        ('7 geodesy tests for the Gazebo bridge', True),
        ('End-to-end over HTTP + WS vs. the simulator', True),
        ('WebSocket closed mid-advance → SAFE_STOP in ≈ 0.6 s', True),
        ('UI in headless browser at phone width', True),
        ('Gazebo run', False),
        ('On the robot, under ROS 2', False),
    ]
    for i, (s, ok) in enumerate(checks):
        a0 = 2.7 + i * 0.45
        fi = p(t, a0, 0.4)
        y = 335 + i * 70
        c = OK if ok else MUTED
        cr.arc(885, y + 16, 19, 0, 2 * math.pi)
        rgba(cr, c, (0.18 if ok else 0.08) * fi)
        cr.fill_preserve()
        rgba(cr, c, fi)
        cr.set_line_width(2)
        if not ok:
            cr.set_dash([4, 4])
        cr.stroke()
        cr.set_dash([])
        if ok:
            check_mark(cr, 885, y + 16, 22, OK, fi, clamp((t - a0) / 0.35))
        text(cr, s, 925 + (1 - fi) * 16, y + 1, 25, INK if ok else MUTED, fi)
        if not ok:
            chip(cr, 925 + measure(cr, s, 25)[0] + 18, y - 1, 'next', ACC, fi, 16, h=32, pad=12)


# 10 ------------------------------------------------------------- outro
def s_outro(cr, t, d):
    straight_road(cr, 860, 1080, t * 80)
    robot_icon(cr, lerp(900, 1300, ease(t / d)), 970, 0, 1.4, 1.0, t=t)
    f = p(t, 0.1, 0.8)
    text(cr, 'JO Operator', W / 2, 250 + (1 - f) * 30, 120, INK, f, 'Bold', anchor='c')
    f2 = p(t, 0.5, 0.8)
    steps = ['Gazebo', 'robot bench test', 'closed-area tuning', 'operator trial']
    total = 0
    ws = []
    for s in steps:
        ws.append(measure(cr, s, 24, 'SemiBold')[0] + 32)
    total = sum(ws) + 46 * (len(ws) - 1)
    x = W / 2 - total / 2
    text(cr, 'NEXT', W / 2, 450, 20, MUTED, f2, 'SemiBold', anchor='c', spacing=4)
    for i, s in enumerate(steps):
        fi = p(t, 0.6 + i * 0.2, 0.5)
        w = chip(cr, x, 500, s, ACC if i == 0 else BLUE, fi, 24)
        if i < len(steps) - 1:
            arrow(cr, [(x + w + 8, 523), (x + w + 36, 523)], fi, MUTED, fi, 2.5)
        x += w + 46
    f3 = p(t, 1.4, 0.8)
    text(cr, 'docs/ARCHITECTURE.md', W / 2, 640, 26, MUTED, f3, font=MONO, anchor='c')


SCENES = [
    (0.0, 8.0, s_title),
    (8.0, 18.0, s_worksite),
    (18.0, 30.0, s_app),
    (30.0, 46.0, s_deploy),
    (46.0, 62.0, s_inside),
    (62.0, 76.0, s_ros),
    (76.0, 92.0, s_advance),
    (92.0, 108.0, s_states),
    (108.0, 116.5, s_sim),
    (116.5, 120.0, s_outro),
]
CHAPTERS[:] = [s for s, _, _ in SCENES]


def render(frame):
    T = frame / FPS
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
    cr = cairo.Context(surf)
    cr.set_antialias(cairo.ANTIALIAS_BEST)
    background(cr, T)
    for i, (s0, s1, fn) in enumerate(SCENES):
        if s0 <= T < s1 or (i == len(SCENES) - 1 and T >= s1):
            t = T - s0
            dur = s1 - s0
            fin = 1.0 if i == 0 else clamp(t / 0.5)
            fout = 1.0 if i == len(SCENES) - 1 else clamp((dur - t) / 0.45)
            a = ease(min(fin, fout))
            if i == len(SCENES) - 1:
                a *= clamp((DURATION - T) / 0.8)
            cr.push_group()
            fn(cr, t, dur)
            cr.pop_group_to_source()
            cr.paint_with_alpha(a)
            break
    chapter_bar(cr, T)
    surf.flush()
    return bytes(surf.get_data())


def main():
    if len(sys.argv) > 2 and sys.argv[1] == '--still':
        T = float(sys.argv[2])
        out = sys.argv[3] if len(sys.argv) > 3 else os.path.join(HERE, f'still_{T:06.2f}.png')
        data = render(int(T * FPS))
        surf = cairo.ImageSurface.create_for_data(bytearray(data), cairo.FORMAT_RGB24, W, H)
        surf.write_to_png(out)
        print(out)
        return
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'jo_operator_architecture_silent.mp4')
    n = int(DURATION * FPS)
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgra',
                           '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'slow',
                           '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out],
                          stdin=subprocess.PIPE)
    with Pool(max(1, os.cpu_count() - 2)) as pool:
        for i, data in enumerate(pool.imap(render, range(n), chunksize=8)):
            ff.stdin.write(data)
            if i % 300 == 0:
                print(f'frame {i}/{n}', flush=True)
    ff.stdin.close()
    ff.wait()
    print(out)


if __name__ == '__main__':
    main()
