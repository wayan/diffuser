#!/usr/bin/env python3
"""Laser-cut graded flash baffle -> SVG on stdout (units: mm); see lib/diffuser/baffle.py.

    python3 baffle.py > baffle.svg
    python3 baffle.py --dist 35 --offset-y 4 > baffle.svg
"""
import argparse
import os
import sys

sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "lib"))

from diffuser.baffle import Baffle
from diffuser.baffle_params import BaffleParams

d = BaffleParams()
p = argparse.ArgumentParser()
p.add_argument("--win-w", type=float, default=d.winW, help="flash window width")
p.add_argument("--win-h", type=float, default=d.winH, help="flash window height")
p.add_argument("--dist", type=float, default=d.dist, help="baffle distance from flash window")
p.add_argument("--core-angle", type=float, default=d.coreAngle,
               help="half-angle (deg) of the direct-beam core the baffle must cover")
p.add_argument("--n", type=float, default=d.n, help="superellipse exponent (2=ellipse, big=rectangle)")
p.add_argument("--pitch", type=float, default=d.pitch, help="hex hole pitch")
p.add_argument("--web", type=float, default=d.web, help="min material between holes (~1.5-2x thickness)")
p.add_argument("--min-hole", type=float, default=d.minHole, help="smallest hole the laser should cut")
p.add_argument("--f0", type=float, default=d.f0, help="open fraction in the centre")
p.add_argument("--gamma", type=float, default=d.gamma, help="profile exponent (>1 = denser centre plateau)")
p.add_argument("--tooth-pitch", type=float, default=d.toothPitch, help="sunburst tooth spacing along edge")
p.add_argument("--tooth-depth", type=float, default=d.toothDepth, help="sunburst tooth depth (0 = plain edge)")
p.add_argument("--offset-x", type=float, default=d.offsetX, help="shift density centre (beam axis) in x")
p.add_argument("--offset-y", type=float, default=d.offsetY, help="shift density centre (beam axis) in y")
p.add_argument("--hex", action="store_true", help="hexagonal holes (uniform web, higher max open area)")
a = p.parse_args()

print(Baffle(BaffleParams(
    winW=a.win_w, winH=a.win_h, dist=a.dist, coreAngle=a.core_angle, n=a.n, pitch=a.pitch, web=a.web,
    minHole=a.min_hole, f0=a.f0, gamma=a.gamma, toothPitch=a.tooth_pitch, toothDepth=a.tooth_depth,
    offsetX=a.offset_x, offsetY=a.offset_y, hexHoles=a.hex)).svg())
