"""Hybrid robot (low drawer body + open top tray + G1 claw legs): kinematics recovered from the owner's pose viewer.

Source: phasealignrobotics-site/img/revf/poses/geometry.js (closed meshes in mm, 12 posed assemblies). The CAD scripts
behind those renders are not on this machine, so the meshes are the only geometry for everything except the new tray.
Body frame = world frame of pose 0 minus its belly height: +x front, +y left, z = 0 at the pan's underside.
Angles: hip 0 = straight ahead, + = outward; thigh 0 = level, + = up; shin = thigh + ankle fold, both "in plane".
"""
import json, base64, pathlib, numpy as np
SRC = pathlib.Path(__file__).resolve().parent / "website_model/geometry.js"        # copy taken 2026-12-24 (website commit 8418c4f); the site now shows the new design
_s = SRC.read_text(); DATA = json.loads(_s[_s.index("{"):_s.rindex("}") + 1])
NAMES = [m[0] for m in DATA["meshes"]]
V = [np.frombuffer(base64.b64decode(m[3]), "<i2").reshape(-1, 3) * .01 for m in DATA["meshes"]]
F = [np.frombuffer(base64.b64decode(m[4]), "<u2").reshape(-1, 3) for m in DATA["meshes"]]
D = np.pi / 180
HX, HY, HZ, L1, L2 = 79.0, 63.8, 18.6, 41.2, 42.0
def T(x, y, z): m = np.eye(4); m[:3, 3] = x, y, z; return m
def RZ(a): m = np.eye(4); c, s = np.cos(a * D), np.sin(a * D); m[:2, :2] = [[c, -s], [s, c]]; return m
def PITCH(a): m = np.eye(4); c, s = np.cos(a * D), np.sin(a * D); m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, -s, s, c; return m  # x -> up
def frames(leg, hip, thigh, ankle):
    """leg 0..3 = front L, front R, rear L, rear R. Returns the coxa, thigh and shin frames in the body frame."""
    sx, sy = (1, 1, -1, -1)[leg], (1, -1, 1, -1)[leg]
    ang = {0: hip, 1: -hip, 2: 180 - hip, 3: 180 + hip}[leg]
    A = T(sx * HX, sy * HY, HZ) @ RZ(ang)
    B = A @ T(L1, 0, 0) @ PITCH(thigh)
    C = B @ T(L2, 0, 0) @ PITCH(-ankle)
    return A, B, C
def mat(m): return np.array(m, float).reshape(4, 4).T
