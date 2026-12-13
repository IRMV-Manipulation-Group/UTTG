#!/usr/bin/env python3
"""Generate kinematics_franka_research_3.yml for the UTTG demo.

The upstream repository does not ship any robot description, but the imc
planner (bundled imc-1.2.0.deb) loads ``kinematics_<Group>.yml`` next to the
planner config. Its format (product-of-exponentials screws, home pose M,
per-joint [upper, lower, vel, acc, jerk] limits) follows the public
IRMV-Manipulation-Group/IKSolver config/config.yml.

The Franka Research 3 model is built from Franka's published modified-DH
parameters and joint limits. Pure Python (no numpy) so it also runs inside
the demo image. The script verifies PoE forward kinematics against DH forward
kinematics on random configurations before writing the file.

Usage: python3 make_fr3_kinematics.py [output.yml]
"""
import math
import random
import sys

# Franka Research 3, Craig (modified) DH: (a_{i-1}, d_i, alpha_{i-1})
DH = [
    (0.0, 0.333, 0.0),
    (0.0, 0.0, -math.pi / 2),
    (0.0, 0.316, math.pi / 2),
    (0.0825, 0.0, math.pi / 2),
    (-0.0825, 0.384, -math.pi / 2),
    (0.0, 0.0, math.pi / 2),
    (0.088, 0.0, math.pi / 2),
]
FLANGE = (0.0, 0.107, 0.0)

# Franka Research 3 datasheet limits
Q_MAX = [2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159]
Q_MIN = [-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159]
DQ_MAX = [2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26]
DDQ_MAX = [10.0] * 7
DDDQ_MAX = [5000.0] * 7


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))]
            for i in range(len(a))]


def eye(n):
    return [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]


def mdh(a, d, alpha, theta):
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return [[ct, -st, 0.0, a],
            [st * ca, ct * ca, -sa, -d * sa],
            [st * sa, ct * sa, ca, d * ca],
            [0.0, 0.0, 0.0, 1.0]]


def fk_dh(q):
    t = eye(4)
    for (a, d, al), qi in zip(DH, q):
        t = matmul(t, mdh(a, d, al, qi))
    return matmul(t, mdh(FLANGE[0], FLANGE[1], FLANGE[2], 0.0))


def skew(w):
    return [[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def exp_se3(s, theta):
    """exp([S] theta) for a unit-rotation screw S = [w, v]."""
    w, v = s[:3], s[3:]
    k = skew(w)
    k2 = matmul(k, k)
    r = [[eye(3)[i][j] + math.sin(theta) * k[i][j] + (1 - math.cos(theta)) * k2[i][j]
          for j in range(3)] for i in range(3)]
    g = [[eye(3)[i][j] * theta + (1 - math.cos(theta)) * k[i][j]
          + (theta - math.sin(theta)) * k2[i][j] for j in range(3)] for i in range(3)]
    p = [sum(g[i][j] * v[j] for j in range(3)) for i in range(3)]
    return [r[0] + [p[0]], r[1] + [p[1]], r[2] + [p[2]], [0.0, 0.0, 0.0, 1.0]]


def log_se3_home(t):
    """Exponential coordinates [w*theta, v*theta] of a homogeneous transform."""
    r = [row[:3] for row in t[:3]]
    p = [t[0][3], t[1][3], t[2][3]]
    c = max(-1.0, min(1.0, (r[0][0] + r[1][1] + r[2][2] - 1) / 2))
    theta = math.acos(c)
    if theta < 1e-9:
        return [0.0, 0.0, 0.0] + p
    if abs(math.pi - theta) < 1e-6:
        # rotation by pi: axis from the diagonal of R
        idx = max(range(3), key=lambda i: r[i][i])
        w = [(r[i][idx] + (1.0 if i == idx else 0.0)) for i in range(3)]
        n = math.sqrt(sum(x * x for x in w))
        w = [x / n for x in w]
    else:
        w = [(r[2][1] - r[1][2]) / (2 * math.sin(theta)),
             (r[0][2] - r[2][0]) / (2 * math.sin(theta)),
             (r[1][0] - r[0][1]) / (2 * math.sin(theta))]
    k = skew(w)
    k2 = matmul(k, k)
    # G^-1(theta) = I/theta - K/2 + (1/theta - cot(theta/2)/2) K^2
    cot = math.cos(theta / 2) / math.sin(theta / 2)
    ginv = [[eye(3)[i][j] / theta - k[i][j] / 2 + (1 / theta - cot / 2) * k2[i][j]
             for j in range(3)] for i in range(3)]
    v = [sum(ginv[i][j] * p[j] for j in range(3)) for i in range(3)]
    return [x * theta for x in w] + [x * theta for x in v]


def screws_and_home():
    t = eye(4)
    screws, links = [], []
    for a, d, al in DH:
        t = matmul(t, mdh(a, d, al, 0.0))
        w = [t[0][2], t[1][2], t[2][2]]
        q = [t[0][3], t[1][3], t[2][3]]
        v = [-x for x in cross(w, q)]
        screws.append(w + v)
        links.append([0.0, 0.0, 0.0] + q)
    home = matmul(t, mdh(FLANGE[0], FLANGE[1], FLANGE[2], 0.0))
    return screws, links, home


def fk_poe(screws, home, q):
    t = eye(4)
    for s, qi in zip(screws, q):
        t = matmul(t, exp_se3(s, qi))
    return matmul(t, home)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "kinematics_franka_research_3.yml"
    screws, links, home = screws_and_home()
    m = log_se3_home(home)
    home_back = exp_se3([x / math.pi for x in m[:3]] + [x / math.pi for x in m[3:]], math.pi) \
        if abs(math.sqrt(sum(x * x for x in m[:3])) - math.pi) < 1e-9 else None
    if home_back is not None:
        assert max(abs(home_back[i][j] - home[i][j]) for i in range(4) for j in range(4)) < 1e-9
    rng = random.Random(0)
    worst = 0.0
    for _ in range(200):
        q = [rng.uniform(lo, hi) for lo, hi in zip(Q_MIN, Q_MAX)]
        a, b = fk_dh(q), fk_poe(screws, home, q)
        worst = max(worst, max(abs(a[i][j] - b[i][j]) for i in range(4) for j in range(4)))
    assert worst < 1e-9, worst
    lines = [
        "# Franka Research 3 kinematics for UTTG/imc (generated by make_fr3_kinematics.py)",
        "# PoE vs DH max FK error on 200 random configs: %.1e" % worst,
        "ik_tolerance_emog: 3e-6", "ik_tolerance_ev: 3e-6",
        "ik_tolerance_emog_elbow: 0.03", "ik_tolerance_ev_elbow: 0.305",
        "ik_tolerance_emog_wrist: 0.005", "ik_tolerance_ev_wrist: 0.062",
        "time_out: 0.005", "max_size: 50", "isSpace: true", "isHuman: false",
    ]

    def block(name, rows):
        lines.append(name + ":")
        for i, row in enumerate(rows):
            lines.append("  %d: [%s]" % (i, ", ".join("%.10g" % x for x in row)))

    block("screws", screws)
    lines.append("M: [%s]" % ", ".join("%.10g" % x for x in m))
    block("limits", [list(x) for x in zip(Q_MAX, Q_MIN, DQ_MAX, DDQ_MAX, DDDQ_MAX)])
    block("links", links)
    lines.append("R: [0, 0, 0]")
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("wrote %s (PoE/DH max error %.1e)" % (out, worst))


if __name__ == "__main__":
    main()
