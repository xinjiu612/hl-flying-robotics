#!/usr/bin/env python3
"""Generate one validated racing development course or a stress profile for roslaunch."""
import argparse
import bisect
import json
import math
import random
from pathlib import Path

TAU = 2*math.pi
FAMILIES = ("oval_sweep", "slalom_loop", "hairpin_circuit", "figure8_3d",
            "split_s_stack", "random_polygon_3d")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def angle(a, b):
    return math.atan2(b[1]-a[1], b[0]-a[0])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def local(g, p):
    x, y = p[0]-g[0], p[1]-g[1]
    c, s = math.cos(g[3]), math.sin(g[3])
    return (c*x+s*y, c*y-s*x, p[2]-g[2])


def along(g, d):
    return [g[0]+d*math.cos(g[3]), g[1]+d*math.sin(g[3]), g[2]]


def blocked(g, a, b, pad=.38):
    """Slab test against a conservatively inflated solid oriented frame hull."""
    lo, hi = 0., 1.
    for x, y, r in zip(local(g, a), local(g, b), (.25+pad, 1.35+pad, 1.35+pad)):
        if abs(y-x) < 1e-10:
            if abs(x) > r:
                return False
        else:
            t, u = (-r-x)/(y-x), (r-x)/(y-x)
            lo, hi = max(lo, min(t, u)), min(hi, max(t, u))
            if lo > hi:
                return False
    return True


def cross(a, b):
    return a[0]*b[1]-a[1]*b[0]


def delta(a, b):
    return [b[j]-a[j] for j in range(3)]


def crossings(gs):
    n = len(gs)
    for i, a in enumerate(gs):
        u = delta(a, gs[(i+1) % n])
        for j in range(i+2, n):
            if i == 0 and j == n-1:
                continue
            b = gs[j]
            v, w = delta(b, gs[(j+1) % n]), delta(a, b)
            det = cross(u, v)
            if abs(det) > 1e-9:
                t, s = cross(w, v)/det, cross(w, u)/det
                if 0 < t < 1 and 0 < s < 1:
                    yield abs(a[2]+t*u[2]-b[2]-s*v[2])


def validate(row):
    gs, family = row["gates"], row["family"]
    n = len(gs)
    require(family in FAMILIES and 7 <= n <= 14, "family/count")
    require(row["laps"] == 3 and row["steps"] == 12000, "budget")
    require(all(len(g) == 4 and all(map(math.isfinite, g)) and -6.5 <= g[2] <= -1.3
                for g in gs), "gate data")
    stack = set()
    turns = []
    for i, g in enumerate(gs):
        j = (i+1) % n
        h = gs[j]
        distance = math.dist(g[:3], h[:3])
        if family == "split_s_stack" and math.dist(g[:2], h[:2]) < .65:
            require(3.15 <= abs(g[2]-h[2]) <= 5.2 and
                    abs(wrap(g[3]-h[3])) > math.radians(165), "stack geometry")
            stack.add(i)
        else:
            require(9 <= distance <= 24, "leg length")
            heading = angle(g, h)
            require(max(abs(wrap(g[3]-heading)), abs(wrap(h[3]-heading))) <
                    math.radians(84), "backwards leg")
        turns.append(math.degrees(wrap(angle(g, h)-angle(gs[i-1], g))))
        for k, other in enumerate(gs):
            if k != i:
                # Disjoint vertical intervals or disjoint horizontal bounding discs.
                require(abs(g[2]-other[2]) >= 2.95 or math.dist(g[:2], other[:2]) >= 3.2,
                        "frame clearance")
                require(not blocked(other, along(g, -3), along(g, 3)), "normal tube")
            if k not in (i, j):
                require(not blocked(other, g, h), "obstructed sight line")
                require(not blocked(other, along(g, 1.3), along(h, -1.3)), "transfer tube")
        if i not in stack:
            require(not blocked(g, along(g, 1.3), along(h, -1.3)) and
                    not blocked(h, along(g, 1.3), along(h, -1.3)), "entry or exit")
    require(len(stack) == int(family == "split_s_stack"), "stack count")
    if family == "figure8_3d":
        gaps = list(crossings(gs))
        require(len(gaps) == 1 and gaps[0] >= 2.5, "crossover")
    elif family != "split_s_stack":
        require(not list(crossings(gs)), "unintended crossing")
    if family == "oval_sweep":
        require(all(15 <= abs(x) <= 70 for x in turns), "sweep")
    if family == "slalom_loop":
        require(sum(a*b < 0 and 40 <= abs(a) <= 95 and 40 <= abs(b) <= 95
                    for a, b in zip(turns, turns[1:]+turns[:1])) >= 3, "slalom")
    if family == "hairpin_circuit":
        require(1 <= sum(110 <= abs(t) <= 160 for t in turns) <= 2 and
                max(map(abs, turns)) <= 160 and min(map(abs, turns)) < 15, "hairpin")
    a, g = row["position"], gs[0]
    x, y, z = local(g, a)
    require(-10 <= x <= -5 and abs(y) < .3 and abs(z) <= 1 and -7.5 <= a[2] <= -1
            and abs(wrap(row["yaw"]-angle(a, g))) < .001, "start alignment")
    require(all(not blocked(h, a, g) for h in gs[1:]), "start clearance")
    require(all(row[k] > 0 for k in ("mass", "lag", "thrust", "drag")), "dynamics")
    return turns


def lemniscate(rng, n):
    # Equal distance samples of a perturbed Gerono curve, offset from the intersection.
    aspect, shear = rng.uniform(.44, .7), rng.uniform(-.16, .16)
    def point(t):
        return (math.sin(t), aspect*math.sin(2*t)+shear*math.sin(t))
    pts = [point(TAU*i/512) for i in range(513)]
    length = [0.]
    for a, b in zip(pts, pts[1:]):
        length.append(length[-1]+math.dist(a, b))
    phase = rng.uniform(.18, .82)
    ts = []
    for i in range(n):
        d = length[-1]*(i+phase+rng.uniform(-.06, .06))/n
        k = bisect.bisect_right(length, d)-1
        ts.append(TAU*(k+(d-length[k])/(length[k+1]-length[k]))/512)
    return [point(t) for t in ts], [-3.9+2.35*math.cos(t)+rng.uniform(-.18, .18) for t in ts]


def rails(r, n, slalom):
    # Two independently bowed rails with alternating offsets or pointed end caps.
    tips = 0 if slalom else (1 if n % 2 else 2)
    count = (n-tips)//2
    width = r.uniform(1.05, 1.42)
    amp = r.uniform(.28, .43) if slalom else r.uniform(.01, .05)
    def side(k, sign):
        return [((count-1)*j/(k-1)+r.uniform(-.06, .06),
                 sign*width/2 + (-1)**j*amp + r.uniform(-.06, .06)) for j in range(k)]
    pts = side(count, -1)
    if tips:
        pts.append((count-1+r.uniform(1.1, 1.55), r.uniform(-.09, .09)))
    pts.extend(reversed(side(n-count-tips, 1)))
    if tips == 2:
        pts.append((-r.uniform(1.1, 1.55), r.uniform(-.1, .1)))
    return pts


def shape(r, family, n, variant):
    z = [r.uniform(-6.5, -1.3) for _ in range(n)]
    if family == "figure8_3d":
        return lemniscate(r, n)
    if family in ("hairpin_circuit", "slalom_loop"):
        return rails(r, n, family == "slalom_loop"), z
    stack = family == "split_s_stack"
    m = n-int(stack)
    aspect, phase = r.uniform(.71, 1.23), r.uniform(0, TAU)
    pts = []
    for i in range(m):
        if family == "random_polygon_3d":
            t = TAU*(i+r.uniform(-.23, .23))/m
            radius = r.uniform(.58, 1.35)
        else:
            t = TAU*(i+r.uniform(-.04, .04))/m
            radius = 1+(.022 if m >= 13 else .055)*math.sin(3*t+phase)+r.uniform(-.005, .005)
        if stack and not i:
            radius += r.uniform(.24, .45)*TAU/m
        pts.append((radius*math.cos(t), aspect*radius*math.sin(t)))
        if family == "oval_sweep":
            z[i] = -3.9 + 1.92*math.sin(2*t+phase)+.55*math.sin(t)
    if stack:
        pts.insert(1, pts[0])
        z[:2] = [r.uniform(-6.5, -5.65), r.uniform(-2.2, -1.35)]
        if variant % 2:
            z[0], z[1] = z[1], z[0]
    return pts, z


def layout(seed, family, split, variant):
    """Replay from seed and stratum. No reference gates or course templates are read."""
    r = random.Random(seed)
    smallest = {"slalom_loop": 10, "figure8_3d": 9, "hairpin_circuit": 8}.get(family, 7)
    n = r.randint(smallest, 14)
    if variant == 0 and family == "oval_sweep":
        n = 7
    elif variant == 3 and family == "random_polygon_3d":
        n = 14
    stack = family == "split_s_stack"
    mirror = -1 if split == "dev_rot" else 1
    for _ in range(4000):
        xy, z = shape(r, family, n, variant)
        lower, upper = 0., math.inf
        for i in range(n):
            if stack and i == 1:
                continue
            d = math.dist(xy[i-1], xy[i])
            dz = z[i-1]-z[i]
            lower = max(lower, math.sqrt(9**2-dz**2)/d)
            upper = min(upper, math.sqrt(24**2-dz**2)/d)
        if upper <= lower:
            continue
        scale = r.uniform(lower, upper)
        rot = r.uniform(-math.pi, math.pi)
        c, s = math.cos(rot), math.sin(rot)
        x0, y0 = r.uniform(-90, 90), r.uniform(-90, 90)
        pts = [[x0+scale*(c*x-mirror*s*y), y0+scale*(s*x+mirror*c*y), h]
               for (x, y), h in zip(xy, z)]
        if stack and variant >= 2:
            pts[1][0] += r.uniform(.15, .39)*c
            pts[1][1] += r.uniform(.15, .39)*s
        gates = []
        for i, p in enumerate(pts):
            incoming, outgoing = angle(pts[i-1], p), angle(p, pts[(i+1) % n])
            if stack and i in (0, 1):
                a = angle(pts[-1], pts[0])
                b = angle(pts[1], pts[2])+math.pi
                yaw = a+.5*wrap(b-a)+i*math.pi
            else:
                yaw = incoming+.5*wrap(outgoing-incoming)
            gates.append(p+[wrap(yaw+r.uniform(-.095, .095))])
        index = r.randrange(2 if stack else 0, n)
        gates = gates[index:]+gates[:index]
        g = gates[0]
        pos = along(g, -r.uniform(5.8, 9.3))
        lateral = r.uniform(-.22, .22)
        pos[0] -= lateral*math.sin(g[3])
        pos[1] += lateral*math.cos(g[3])
        pos[2] = min(-1.1, pos[2]+r.uniform(-.8, .8))
        row = dict(seed=seed, family=family, variant=variant, split=split, slice="nominal",
                   position=pos, velocity=[r.uniform(-.15, .15) for _ in range(3)],
                   yaw=angle(pos, g), rotation=rot, gates=gates, mass=1, thrust=1, lag=1,
                   drag=1, wind=[0, 0, 0], steps=12000, laps=3)
        try:
            validate(row)
        except ValueError:
            continue
        return row
    raise ValueError(f"rejection limit for {family}, n={n}, seed={seed}")


def stress(seed):
    # Preserve the original desktop demo when no stress seed is supplied.
    if seed == 43000:
        return json.loads((Path(__file__).resolve().parents[1]/"config/stress.json").read_text())
    r = random.Random(seed ^ 0x577A)

    def drift(limit):
        return 1+r.uniform(-limit, limit)

    a, v = r.uniform(-math.pi, math.pi), r.uniform(.75, 1.65)
    return dict(seed=seed, mass=drift(.1), lag=drift(.24), thrust=drift(.13),
                drag=drift(.22), wind=[v*math.cos(a), v*math.sin(a), r.uniform(-.2, .2)])


def generate(seed, family):
    if family == "any":
        family = random.Random(seed).choice(FAMILIES)
    # Python Random treats signed seeds by magnitude. Use the ROS int32 bit pattern.
    seed &= 0xffffffff
    return layout(seed, family, "dev", seed % 4)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("course", "stress"))
    parser.add_argument("seed", type=int)
    parser.add_argument("family", nargs="?", choices=("any",)+FAMILIES, default="any")
    args = parser.parse_args()
    row = generate(args.seed, args.family) if args.mode == "course" else stress(args.seed)
    print(json.dumps(row, allow_nan=False, separators=(",", ":")))
