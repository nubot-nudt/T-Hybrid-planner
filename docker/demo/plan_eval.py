#!/usr/bin/env python3
"""Headless benchmark client for the T-Hybrid A* planner (Thybrid_astar node).

It samples random start/goal pairs on the bundled hybrid map, sends them to the
planner exactly as RViz would (/initialpose, /move_base_simple/goal), collects
the raw (/path) and smoothed (/sPath) paths and scores them:

* reached     - the raw path starts at the start and ends at the goal (0.5 m)
* length      - length of the smoothed path [m]
* time        - wall time from sending the goal to receiving the path [s]
* fail points - waypoints that violate the planner's own safety thresholds
                (2D/impassable voxel, missing terrain, |roll|, pitch, roughness;
                the same test as src/path_planner/src/algorithm.cpp) or lie on
                an occupied cell of map.pgm; the paper's "failure rate" is the
                ratio of failure points to all path points (Table II).

Two planners are compared, as in the paper:
* ours      - T-Hybrid A* on the hybrid map (bundled terrainData.txt)
* 2D        - the same Hybrid A* with a "flattened" terrain file: the 2D
              (impassable, static < 0.5) voxels are kept as obstacles, but every
              other voxel gets a level normal and a constant roughness chosen so
              that tau = 0.75 and the node cost reduces to the plain Hybrid A*
              cost (distance x turning/reversing penalties). This planner sees
              only the 2D obstacles; its paths are then scored against the real
              terrain. (tau = 1 cannot be used: algorithm.cpp/node3d.cpp scale
              every cost by (1 - tau), which would make all costs zero.)

Environment: DEMO_PAIRS, DEMO_SEED, DEMO_MIN_DIST, DEMO_MAX_DIST, DEMO_OUT.
"""
import csv
import math
import os
import shutil
import sys
import time

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path

REPO = "/home/nubot/T-Hybrid-planner"
TERRAIN_FILE = os.path.join(REPO, "src/data/terrainData.txt")
TERRAIN_ORIG = os.path.join(REPO, "docker/demo/terrainData.orig.txt")
MAP_YAML = os.path.join(REPO, "src/path_planner/maps/map.yaml")

# constants.h / algorithm.cpp
CELL = 0.3
VOLNUM = int(round(27 / 0.3))
THETA_YMIN, THETA_YMAX, THETA_XMAX = -0.3, 0.25, 0.18
W_PITCH, W_ROLL, W_ROUGH = 0.4, 0.4, 0.3


def load_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    tokens = []
    pos = 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            while data[pos:pos + 1] != b"\n":
                pos += 1
            continue
        start = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos])
    w, h = int(tokens[1]), int(tokens[2])
    img = np.frombuffer(data[pos + 1:pos + 1 + w * h], dtype=np.uint8).reshape(h, w)
    return img


def load_occupancy():
    with open(MAP_YAML) as f:
        meta = yaml.safe_load(f)
    img = load_pgm(os.path.join(os.path.dirname(MAP_YAML), meta["image"]))
    occ_prob = (255.0 - img) / 255.0  # negate: 0
    occupied = occ_prob > meta["occupied_thresh"]
    # map_server: image row 0 is the top (max y); grid[y][x]
    return np.flipud(occupied)


def load_terrain(path):
    terrain = {}
    with open(path) as f:
        for line in f:
            p = line.split()
            if len(p) == 6:
                terrain[int(float(p[0]))] = [float(v) for v in p[1:]]
    return terrain


def eigen_euler_210(m):
    """Eigen 3.3 MatrixBase::eulerAngles(2, 1, 0)."""
    i, j, k = 2, 1, 0
    r0 = math.atan2(m[j, k], m[k, k])
    c2 = math.hypot(m[i, i], m[i, j])
    if r0 < 0:  # odd == 1
        r0 += math.pi
        r1 = math.atan2(-m[i, k], -c2)
    else:
        r1 = math.atan2(-m[i, k], c2)
    s1, c1 = math.sin(r0), math.cos(r0)
    r2 = math.atan2(s1 * m[k, i] - c1 * m[j, i], c1 * m[j, j] - s1 * m[k, j])
    return np.array([r0, r1, r2])


def car_angle(normal, t):
    """Port of MyPcl::Car_Angle (include/mypcl.h)."""
    x1 = np.array([math.cos(t), math.sin(t), 0.0])
    y1 = np.array([-math.sin(t), math.cos(t), 0.0])
    normal_size = int(x1.dot(normal))  # int in the C++ code
    normal_dir = -1 if normal_size > 0 else 1
    z2 = normal
    f = np.cross(y1, z2)
    x2 = f / np.linalg.norm(f)
    y2 = np.cross(z2, x2)
    rot = np.column_stack([x2, y2, z2])
    e = eigen_euler_210(rot)
    for n in (1, 2):
        if abs(e[n]) > 1.57:
            e[n] = math.copysign(3.1415 - abs(e[n]), e[n])
    return normal_dir * e


def check_pose(terrain, x, y, t):
    """Same test as the node expansion in algorithm.cpp. Returns (ok, reason, tau)."""
    cx = int(round(x / CELL)) - 1
    cy = int(round(y / CELL)) - 1
    cid = cx + cy * VOLNUM
    for cand in (cid, cid - 1, cid + 1, cid - VOLNUM, cid + VOLNUM):
        if cand in terrain:
            cid = cand
            break
    else:
        return False, "no_terrain", 0.0
    static, rough, nx, ny, nz = terrain[cid]
    if static < 0.5:
        return False, "2d_area", 0.0
    dis_fac = rough * 0.5
    ang = car_angle(np.array([nx, ny, nz]), t)
    pitch_fac = max(ang[1] / THETA_YMIN, ang[1] / THETA_YMAX)
    roll_fac = abs(ang[2]) / THETA_XMAX
    if pitch_fac >= 1:
        return False, "pitch", 0.0
    if roll_fac >= 1:
        return False, "roll", 0.0
    if dis_fac >= 1.0:
        return False, "rough", 0.0
    tau = 1 - (W_PITCH * pitch_fac + W_ROLL * roll_fac + W_ROUGH * dis_fac)
    return True, "ok", tau


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def free_around(occ, x, y, r=1):
    gx, gy = int(x / CELL), int(y / CELL)
    h, w = occ.shape
    if gx - r < 0 or gy - r < 0 or gx + r >= w or gy + r >= h:
        return False
    return not occ[gy - r:gy + r + 1, gx - r:gx + r + 1].any()


def sample_pairs(occ, terrain, lab, n, seed, dmin, dmax):
    rng = np.random.default_rng(seed)
    h, w = occ.shape
    headings = [k * math.pi / 4 for k in range(8)]

    def valid_pose():
        for _ in range(10000):
            x = (rng.integers(0, w) + 0.5) * CELL
            y = (rng.integers(0, h) + 0.5) * CELL
            t = headings[rng.integers(0, 8)]
            if free_around(occ, x, y) and check_pose(terrain, x, y, t)[0]:
                return x, y, t
        raise RuntimeError("no valid pose found")

    pairs = []
    while len(pairs) < n:
        s = valid_pose()
        g = valid_pose()
        # like the paper, discard pairs that cannot be joined (different
        # traversable regions); the planner segfaults when no path exists
        if dmin <= math.hypot(g[0] - s[0], g[1] - s[1]) <= dmax and connected(lab, s, g):
            pairs.append((s, g))
    return pairs


class Client:
    def __init__(self):
        self.msgs = {"/path": [], "/sPath": []}
        rospy.Subscriber("/path", Path, self.cb, "/path", queue_size=50)
        rospy.Subscriber("/sPath", Path, self.cb, "/sPath", queue_size=50)
        self.pub_start = rospy.Publisher("/initialpose", PoseWithCovarianceStamped,
                                         queue_size=1, latch=False)
        self.pub_goal = rospy.Publisher("/move_base_simple/goal", PoseStamped,
                                        queue_size=1, latch=False)
        self.goal_set = False

    def cb(self, msg, topic):
        self.msgs[topic].append((time.monotonic(), msg))

    def wait_ready(self, timeout=60):
        t0 = time.time()
        while not rospy.is_shutdown() and time.time() - t0 < timeout:
            if (self.pub_start.get_num_connections() > 0
                    and self.pub_goal.get_num_connections() > 0
                    and len(self.msgs) == 2):
                try:
                    rospy.wait_for_message("/map", rospy.AnyMsg, timeout=1.0)
                    time.sleep(2.0)
                    return True
                except rospy.ROSException:
                    pass
            time.sleep(0.2)
        return False

    def _wait_msgs(self, n_before, timeout):
        # every plan() publishes an empty path (clear) and then the result
        t0 = time.time()
        while time.time() - t0 < timeout and not rospy.is_shutdown():
            if len(self.msgs["/sPath"]) >= n_before + 2 and len(self.msgs["/path"]) >= \
                    self.n_path_before + 2:
                return True
            time.sleep(0.01)
        return False

    def plan(self, start, goal, timeout=30):
        n0 = len(self.msgs["/sPath"])
        self.n_path_before = len(self.msgs["/path"])
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = rospy.Time.now()
        m.pose.pose.position.x, m.pose.pose.position.y = start[0], start[1]
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y,
         m.pose.pose.orientation.z, m.pose.pose.orientation.w) = quat(start[2])
        self.pub_start.publish(m)
        if self.goal_set:  # a new start re-plans with the old goal: drain it
            self._wait_msgs(n0, timeout)
        else:
            time.sleep(0.5)
        n0 = len(self.msgs["/sPath"])
        self.n_path_before = len(self.msgs["/path"])
        g = PoseStamped()
        g.header.frame_id = "map"
        g.header.stamp = rospy.Time.now()
        g.pose.position.x, g.pose.position.y = goal[0], goal[1]
        (g.pose.orientation.x, g.pose.orientation.y,
         g.pose.orientation.z, g.pose.orientation.w) = quat(goal[2])
        t_send = time.monotonic()
        self.pub_goal.publish(g)
        self.goal_set = True
        ok = self._wait_msgs(n0, timeout)
        if not ok:
            return None, None, None
        t_recv, spath = self.msgs["/sPath"][-1]
        _, raw = self.msgs["/path"][-1]
        return raw, spath, max(t_recv, self.msgs["/path"][-1][0]) - t_send


def score(raw, spath, start, goal, terrain, occ):
    pts = [(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation))
           for p in spath.poses]
    rpts = [(p.pose.position.x, p.pose.position.y) for p in raw.poses]
    reached = False
    if len(rpts) >= 2:
        ends = [rpts[0], rpts[-1]]
        dg = min(math.hypot(e[0] - goal[0], e[1] - goal[1]) for e in ends)
        ds = min(math.hypot(e[0] - start[0], e[1] - start[1]) for e in ends)
        reached = dg <= 0.5 and ds <= 0.5
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    fails, reasons, taus = 0, {}, []
    h, w = occ.shape
    for x, y, t in pts:
        ok, why, tau = check_pose(terrain, x, y, t)
        gx, gy = int(x / CELL), int(y / CELL)
        if ok and 0 <= gx < w and 0 <= gy < h and occ[gy, gx]:
            ok, why = False, "occupied"
        if not ok:
            fails += 1
            reasons[why] = reasons.get(why, 0) + 1
        else:
            taus.append(tau)
    # raw (unsmoothed) nodes: the planner itself rejects unsafe nodes, so this
    # validates the Python port of the safety test
    raw_fails = sum(1 for p in raw.poses if not check_pose(
        terrain, p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation))[0])
    return {
        "reached": reached, "length_m": length, "n_points": len(pts),
        "fail_points": fails, "fail_rate": fails / len(pts) if pts else float("nan"),
        "fail_reasons": ";".join(f"{k}:{v}" for k, v in sorted(reasons.items())),
        "mean_tau": float(np.mean(taus)) if taus else float("nan"),
        "raw_points": len(raw.poses), "raw_fail_points": raw_fails,
    }


def write_flat_terrain(path, terrain):
    # tau = 1 - W_ROUGH * 0.5 * rough = 0.75  ->  (1 - tau) * traverPenality = 1
    rough = 0.25 / (W_ROUGH * 0.5)
    with open(path, "w") as f:
        for cid in sorted(terrain):
            static = terrain[cid][0]
            f.write(f"{cid} {static} {rough:.6f} 0 0 1\n")


def components(terrain, occ):
    """4-connected components of cells with a non-2D terrain voxel (static >= 0.5)."""
    h, w = occ.shape
    ok = np.zeros((h, w), bool)
    for gy in range(h):
        for gx in range(w):
            cid = gx + gy * VOLNUM
            ok[gy, gx] = cid in terrain and terrain[cid][0] >= 0.5 and not occ[gy, gx]
    lab = -np.ones((h, w), int)
    n = 0
    for gy in range(h):
        for gx in range(w):
            if ok[gy, gx] and lab[gy, gx] < 0:
                stack = [(gy, gx)]
                lab[gy, gx] = n
                while stack:
                    cy, cx = stack.pop()
                    for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        ny, nx = cy + dy, cx + dx
                        if 0 <= ny < h and 0 <= nx < w and ok[ny, nx] and lab[ny, nx] < 0:
                            lab[ny, nx] = n
                            stack.append((ny, nx))
                n += 1
    return lab


def connected(lab, s, g):
    def cell(p):
        # terrain ID convention of algorithm.cpp: round(x / cell) - 1
        return int(round(p[1] / CELL)) - 1, int(round(p[0] / CELL)) - 1
    (sy, sx), (gy, gx) = cell(s), cell(g)
    return lab[sy, sx] >= 0 and lab[sy, sx] == lab[gy, gx]


def main():
    n = int(os.environ.get("DEMO_PAIRS", "20"))
    seed = int(os.environ.get("DEMO_SEED", "0"))
    dmin = float(os.environ.get("DEMO_MIN_DIST", "8"))
    dmax = float(os.environ.get("DEMO_MAX_DIST", "15"))
    out = os.environ.get("DEMO_OUT", ".")

    occ = load_occupancy()
    terrain = load_terrain(TERRAIN_ORIG)
    print(f"[demo] map {occ.shape[1]}x{occ.shape[0]} cells @ {CELL} m, "
          f"{int(occ.sum())} occupied; terrain voxels {len(terrain)}, "
          f"2D-area voxels (static<0.5) {sum(1 for v in terrain.values() if v[0] < 0.5)}")
    lab = components(terrain, occ)
    pairs = sample_pairs(occ, terrain, lab, n, seed, dmin, dmax)
    conn = [connected(lab, s, g) for s, g in pairs]
    print(f"[demo] {n} start/goal pairs, seed {seed}, straight-line distance "
          f"{dmin}-{dmax} m; {sum(conn)} pairs lie in one 4-connected traversable region")

    rospy.init_node("plan_eval", anonymous=True, disable_signals=True)
    cli = Client()
    if not cli.wait_ready():
        print("[demo] RESULT: FAIL planner not reachable")
        return 1

    rows = []
    dead = False
    for label in ("ours", "2D"):
        if label == "ours":
            shutil.copyfile(TERRAIN_ORIG, TERRAIN_FILE)
        else:
            write_flat_terrain(TERRAIN_FILE, terrain)
        for i, (s, g) in enumerate(pairs):
            if dead:
                raw = None
            else:
                raw, spath, dt = cli.plan(s, g)
                if raw is None:
                    dead = True
                    print("[demo] planner did not answer (crashed?); remaining queries "
                          "counted as not reached", flush=True)
            if raw is None:
                r = {"reached": False, "length_m": float("nan"), "n_points": 0,
                     "fail_points": 0, "fail_rate": float("nan"), "fail_reasons": "timeout",
                     "mean_tau": float("nan"), "raw_points": 0, "raw_fail_points": 0}
                dt = float("nan")
            else:
                r = score(raw, spath, s, g, terrain, occ)
            r.update({"planner": label, "pair": i, "sx": s[0], "sy": s[1], "st": s[2],
                      "gx": g[0], "gy": g[1], "gt": g[2], "time_s": dt,
                      "dist_m": math.hypot(g[0] - s[0], g[1] - s[1]), "connected": conn[i]})
            rows.append(r)
            print(f"[demo] {label:4s} pair {i:2d} d={r['dist_m']:5.2f} m conn={conn[i]!s:5s} reached={r['reached']!s:5s} "
                  f"len={r['length_m']:6.2f} m t={dt:6.3f} s pts={r['n_points']:3d} "
                  f"fail={r['fail_points']:3d} ({r['fail_reasons']}) raw_fail={r['raw_fail_points']}",
                  flush=True)
    shutil.copyfile(TERRAIN_ORIG, TERRAIN_FILE)

    with open(os.path.join(out, "plan_eval.csv"), "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)

    summ = {}
    for label in ("ours", "2D"):
        rs = [r for r in rows if r["planner"] == label]
        ok = [r for r in rs if r["reached"]]
        unsafe = [r for r in ok if r["fail_points"] > 0]
        summ[label] = {
            "reached": len(ok), "n": len(rs), "unsafe": len(unsafe),
            "len": np.mean([r["length_m"] for r in ok]) if ok else float("nan"),
            "time": np.mean([r["time_s"] for r in ok]) if ok else float("nan"),
            "rate": np.mean([r["fail_rate"] for r in ok]) if ok else float("nan"),
            "raw_fail": sum(r["raw_fail_points"] for r in ok),
            "raw_unsafe": sum(1 for r in ok if r["raw_fail_points"] > 0),
            "conn_reached": sum(1 for r in ok if r["connected"]),
            "conn_n": sum(1 for r in rs if r["connected"]),
        }
        s = summ[label]
        print(f"[demo] SUMMARY {label}: reached {s['reached']}/{s['n']}, "
              f"paths with failure points {s['unsafe']}/{s['reached']}, "
              f"mean failure rate {s['rate']:.3f}, mean length {s['len']:.2f} m, "
              f"mean time {s['time']:.3f} s; raw (unsmoothed) paths with failure points "
              f"{s['raw_unsafe']}/{s['reached']}; reached among connected pairs "
              f"{s['conn_reached']}/{s['conn_n']}")
    o = summ["ours"]
    passed = o["reached"] >= math.ceil(0.9 * o["n"]) and o["unsafe"] == 0
    print("[demo] criterion: ours reaches >=90% of goals and no reached (smoothed) path "
          "has a failure point (paper Table II: failure rate 0.000)")
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'} ours reached {o['reached']}/{o['n']}, "
          f"unsafe {o['unsafe']}, fail rate {o['rate']:.3f}; 2D baseline unsafe "
          f"{summ['2D']['unsafe']}/{summ['2D']['reached']}, fail rate {summ['2D']['rate']:.3f}")
    return 0 if passed else 2


if __name__ == "__main__":
    sys.exit(main())
