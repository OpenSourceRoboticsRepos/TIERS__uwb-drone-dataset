#!/usr/bin/env python3
"""
[OSRR replication] OWN analysis script -- NOT part of the upstream repository.

Re-implements the accuracy characterization of
  "UWB-based System for UAV Localization in GNSS-Denied Environments:
   Characterization and Dataset" (Pena Queralta et al., IROS 2020, arXiv 2003.04380)
from the rosbags bundled in dataset/. The authors did not publish their analysis
code, so every choice below (time alignment, in-flight filter, binning, which
error norm) is ours and is documented in the printed output and in the log.

Method
  * UWB tag positions: geometry_msgs/Pose (no header) on /dwm1001/tag/<id>/position,
    stamped with the bag receive time; NaN fixes are dropped.
  * Ground truth: Optitrack /vrpn_client_node/drone/pose (PoseStamped, 50 Hz),
    header stamps, linearly interpolated at the UWB sample times.
  * Frames: UWB anchor coordinates were configured in the Optitrack frame, so the
    XY axes already coincide (checked: mean XY offset is a few cm) -> no frame fit.
    The UWB z estimate of Decawave's DRTLS is strongly biased with (near-)coplanar
    anchors, so the main metric is the HORIZONTAL (XY) error, as in the paper's
    Fig. 3 (UWB for XY, lidar for height). 3D and z errors are also reported.
  * Time alignment: for ground-station (GS, passive tag) bags the README states a
    ~400 ms latency. For every bag we search a constant delay d in [0, 1.0] s
    (10 ms steps) minimising the median XY error of  uwb(t) vs gt(t - d).
  * In flight: samples with ground-truth height > 0.3 m (the paper's Fig. 3 box
    plots use in-flight samples only).
  * Speed: norm of the 3D ground-truth velocity (central differences on a 0.2 s
    moving-average-smoothed trajectory). Height: ground-truth z. Distance to the
    centre of mass of the anchors: 3D distance from ground truth to the anchor
    centroid. Anchors: the AN* topics are not tied to a physical anchor (the
    DRTLS list order changes), so anchor positions are recovered by clustering
    all published anchor coordinates (5 cm grid) and keeping the 4 most frequent.
  * Inside / outside: ground-truth XY inside the 2D convex hull of the anchors.

Usage: uwb_characterization.py --dataset <repo>/dataset --out <dir>
"""
import argparse
import glob
import json
import os
import sys
from collections import Counter

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from scipy.spatial import ConvexHull
from scipy.stats import spearmanr

import rosbag

GT_TOPIC = "/vrpn_client_node/drone/pose"
IN_FLIGHT_Z = 0.3
MAX_DELAY = 1.5

# Subset description (folder -> label, paper Table III / figure it relates to)
SUBSETS = [
    ("UAV/anchors_in_room_corners", "UAV-corners", "Table III room corners, active tag on UAV, autonomous flight (Fig. 3)"),
    ("GS/anchors_in_room_corners/ANCHORS_4_TAG_1", "GS-corners-1tag", "Table III room corners, 1 tag, passive tag at GS (Fig. 4)"),
    ("GS/anchors_in_room_corners/ANCHORS_4_TAG_2", "GS-corners-2tags", "Table III room corners, 2 tags (3-4 anchors), passive tag at GS (Fig. 4)"),
    ("UAV/anchors_in_one_single_corner", "UAV-single-corner", "Table III #6 single corner (Fig. 5)"),
    ("GS/anchors_in_room_center", "GS-center-4tags", "Table III #7 room center, 4 tags (Fig. 8, Fig. 9)"),
]


def read_bag(path):
    bag = rosbag.Bag(path)
    topics = bag.get_type_and_topic_info().topics
    tag_topics = [t for t in topics if t.startswith("/dwm1001/tag/") and t.endswith("/position")]
    anc_topics = [t for t in topics if t.startswith("/dwm1001/anchor/")]
    gt, tags, anchors = [], {}, []
    for topic, msg, ts in bag.read_messages(topics=[GT_TOPIC] + tag_topics + anc_topics):
        if topic == GT_TOPIC:
            p = msg.pose.position
            q = msg.pose.orientation
            gt.append((msg.header.stamp.to_sec(), p.x, p.y, p.z, q.w, q.x, q.y, q.z))
        elif topic in anc_topics:
            p = msg.position
            anchors.append((p.x, p.y, p.z))
        else:
            p = msg.position
            tags.setdefault(topic.split("/")[3], []).append((ts.to_sec(), p.x, p.y, p.z))
    bag.close()
    gt = np.array(gt)
    gt = gt[np.argsort(gt[:, 0])]
    tags = {k: np.array(v) for k, v in tags.items()}
    return gt, tags, np.array(anchors)


def anchor_positions(anchors, n=4):
    a = anchors[~np.isnan(anchors).any(1)]
    keys = [tuple(np.round(r / 0.05).astype(int)) for r in a]
    cnt = Counter(keys)
    out = []
    for k, _ in cnt.most_common():
        c = np.array(k) * 0.05
        if all(np.linalg.norm(c - o) > 0.3 for o in out):
            out.append(c)
        if len(out) == n:
            break
    pos = []
    for c in out:  # refine: median of members within 10 cm
        m = a[np.linalg.norm(a - c, axis=1) < 0.1]
        pos.append(np.median(m, 0))
    return np.array(pos)


def interp_gt(gt, t):
    return np.stack([np.interp(t, gt[:, 0], gt[:, i]) for i in (1, 2, 3)], 1)


def quat_to_R2(q):
    """Top-left 2x2 block of the rotation matrix (body XY -> world XY) for quaternions (w,x,y,z)."""
    w, x, y, z = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z)], -1)], -2)


def lever_arm(gt, t, dxy):
    """Least-squares constant body-frame XY offset o of the tag w.r.t. the Optitrack body origin,
    so that uwb_xy - gt_xy ~= R2(q(t)) o (assumes near-level flight). Returns (o, R2 per sample)."""
    idx = np.clip(np.searchsorted(gt[:, 0], t), 0, len(gt) - 1)
    q = gt[idx, 4:8]
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    R2 = quat_to_R2(q)
    A = R2.reshape(-1, 2)
    o, *_ = np.linalg.lstsq(A, dxy.reshape(-1), rcond=None)
    return o, R2


def gt_speed(gt):
    t = gt[:, 0]
    xyz = gt[:, 1:4].copy()
    k = 10  # 0.2 s at 50 Hz
    ker = np.ones(k) / k
    sm = np.stack([np.convolve(xyz[:, i], ker, mode="same") for i in range(3)], 1)
    v = np.gradient(sm, t, axis=0)
    return np.linalg.norm(v, axis=1)


def estimate_delay(gt, uwb):
    t = uwb[:, 0]
    sel = (t > gt[0, 0] + 1.0) & (t < gt[-1, 0] - 0.1)
    best = (np.inf, 0.0)
    for d in np.arange(0.0, MAX_DELAY + 1e-4, 0.01):
        g = interp_gt(gt, t[sel] - d)
        e = np.median(np.linalg.norm(uwb[sel, 1:3] - g[:, :2], axis=1))
        if e < best[0]:
            best = (e, d)
    return best[1]


def stats(e):
    e = np.asarray(e)
    if len(e) == 0:
        return dict(n=0)
    return dict(n=int(len(e)), mean=float(np.mean(e)), std=float(np.std(e)),
                rmse=float(np.sqrt(np.mean(e ** 2))), median=float(np.median(e)),
                p25=float(np.percentile(e, 25)), p75=float(np.percentile(e, 75)),
                p95=float(np.percentile(e, 95)), max=float(np.max(e)))


def process(dataset_dir):
    rows = []  # per sample records
    meta = []
    for folder, label, desc in SUBSETS:
        bags = sorted(glob.glob(os.path.join(dataset_dir, folder, "*.bag")))
        for b in bags:
            gt, tags, anchors_raw = read_bag(b)
            anc = anchor_positions(anchors_raw)
            hull = ConvexHull(anc[:, :2])
            hull_path = Path(anc[hull.vertices, :2])
            centroid = anc.mean(0)
            spd_gt = gt_speed(gt)
            for tag, u in tags.items():
                if tag in ("fixed_tag", "8A09"):
                    # static tag at the ground station (README: 8A09 seen by passive tag
                    # == fixed_tag from the active tag), not on the UAV
                    if np.nanstd(u[:, 1]) < 1.0 and abs(np.nanmean(u[:, 1]) - np.nanmean(gt[:, 1])) > 2.0:
                        continue
                u = u[~np.isnan(u[:, 1:]).any(1)]
                u = u[(u[:, 0] > gt[0, 0] + 1.0) & (u[:, 0] < gt[-1, 0] - 0.1)]
                if len(u) < 20:
                    continue
                d = estimate_delay(gt, u)
                g = interp_gt(gt, u[:, 0] - d)
                spd = np.interp(u[:, 0] - d, gt[:, 0], spd_gt)
                fl = g[:, 2] > IN_FLIGHT_Z
                exy = np.linalg.norm(u[:, 1:3] - g[:, :2], axis=1)
                # variant 1: tag lever arm compensated (body-frame XY offset fitted on in-flight samples)
                if fl.sum() > 20:
                    o, _ = lever_arm(gt, u[fl, 0] - d, u[fl, 1:3] - g[fl, :2])
                else:
                    o = np.zeros(2)
                idx = np.clip(np.searchsorted(gt[:, 0], u[:, 0] - d), 0, len(gt) - 1)
                qq = gt[idx, 4:8] / np.linalg.norm(gt[idx, 4:8], axis=1, keepdims=True)
                corr = np.einsum("nij,j->ni", quat_to_R2(qq), o)
                exy_la = np.linalg.norm(u[:, 1:3] - g[:, :2] - corr, axis=1)
                ex_la = u[:, 1] - g[:, 0] - corr[:, 0]
                # variant 2: no latency compensation (delay = 0)
                g0 = interp_gt(gt, u[:, 0])
                exy_nodelay = np.linalg.norm(u[:, 1:3] - g0[:, :2], axis=1)
                e3 = np.linalg.norm(u[:, 1:4] - g, axis=1)
                ez = u[:, 3] - g[:, 2]
                ex = u[:, 1] - g[:, 0]
                ey = u[:, 2] - g[:, 1]
                dc = np.linalg.norm(g - centroid, axis=1)
                inside = hull_path.contains_points(g[:, :2])
                for i in np.where(fl)[0]:
                    rows.append(dict(subset=label, bag=os.path.relpath(b, dataset_dir), tag=tag,
                                     t=u[i, 0] - u[0, 0], exy=exy[i], exy_la=exy_la[i], ex_la=ex_la[i],
                                     exy_nodelay=exy_nodelay[i], e3=e3[i], ez=ez[i], ex=ex[i], ey=ey[i],
                                     speed=spd[i], height=g[i, 2], dcent=dc[i], inside=bool(inside[i])))
                meta.append(dict(subset=label, bag=os.path.relpath(b, dataset_dir), tag=tag, delay_s=round(float(d), 2),
                                 n_uwb=int(len(u)), n_inflight=int(fl.sum()), lever_arm_body_xy=np.round(o, 3).tolist(),
                                 anchors=np.round(anc, 2).tolist(), mean_bias_xy=np.round(np.mean((u[fl, 1:3] - g[fl, :2]), 0), 3).tolist(),
                                 mean_bias_z=round(float(np.mean(ez[fl])), 3) if fl.any() else None))
    return rows, meta


def col(rows, key, **flt):
    return np.array([r[key] for r in rows if all(r[k] == v for k, v in flt.items())])


def binned(rows, key, edges, err="exy", **flt):
    x = col(rows, key, **flt)
    e = col(rows, err, **flt)
    out = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (x >= lo) & (x < hi)
        out.append(((lo, hi), e[m]))
    return out, x, e


def cdf_plot(ax, groups, unit, title, min_n=30):
    for (lo, hi), e in groups:
        if len(e) < min_n:
            continue
        s = np.sort(e)
        ax.plot(s, np.arange(1, len(s) + 1) / len(s), label=f"{lo:g}-{hi:g} {unit} (n={len(e)})")
    ax.set_xlabel("XY position error (m)")
    ax.set_ylabel("Cumulative error probability")
    ax.set_title(title, fontsize=9)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rows, meta = process(a.dataset)

    print("[analysis] per bag / tag: estimated UWB->GT delay, samples, anchors")
    for m in meta:
        print(f"  {m['subset']:18s} {m['bag']:55s} tag={m['tag']:6s} delay={m['delay_s']:.2f}s "
              f"n_uwb={m['n_uwb']:5d} in_flight={m['n_inflight']:5d} lever_arm={m['lever_arm_body_xy']} bias_xy={m['mean_bias_xy']} bias_z={m['mean_bias_z']}")

    summary = {}
    print("\n[analysis] error statistics per subset (in-flight samples, metres)")
    hdr = f"  {'subset':18s} {'metric':11s} {'n':>6s} {'mean':>6s} {'std':>6s} {'rmse':>6s} {'med':>6s} {'p25':>6s} {'p75':>6s} {'p95':>6s} {'max':>6s}"
    print(hdr)
    for _, label, desc in SUBSETS:
        summary[label] = {"description": desc}
        for err in ("exy", "exy_la", "exy_nodelay", "e3"):
            s = stats(col(rows, err, subset=label))
            summary[label][err] = s
            if s["n"]:
                print(f"  {label:18s} {err:11s} {s['n']:6d} {s['mean']:6.3f} {s['std']:6.3f} {s['rmse']:6.3f} {s['median']:6.3f} {s['p25']:6.3f} {s['p75']:6.3f} {s['p95']:6.3f} {s['max']:6.3f}")
        ez = col(rows, "ez", subset=label)
        summary[label]["z_bias_mean"] = float(np.mean(ez)) if len(ez) else None
        for ins in (True, False):
            s = stats(col(rows, "exy", subset=label, inside=ins))
            summary[label]["exy_inside" if ins else "exy_outside"] = s
        si, so = summary[label]["exy_inside"], summary[label]["exy_outside"]
        print(f"  {label:18s} XY inside hull: n={si['n']} median={si.get('median', float('nan')):.3f} rmse={si.get('rmse', float('nan')):.3f} | "
              f"outside: n={so['n']} median={so.get('median', float('nan')):.3f} rmse={so.get('rmse', float('nan')):.3f}")
        print(f"  {label:18s} mean z bias (UWB - GT) = {summary[label]['z_bias_mean']:+.3f} m")

    # ---------------- Characterization: room corners (Fig. 4) ----------------
    corners = [r for r in rows if r["subset"] in ("GS-corners-1tag", "GS-corners-2tags", "UAV-corners")]
    center = [r for r in rows if r["subset"] == "GS-center-4tags"]
    checks = []

    def trend(rs, key, edges, name, unit, ax, title, err="exy"):
        groups, x, e = binned(rs, key, edges, err=err)
        cdf_plot(ax, groups, unit, title)
        rho, p = spearmanr(x, e)
        print(f"  {name}: Spearman rho(error, {key}) = {rho:+.3f} (p={p:.1e}, n={len(x)})")
        for (lo, hi), ee in groups:
            if len(ee):
                print(f"     {lo:4.1f}-{hi:4.1f} {unit:4s} n={len(ee):5d} median={np.median(ee):.3f} mean={np.mean(ee):.3f} p90={np.percentile(ee, 90):.3f}")
        return rho, p, groups

    print("\n[analysis] room-corner anchors (all corner bags pooled), cf. paper Fig. 4")
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.2))
    rd, pd_, _ = trend(corners, "dcent", np.arange(0, 7, 1.0), "Fig4a distance to anchor centroid", "m", axs[0], "(a) distance to anchors' centre of mass")
    rh, ph, _ = trend(corners, "height", np.arange(0, 5, 1.0), "Fig4b height", "m", axs[1], "(b) UAV height")
    rs, ps, _ = trend(corners, "speed", np.arange(0, 6, 1.0), "Fig4c speed", "m/s", axs[2], "(c) UAV speed")
    fig.suptitle("Room-corner anchors: XY error CDFs (OSRR re-analysis, cf. paper Fig. 4)")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "fig4_corners_cdf.png"), dpi=120)
    plt.close(fig)
    print("  -- same, WITHOUT compensating the ~0.4 s passive-tag latency (delay = 0):")
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.2))
    rd0, _, _ = trend(corners, "dcent", np.arange(0, 7, 1.0), "Fig4a (no delay comp.)", "m", axs[0], "(a) distance to centroid, no delay comp.", err="exy_nodelay")
    rh0, _, _ = trend(corners, "height", np.arange(0, 5, 1.0), "Fig4b (no delay comp.)", "m", axs[1], "(b) height, no delay comp.", err="exy_nodelay")
    rs0, ps0, _ = trend(corners, "speed", np.arange(0, 6, 1.0), "Fig4c (no delay comp.)", "m/s", axs[2], "(c) speed, no delay comp.", err="exy_nodelay")
    fig.suptitle("Room-corner anchors, latency NOT compensated (OSRR re-analysis variant)")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "fig4_corners_cdf_nodelay.png"), dpi=120)
    plt.close(fig)
    checks.append(("Fig4a corners: error grows with distance to anchors' centre of mass", rd > 0 and pd_ < 0.01, f"rho={rd:+.2f}"))
    checks.append(("Fig4b corners: higher flight -> smaller error", rh < 0 and ph < 0.01, f"rho={rh:+.2f}"))
    checks.append(("Fig4c corners: higher speed -> larger error", rs > 0 and ps < 0.01, f"rho={rs:+.2f}"))

    print("\n[analysis] room-center anchors (0.1 m high, 1.8 m apart), cf. paper Fig. 9")
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.2))
    rd2, pd2, _ = trend(center, "dcent", np.arange(0, 6, 0.5), "Fig9a distance to anchor centroid", "m", axs[0], "(a) distance to anchors' centre of mass")
    rh2, ph2, gh2 = trend(center, "height", np.arange(0, 3, 0.5), "Fig9b height", "m", axs[1], "(b) UAV height")
    fig.suptitle("Room-center anchors: XY error CDFs (OSRR re-analysis, cf. paper Fig. 9)")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "fig9_center_cdf.png"), dpi=120)
    plt.close(fig)
    checks.append(("Fig9a center: error grows with distance to anchors' centre of mass", rd2 > 0 and pd2 < 0.01, f"rho={rd2:+.2f}"))
    checks.append(("Fig9b center: no strong height dependence (|rho| < 0.3)", abs(rh2) < 0.3, f"rho={rh2:+.2f}"))

    # ---------------- Fig. 3: autonomous flight, UAV, corners ----------------
    exy = col(rows, "exy", subset="UAV-corners")
    ex = col(rows, "ex", subset="UAV-corners")
    ey = col(rows, "ey", subset="UAV-corners")
    frac10 = float(np.mean(exy < 0.10))
    q = np.percentile(ex, [25, 75])
    qy = np.percentile(ey, [25, 75])
    print(f"\n[analysis] UAV-corners autonomous flight (paper Fig. 3): fraction XY error < 10 cm = {frac10:.2f}; "
          f"x-error quartiles = [{q[0]:+.3f}, {q[1]:+.3f}] m; y-error quartiles = [{qy[0]:+.3f}, {qy[1]:+.3f}] m")
    checks.append(("Fig3: >50% of samples with error < 10 cm (autonomous flight)", frac10 > 0.5, f"{frac10*100:.0f}% (XY norm)"))
    checks.append(("Fig3d: x-error quartiles within +-5 cm", abs(q[0]) <= 0.05 and abs(q[1]) <= 0.05, f"[{q[0]*100:+.1f}, {q[1]*100:+.1f}] cm"))
    fx, fy = float(np.mean(np.abs(ex) < 0.10)), float(np.mean(np.abs(ey) < 0.10))
    print(f"[analysis] UAV-corners per-axis: fraction |x error| < 10 cm = {fx:.2f}, |y error| < 10 cm = {fy:.2f}")
    checks.append(("Fig3 (per axis): >50% of samples with |x|,|y| error < 10 cm", fx > 0.5 and fy > 0.5, f"x {fx*100:.0f}%, y {fy*100:.0f}%"))
    exla = col(rows, "exy_la", subset="UAV-corners")
    xla = col(rows, "ex_la", subset="UAV-corners")
    f10la = float(np.mean(exla < 0.10))
    qla = np.percentile(xla, [25, 75])
    print(f"[analysis] UAV-corners with tag lever arm compensated: fraction XY error < 10 cm = {f10la:.2f}; x-error quartiles = [{qla[0]:+.3f}, {qla[1]:+.3f}] m")
    checks.append(("Fig3 (tag lever arm compensated): >50% of samples with error < 10 cm", f10la > 0.5, f"{f10la*100:.0f}%"))
    checks.append(("Fig3d (tag lever arm compensated): x-error quartiles within +-5 cm", abs(qla[0]) <= 0.05 and abs(qla[1]) <= 0.05, f"[{qla[0]*100:+.1f}, {qla[1]*100:+.1f}] cm"))
    t = col(rows, "t", subset="UAV-corners")
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.5))
    axs[0].plot(t, ex, ".", ms=2); axs[0].set_title("x-coordinate error (UAV-corners, cf. Fig. 3d)")
    axs[1].plot(t, ey, ".", ms=2); axs[1].set_title("y-coordinate error (UAV-corners, cf. Fig. 3e)")
    for ax in axs:
        ax.set_xlabel("time (s)"); ax.set_ylabel("error (m)"); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(a.out, "fig3_uav_corners_xy_error.png"), dpi=120); plt.close(fig)

    # ---------------- Fig. 5: single corner ----------------
    ex5 = col(rows, "ex", subset="UAV-single-corner")
    ey5 = col(rows, "ey", subset="UAV-single-corner")
    e5 = col(rows, "exy", subset="UAV-single-corner")
    q5 = np.percentile(ex5, [25, 75]); q5y = np.percentile(ey5, [25, 75])
    print(f"[analysis] UAV-single-corner (paper Fig. 5): x-error IQR=[{q5[0]:+.2f},{q5[1]:+.2f}] y-error IQR=[{q5y[0]:+.2f},{q5y[1]:+.2f}] "
          f"median XY={np.median(e5):.2f} max XY={e5.max():.2f} p95={np.percentile(e5, 95):.2f} m")
    checks.append(("Fig5 single corner: unstable (max XY error > 2 m) while median stays < 1 m",
                   e5.max() > 2.0 and np.median(e5) < 1.0, f"median={np.median(e5):.2f} m, max={e5.max():.2f} m"))
    t5 = col(rows, "t", subset="UAV-single-corner")
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.5))
    axs[0].plot(t5, ex5, ".", ms=2); axs[0].set_title("x error, single-corner anchors (cf. Fig. 5a)")
    axs[1].plot(t5, ey5, ".", ms=2); axs[1].set_title("y error, single-corner anchors (cf. Fig. 5b)")
    for ax in axs:
        ax.set_xlabel("time (s)"); ax.set_ylabel("error (m)"); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(a.out, "fig5_single_corner_error.png"), dpi=120); plt.close(fig)

    # ---------------- Fig. 8: center vs corners ----------------
    mc = summary["GS-center-4tags"]["exy"]["median"]
    mk = stats(col(corners, "exy"))["median"]
    print(f"[analysis] median XY error: room-center {mc:.3f} m vs room-corners {mk:.3f} m (ratio {mc/mk:.2f}; paper: 'accuracy ... doubles')")
    checks.append(("Fig8 center anchors: error larger than corners (paper: roughly x2)", mc > mk, f"ratio={mc/mk:.2f}"))

    # inside vs outside hull for the center subset (Sec. III-C motivation)
    si, so = summary["GS-center-4tags"]["exy_inside"], summary["GS-center-4tags"]["exy_outside"]
    checks.append(("Center: error outside the anchors' convex hull > inside", so["median"] > si["median"],
                   f"inside {si['median']:.2f} m vs outside {so['median']:.2f} m"))

    # per subset bar plot
    fig, ax = plt.subplots(figsize=(8, 3.8))
    labels = [l for _, l, _ in SUBSETS]
    data = [col(rows, "exy", subset=l) for l in labels]
    ax.boxplot(data, labels=labels, showfliers=False)
    ax.set_ylabel("XY error (m)"); ax.set_title("XY error per subset (in flight, no outliers drawn)")
    plt.setp(ax.get_xticklabels(), rotation=15, fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(a.out, "subset_boxplot.png"), dpi=120); plt.close(fig)

    print("\n[analysis] paper claims vs. this re-analysis")
    n_ok = 0
    for name, ok, val in checks:
        n_ok += bool(ok)
        print(f"  [{'MATCH ' if ok else 'DIFFERS'}] {name}: {val}")
    print(f"  {n_ok}/{len(checks)} qualitative claims reproduced")

    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump(dict(per_bag=meta, per_subset=summary,
                       claims=[dict(claim=c, match=bool(o), value=v) for c, o, v in checks]), f, indent=1)
    with open(os.path.join(a.out, "samples.csv"), "w") as f:
        keys = list(rows[0].keys())
        f.write(",".join(keys) + "\n")
        for r in rows:
            f.write(",".join(str(r[k]) for k in keys) + "\n")
    ok = len(rows) > 1000 and all(summary[l]["exy"]["n"] > 0 for l in labels)
    print(f"\n[analysis] {len(rows)} aligned in-flight samples from {len(meta)} bag/tag streams; outputs in {a.out}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
