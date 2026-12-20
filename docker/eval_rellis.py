#!/usr/bin/env python3
"""Evaluate TRAVEL ground segmentation (TGS) + object clustering (AOS) on
labelled LiDAR scans in SemanticKITTI layout (here: RELLIS-3D Ouster OS1-64).

For every <seq>/velodyne/<frame>.bin with a matching <seq>/labels/<frame>.label
under the data root, the scan is segmented with ``travel_seg`` and compared
with the ground-truth labels:

  * ground truth "ground" = RELLIS-3D classes dirt, grass, water, asphalt,
    concrete, puddle, mud (ids 1, 3, 6, 10, 23, 31, 33); void (0) is ignored;
  * only points with min_range <= r <= max_range are scored (TRAVEL ignores
    the rest), and (0, 0, 0) "no return" points are dropped before segmenting;
  * precision, recall, F1 and accuracy per scan, then mean / stdev over scans
    (the statistics reported in Table III of the paper);
  * a single-plane RANSAC baseline is scored the same way for reference;
  * a supplementary line repeats the TRAVEL scores with "bush" (id 19, low
    vegetation) left out of scoring; it is not part of the pass criterion.

Ground parameters are the repository's KITTI defaults (GroundSegConfig()).
AOS uses the sensor geometry of the Ouster OS1-64 (64 x 2048, +-16.6 deg),
which describes the sensor and is not tuned.

Writes per-scan results to $OUT_DIR/per_scan.csv (a temporary directory if
OUT_DIR is unset) and prints "[demo] RESULT: PASS|FAIL" against the
criterion given by --min-precision / --min-recall (percent, mean over scans).
"""

import argparse
import csv
import glob
import os
import sys
import tempfile
import time

import numpy as np
import travel_seg as ts

GROUND_IDS = np.array([1, 3, 6, 10, 23, 31, 33], dtype=np.uint32)
VOID_ID = 0
BUSH_ID = 19  # low vegetation: ambiguous ground/non-ground, reported separately


def scores(pred, gt):
    tp = int(np.sum(pred & gt))
    fp = int(np.sum(pred & ~gt))
    fn = int(np.sum(~pred & gt))
    tn = int(np.sum(~pred & ~gt))
    p = 100.0 * tp / (tp + fp) if tp + fp else 0.0
    r = 100.0 * tp / (tp + fn) if tp + fn else 0.0
    f1 = 2 * p * r / (p + r) if p + r else 0.0
    acc = 100.0 * (tp + tn) / max(tp + fp + fn + tn, 1)
    return p, r, f1, acc


def ransac_ground(xyz, rng, iters=100, thr=0.2):
    """Single-plane RANSAC baseline (as in the paper's RANSAC row)."""
    best = None
    best_n = -1
    n = len(xyz)
    for _ in range(iters):
        a, b, c = xyz[rng.choice(n, 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-6 or abs(normal[2]) / norm < 0.8:
            continue
        normal /= norm
        inl = np.abs((xyz - a) @ normal) < thr
        cnt = int(inl.sum())
        if cnt > best_n:
            best_n, best = cnt, inl
    return best if best is not None else np.zeros(n, dtype=bool)


def main():
    ap = argparse.ArgumentParser(description="TRAVEL evaluation on labelled scans")
    ap.add_argument("data_root")
    ap.add_argument("--max-scans", type=int, default=0, help="0 = all")
    ap.add_argument("--min-precision", type=float, default=80.0)
    ap.add_argument("--min-recall", type=float, default=80.0)
    args = ap.parse_args()

    out_dir = os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="travel_eval_")
    os.makedirs(out_dir, exist_ok=True)

    scans = []
    for vpath in sorted(glob.glob(os.path.join(args.data_root, "**", "velodyne", "*.bin"), recursive=True)):
        lpath = os.path.join(os.path.dirname(os.path.dirname(vpath)), "labels",
                             os.path.basename(vpath)[:-4] + ".label")
        if os.path.exists(lpath):
            scans.append((vpath, lpath))
    if args.max_scans:
        scans = scans[: args.max_scans]
    if not scans:
        print(f"[demo] no labelled scans found under {args.data_root}")
        print("[demo] RESULT: FAIL")
        return 1

    gcfg = ts.GroundSegConfig()
    ocfg = ts.ObjectClusterConfig(vert_scan=64, horz_scan=2048,
                                  min_vert_angle=-16.6, max_vert_angle=16.6, seed=42)
    tgs = ts.TravelGroundSeg(gcfg)
    aos = ts.ObjectCluster(ocfg)
    rng = np.random.default_rng(0)

    rows = []
    failures = 0
    for vpath, lpath in scans:
        pts = np.fromfile(vpath, dtype=np.float32).reshape(-1, 4)
        lab = np.fromfile(lpath, dtype=np.uint32) & 0xFFFF
        if len(lab) != len(pts):
            print(f"[demo] size mismatch {vpath}: {len(pts)} pts vs {len(lab)} labels")
            failures += 1
            continue
        rng_xyz = np.linalg.norm(pts[:, :3], axis=1)
        valid = rng_xyz > 1e-3
        pts, lab, rng_xyz = pts[valid], lab[valid], rng_xyz[valid]

        t0 = time.perf_counter()
        ground_mask, t_tgs = tgs.estimate_ground(pts)
        t1 = time.perf_counter()
        ng_idx = np.flatnonzero(~ground_mask)
        ids = aos.segment_objects(pts[ng_idx]) if ng_idx.size else np.zeros(0, np.int32)
        t2 = time.perf_counter()

        scored = (rng_xyz >= gcfg.min_range) & (rng_xyz <= gcfg.max_range) & (lab != VOID_ID)
        gt = np.isin(lab, GROUND_IDS)
        p, r, f1, acc = scores(ground_mask[scored], gt[scored])
        base = ransac_ground(pts[scored, :3], rng)
        bp, br, bf1, bacc = scores(base, gt[scored])
        nb = scored & (lab != BUSH_ID)
        xp, xr, xf1, _ = scores(ground_mask[nb], gt[nb])
        n_clusters = int(len(np.unique(ids[ids > 0])))
        seq = os.path.basename(os.path.dirname(os.path.dirname(vpath)))
        frame = os.path.basename(vpath)[:-4]
        rows.append(dict(seq=seq, frame=frame, points=len(pts), scored=int(scored.sum()),
                         gt_ground=int(gt[scored].sum()), pred_ground=int(ground_mask[scored].sum()),
                         P=p, R=r, F1=f1, Acc=acc, clusters=n_clusters,
                         tgs_ms=1000 * (t1 - t0), tgs_core_ms=1000 * t_tgs, aos_ms=1000 * (t2 - t1),
                         ransac_P=bp, ransac_R=br, ransac_F1=bf1, ransac_Acc=bacc,
                         nobush_P=xp, nobush_R=xr, nobush_F1=xf1))
        print(f"[scan] {seq}/{frame}: n={len(pts)} P={p:.1f} R={r:.1f} F1={f1:.1f} "
              f"clusters={n_clusters} TGS={1000 * (t1 - t0):.1f}ms AOS={1000 * (t2 - t1):.1f}ms", flush=True)

    csv_path = os.path.join(out_dir, "per_scan.csv")
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    def ms(key):
        v = np.array([row[key] for row in rows])
        return v.mean(), v.std()

    seqs = sorted({row["seq"] for row in rows})
    print(f"[demo] scans evaluated: {len(rows)} (failed to load: {failures}); sequences: {','.join(seqs)}")
    print("[demo]            P mean   R mean   F1 mean (std)   Acc mean (std)   time ms")
    p_m, _ = ms("P")
    r_m, _ = ms("R")
    f_m, f_s = ms("F1")
    a_m, a_s = ms("Acc")
    t_m, _ = ms("tgs_ms")
    o_m, _ = ms("aos_ms")
    print(f"[demo] TRAVEL    {p_m:6.1f}   {r_m:6.1f}   {f_m:5.1f} ({f_s:4.1f})    {a_m:5.1f} ({a_s:4.1f})     "
          f"TGS {t_m:.1f} + AOS {o_m:.1f}")
    bp_m, _ = ms("ransac_P")
    br_m, _ = ms("ransac_R")
    bf_m, bf_s = ms("ransac_F1")
    ba_m, ba_s = ms("ransac_Acc")
    print(f"[demo] RANSAC    {bp_m:6.1f}   {br_m:6.1f}   {bf_m:5.1f} ({bf_s:4.1f})    {ba_m:5.1f} ({ba_s:4.1f})")
    xp_m, _ = ms("nobush_P")
    xr_m, _ = ms("nobush_R")
    xf_m, xf_s = ms("nobush_F1")
    print(f"[demo] TRAVEL, bush not scored (supplementary): P {xp_m:.1f}  R {xr_m:.1f}  F1 {xf_m:.1f} ({xf_s:.1f})")
    c_m, _ = ms("clusters")
    print(f"[demo] AOS clusters per scan: mean {c_m:.1f}")
    print(f"[demo] per-scan results: {csv_path}")

    ok = failures == 0 and p_m >= args.min_precision and r_m >= args.min_recall
    print(f"[demo] criterion: mean P >= {args.min_precision} and mean R >= {args.min_recall}, all scans loaded")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'} (P {p_m:.1f}, R {r_m:.1f}, F1 {f_m:.1f}, {len(rows)} scans)")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
