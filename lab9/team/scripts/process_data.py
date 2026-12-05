#!/usr/bin/env python3
"""Reprocess the raw results of Lab 9 into the tables behind every data figure.

Input : results/d1/spy_pattern.txt, results/d6/{kimera,orbslam}/*.txt, results/d6/data.tum,
        results/d7/ldso*.txt
Output: results/d1/answers.json, results/d6/metrics.json, results/d7/metrics.json
        results/processed/errors_<alignment>_<system>.csv   one row per matched pose
        results/processed/data_audit.csv                    pose counts and checks per file
Alignments: se3 (rotation + translation), sim3 (+ scale), origin (first pose only).
No pose is removed except those without a ground-truth stamp within 10 ms.
"""
import copy
import json
from pathlib import Path

import numpy as np
from evo.core import metrics, sync
from evo.tools import file_interface

LAB = Path(__file__).resolve().parents[1]
RES = LAB / "results"
OUT = RES / "processed"
MAX_DIFF = 0.01  # s

SYSTEMS = {  # key: (display name, trajectory file)
    "kimera": ("Kimera-VIO", RES / "d6" / "kimera" / "kimera.txt"),
    "orbslam": ("ORB-SLAM3", RES / "d6" / "orbslam" / "orb_slam3.txt"),
    "ldso": ("LDSO", RES / "d7" / "ldso.txt"),
    "ldso_noloop": ("LDSO (no loop closure)", RES / "d7" / "ldso_noloop.txt"),
}


def read(path):
    return file_interface.read_tum_trajectory_file(str(path))


def stats(ref, est, relation=metrics.PoseRelation.translation_part):
    ape = metrics.APE(relation)
    ape.process_data((ref, est))
    return ape


# --------------------------------------------------------------------------- D1
def load_spy():
    names = [f"x{i}" for i in range(1, 9)] + [f"l{i}" for i in range(1, 13)]
    idx = {n: i for i, n in enumerate(names)}
    A = np.eye(len(names), dtype=bool)
    for line in (RES / "d1" / "spy_pattern.txt").read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        a, rest = line.split(":")
        for b in rest.split():
            A[idx[a], idx[b]] = A[idx[b], idx[a]] = True
    return names, A


def marginalize(names, A, drop):
    """Symbolic Schur complement: neighbours of the eliminated set become a clique
    (per connected component of the eliminated variables)."""
    A = A.copy()
    for d in drop:  # eliminate one at a time (exact for symbolic fill-in)
        i = names.index(d)
        nb = np.flatnonzero(A[i])
        A[np.ix_(nb, nb)] = True
        keep = [k for k in range(len(names)) if k != i]
        A = A[np.ix_(keep, keep)]
        names = [names[k] for k in keep]
    return names, A


def d1():
    names, A = load_spy()
    nofill = []
    for v in names:  # D1.8: which single eliminations create no fill-in
        n2, A2 = marginalize(names, A, [v])
        ref = A[np.ix_([names.index(k) for k in n2], [names.index(k) for k in n2])]
        if (A2 == ref).all():
            nofill.append(v)
    counts = {nm: int(A[i, 8:].sum()) for i, nm in enumerate(names[:8])}
    out = {"poses": 8, "landmarks": 12, "landmarks_per_pose": counts,
           "observers_of_l2": [names[i] for i in np.flatnonzero(A[names.index("l2"), :8])],
           "no_fill_in_variables": nofill}
    (RES / "d1" / "answers.json").write_text(json.dumps(out, indent=2))
    print("D1:", out)


# --------------------------------------------------------------------------- trajectories
def audit(gt):
    rows = ["file,poses,matched_to_ground_truth,unmatched,non_finite_rows,"
            "non_increasing_stamps"]
    for path in [RES / "d6" / "data.tum"] + [p for _, p in SYSTEMS.values()]:
        tr = read(path)
        _, e = sync.associate_trajectories(gt, tr, max_diff=MAX_DIFF)
        bad = int((~np.isfinite(tr.positions_xyz).all(axis=1)).sum())
        back = int((np.diff(tr.timestamps) <= 0).sum())
        rows.append(f"{path.relative_to(LAB)},{tr.num_poses},{e.num_poses},"
                    f"{tr.num_poses - e.num_poses},{bad},{back}")
    (OUT / "data_audit.csv").write_text("\n".join(rows) + "\n")
    print("\n".join(rows))


def aligned(gt, path, how):
    """Return (matched ground truth, aligned estimate, rotation, translation, scale)."""
    ref, e = sync.associate_trajectories(gt, read(path), max_diff=MAX_DIFF)
    e = copy.deepcopy(e)
    if how == "origin":
        e.align_origin(ref)
        return ref, e, None, None, 1.0
    r, t, s = e.align(ref, correct_scale=how == "sim3")
    return ref, e, r, t, s


def errors_table(gt, key, how):
    ref, e, *_ = aligned(gt, SYSTEMS[key][1], how)
    d = e.positions_xyz - ref.positions_xyz
    err = np.linalg.norm(d, axis=1)
    # distance flown, measured along the full-rate ground truth (not the sparse matches)
    travelled = np.concatenate(([0], np.cumsum(np.linalg.norm(
        np.diff(gt.positions_xyz, axis=0), axis=1))))
    dist = np.interp(ref.timestamps, gt.timestamps, travelled)
    tab = np.column_stack([ref.timestamps - gt.timestamps[0], dist, e.positions_xyz, d, err])
    np.savetxt(OUT / f"errors_{how}_{key}.csv", tab, delimiter=",", fmt="%.6f", comments="",
               header="t_s,distance_m,x_m,y_m,z_m,err_x_m,err_y_m,err_z_m,err_m")


def d6(gt):
    res = {"gt": {"poses": gt.num_poses, "length_m": float(gt.path_length),
                  "t0": float(gt.timestamps[0]), "t1": float(gt.timestamps[-1])}}
    for key in ("kimera", "orbslam"):
        name, path = SYSTEMS[key]
        tr = read(path)
        p = tr.positions_xyz
        ref, e_se3, r, t, _ = aligned(gt, path, "se3")
        ape = stats(ref, e_se3)
        _, e_sim, _, _, scale = aligned(gt, path, "sim3")
        rot = stats(ref, e_se3, metrics.PoseRelation.rotation_angle_deg)
        # odometric drift: align only the first matched pose (evo --align_origin)
        _, e_o, *_ = aligned(gt, path, "origin")
        dev = np.linalg.norm(e_o.positions_xyz - ref.positions_xyz, axis=1)
        yaw = float(np.degrees(np.arctan2(r[1, 0], r[0, 0])))
        tilt = float(np.degrees(np.arccos(np.clip(r[2, 2], -1, 1))))
        res[name] = {
            "poses": tr.num_poses, "t0": float(tr.timestamps[0]),
            "t1": float(tr.timestamps[-1]), "length_m": float(tr.path_length),
            "start_xyz": p[0].tolist(), "end_xyz": p[-1].tolist(),
            "matched_poses": e_se3.num_poses,
            "ate_se3": {k: float(v) for k, v in ape.get_all_statistics().items()},
            "rot_err_deg_se3": {k: float(v) for k, v in rot.get_all_statistics().items()},
            "ate_sim3_rmse": float(stats(ref, e_sim).get_statistic(
                metrics.StatisticsType.rmse)),
            "sim3_scale": float(scale),
            "align_R": r.tolist(), "align_t": t.tolist(),
            "align_yaw_deg": yaw, "align_tilt_deg": tilt,
            "end_error_origin_align_m": float(dev[-1]),
            "max_error_origin_align_m": float(dev.max()),
            "ref_length_m": float(ref.path_length),
        }
        for how in ("se3", "origin"):
            errors_table(gt, key, how)
    (RES / "d6" / "metrics.json").write_text(json.dumps(res, indent=2))


def d7(gt):
    res = {}
    for key, (name, path) in SYSTEMS.items():
        tr = read(path)
        ref, e_se3, *_ = aligned(gt, path, "se3")
        _, e, _, _, s = aligned(gt, path, "sim3")
        res[name] = {"poses": tr.num_poses, "matched_poses": e.num_poses,
                     "t0": float(tr.timestamps[0]), "t1": float(tr.timestamps[-1]),
                     "raw_length": float(tr.path_length), "sim3_scale": float(s),
                     "ate_sim3": {k: float(v) for k, v in
                                  stats(ref, e).get_all_statistics().items()},
                     "ate_se3_rmse": float(stats(ref, e_se3).get_statistic(
                         metrics.StatisticsType.rmse))}
        errors_table(gt, key, "sim3")
    (RES / "d7" / "metrics.json").write_text(json.dumps(res, indent=2))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    d1()
    gt = read(RES / "d6" / "data.tum")
    audit(gt)
    d6(gt)
    d7(gt)


if __name__ == "__main__":
    main()
