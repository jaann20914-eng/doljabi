"""Training table from the labeled stances: one row per done move A->B.

Inputs: Google Sheet '전체' (status done) + out/<video_id>.npz from label_pose.py.
Coordinates: origin = COM of stance A, unit = this video's arm length in px, image axes (x right, y down).
A and B share A's frame, so B - A is the movement.

moves.npz
  row_id (N,)                 sheet row_id
  A, B (N,25,3)               joints x, y, RTMW score: COCO 17, feet (lbigtoe lsmalltoe lheel rbigtoe rsmalltoe rheel),
                              lhand rhand (mean of RTMW hand points; wrist if the hand scores < 0.3)
  com_b (N,2)                 COM of B (COM of A is the origin)
  click_a, click_b (N,4,2)    clicked limb points lh rh lf rf, NaN where blank
  end_a, end_b (N,4,2)        limb ends: click if present, else pose (hand centre / big toe)
  ct_a, ct_b (N,4) int8       contact 0 hold, 1 wall, 2 air, 3 unknown
  moved (N,4) bool            lh rh lf rf
  arm_px (N,), split (N,)     split = train / val / test by video (video = person = problem)
  com_a_px (N,2)              COM of A in pixels, to map points between rows of the same video (px = xy * arm_px + com_a_px)
  ok (N,) bool                pose found at A and B, contacts known, pose limb ends within 0.5 arm of the clicks
moves.csv: one line per row with ids, split and the quality numbers behind ok.

Usage (server, ~/label_pose): ../pose_cmp/venv/bin/python build_table.py
"""
import csv, hashlib, pathlib, numpy as np
from label_pose import sheet_rows, parse_pts

END = [23, 24, 17, 20]                      # lhand rhand lbigtoe rbigtoe = lh rh lf rf. Hand centre is 0.06 arm from
                                            # the clicks (median), the wrist 0.15; big toe 0.09, ankle 0.24 (11/06, 14 videos)
CT = {"H": 0, "W": 1, "A": 2}
# 2D segmental COM, Dempster/Winter: (proximal, distal, COM fraction from proximal, mass fraction)
SEG = [((5, 6), (11, 12), 0.5, 0.497), ((3, 4), (3, 4), 0.0, 0.081),
       ((5,), (7,), 0.436, 0.028), ((6,), (8,), 0.436, 0.028), ((7,), (9,), 0.682, 0.022), ((8,), (10,), 0.682, 0.022),
       ((11,), (13,), 0.433, 0.100), ((12,), (14,), 0.433, 0.100), ((13,), (15,), 0.606, 0.061), ((14,), (16,), 0.606, 0.061)]


def joints(k):
    """(133,3) RTMW -> (25,3): body 0-22 plus hand centres."""
    hand = [k[a:a + 21].mean(0) if k[a:a + 21, 2].mean() > 0.3 else k[w] for a, w in ((91, 9), (112, 10))]
    return np.r_[k[:23], hand]


def com(kp):
    mid = lambda ids: kp[list(ids), :2].mean(0)
    return sum(m * (mid(p) + f * (mid(d) - mid(p))) for p, d, f, m in SEG)


def arm_len(kps):
    """90th percentile of shoulder-elbow-wrist length over every scene and side of one video (px)."""
    L = [np.linalg.norm(k[s, :2] - k[e, :2]) + np.linalg.norm(k[e, :2] - k[w, :2])
         for k in kps if k[:, 2].any() for s, e, w in ((5, 7, 9), (6, 8, 10)) if min(k[s, 2], k[e, 2], k[w, 2]) > 0.3]
    return float(np.percentile(L, 90)) if L else np.nan


def split(v):
    h = int(hashlib.md5(v.encode()).hexdigest(), 16) % 100
    return "train" if h < 70 else "val" if h < 85 else "test"


def main():
    rows = sheet_rows()
    poses, out, meta = {}, {k: [] for k in "row_id A B com_b click_a click_b end_a end_b ct_a ct_b moved arm_px com_a_px split ok".split()}, []
    for v in sorted({r["video_id"] for r in rows}):
        p = pathlib.Path("out") / f"{v}.npz"
        if p.exists():
            d = np.load(p); poses[v] = (dict(zip(d["frame"].tolist(), d["kp"])), arm_len(d["kp"]), d["hw"])
    for r in rows:
        v = r["video_id"]
        if v not in poses:
            continue
        kp, arm, (H, W) = poses[v]
        fa, fb = int(float(r["from_frame"])), int(float(r["to_frame"]))
        ka, kb = kp.get(fa, np.zeros((133, 3))), kp.get(fb, np.zeros((133, 3)))
        found = bool(ka[:, 2].any() and kb[:, 2].any())
        c0 = com(ka) if found else np.zeros(2)
        norm = lambda xy: (xy - c0) / arm
        ja, jb = joints(ka), joints(kb)
        A = np.c_[norm(ja[:, :2]), ja[:, 2]]; B = np.c_[norm(jb[:, :2]), jb[:, 2]]
        ca, cb = norm(parse_pts(r["a_pt"]) * [W, H]), norm(parse_pts(r["b_pt"]) * [W, H])
        ea, eb = np.where(np.isnan(ca), A[END, :2], ca), np.where(np.isnan(cb), B[END, :2], cb)
        err = np.r_[np.linalg.norm(ca - A[END, :2], axis=1), np.linalg.norm(cb - B[END, :2], axis=1)]
        err_max = float(np.nanmax(err)) if found and not np.isnan(err).all() else np.nan
        cta = [CT.get(c, 3) for c in (r["a_ct"] + "????")[:4]]; ctb = [CT.get(c, 3) for c in (r["b_ct"] + "????")[:4]]
        ok = found and r["ct_ok"] == "TRUE" and err_max < 0.5
        for k, x in zip(out, [r["row_id"], A, B, norm(com(kb)) if found else np.zeros(2), ca, cb, ea, eb, cta, ctb,
                              [r[l] == "TRUE" for l in ("lh", "rh", "lf", "rf")], arm, c0, split(v), ok]):
            out[k].append(x)
        meta.append(dict(row_id=r["row_id"], video_id=v, attempt_id=r["attempt_id"], move_type=r["move_type"],
                         from_frame=fa, to_frame=fb, a_ct=r["a_ct"], b_ct=r["b_ct"], split=split(v), found=found,
                         arm_px=round(arm, 1), click_err_max=round(err_max, 3), ok=ok))
    np.savez_compressed("moves.npz", **{k: np.array(x, np.int8 if k.startswith("ct") else None) for k, x in out.items()})
    with open("moves.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(meta[0])); w.writeheader(); w.writerows(meta)
    ok = np.array(out["ok"]); sp = np.array(out["split"])
    print("rows", len(ok), "ok", int(ok.sum()), "videos", len(poses), {s: int((ok & (sp == s)).sum()) for s in ("train", "val", "test")})
    e = np.array([m["click_err_max"] for m in meta], float)
    print("click_err_max (arm units) p50/p90/p99:", np.round(np.nanpercentile(e, [50, 90, 99]), 3), "found", sum(m["found"] for m in meta))


if __name__ == "__main__":
    main()
