#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Compare estimated frame poses (patched dump: "frameID r00 r01 r02 t0 r10 ... t2", Sim3
camToWorld) with the synthetic ground truth (TUM-like "i tx ty tz qx qy qz qw").

Prints translational RMSE (cm) and rotational RMSE (deg) with both trajectories anchored at
their first frame (metric scale comes from the GT depth initialisation), plus the translational
RMSE after a Sim(3) Umeyama fit of the positions.
Usage: eval_traj.py est.txt gt.txt [label]
"""
from __future__ import print_function, division
import sys
import numpy as np


def quat2rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def umeyama(src, dst, with_scale):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    s0, d0 = src - mu_s, dst - mu_d
    C = d0.T.dot(s0) / len(src)
    U, D, Vt = np.linalg.svd(C)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U.dot(S).dot(Vt)
    if with_scale:
        var = (s0 ** 2).sum() / len(src)
        c = np.trace(np.diag(D).dot(S)) / var
    else:
        c = 1.0
    t = mu_d - c * R.dot(mu_s)
    return c, R, t


def rot_angle_deg(R):
    return np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2.0, -1, 1)))


def main():
    est_f, gt_f = sys.argv[1], sys.argv[2]
    label = sys.argv[3] if len(sys.argv) > 3 else est_f
    gt = np.loadtxt(gt_f, ndmin=2)
    gtd = dict((int(r[0]), r[1:]) for r in gt)
    est = {}
    for line in open(est_f):
        v = line.split()
        if len(v) != 13:
            continue
        M = np.array([float(x) for x in v[1:]]).reshape(3, 4)
        sR = M[:, :3]
        s = abs(np.linalg.det(sR)) ** (1.0 / 3.0)
        est[int(v[0])] = (sR / s, M[:, 3])
    ids = sorted(i for i in est if i in gtd)
    if len(ids) < 3:
        print('[eval] %s: only %d matched poses' % (label, len(ids)))
        print('[eval] SUMMARY %s frames=%d trans_rmse_cm=nan rot_rmse_deg=nan' % (label, len(ids)))
        return
    P_e = np.array([est[i][1] for i in ids])
    P_g = np.array([gtd[i][:3] for i in ids])
    R_e = [est[i][0] for i in ids]
    R_g = [quat2rot(gtd[i][3:]) for i in ids]
    # (1) anchored: both trajectories expressed relative to their first matched frame
    #     (frame 0 is the identity in the estimate and the GT world frame); no fitting.
    R0e, t0e = R_e[0], P_e[0]
    R0g, t0g = R_g[0], P_g[0]
    te, re = [], []
    for k in range(len(ids)):
        Re_k = R0e.T.dot(R_e[k]); pe_k = R0e.T.dot(P_e[k] - t0e)
        Rg_k = R0g.T.dot(R_g[k]); pg_k = R0g.T.dot(P_g[k] - t0g)
        te.append(np.linalg.norm(pe_k - pg_k))
        re.append(rot_angle_deg(Rg_k.T.dot(Re_k)))
    te, re = np.array(te), np.array(re)
    t_rmse = np.sqrt((te ** 2).mean()) * 100
    r_rmse = np.sqrt((re ** 2).mean())
    print('[eval] %s anchored at frame %d: frames=%d trans RMSE=%.2f cm (max %.2f) rot RMSE=%.3f deg (max %.3f)'
          % (label, ids[0], len(ids), t_rmse, te.max() * 100, r_rmse, re.max()))
    # (2) Sim(3) Umeyama on positions only (translation error after best similarity fit)
    c, R, t = umeyama(P_e, P_g, True)
    Pa = c * P_e.dot(R.T) + t
    ts = np.linalg.norm(Pa - P_g, axis=1)
    s_rmse = np.sqrt((ts ** 2).mean()) * 100
    print('[eval] %s sim3-aligned positions: trans RMSE=%.2f cm scale=%.3f' % (label, s_rmse, c))
    path_len = np.linalg.norm(np.diff(P_g, axis=0), axis=1).sum()
    print('[eval] %s GT path length over matched frames = %.1f cm' % (label, path_len * 100))
    print('[eval] SUMMARY %s frames=%d trans_rmse_cm=%.2f rot_rmse_deg=%.3f sim3_trans_rmse_cm=%.2f'
          % (label, len(ids), t_rmse, r_rmse, s_rmse))


if __name__ == '__main__':
    main()
