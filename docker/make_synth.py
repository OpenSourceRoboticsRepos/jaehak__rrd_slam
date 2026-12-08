#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Synthetic Radial-RS sequence generator for the RRD-SLAM replication.

The paper's POV-Ray sequences are not public, so this script ray-traces a textured
box room with a FOV (fisheye) camera model and a rolling shutter: every image row
r of frame i is rendered from the camera pose at time t = (i + r/H) / hz
(readout time = frame time, i.e. the RRD-SLAM default _readoutTime).

Outputs (in OUT dir):
  images_rs/NNNNNN.png      Radial-RS images (rolling shutter + radial distortion)
  images_gs/NNNNNN.png      Radial-GS images (same distortion, whole frame at row-0 time)
  calib_fov.cfg             LSD-SLAM FOV calibration ("fx fy cx cy omega" normalised)
  depth_rs_dist.txt list    GT z-depth of frame 0 on the distorted grid (RRD/RSD init)
  depth_undist.txt list     GT z-depth of frame 0 on the undistorted output grid (LSD-SLAM init)
  gt_row0.txt, gt_mid.txt   GT camera-to-world poses per frame (TUM format: i tx ty tz qx qy qz qw)
                            at the time of row 0 and of the middle row
Works with python2 (Ubuntu 14.04) and python3, numpy + cv2.
"""
from __future__ import print_function, division
import os
import sys
import numpy as np
import cv2

W, H = 320, 240
FX, FY = 200.0, 200.0
OMEGA = 1.0                      # FOV-model distortion parameter (strong fisheye)
HZ = 30.0
SS = 2                           # supersampling per axis
# Output (undistorted) camera written explicitly in the calibration file
OFX, OFY = 200.0, 200.0         # keeps the whole output view inside the distorted input
ROOM_MIN = np.array([-2.5, -1.5, -1.5])
ROOM_MAX = np.array([2.5, 1.5, 3.5])

cx_in = 0.5 * W - 0.5
cy_in = 0.5 * H - 0.5
ocx = 0.5 * W - 0.5
ocy = 0.5 * H - 0.5


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def roty(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def rotx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def pose(t):
    """Camera-to-world pose at time t (s). Small looped trajectory (period 1 s = 30 frames)."""
    w = 2 * np.pi
    p = np.array([0.35 * np.sin(w * t),
                  0.12 * np.sin(2 * w * t),
                  0.25 * (1 - np.cos(w * t))])
    R = roty(0.30 * np.sin(w * t)).dot(rotx(0.10 * np.sin(2 * w * t))).dot(rotz(0.05 * np.sin(w * t)))
    return R, p


# ---------------------------------------------------------------- texture
class ValueNoise(object):
    def __init__(self, seed, cells):
        self.rng = np.random.RandomState(seed)
        self.layers = []
        for cell, wgt in cells:
            n = int(np.ceil(6.0 / cell)) + 3
            self.layers.append((cell, wgt, self.rng.rand(n, n)))

    def __call__(self, u, v):
        out = np.zeros_like(u)
        for cell, wgt, grid in self.layers:
            x = (u + 3.0) / cell
            y = (v + 3.0) / cell
            x0 = np.floor(x).astype(int)
            y0 = np.floor(y).astype(int)
            fx = x - x0
            fy = y - y0
            fx = fx * fx * (3 - 2 * fx)
            fy = fy * fy * (3 - 2 * fy)
            n = grid.shape[0] - 1
            x0 = np.clip(x0, 0, n - 1)
            y0 = np.clip(y0, 0, n - 1)
            a = grid[y0, x0]
            b = grid[y0, x0 + 1]
            c = grid[y0 + 1, x0]
            d = grid[y0 + 1, x0 + 1]
            out += wgt * ((a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy)
        return out


TEX = [ValueNoise(10 + k, [(0.08, 0.30), (0.2, 0.40), (0.6, 0.30)]) for k in range(6)]


def trace(origin, dirs):
    """origin (3,), dirs (N,3) world frame -> intensity (N,), distance t (N,)."""
    with np.errstate(divide='ignore', invalid='ignore'):
        tmax = np.where(dirs > 0, (ROOM_MAX - origin) / dirs, (ROOM_MIN - origin) / dirs)
    tmax[~np.isfinite(tmax)] = np.inf
    axis = np.argmin(tmax, axis=1)
    t = tmax[np.arange(len(dirs)), axis]
    P = origin + dirs * t[:, None]
    val = np.zeros(len(dirs))
    for ax in range(3):
        for side in range(2):
            m = (axis == ax) & ((dirs[:, ax] > 0) == (side == 1))
            if not np.any(m):
                continue
            others = [k for k in range(3) if k != ax]
            val[m] = TEX[2 * ax + side](P[m, others[0]], P[m, others[1]])
    return val, t


def undistort_norm(xd, yd):
    """Distorted pixel -> undistorted normalised coords (FOV model, as UndistorterPTAM)."""
    xp = (xd - cx_in) / FX
    yp = (yd - cy_in) / FY
    rp = np.sqrt(xp * xp + yp * yp)
    with np.errstate(divide='ignore', invalid='ignore'):
        fac = np.where(rp == 0, 1.0, np.tan(rp * OMEGA) / (2 * np.tan(OMEGA / 2)) / rp)
    return fac * xp, fac * yp


def distort_px(xn, yn):
    """Undistorted normalised -> distorted pixel (inverse FOV model)."""
    ru = np.sqrt(xn * xn + yn * yn)
    with np.errstate(divide='ignore', invalid='ignore'):
        fac = np.where(ru == 0, 1.0, np.arctan(ru * 2 * np.tan(OMEGA / 2)) / (OMEGA * ru))
    return FX * fac * xn + cx_in, FY * fac * yn + cy_in


def render(frame, rolling):
    img = np.zeros((H, W))
    zdep = np.zeros((H, W))
    offs = (np.arange(SS) + 0.5) / SS - 0.5
    xs = np.arange(W)
    for r in range(H):
        t = (frame + (r / float(H) if rolling else 0.0)) / HZ
        R, p = pose(t)
        acc = np.zeros(W)
        for oy in offs:
            for ox in offs:
                xn, yn = undistort_norm(xs + ox, r + oy)
                d = np.column_stack([xn, yn * np.ones_like(xn), np.ones_like(xn)])
                dw = d.dot(R.T)
                val, tt = trace(p, dw)
                acc += val
                if ox == offs[0] and oy == offs[0]:
                    pass
        img[r] = acc / (SS * SS)
        # GT z-depth at pixel centre (camera z == ray parameter since d_z = 1)
        xn, yn = undistort_norm(xs.astype(float), float(r))
        d = np.column_stack([xn, yn * np.ones_like(xn), np.ones_like(xn)])
        _, tt = trace(p, d.dot(R.T))
        zdep[r] = tt
    img = np.clip(30 + 200 * (img - 0.2) / 0.6, 0, 255).astype(np.uint8)
    return img, zdep


def rot2quat(R):
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        return np.array([(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s])
    i = np.argmax(np.diag(R))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = np.zeros(4)
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return q


def main():
    out = sys.argv[1]
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 12
    for d in ('images_rs', 'images_gs', 'depth'):
        if not os.path.isdir(os.path.join(out, d)):
            os.makedirs(os.path.join(out, d))
    with open(os.path.join(out, 'calib_fov.cfg'), 'w') as f:
        f.write('%f %f %f %f %f\n' % (FX / W, FY / H, 0.5, 0.5, OMEGA))
        f.write('%d %d\n' % (W, H))
        f.write('%f %f %f %f 0\n' % (OFX / W, OFY / H, 0.5, 0.5))
        f.write('%d %d\n' % (W, H))
    gts = {'row0': [], 'mid': []}
    for i in range(n):
        img, z = render(i, True)
        cv2.imwrite(os.path.join(out, 'images_rs', '%06d.png' % i), img)
        imgg, zg = render(i, False)
        cv2.imwrite(os.path.join(out, 'images_gs', '%06d.png' % i), imgg)
        if i == 0:
            np.savetxt(os.path.join(out, 'depth', 'rs_dist_000000.txt'), z, fmt='%.5f')
            np.savetxt(os.path.join(out, 'depth', 'gs_dist_000000.txt'), zg, fmt='%.5f')
            # undistorted output grid: distort each output pixel and sample depth
            uu, vv = np.meshgrid(np.arange(W, dtype=float), np.arange(H, dtype=float))
            xd, yd = distort_px((uu - ocx) / OFX, (vv - ocy) / OFY)
            for name, zz in (('rs_undist', z), ('gs_undist', zg)):
                zu = cv2.remap(zz.astype(np.float32), xd.astype(np.float32), yd.astype(np.float32),
                               cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
                np.savetxt(os.path.join(out, 'depth', name + '_000000.txt'), zu, fmt='%.5f')
        for key, frac in (('row0', 0.0), ('mid', 0.5)):
            R, p = pose((i + frac) / HZ)
            q = rot2quat(R)
            gts[key].append([i] + list(p) + list(q))
        print('frame %d rendered' % i)
        sys.stdout.flush()
    for key in gts:
        np.savetxt(os.path.join(out, 'gt_%s.txt' % key), np.array(gts[key]), fmt='%.8f')
    for name in ('rs_dist', 'gs_dist', 'rs_undist', 'gs_undist'):
        with open(os.path.join(out, 'depth_%s.list' % name), 'w') as f:
            f.write(os.path.join(out, 'depth', name + '_000000.txt') + '\n')
    for name in ('rs', 'gs'):
        with open(os.path.join(out, 'images_%s.list' % name), 'w') as f:
            for i in range(n):
                f.write(os.path.join(out, 'images_' + name, '%06d.png' % i) + '\n')


if __name__ == '__main__':
    main()
