#!/usr/bin/env python3
"""Persistent GPU PyTorch inference worker for Pillar-CenterPoint (spawned by lidar_perception_node).

Communicates over binary stdin/stdout pipes so ROS2 Jazzy (Python 3.14) can run real-time
CUDA PyTorch inference in the isolated `pytorch` conda environment with zero dependency conflicts.

Wire protocol:
  Request  (stdin):  uint32 N, followed by N * 4 float32 bytes [x, y, z, intensity] (z ground-leveled)
  Response (stdout): uint32 K, followed by K * 8 float32 bytes [cls_id, score, x, y, z, w, l, h]
"""

import argparse
import math
import struct
import sys
from typing import Dict, List, Tuple

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

PC_RANGE = (0.0, -20.0, 0.015, 40.0, 20.0, 1.0)
PILLAR_SIZE = (0.20, 0.20)
GRID_W = int(round((PC_RANGE[3] - PC_RANGE[0]) / PILLAR_SIZE[0]))  # 200
GRID_H = int(round((PC_RANGE[4] - PC_RANGE[1]) / PILLAR_SIZE[1]))  # 200
LOG_I_SCALE = math.log1p(255.0)


def normalize_intensity(raw_i: np.ndarray) -> np.ndarray:
    arr = np.clip(raw_i.astype(np.float32), 0.0, 255.0)
    if len(arr) > 0 and arr.max() <= 1.5:
        arr = arr * 255.0
    return np.log1p(arr) / LOG_I_SCALE


def voxelize_to_pillars(
    points: np.ndarray, max_pillars: int = 8000, max_pts_per_pillar: int = 32
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    xmin, ymin, zmin, xmax, ymax, zmax = PC_RANGE
    dx, dy = PILLAR_SIZE

    mask = (
        (points[:, 0] >= xmin) & (points[:, 0] < xmax)
        & (points[:, 1] >= ymin) & (points[:, 1] < ymax)
        & (points[:, 2] >= zmin) & (points[:, 2] < zmax)
    )
    pts = points[mask]
    if len(pts) == 0:
        return (
            np.zeros((1, max_pts_per_pillar, 10), dtype=np.float32),
            np.zeros((1, 2), dtype=np.int64),
            np.zeros((1,), dtype=np.int64),
        )

    gx = np.clip(np.floor((pts[:, 0] - xmin) / dx).astype(np.int64), 0, GRID_W - 1)
    gy = np.clip(np.floor((pts[:, 1] - ymin) / dy).astype(np.int64), 0, GRID_H - 1)
    keys = gy * GRID_W + gx

    order = np.argsort(keys, kind="mergesort")
    keys_s, pts_s, gx_s, gy_s = keys[order], pts[order], gx[order], gy[order]
    uniq_keys, first_idx, counts = np.unique(keys_s, return_index=True, return_counts=True)
    n_pillars = len(uniq_keys)

    if n_pillars > max_pillars:
        p_inv = np.repeat(np.arange(n_pillars), counts)
        max_z = np.full(n_pillars, -1e9, dtype=np.float32)
        np.maximum.at(max_z, p_inv, pts_s[:, 2])
        keep_p = np.argpartition(max_z, -max_pillars)[-max_pillars:]
        km = np.isin(p_inv, keep_p)
        keys_s, pts_s, gx_s, gy_s = keys_s[km], pts_s[km], gx_s[km], gy_s[km]
        uniq_keys, first_idx, counts = np.unique(keys_s, return_index=True, return_counts=True)
        n_pillars = len(uniq_keys)

    p_ids = np.repeat(np.arange(n_pillars, dtype=np.int64), counts)
    within_idx = np.arange(len(pts_s), dtype=np.int64) - np.repeat(first_idx, counts)
    valid = within_idx < max_pts_per_pillar
    p_v, w_v, pts_v = p_ids[valid], within_idx[valid], pts_s[valid]

    log_i = normalize_intensity(pts_v[:, 3])
    n_clamped = np.minimum(counts, max_pts_per_pillar).astype(np.int64)
    denom = np.maximum(n_clamped, 1).astype(np.float32)

    mean_x = np.bincount(p_v, weights=pts_v[:, 0], minlength=n_pillars).astype(np.float32) / denom
    mean_y = np.bincount(p_v, weights=pts_v[:, 1], minlength=n_pillars).astype(np.float32) / denom
    mean_z = np.bincount(p_v, weights=pts_v[:, 2], minlength=n_pillars).astype(np.float32) / denom
    mean_i = np.bincount(p_v, weights=log_i, minlength=n_pillars).astype(np.float32) / denom

    p_gx, p_gy = gx_s[first_idx], gy_s[first_idx]
    p_cx = xmin + (p_gx.astype(np.float32) + 0.5) * dx
    p_cy = ymin + (p_gy.astype(np.float32) + 0.5) * dy

    feats = np.zeros((n_pillars, max_pts_per_pillar, 10), dtype=np.float32)
    feats[p_v, w_v, 0] = pts_v[:, 0] / xmax
    feats[p_v, w_v, 1] = pts_v[:, 1] / ymax
    feats[p_v, w_v, 2] = pts_v[:, 2]
    feats[p_v, w_v, 3] = log_i
    feats[p_v, w_v, 4] = pts_v[:, 0] - mean_x[p_v]
    feats[p_v, w_v, 5] = pts_v[:, 1] - mean_y[p_v]
    feats[p_v, w_v, 6] = pts_v[:, 2] - mean_z[p_v]
    feats[p_v, w_v, 7] = log_i - mean_i[p_v]
    feats[p_v, w_v, 8] = pts_v[:, 0] - p_cx[p_v]
    feats[p_v, w_v, 9] = pts_v[:, 1] - p_cy[p_v]

    coords = np.stack([p_gy, p_gx], axis=1).astype(np.int64)
    return feats, coords, n_clamped


class ConvBNAct(nn.Module):
    def __init__(self, c_in: int, c_out: int, k: int = 3, s: int = 1, p: int = 1):
        super().__init__()
        self.block = nn.Sequential(
            nn.Conv2d(c_in, c_out, kernel_size=k, stride=s, padding=p, bias=False),
            nn.BatchNorm2d(c_out),
            nn.SiLU(inplace=True),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.block(x)


class PillarFeatureNet(nn.Module):
    def __init__(self, in_channels: int = 10, out_channels: int = 48):
        super().__init__()
        self.fc1 = nn.Linear(in_channels, out_channels, bias=False)
        self.bn1 = nn.BatchNorm1d(out_channels)
        self.fc2 = nn.Linear(out_channels * 2, out_channels, bias=False)
        self.bn2 = nn.BatchNorm1d(out_channels)

    def forward(self, feats: torch.Tensor, num_points: torch.Tensor) -> torch.Tensor:
        P, M, _ = feats.shape
        idx = torch.arange(M, device=feats.device).unsqueeze(0)
        mask = (idx < num_points.unsqueeze(1)).unsqueeze(-1).float()
        x = F.silu(self.bn1(self.fc1(feats).transpose(1, 2)).transpose(1, 2)) * mask
        pooled = x.max(dim=1, keepdim=True).values
        x2 = torch.cat([x, pooled.expand(-1, M, -1)], dim=-1)
        x2 = F.silu(self.bn2(self.fc2(x2).transpose(1, 2)).transpose(1, 2)) * mask
        return x2.max(dim=1).values


class BEVBackboneFPN(nn.Module):
    def __init__(self, in_ch: int = 48, base_ch: int = 48):
        super().__init__()
        self.stage1 = nn.Sequential(
            ConvBNAct(in_ch, base_ch, 3, 2, 1),
            ConvBNAct(base_ch, base_ch, 3, 1, 1),
            ConvBNAct(base_ch, base_ch, 3, 1, 1),
        )
        self.stage2 = nn.Sequential(
            ConvBNAct(base_ch, base_ch * 2, 3, 2, 1),
            ConvBNAct(base_ch * 2, base_ch * 2, 3, 1, 1),
            ConvBNAct(base_ch * 2, base_ch * 2, 3, 1, 1),
        )
        self.stage3 = nn.Sequential(
            ConvBNAct(base_ch * 2, base_ch * 4, 3, 2, 1),
            ConvBNAct(base_ch * 4, base_ch * 4, 3, 1, 1),
            ConvBNAct(base_ch * 4, base_ch * 4, 3, 1, 1),
        )
        self.up1 = ConvBNAct(base_ch, base_ch, 1, 1, 0)
        self.up2 = nn.Sequential(
            nn.ConvTranspose2d(base_ch * 2, base_ch, 2, 2, bias=False),
            nn.BatchNorm2d(base_ch),
            nn.SiLU(inplace=True),
        )
        self.up3 = nn.Sequential(
            nn.ConvTranspose2d(base_ch * 4, base_ch, 4, 4, bias=False),
            nn.BatchNorm2d(base_ch),
            nn.SiLU(inplace=True),
        )
        self.fuse = ConvBNAct(base_ch * 3, base_ch * 2, 3, 1, 1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        c1 = self.stage1(x)
        c2 = self.stage2(c1)
        c3 = self.stage3(c2)
        return self.fuse(torch.cat([self.up1(c1), self.up2(c2), self.up3(c3)], dim=1))


class CenterPointHead(nn.Module):
    def __init__(self, in_ch: int = 96, num_classes: int = 2):
        super().__init__()
        self.hm_head = nn.Sequential(ConvBNAct(in_ch, 64, 3, 1, 1), nn.Conv2d(64, num_classes, 1))
        self.off_head = nn.Sequential(ConvBNAct(in_ch, 64, 3, 1, 1), nn.Conv2d(64, 2, 1))
        self.zdim_head = nn.Sequential(ConvBNAct(in_ch, 64, 3, 1, 1), nn.Conv2d(64, 4, 1))

    def forward(self, feat: torch.Tensor) -> Dict[str, torch.Tensor]:
        hm = torch.sigmoid(self.hm_head(feat).float()).clamp(1e-4, 1.0 - 1e-4)
        off = torch.sigmoid(self.off_head(feat).float())
        zdim = self.zdim_head(feat).float()
        return {"heatmap": hm, "offset": off, "z_dim": zdim}


class PillarCenterPoint(nn.Module):
    def __init__(self, num_classes: int = 2, pillar_ch: int = 48, in_channels: int = 10):
        super().__init__()
        self.pillar_ch = pillar_ch
        self.pfn = PillarFeatureNet(in_channels, pillar_ch)
        self.backbone = BEVBackboneFPN(pillar_ch, pillar_ch)
        self.head = CenterPointHead(pillar_ch * 2, num_classes)

    def forward(self, feats: torch.Tensor, coords: torch.Tensor, num_points: torch.Tensor, batch_size: int):
        embs = self.pfn(feats, num_points)
        canvas = torch.zeros((batch_size, self.pillar_ch, GRID_H, GRID_W), dtype=embs.dtype, device=embs.device)
        canvas[coords[:, 0], :, coords[:, 1], coords[:, 2]] = embs
        return self.head(self.backbone(canvas))


@torch.no_grad()
def decode_with_nms(
    preds: Dict[str, torch.Tensor], score_thresh: float = 0.38, min_dist: float = 0.55, stride: int = 2
) -> np.ndarray:
    hm = preds["heatmap"][0]  # (C, H, W)
    off = preds["offset"][0]
    zdim = preds["z_dim"][0]
    C, H, W = hm.shape

    hm_max = F.max_pool2d(hm.unsqueeze(0), 3, 1, 1)[0]
    hm_peaks = hm * (hm == hm_max).float()
    scores_map, cls_map = hm_peaks.max(dim=0)

    flat = scores_map.reshape(-1)
    vals, inds = torch.topk(flat, k=min(100, flat.numel()))
    valid = vals >= score_thresh
    vals, inds = vals[valid].cpu().tolist(), inds[valid].cpu().tolist()

    xmin, ymin, _, _, _, _ = PC_RANGE
    dx, dy = PILLAR_SIZE

    kept: List[List[float]] = []
    min_d2 = min_dist * min_dist
    for sc, fidx in zip(vals, inds):
        iy, ix = fidx // W, fidx % W
        c_id = int(cls_map[iy, ix].item())
        cx = xmin + (ix + float(off[0, iy, ix].item())) * dx * stride
        cy = ymin + (iy + float(off[1, iy, ix].item())) * dy * stride

        # Lightweight class-agnostic 2D center NMS prevents adjacent-cell double peaks
        if any((cx - k[2]) ** 2 + (cy - k[3]) ** 2 < min_d2 for k in kept):
            continue

        cz = float(zdim[0, iy, ix].item())
        cw = math.exp(float(np.clip(zdim[1, iy, ix].item(), -3.0, 1.5)))
        cl = math.exp(float(np.clip(zdim[2, iy, ix].item(), -3.0, 1.5)))
        ch = math.exp(float(np.clip(zdim[3, iy, ix].item(), -3.0, 1.5)))
        kept.append([float(c_id), float(sc), cx, cy, cz, cw, cl, ch])

    return np.array(kept, dtype=np.float32) if kept else np.zeros((0, 8), dtype=np.float32)


def read_exact(stream, nbytes: int) -> bytes:
    buf = bytearray()
    while len(buf) < nbytes:
        chunk = stream.read(nbytes - len(buf))
        if not chunk:
            return b""
        buf.extend(chunk)
    return bytes(buf)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", type=str, required=True)
    parser.add_argument("--thresh", type=float, default=0.38)
    args = parser.parse_args()

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    ckpt = torch.load(args.weights, map_location=device, weights_only=True)
    pillar_ch = int(ckpt.get("pillar_ch", 48))
    in_ch = int(ckpt.get("in_channels", 10))
    model = PillarCenterPoint(num_classes=2, pillar_ch=pillar_ch, in_channels=in_ch).to(device)
    model.load_state_dict(ckpt["state_dict"])
    model.eval()

    # Warmup GPU kernels
    dummy_f = torch.zeros((4, 32, in_ch), dtype=torch.float32, device=device)
    dummy_c = torch.zeros((4, 3), dtype=torch.long, device=device)
    dummy_n = torch.ones((4,), dtype=torch.long, device=device)
    with torch.no_grad():
        _ = model(dummy_f, dummy_c, dummy_n, 1)
    if device.type == "cuda":
        torch.cuda.synchronize()

    sys.stderr.write(f"READY device={device} pillar_ch={pillar_ch}\n")
    sys.stderr.flush()

    stdin = sys.stdin.buffer
    stdout = sys.stdout.buffer

    while True:
        hdr = read_exact(stdin, 4)
        if not hdr:
            break
        (n_pts,) = struct.unpack("<I", hdr)
        if n_pts == 0:
            stdout.write(struct.pack("<I", 0))
            stdout.flush()
            continue

        payload = read_exact(stdin, n_pts * 16)
        if not payload:
            break
        pts = np.frombuffer(payload, dtype=np.float32).reshape(n_pts, 4)
        feats, coords, n_per_p = voxelize_to_pillars(pts)
        b_col = np.zeros((len(coords), 1), dtype=np.int64)
        coords_b = np.hstack([b_col, coords])

        with torch.no_grad():
            preds = model(
                torch.from_numpy(feats).to(device),
                torch.from_numpy(coords_b).to(device),
                torch.from_numpy(n_per_p).to(device),
                1,
            )
            dets = decode_with_nms(preds, score_thresh=args.thresh)

        stdout.write(struct.pack("<I", len(dets)))
        if len(dets) > 0:
            stdout.write(dets.astype(np.float32).tobytes())
        stdout.flush()


if __name__ == "__main__":
    main()
