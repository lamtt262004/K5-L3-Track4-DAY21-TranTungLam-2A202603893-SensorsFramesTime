"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    t = np.asarray(odom["t"], float)
    tq = np.asarray(t_query, float)
    if np.any(tq < t[0]) or np.any(tq > t[-1]):
        raise ExtrapolationError(f"t_query ngoài khoảng odom [{t[0]:.3f}, {t[-1]:.3f}] s")
    yaw = np.unwrap(np.asarray(odom["yaw"], float))
    x = np.interp(tq, t, np.asarray(odom["x"], float))
    y = np.interp(tq, t, np.asarray(odom["y"], float))
    psi = np.interp(tq, t, yaw)
    return np.asarray(x), np.asarray(y), np.asarray(psi)


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    c_L = np.atleast_2d(np.asarray(c_L, float))
    t_point = np.broadcast_to(np.asarray(t_point, float).reshape(-1), (c_L.shape[0],))
    t_cam = np.broadcast_to(np.asarray(t_cam, float).reshape(-1), (c_L.shape[0],))
    # 1. {L} → {B} (lúc LiDAR đo)
    p_B = frames.transform(calib["T_B_L"], c_L)
    # 2. {B} → {W} bằng pose lúc t_point
    p_W = _body_to_world(p_B, t_point, odom)
    # 3. {W} → {B} bằng nghịch đảo pose lúc t_cam
    p_B2 = _world_to_body(p_W, t_cam, odom)
    # 4. {B} → {C}, 5. chiếu lên ảnh
    p_C = frames.transform(frames.inv_T(calib["T_B_C"]), p_B2)
    uv, _ = camera.project(calib["K"], p_C)
    return uv


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    grid = np.arange(-50.0, 250.0 + 1e-9, 2.0) if grid_ms is None else np.asarray(grid_ms, float)

    def evaluate(tau_ms):
        per_seg = {seg: tau_cost(log, calib, tau_ms / 1000.0, seg) for seg in segments}
        sse = sum(rms ** 2 * n for rms, n in per_seg.values() if n > 0 and np.isfinite(rms))
        n_tot = sum(n for rms, n in per_seg.values() if n > 0 and np.isfinite(rms))
        return per_seg, sse, n_tot

    curves = {"grid_ms": grid.tolist(), **{seg: [] for seg in segments}, "total": []}
    sse_grid = np.full(grid.size, np.inf)
    for i, tm in enumerate(grid):
        per_seg, sse, n_tot = evaluate(tm)
        for seg in segments:
            curves[seg].append(per_seg[seg][0])
        curves["total"].append(float(np.sqrt(sse / n_tot)) if n_tot else float("nan"))
        if n_tot:
            sse_grid[i] = sse
    best = float(grid[int(np.argmin(sse_grid))])

    fine = np.arange(best - 3.0, best + 3.0 + 1e-9, 0.25)
    sse_fine = np.array([evaluate(tm)[1] for tm in fine])
    tau_ms = float(fine[int(np.argmin(sse_fine))])
    return tau_ms / 1000.0, curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_point = log.lidar["scan_stamp"][cen["scan_id"]] - tau + cen["t_rel"]
    t_odom = log.odom["t"]
    in_odom = (t_point >= t_odom[0]) & (t_point <= t_odom[-1])
    p_B = frames.transform(calib["T_B_L"], cen["c_L"])

    means = {}
    for seg in ("S0", "S1", "S2"):
        t0, t1 = log.segment(seg)
        m = in_odom & (t_point >= t0) & (t_point <= t1)
        p_W = _body_to_world(p_B[m], t_point[m], log.odom)
        ids = cen["pole_id"][m]
        means[seg] = {int(k): p_W[ids == k].mean(axis=0) for k in np.unique(ids)}

    def shift(seg):
        common = sorted(set(means[seg]) & set(means["S0"]))
        if not common:
            return float("nan")
        return float(np.mean([means[seg][k][0] - means["S0"][k][0] for k in common]))

    def speed(seg):
        t0, t1 = log.segment(seg)
        x, y, _ = interp_pose(np.array([t0, t1]), log.odom)
        return float(np.hypot(x[1] - x[0], y[1] - y[0]) / (t1 - t0))

    dx1, dx2 = shift("S1"), shift("S2")
    v1, v2 = speed("S1"), speed("S2")
    return {"dx_S1_m": dx1, "dx_S2_m": dx2, "v_S1": v1, "v_S2": v2,
            "ratio": dx1 / dx2 if dx2 != 0 else float("nan"),
            "tau_S1_ms": (tau + dx1 / v1) * 1000.0, "tau_S2_ms": (tau + dx2 / v2) * 1000.0}


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    P = np.atleast_2d(np.asarray(points_L, float))[:, :3]
    t_rel = np.broadcast_to(np.asarray(t_rel, float).reshape(-1), (P.shape[0],))
    p_B = frames.transform(calib["T_B_L"], P)
    p_W = _body_to_world(p_B, t0 + t_rel, odom)
    return _world_to_body(p_W, np.full(P.shape[0], float(t0)), odom)


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    # B4 (đã sửa): bản gốc trả t_recv (lúc driver nhận, trễ 30 ms) làm τ lệch thêm đúng độ trễ truyền.
    return cam["t_meas"]


def _body_to_world(p_B, t, odom) -> np.ndarray:
    """p_W = rot_z(yaw(t))·p_B + (x(t), y(t), 0), từng điểm với pose tại thời điểm riêng của nó."""
    x, y, yaw = interp_pose(np.asarray(t, float).reshape(-1), odom)
    R = lib_rot_z_batch(yaw)
    return np.einsum("nij,nj->ni", R, p_B) + np.column_stack([x, y, np.zeros_like(x)])


def _world_to_body(p_W, t, odom) -> np.ndarray:
    """p_B = rot_z(yaw(t))ᵀ·(p_W − (x(t), y(t), 0))."""
    x, y, yaw = interp_pose(np.asarray(t, float).reshape(-1), odom)
    R = lib_rot_z_batch(yaw)
    return np.einsum("nji,nj->ni", R, p_W - np.column_stack([x, y, np.zeros_like(x)]))


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
