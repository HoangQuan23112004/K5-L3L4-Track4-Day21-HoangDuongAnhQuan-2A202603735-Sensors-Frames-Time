"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR (không dùng camera).

Ý tưởng:
  - Trong mỗi vòng quét s, lấy cụm điểm tường (label == 0) và fit hướng đường thẳng của tường
    trong hệ {L} bằng PCA. Gọi phi_wall[s] là góc của tường (mod π) và t_wall_raw[s] là
    thời điểm raw trung bình của các điểm tường (scan_stamp[s] + mean(t_rel)).
  - Vì tường đứng yên trong {W}, khi robot quay một góc Δyaw thì tường trong {L} quay −Δyaw.
    Do đó tốc độ quay trung bình đo từ LiDAR giữa hai vòng quét liên tiếp là:
        omega_lidar[s] = −wrap_pi(phi_wall[s+1] − phi_wall[s]) / (t_wall_raw[s+1] − t_wall_raw[s])
  - So sánh chuỗi omega_lidar với tốc độ quay tương ứng từ odometry tại thời điểm dịch đi τ:
        omega_odom(s; τ) = (yaw_odom(t_wall_raw[s+1] − τ) − yaw_odom(t_wall_raw[s] − τ)) / dt
    Tìm τ tối đa hoá hệ số tương quan chuẩn hoá (normalized cross-correlation) và tối thiểu hoá
    RMSE giữa hai chuỗi tốc độ quay.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from lib.io import load_log, write_json  # noqa: E402
from starter.timing import interp_pose  # noqa: E402


def wall_angles_per_scan(lidar: dict, min_points: int = 20) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Trả (scan_id, t_wall_raw, phi_wall_rad) cho mọi vòng quét có đủ điểm tường."""
    P, lab, sid, stamps = lidar["points"], lidar["label"], lidar["scan_id"], lidar["scan_stamp"]
    sids, t_raws, phis = [], [], []
    for s in range(stamps.size):
        m = (sid == s) & (lab == 0)
        if int(m.sum()) < min_points:
            continue
        pts = P[m]
        xy = pts[:, :2]
        d = xy - xy.mean(axis=0)
        _, _, vt = np.linalg.svd(d, full_matrices=False)
        direction = vt[0]
        phi = float(np.arctan2(direction[1], direction[0]))
        sids.append(s)
        t_raws.append(float(stamps[s] + pts[:, 3].mean()))
        phis.append(phi)
    return np.asarray(sids, int), np.asarray(t_raws, float), np.asarray(phis, float)


def wrap_half_pi(angle: np.ndarray) -> np.ndarray:
    """Đưa góc sai khác của đường thẳng (chu kỳ π) về [−π/2, π/2)."""
    return (angle + 0.5 * np.pi) % np.pi - 0.5 * np.pi


def estimate_tau_xcorr(log, window: tuple[float, float] | None = None,
                       grid_ms: np.ndarray | None = None) -> dict:
    """Ước lượng τ bằng cross-correlation tốc độ quay LiDAR ↔ odometry."""
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 0.5)
    grid_s = grid_ms / 1000.0

    _, t_wall, phi = wall_angles_per_scan(log.lidar)
    dt = np.diff(t_wall)
    dphi = wrap_half_pi(np.diff(phi))
    omega_lidar = -dphi / dt
    t0_pair = t_wall[:-1]
    t1_pair = t_wall[1:]
    t_mid = 0.5 * (t0_pair + t1_pair)

    t_odom_min = float(log.odom["t"][0])
    t_odom_max = float(log.odom["t"][-1])
    keep = (t0_pair - grid_s.max() >= t_odom_min) & (t1_pair - grid_s.min() <= t_odom_max)
    if window is not None:
        keep &= (t_mid >= window[0]) & (t_mid <= window[1])

    t0_k, t1_k, dt_k, w_l = t0_pair[keep], t1_pair[keep], dt[keep], omega_lidar[keep]
    w_l_centered = w_l - w_l.mean()
    w_l_norm = float(np.linalg.norm(w_l_centered))

    corrs = np.empty(grid_s.size, dtype=float)
    rmses = np.empty(grid_s.size, dtype=float)
    for i, tau in enumerate(grid_s):
        _, _, yaw0 = interp_pose(t0_k - tau, log.odom)
        _, _, yaw1 = interp_pose(t1_k - tau, log.odom)
        w_o = (yaw1 - yaw0) / dt_k
        w_o_centered = w_o - w_o.mean()
        denom = w_l_norm * float(np.linalg.norm(w_o_centered))
        corrs[i] = float(np.dot(w_l_centered, w_o_centered) / denom) if denom > 1e-12 else 0.0
        rmses[i] = float(np.sqrt(np.mean((w_l - w_o) ** 2)))

    i_corr = int(np.argmax(corrs))
    i_rmse = int(np.argmin(rmses))
    tau_corr_ms = float(grid_ms[i_corr])
    tau_rmse_ms = float(grid_ms[i_rmse])

    # Chuỗi yaw-rate tối ưu để vẽ biểu đồ
    _, _, yaw0_best = interp_pose(t0_k - tau_corr_ms / 1000.0, log.odom)
    _, _, yaw1_best = interp_pose(t1_k - tau_corr_ms / 1000.0, log.odom)
    w_o_best = (yaw1_best - yaw0_best) / dt_k

    _, _, yaw0_zero = interp_pose(t0_k, log.odom)
    _, _, yaw1_zero = interp_pose(t1_k, log.odom)
    w_o_zero = (yaw1_zero - yaw0_zero) / dt_k

    return {
        "n_pairs": int(t0_k.size),
        "tau_xcorr_ms": tau_corr_ms,
        "max_corr": float(corrs[i_corr]),
        "tau_rmse_ms": tau_rmse_ms,
        "min_rmse_deg_s": float(np.degrees(rmses[i_rmse])),
        "rmse_at_tau0_deg_s": float(np.degrees(np.sqrt(np.mean((w_l - w_o_zero) ** 2)))),
        "grid_ms": grid_ms,
        "corrs": corrs,
        "rmses_deg_s": np.degrees(rmses),
        "t_mid": t_mid[keep],
        "w_lidar_deg_s": np.degrees(w_l),
        "w_odom_tau0_deg_s": np.degrees(w_o_zero),
        "w_odom_aligned_deg_s": np.degrees(w_o_best),
    }


def main() -> None:
    log = load_log(LAB / "data" / "my_log")
    s3_start, s3_end = log.segment("S3")
    # Cửa sổ quanh đoạn chuyển tiếp vào S3 (robot bắt đầu quay từ 0 -> 90 deg/s)
    res_rot = estimate_tau_xcorr(log, window=(s3_start - 1.5, s3_end))
    # Kiểm chứng thêm trên đoạn chạy thẳng S1–S2 (không quay)
    s1_start, _ = log.segment("S1")
    _, s2_end = log.segment("S2")
    res_straight = estimate_tau_xcorr(log, window=(s1_start, s2_end))

    cp5_path = LAB / "results" / "cp5_time.json"
    tau_cp5_ms = float(json.loads(cp5_path.read_text(encoding="utf-8"))["tau_ms"]) if cp5_path.exists() else None

    out = {
        "mshv": log.meta.get("mshv"),
        "method": "Normalized cross-correlation & RMSE of wall-angle yaw-rate (LiDAR) vs odometry yaw-rate",
        "rotation_window_s": [round(s3_start - 1.5, 3), round(s3_end, 3)],
        "n_pairs_rotation": res_rot["n_pairs"],
        "tau_xcorr_ms": res_rot["tau_xcorr_ms"],
        "max_corr": round(res_rot["max_corr"], 6),
        "tau_rmse_ms": res_rot["tau_rmse_ms"],
        "min_rmse_deg_s": round(res_rot["min_rmse_deg_s"], 4),
        "rmse_at_tau0_deg_s": round(res_rot["rmse_at_tau0_deg_s"], 4),
        "tau_cp5_camera_ms": tau_cp5_ms,
        "diff_xcorr_minus_cp5_ms": round(res_rot["tau_xcorr_ms"] - tau_cp5_ms, 3) if tau_cp5_ms is not None else None,
        "straight_window_s": [round(s1_start, 3), round(s2_end, 3)],
        "straight_max_corr": round(res_straight["max_corr"], 6),
        "straight_tau_xcorr_ms": res_straight["tau_xcorr_ms"],
    }
    write_json(LAB / "results" / "stretch_ST2.json", out)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 3.6), dpi=110)
    ax1.plot(res_rot["grid_ms"], res_rot["corrs"], color="#2f6db5", lw=1.6, label="S3 (có chuyển tiếp quay)")
    ax1.plot(res_straight["grid_ms"], res_straight["corrs"], color="#8a8a8a", lw=1.1, ls="--", label="S1–S2 (chạy thẳng)")
    ax1.axvline(res_rot["tau_xcorr_ms"], color="#d1495b", ls=":", label=f"xcorr: {res_rot['tau_xcorr_ms']:.1f} ms")
    if tau_cp5_ms is not None:
        ax1.axvline(tau_cp5_ms, color="#3a9d5d", ls="-.", label=f"CP5 (camera): {tau_cp5_ms:.2f} ms")
    ax1.set_xlabel("τ thử (ms)")
    ax1.set_ylabel("Hệ số tương quan chuẩn hoá")
    ax1.set_title("ST2 · Cross-correlation yaw-rate")
    ax1.legend(frameon=False, fontsize=8)
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)

    ax2.plot(res_rot["t_mid"], res_rot["w_lidar_deg_s"], "o-", ms=3, color="#2f6db5", label="LiDAR (góc tường)")
    ax2.plot(res_rot["t_mid"], res_rot["w_odom_tau0_deg_s"], "--", color="#8a8a8a", label="Odom (τ = 0 ms)")
    ax2.plot(res_rot["t_mid"], res_rot["w_odom_aligned_deg_s"], "-", color="#d1495b",
             label=f"Odom (dịch τ = {res_rot['tau_xcorr_ms']:.1f} ms)")
    ax2.set_xlabel("Thời gian (s)")
    ax2.set_ylabel("Tốc độ quay (°/s)")
    ax2.set_title("Khớp tốc độ quay quanh S3")
    ax2.legend(frameon=False, fontsize=8)
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)

    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_ST2.png")
    plt.close(fig)

    print(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
