"""Stretch ST3: RMS tái chiếu thấp chưa chắc calibration đúng.

Mô phỏng hiệu chuẩn camera pinhole bằng bàn cờ phẳng (8×6 góc trong, ô 5 cm) theo hai chiến lược chụp:
  1. Bàn cờ chỉ nằm ở vùng giữa ảnh (góc nghiêng nhỏ, độ phủ ảnh thấp).
  2. Bàn cờ phủ đều toàn ảnh (góc nghiêng lớn và trải đều cả 4 góc + tâm ảnh).
Tối ưu đồng thời nội tham K = (fx, fy, cx, cy) và ngoại tham từng khung ảnh (rvec, tvec) bằng
Levenberg-Marquardt (thuần NumPy) trên nhiều lần mô phỏng Monte Carlo có nhiễu pixel σ = 0,5 px.
So sánh RMS tái chiếu, sai số tiêu cự f, độ phủ ảnh và số điều kiện của ma trận Jacobian.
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

from lib.io import write_json  # noqa: E402


def rodrigues(rvec: np.ndarray) -> np.ndarray:
    """Vector quay (3,) -> ma trận xoay 3×3 theo công thức Rodrigues."""
    theta = float(np.linalg.norm(rvec))
    if theta < 1e-12:
        return np.eye(3)
    k = rvec / theta
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)


def make_board(nx: int = 8, ny: int = 6, square_m: float = 0.05) -> np.ndarray:
    """Toạ độ 3D (M, 3) các góc trong bàn cờ trên mặt phẳng Z = 0, đặt tâm tại gốc."""
    xs = (np.arange(nx) - 0.5 * (nx - 1)) * square_m
    ys = (np.arange(ny) - 0.5 * (ny - 1)) * square_m
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)])


def project_board(fx: float, fy: float, cx: float, cy: float,
                  rvec: np.ndarray, tvec: np.ndarray, board: np.ndarray) -> np.ndarray:
    R = rodrigues(rvec)
    P = board @ R.T + tvec
    u = fx * (P[:, 0] / P[:, 2]) + cx
    v = fy * (P[:, 1] / P[:, 2]) + cy
    return np.column_stack([u, v])


def sample_views(mode: str, n_views: int, board: np.ndarray,
                 fx: float, fy: float, cx: float, cy: float,
                 w: int, h: int, rng: np.random.Generator) -> list[tuple[np.ndarray, np.ndarray]]:
    """Sinh các pose bàn cờ nằm trọn trong khung ảnh theo chế độ 'center' hoặc 'full'."""
    views = []
    # Với chế độ full, trải chủ đích các tâm bàn cờ ở các vùng khác nhau của ảnh
    grid_anchors = [
        (0.0, 0.0), (-0.55, -0.45), (0.55, -0.45), (-0.55, 0.45), (0.55, 0.45),
        (0.0, -0.48), (0.0, 0.48), (-0.60, 0.0), (0.60, 0.0),
        (-0.35, -0.25), (0.35, 0.25), (-0.35, 0.25), (0.35, -0.25), (0.0, 0.0), (0.2, -0.35),
    ]
    attempts = 0
    while len(views) < n_views and attempts < 5000:
        attempts += 1
        if mode == "center":
            tz = rng.uniform(1.5, 1.8)
            tx = rng.uniform(-0.10, 0.10)
            ty = rng.uniform(-0.07, 0.07)
            rx = np.radians(rng.uniform(-8.0, 8.0))
            ry = np.radians(rng.uniform(-8.0, 8.0))
            rz = np.radians(rng.uniform(-12.0, 12.0))
        else:
            tz = rng.uniform(0.75, 1.9)
            ax, ay = grid_anchors[len(views) % len(grid_anchors)]
            max_x = (w / 2.0) * tz / fx * 0.72
            max_y = (h / 2.0) * tz / fy * 0.72
            tx = ax * max_x + rng.uniform(-0.08, 0.08)
            ty = ay * max_y + rng.uniform(-0.06, 0.06)
            rx = np.radians(rng.uniform(-35.0, 35.0))
            ry = np.radians(rng.uniform(-35.0, 35.0))
            rz = np.radians(rng.uniform(-35.0, 35.0))

        rvec = np.array([rx, ry, rz])
        tvec = np.array([tx, ty, tz])
        uv = project_board(fx, fy, cx, cy, rvec, tvec, board)
        margin = 15.0
        if np.all((uv[:, 0] >= margin) & (uv[:, 0] <= w - margin)
                  & (uv[:, 1] >= margin) & (uv[:, 1] <= h - margin)):
            if mode == "center":
                # Ràng buộc bàn cờ chỉ ở vùng giữa (35% trung tâm ảnh)
                if np.all((uv[:, 0] >= 0.30 * w) & (uv[:, 0] <= 0.70 * w)
                          & (uv[:, 1] >= 0.28 * h) & (uv[:, 1] <= 0.72 * h)):
                    views.append((rvec, tvec))
            else:
                views.append((rvec, tvec))
    return views


def calibrate_lm(obs_list: list[np.ndarray], init_views: list[tuple[np.ndarray, np.ndarray]],
                 board: np.ndarray, init_k: np.ndarray, max_iter: int = 35) -> dict:
    """Tối ưu [fx, fy, cx, cy, rvec_0, tvec_0, ...] bằng Levenberg-Marquardt với Jacobian sai phân."""
    n_views = len(obs_list)
    M = board.shape[0]
    theta = np.concatenate([init_k] + [np.concatenate([rv, tv]) for rv, tv in init_views])
    obs_flat = np.concatenate([uv.ravel() for uv in obs_list])

    def residuals(p: np.ndarray) -> np.ndarray:
        fx, fy, cx, cy = p[:4]
        out = np.empty(n_views * M * 2, dtype=float)
        for i in range(n_views):
            rv = p[4 + 6 * i: 4 + 6 * i + 3]
            tv = p[4 + 6 * i + 3: 4 + 6 * i + 6]
            out[2 * M * i: 2 * M * (i + 1)] = project_board(fx, fy, cx, cy, rv, tv, board).ravel()
        return out - obs_flat

    def jacobian(p: np.ndarray, r0: np.ndarray) -> np.ndarray:
        n_p = p.size
        J = np.zeros((r0.size, n_p), dtype=float)
        eps_k = np.array([1e-3, 1e-3, 1e-3, 1e-3])
        for j in range(4):
            dp = np.zeros(n_p)
            dp[j] = eps_k[j]
            J[:, j] = (residuals(p + dp) - r0) / eps_k[j]
        # Mỗi view chỉ ảnh hưởng đến block 2M hàng tương ứng (tính nhanh O(V))
        fx, fy, cx, cy = p[:4]
        for i in range(n_views):
            base = 4 + 6 * i
            row0, row1 = 2 * M * i, 2 * M * (i + 1)
            rv = p[base: base + 3]
            tv = p[base + 3: base + 6]
            r_i = r0[row0:row1] + obs_flat[row0:row1]
            for k in range(6):
                step = 1e-6
                rv2, tv2 = rv.copy(), tv.copy()
                if k < 3:
                    rv2[k] += step
                else:
                    tv2[k - 3] += step
                pred2 = project_board(fx, fy, cx, cy, rv2, tv2, board).ravel()
                J[row0:row1, base + k] = (pred2 - r_i) / step
        return J

    lam = 1e-3
    r = residuals(theta)
    cost = float(np.dot(r, r))
    for _ in range(max_iter):
        J = jacobian(theta, r)
        JTJ = J.T @ J
        JTr = J.T @ r
        diag = np.maximum(np.diag(JTJ), 1e-8)
        step = np.linalg.solve(JTJ + lam * np.diag(diag), -JTr)
        theta_new = theta + step
        r_new = residuals(theta_new)
        cost_new = float(np.dot(r_new, r_new))
        if cost_new < cost:
            theta, r, cost = theta_new, r_new, cost_new
            lam = max(lam * 0.3, 1e-9)
            if float(np.linalg.norm(step)) < 1e-7:
                break
        else:
            lam = min(lam * 5.0, 1e6)

    # Số điều kiện trên khối chuẩn hoá của J để đo mức độ khả quan sát của f
    J_final = jacobian(theta, r)
    svals = np.linalg.svd(J_final, compute_uv=False)
    cond = float(svals[0] / max(svals[-1], 1e-12))
    # RMS pixel = sqrt(mean(||u_i - u_hat_i||^2))
    r_2d = r.reshape(-1, 2)
    rms_px = float(np.sqrt(np.mean(np.sum(r_2d ** 2, axis=1))))
    return {"fx": float(theta[0]), "fy": float(theta[1]), "cx": float(theta[2]), "cy": float(theta[3]),
            "rms_px": rms_px, "cond_J": cond}


def run_experiment(n_trials: int = 12, n_views: int = 15, noise_px: float = 0.5) -> dict:
    w, h = 1280, 720
    fx_true, fy_true, cx_true, cy_true = 800.0, 800.0, 640.0, 360.0
    board = make_board(8, 6, 0.05)
    rng = np.random.default_rng(202603735)

    summary = {}
    sample_pts = {}
    for mode in ("center", "full"):
        rms_list, f_err_list, cond_list, cov_list = [], [], [], []
        for trial in range(n_trials):
            views = sample_views(mode, n_views, board, fx_true, fy_true, cx_true, cy_true, w, h, rng)
            obs_list = []
            all_uv = []
            for rv, tv in views:
                uv_clean = project_board(fx_true, fy_true, cx_true, cy_true, rv, tv, board)
                uv_noisy = uv_clean + rng.normal(0.0, noise_px, uv_clean.shape)
                obs_list.append(uv_noisy)
                all_uv.append(uv_noisy)
            all_uv_arr = np.vstack(all_uv)
            if trial == 0:
                sample_pts[mode] = all_uv_arr
            cov_x = (all_uv_arr[:, 0].max() - all_uv_arr[:, 0].min()) / w
            cov_y = (all_uv_arr[:, 1].max() - all_uv_arr[:, 1].min()) / h
            cov_list.append(float(cov_x * cov_y * 100.0))

            # Khởi tạo nhiễu nhẹ quanh giá trị thực để mô phỏng sau bước Zhang tuyến tính
            init_k = np.array([
                fx_true * rng.uniform(0.95, 1.05),
                fy_true * rng.uniform(0.95, 1.05),
                cx_true + rng.uniform(-10.0, 10.0),
                cy_true + rng.uniform(-10.0, 10.0),
            ])
            init_views = [(rv + rng.normal(0, 0.01, 3), tv + rng.normal(0, 0.02, 3)) for rv, tv in views]
            res = calibrate_lm(obs_list, init_views, board, init_k)
            f_est = 0.5 * (res["fx"] + res["fy"])
            rms_list.append(res["rms_px"])
            f_err_list.append(abs(f_est - fx_true))
            cond_list.append(res["cond_J"])

        summary[mode] = {
            "n_trials": n_trials,
            "n_views": n_views,
            "bbox_coverage_pct_mean": round(float(np.mean(cov_list)), 1),
            "reproj_rms_px_mean": round(float(np.mean(rms_list)), 4),
            "reproj_rms_px_std": round(float(np.std(rms_list)), 4),
            "f_abs_err_px_mean": round(float(np.mean(f_err_list)), 2),
            "f_abs_err_px_median": round(float(np.median(f_err_list)), 2),
            "f_abs_err_px_max": round(float(np.max(f_err_list)), 2),
            "f_rel_err_pct_mean": round(float(np.mean(f_err_list) / fx_true * 100.0), 3),
            "jacobian_cond_median": round(float(np.median(cond_list)), 1),
            "f_abs_err_trials_px": [round(float(x), 2) for x in f_err_list],
            "rms_trials_px": [round(float(x), 4) for x in rms_list],
        }

    out = {
        "true_K": {"fx": fx_true, "fy": fy_true, "cx": cx_true, "cy": cy_true, "width": w, "height": h},
        "pixel_noise_std_px": noise_px,
        "center_only": summary["center"],
        "full_coverage": summary["full"],
        "f_error_ratio_center_over_full": round(
            summary["center"]["f_abs_err_px_mean"] / max(summary["full"]["f_abs_err_px_mean"], 1e-9), 2
        ),
    }
    return out, sample_pts


def main() -> None:
    out, pts = run_experiment()
    write_json(LAB / "results" / "stretch_ST3.json", out)

    fig, axes = plt.subplots(1, 3, figsize=(11.2, 3.4), dpi=110)
    w, h = 1280, 720
    for ax, (mode, title, col) in zip(
        axes[:2],
        [("center", "Chụp vùng giữa ảnh", "#d1495b"), ("full", "Chụp phủ đều toàn ảnh", "#2f6db5")],
    ):
        ax.scatter(pts[mode][:, 0], pts[mode][:, 1], s=4, alpha=0.45, color=col)
        ax.set_xlim(0, w)
        ax.set_ylim(h, 0)
        ax.set_aspect("equal")
        ax.set_xlabel("u (px)")
        ax.set_ylabel("v (px)")
        cov = out["center_only" if mode == "center" else "full_coverage"]["bbox_coverage_pct_mean"]
        ax.set_title(f"{title} (phủ ~{cov:.0f}%)")

    ax3 = axes[2]
    labels = ["Vùng giữa", "Phủ đều"]
    rms_vals = [out["center_only"]["reproj_rms_px_mean"], out["full_coverage"]["reproj_rms_px_mean"]]
    ferr_vals = [out["center_only"]["f_abs_err_px_mean"], out["full_coverage"]["f_abs_err_px_mean"]]
    x = np.arange(2)
    bars = ax3.bar(x, ferr_vals, width=0.5, color=["#d1495b", "#2f6db5"])
    for b, rv, fv in zip(bars, rms_vals, ferr_vals):
        ax3.text(b.get_x() + b.get_width() / 2, fv + max(ferr_vals) * 0.03,
                 f"|Δf|={fv:.1f} px\n(RMS={rv:.3f} px)", ha="center", va="bottom", fontsize=8)
    ax3.set_xticks(x)
    ax3.set_xticklabels(labels)
    ax3.set_ylabel("Sai số tiêu cự |Δf| trung bình (px)")
    ax3.set_ylim(0, max(ferr_vals) * 1.28)
    ax3.set_title("ST3 · RMS thấp nhưng |Δf| khác biệt lớn")
    ax3.spines["top"].set_visible(False)
    ax3.spines["right"].set_visible(False)

    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_ST3.png")
    plt.close(fig)

    print(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
