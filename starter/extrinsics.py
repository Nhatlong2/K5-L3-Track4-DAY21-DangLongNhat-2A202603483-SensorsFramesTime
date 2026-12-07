"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

from copy import deepcopy

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    centers = scan_centers(log.lidar, calib["pole_radius"])
    scan_time = log.lidar["scan_stamp"][centers["scan_id"]]
    in_lidar = (scan_time >= t0) & (scan_time <= t1)
    lidar_ids = centers["pole_id"][in_lidar]
    lidar_centers = centers["c_L"][in_lidar]

    cam = log.camera
    in_camera = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    camera_ids = cam["pole_id"][in_camera]
    camera_pixels = np.column_stack((cam["u"][in_camera], cam["v"][in_camera]))

    pole_ids = np.intersect1d(lidar_ids, camera_ids)
    c_L = np.empty((len(pole_ids), 3))
    uv_cam = np.empty((len(pole_ids), 2))
    for i, pole_id in enumerate(pole_ids):
        c_L[i] = lidar_centers[lidar_ids == pole_id].mean(axis=0)
        uv_cam[i] = camera_pixels[camera_ids == pole_id].mean(axis=0)

    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    c_C = frames.transform(T_C_L, c_L)
    uv_lidar, _ = camera.project(calib["K"], c_C)
    residual = uv_lidar - uv_cam
    return {
        "pole_id": pole_ids,
        "Z": c_C[:, 2],
        "du": residual[:, 0],
        "dv": residual[:, 1],
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, dtype=float)
    du = np.asarray(du, dtype=float)
    valid = np.isfinite(Z) & (Z > 0) & np.isfinite(du)
    depths = Z[valid]
    if np.unique(depths).size < 2:
        raise ValueError("Cần ít nhất hai độ sâu khác nhau có residual hợp lệ.")

    design = np.column_stack((np.ones(len(depths)), 1.0 / depths))
    a, b = np.linalg.lstsq(design, du[valid], rcond=None)[0]
    theta_deg = np.degrees(np.arctan(a / f))
    d_m = b / f
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1:
        kind = "translation"
    else:
        kind = "both"
    return {
        "a_px": float(a),
        "b_px_m": float(b),
        "theta_deg": float(theta_deg),
        "d_m": float(d_m),
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    residuals = pole_residuals(log, calib)
    K = np.asarray(calib["K"], dtype=float)
    if init is None:
        init = classify_offset(residuals["Z"], residuals["du"], K[0, 0])

    T_B_L = np.asarray(calib["T_B_L"], dtype=float)
    T_C_B = frames.inv_T(calib["T_B_C"])

    def corrected_transform(theta_deg, d_m):
        R = frames.rot_z(np.deg2rad(theta_deg)) @ T_B_L[:3, :3]
        t = T_B_L[:3, 3] + [0.0, d_m, 0.0]
        return frames.make_T(R, t)

    def rms(transform_B_L):
        c_C = frames.transform(T_C_B @ transform_B_L, residuals["c_L"])
        uv, _ = camera.project(K, c_C)
        return camera.reprojection_rmse(residuals["uv_cam"], uv)

    def search(theta_center, d_center, theta_span, d_span):
        angles = theta_center + np.linspace(-theta_span, theta_span, 31)
        offsets = d_center + np.linspace(-d_span, d_span, 31)
        best_rms = np.inf
        best_theta, best_d = theta_center, d_center
        for theta_deg in angles:
            for d_m in offsets:
                candidate_rms = rms(corrected_transform(theta_deg, d_m))
                if candidate_rms < best_rms:
                    best_theta, best_d = theta_deg, d_m
                    best_rms = candidate_rms
        if not np.isfinite(best_rms):
            raise ValueError("Không chiếu được cặp cọc hợp lệ trên lưới hiệu chuẩn.")
        return best_theta, best_d, best_rms

    theta, d, _ = search(init["theta_deg"], init["d_m"], span_deg, span_m)
    # Với cùng số điểm, giảm span 10 lần cũng giảm bước lưới 10 lần.
    theta, d, rms_after = search(theta, d, span_deg / 10, span_m / 10)

    corrected = deepcopy(calib)
    corrected["T_B_L"] = corrected_transform(theta, d)
    return corrected, {
        "theta_deg": float(theta),
        "d_m": float(d),
        "rms_before_px": rms(T_B_L),
        "rms_after_px": rms_after,
    }
