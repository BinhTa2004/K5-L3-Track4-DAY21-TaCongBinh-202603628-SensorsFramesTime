"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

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
    start, end = log.segment(segment)
    centers = scan_centers(log.lidar, calib["pole_radius"])
    scan_stamps = log.lidar["scan_stamp"][centers["scan_id"]]
    lidar_in_segment = (scan_stamps >= start) & (scan_stamps <= end)
    lidar_ids = centers["pole_id"][lidar_in_segment]
    lidar_xyz = centers["c_L"].reshape(-1, 3)[lidar_in_segment]

    cam = log.camera
    cam_in_segment = (cam["t_meas"] >= start) & (cam["t_meas"] <= end)
    camera_ids = cam["pole_id"][cam_in_segment]
    camera_uv = np.column_stack((cam["u"][cam_in_segment], cam["v"][cam_in_segment]))

    pole_ids = np.intersect1d(lidar_ids, camera_ids)
    c_L = np.asarray([lidar_xyz[lidar_ids == pole].mean(axis=0) for pole in pole_ids]).reshape(-1, 3)
    uv_cam = np.asarray([camera_uv[camera_ids == pole].mean(axis=0) for pole in pole_ids]).reshape(-1, 2)
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    c_C = frames.transform(T_C_L, c_L)
    uv_lidar, _ = camera.project(calib["K"], c_C)
    residuals = uv_lidar - uv_cam
    return {"pole_id": pole_ids, "Z": c_C[:, 2], "du": residuals[:, 0], "dv": residuals[:, 1],
            "c_L": c_L, "uv_cam": uv_cam}


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    depth = np.asarray(Z, dtype=float)
    horizontal_error = np.asarray(du, dtype=float)
    valid = (depth > 0.0) & np.isfinite(depth) & np.isfinite(horizontal_error)
    depth, horizontal_error = depth[valid], horizontal_error[valid]
    if np.unique(depth).size < 2:
        raise ValueError("Cần ít nhất hai độ sâu khác nhau")

    design = np.column_stack((np.ones(len(depth)), 1.0 / depth))
    a, b = np.linalg.lstsq(design, horizontal_error, rcond=None)[0]
    d = b / f
    if abs(d) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {"a_px": float(a), "b_px_m": float(b), "theta_deg": float(np.degrees(np.arctan(a / f))),
            "d_m": float(d), "kind": kind}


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
    K = calib["K"]
    if init is None:
        init = classify_offset(residuals["Z"], residuals["du"], K[0, 0])

    T_B_L = np.asarray(calib["T_B_L"], dtype=float)
    T_C_B = frames.inv_T(calib["T_B_C"])

    def corrected_transform(theta_deg, d_m):
        rotation = frames.rot_z(np.radians(theta_deg)) @ T_B_L[:3, :3]
        translation = T_B_L[:3, 3] + np.array([0.0, d_m, 0.0])
        return frames.make_T(rotation, translation)

    rms_before = camera.reprojection_rmse(np.column_stack((residuals["du"], residuals["dv"])),
                                           np.zeros_like(residuals["uv_cam"]))
    best_theta, best_d = init["theta_deg"], init["d_m"]
    best_rms = float("inf")
    for scale in (1.0, 0.1):
        theta_grid = best_theta + np.linspace(-span_deg, span_deg, 31) * scale
        d_grid = best_d + np.linspace(-span_m, span_m, 31) * scale
        for theta_deg in theta_grid:
            for d_m in d_grid:
                T_C_L = T_C_B @ corrected_transform(theta_deg, d_m)
                c_C = frames.transform(T_C_L, residuals["c_L"])
                uv, _ = camera.project(K, c_C)
                rms = camera.reprojection_rmse(residuals["uv_cam"], uv)
                if rms < best_rms:
                    best_theta, best_d, best_rms = theta_deg, d_m, rms

    if not np.isfinite(best_rms):
        raise ValueError("Không có cặp chiếu hợp lệ để hiệu chỉnh")
    corrected = dict(calib, T_B_L=corrected_transform(best_theta, best_d))
    return corrected, {"theta_deg": float(best_theta), "d_m": float(best_d),
                       "rms_before_px": rms_before, "rms_after_px": best_rms}
