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
    t0, t1 = log.segment(segment)

    # 1. tâm cọc trong {L} ở các vòng quét thuộc đoạn, trung bình theo cọc
    cen = scan_centers(log.lidar, calib["pole_radius"])
    stamp = log.lidar["scan_stamp"][cen["scan_id"]]
    m_l = (stamp >= t0) & (stamp <= t1)
    lid_ids, lid_pid = np.unique(cen["pole_id"][m_l], return_inverse=True)
    c_L_all = cen["c_L"][m_l]
    c_L = np.array([c_L_all[lid_pid == i].mean(axis=0) for i in range(lid_ids.size)]).reshape(-1, 3)

    # 2. (u, v) của camera có t_meas thuộc đoạn, trung bình theo cọc
    cam = log.camera
    m_c = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    cam_ids, cam_pid = np.unique(cam["pole_id"][m_c], return_inverse=True)
    uv_all = np.column_stack([cam["u"][m_c], cam["v"][m_c]])
    uv = np.array([uv_all[cam_pid == i].mean(axis=0) for i in range(cam_ids.size)]).reshape(-1, 2)

    # chỉ giữ cọc có ở cả hai nguồn (np.intersect1d trả pole_id tăng dần)
    ids, il, ic = np.intersect1d(lid_ids, cam_ids, return_indices=True)
    c_L, uv_cam = c_L[il], uv[ic]

    # 3–4. {L} → {C} → ảnh
    uv_lid, Z = _project_lidar(calib, c_L)
    d = uv_lid - uv_cam
    return {"pole_id": ids.astype(int), "Z": Z, "du": d[:, 0], "dv": d[:, 1], "c_L": c_L, "uv_cam": uv_cam}


def _project_lidar(calib: dict, c_L) -> tuple[np.ndarray, np.ndarray]:
    """Chiếu tâm cọc trong {L} lên ảnh theo calib. Trả (uv (n, 2), Z (n,) độ sâu trong {C})."""
    P_C = frames.transform(frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]), c_L)
    uv, _ = camera.project(calib["K"], P_C)
    return uv, P_C[:, 2]


def _corrected_T_B_L(T_B_L, theta_deg: float, d_m: float) -> np.ndarray:
    """ᴮT_L_mới = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0)) (quy ước docs/FRAMES.md)."""
    T_B_L = np.asarray(T_B_L, float)
    return frames.make_T(frames.rot_z(np.radians(theta_deg)) @ T_B_L[:3, :3], T_B_L[:3, 3] + np.array([0.0, d_m, 0.0]))


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, float).ravel()
    du = np.asarray(du, float).ravel()
    if Z.shape != du.shape:
        raise ValueError(f"Z và du phải cùng độ dài ({Z.size} ≠ {du.size})")
    ok = np.isfinite(Z) & np.isfinite(du) & (Z > 0)
    Z, du = Z[ok], du[ok]
    if np.unique(Z).size < 2:
        raise ValueError("cần ít nhất 2 khoảng cách Z khác nhau để tách a và b/Z")
    A = np.column_stack([np.ones_like(Z), 1.0 / Z])
    (a, b), *_ = np.linalg.lstsq(A, du, rcond=None)
    a, b = float(a), float(b)
    d_m = b / f
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {"a_px": a, "b_px_m": b, "theta_deg": float(np.degrees(np.arctan(a / f))), "d_m": d_m, "kind": kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    r = pole_residuals(log, calib, segment="S0")
    if init is None:
        init = classify_offset(r["Z"], r["du"], float(calib["K"][0, 0]))
    c_L, uv_cam = r["c_L"], r["uv_cam"]

    def rms(theta_deg: float, d_m: float) -> float:
        cal = dict(calib, T_B_L=_corrected_T_B_L(calib["T_B_L"], theta_deg, d_m))
        return camera.reprojection_rmse(_project_lidar(cal, c_L)[0], uv_cam)

    def grid(th_c: float, d_c: float, th_half: float, d_half: float) -> tuple[float, float, float]:
        best = (np.inf, th_c, d_c)
        for th in np.linspace(th_c - th_half, th_c + th_half, 31):
            for d in np.linspace(d_c - d_half, d_c + d_half, 31):
                e = rms(th, d)
                if e < best[0]:
                    best = (e, th, d)
        return best

    th0, d0 = float(init["theta_deg"]), float(init["d_m"])
    _, th1, d1 = grid(th0, d0, span_deg, span_m)
    # lưới mịn: bước = 1/10 bước thô (bước thô = 2·span/30), 31 điểm quanh điểm tốt nhất
    e2, th2, d2 = grid(th1, d1, span_deg / 10.0, span_m / 10.0)

    new = dict(calib)
    new["T_B_L"] = _corrected_T_B_L(calib["T_B_L"], th2, d2)
    info = {"theta_deg": float(th2), "d_m": float(d2),
            "rms_before_px": camera.reprojection_rmse(_project_lidar(calib, c_L)[0], uv_cam),
            "rms_after_px": float(e2)}
    return new, info
