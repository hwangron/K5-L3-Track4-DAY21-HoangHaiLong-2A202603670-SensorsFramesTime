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

    # 1. Tâm cọc LiDAR trong {L}: giữ các vòng quét có scan_stamp thuộc đoạn, rồi trung bình theo pole_id
    sc = scan_centers(log.lidar, calib["pole_radius"])
    stamp = log.lidar["scan_stamp"][sc["scan_id"]]  # scan_stamp của từng vòng quét chứa cọc
    keep = (stamp >= t0) & (stamp <= t1)
    cL = {int(k): sc["c_L"][keep & (sc["pole_id"] == k)].mean(axis=0) for k in np.unique(sc["pole_id"][keep])}

    # 2. (u, v) camera: giữ các phép đo có t_meas thuộc đoạn, rồi trung bình theo pole_id
    cam = log.camera
    m = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    uvc = {int(k): np.array([cam["u"][m & (cam["pole_id"] == k)].mean(),
                             cam["v"][m & (cam["pole_id"] == k)].mean()]) for k in np.unique(cam["pole_id"][m])}

    # chỉ giữ cọc có ở cả hai nguồn, pole_id tăng dần
    ids = np.array(sorted(set(cL) & set(uvc)), int)
    c_L = np.array([cL[i] for i in ids])
    uv_cam = np.array([uvc[i] for i in ids])

    # 3-4. {L} -> {C} bằng ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L, rồi chiếu lên ảnh
    P_C = frames.transform(frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]), c_L)
    uv_L, _ = camera.project(calib["K"], P_C)
    du, dv = (uv_L - uv_cam).T  # LiDAR − camera
    return {"pole_id": ids, "Z": P_C[:, 2], "du": du, "dv": dv, "c_L": c_L, "uv_cam": uv_cam}


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z, du = np.asarray(Z, float), np.asarray(du, float)
    if np.unique(np.round(Z, 6)).size < 2:
        raise ValueError("cần ít nhất 2 khoảng cách khác nhau")
    # du = a + b/Z: bình phương tối thiểu với ma trận [1, 1/Z]
    A = np.column_stack([np.ones_like(Z), 1.0 / Z])
    (a, b), *_ = np.linalg.lstsq(A, du, rcond=None)
    theta_deg = float(np.degrees(np.arctan(a / f)))  # a = f·tanθ
    d_m = float(b / f)                               # b = f·d
    kind = "rotation" if abs(d_m) < 0.01 else "translation" if abs(a) < 1.0 else "both"
    return {"a_px": float(a), "b_px_m": float(b), "theta_deg": theta_deg, "d_m": d_m, "kind": kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    r0 = pole_residuals(log, calib)
    if init is None:
        init = classify_offset(r0["Z"], r0["du"], calib["K"][0, 0])
    T_old = calib["T_B_L"]

    def make_calib(theta_deg, d):
        # ᴮT_L_mới = make_T(rot_z(θ)·R_cũ, t_cũ + (0, d, 0)); trả về bản sao, không sửa calib gốc
        new = dict(calib)
        new["T_B_L"] = frames.make_T(frames.rot_z(np.radians(theta_deg)) @ T_old[:3, :3],
                                     T_old[:3, 3] + np.array([0.0, d, 0.0]))
        return new

    def cost(theta_deg, d):
        # RMS pixel sqrt(mean(du² + dv²)) của tâm cọc LiDAR so với camera
        r = pole_residuals(log, make_calib(theta_deg, d))
        return float(np.sqrt(np.mean(r["du"] ** 2 + r["dv"] ** 2)))

    def sweep(th_c, d_c, th_span, d_span):
        # quét lưới 31×31 quanh tâm, trả về (theta, d) có RMS nhỏ nhất
        ths, ds = np.linspace(th_c - th_span, th_c + th_span, 31), np.linspace(d_c - d_span, d_c + d_span, 31)
        best = min(((cost(t, d), t, d) for t in ths for d in ds))
        return best[1], best[2]

    th, d = sweep(init["theta_deg"], init["d_m"], span_deg, span_m)  # lưới thô
    # lưới mịn: bước bằng 1/10 bước thô, tức khoảng quét bằng 1/10 khoảng thô
    th, d = sweep(th, d, span_deg / 10, span_m / 10)
    info = {"theta_deg": float(th), "d_m": float(d),
            "rms_before_px": cost(0.0, 0.0), "rms_after_px": cost(th, d)}
    return make_calib(th, d), info
