import argparse
import collections
import csv
import math
import os
import subprocess
import sys
import threading
import time

try:
    import serial
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
except ModuleNotFoundError:
    _py310 = r"C:\Users\cheesecong\AppData\Local\Programs\Python\Python310\python.exe"
    if os.path.exists(_py310) and os.path.normcase(sys.executable) != os.path.normcase(_py310):
        _p = subprocess.Popen([_py310, *sys.argv])
        try:
            sys.exit(_p.wait())
        except KeyboardInterrupt:
            sys.exit(_p.wait())
    raise

import modbus_rs485_AGV
import magnetic_sensor_AGV
import magnetic_sensor_2_AGV
import RFID_AGV
import DRIVER_AUTO_AGV
import pallet_AGV

# =====================================================================
# 1. CẤU HÌNH CỔNG GIAO TIẾP RS485
# =====================================================================
COM_SENSORS = "COM7"   # Cổng RS485 cho 2 Cảm biến từ (ID 20, ID 87) + 1 RFID (ID 15)
COM_DRIVER = "COM8"    # Cổng RS485 riêng cho Driver động cơ (ID 10)
BAUDRATE = 115200

SENSOR_TRUOC_ID = 20
SENSOR_SAU_ID = 87

# =====================================================================
# 2. CẤU HÌNH VẬN TỐC & KỊCH BẢN THẺ RFID 20092004 (LÙI LIÊN TỤC THEO LINE + ĐUÔI XE QUÉT CUA 90°)
# =====================================================================
VAN_TOC_TOI_DA = 30.0            # Giới hạn vận tốc tối đa của xe: 30.0 cm/s
VAN_TOC_DI_THANG = 30.0          # Vận tốc dài khi đi thẳng chiều TIẾN (cm/s)
VAN_TOC_GIAM_TOC = 20.0          # Vận tốc dài sau khi quét thẻ giảm tốc (00000001/02/04/05/10) (cm/s)
VAN_TOC_VAO_CUA = 7.0            # Vận tốc dài khi lệch lớn / vào cua (cm/s) giúp thu hồi tâm êm
GIAM_TOC_TUDONG_KHI_CUA = True   # Tự động giảm tốc mượt về 7.0 cm/s khi |error| lớn (> 18mm)
THOI_GIAN_KHOI_HANH_EM = 1.0     # Tăng tốc êm từ 5cm/s -> tốc độ mục tiêu trong 1.0s đầu

# Cấu hình kịch bản đặc biệt khi quét được thẻ 20092004:        
#   Quét thẻ 20092004 -> Dừng êm 0.5s -> Chuyển sang LÙI LIÊN TỤC THEO LINE bằng PID
#   (Cảm biến đuôi xe ID 87 đảm nhận dẫn hướng chính + quét & xoay góc cua 90°)
TAG_LUI_THEO_LINE = "20092004"
TAG_LUI_1M_QUEO_TRAI = TAG_LUI_THEO_LINE  # Giữ tương thích tên biến cũ
QUANG_DUONG_LUI_CM = 100.0       # Giữ tương thích tham số CLI cũ (không còn giới hạn lùi 1m)
VAN_TOC_LUI_CM_S = 20.0          # Vận tốc lùi liên tục theo line (cm/s)
VAN_TOC_BANH_QUEO_CM_S = 14.0    # Vận tốc bánh ngoài khi xoay góc cua 90 độ (14 cm/s -> tâm xe 7.0 cm/s)
# Thời gian xoay 90 độ (1 bánh dừng = 0, 1 bánh chạy cung 90° bán kính L=58cm -> S = 58*pi/2 = 91.11cm):
THOI_GIAN_QUEO_TRAI_90_GIAY = round(
    (DRIVER_AUTO_AGV.KHOANG_CACH_2_BANH * (math.pi / 2.0)) / VAN_TOC_BANH_QUEO_CM_S, 2
)  # ~6.51 giây ở V_bánh=14cm/s (tâm xe 7.0cm/s; có thể chỉnh bằng --turn-time)
THOI_GIAN_PHANH_CHUYEN_BUOC = 0.50  # Dừng êm 0.5s trước khi đảo chiều Tiến <-> Lùi
BAT_LINE_SOM_KHI_QUEO_90 = True     # Sau khi đã quay >= 65% góc 90°, nếu cảm biến dẫn hướng bắt được tâm line mới thì vào line luôn
TY_LE_GOC_TOI_THIEU_BAT_LINE = 0.65

# =====================================================================
# 2B. CẤU HÌNH TỐI ƯU QUÉT LINE TỪ & XỬ LÝ GÓC CUA 90 ĐỘ / NGÃ BA (TIẾN: ĐẦU ID 20 | LÙI: ĐUÔI ID 87)
# =====================================================================
# - Khi ĐI TIẾN: Cảm biến ĐẦU XE (ID 20) phát hiện line vuông góc (Trái/Phải) -> tiến thêm -> xoay 90°.
# - Khi ĐI LÙI (sau thẻ 20092004 / rời trạm 13032004 tìm ngã ba): Cảm biến ĐUÔI XE (ID 87) đảm nhận.
BAT_CHE_DO_CUA_90_TU_DONG = True
QUANG_DUONG_TIEN_TRUOC_KHI_CUA_90_CM = 14.0  # Quãng đường tiến thêm khi đầu xe (ID 20) phát hiện góc 90° (cm)
QUANG_DUONG_LUI_TRUOC_KHI_CUA_90_CM = 14.0   # Quãng đường lùi thêm khi đuôi xe (ID 87) phát hiện góc 90° / ngã ba (cm)
VAN_TOC_TIEN_GOC_90_CM_S = 7.0               # Vận tốc đi thẳng vào tâm góc cua 90° (cm/s)
VAN_TOC_LUI_TIM_NGA_BA_CM_S = 10.0           # Vận tốc lùi bám line tìm ngã ba bằng cảm biến đuôi ID 87 sau trạm 13032004 (cm/s)
SO_MAT_HALL_TOI_THIEU_NGA_BA = 10            # Ngã ba (chữ T) phủ đồng thời cả 2 nửa cảm biến ID 87 (>= 10 mắt liền mạch)
SO_MAT_MOI_BEN_NGA_BA = 3                    # Mỗi nửa Trái/Phải đều phải có >= 3 mắt sáng để phân biệt ngã ba với góc cua 90°
DO_RONG_TOI_THIEU_NGA_BA_MM = 90.0           # Bề rộng tối thiểu của vạch ngang ngã ba (mm)
SO_KHUNG_XAC_NHAN_NGA_BA = 2                 # Xác nhận liên tiếp 2 khung hình ngã ba chống nhiễu
HUONG_XOAY_DUOI_NGA_BA_VE_HOME = "TRAI"      # Xoay đuôi sang TRÁI (về nhánh cũ 00000005) để đầu xe hướng sang nhánh mới 00000010 về HOME
THOI_GIAN_PHANH_TRUOC_XOAY_90 = 0.35         # Dừng êm 0.35s tại tâm góc cua triệt quán tính trước khi xoay 90°
SO_MAT_HALL_TOI_THIEU_GOC_90 = 7             # Tổng số mắt Hall sáng liền mạch & cùng cực từ tối thiểu ở góc cua 90° (thực tế: 8..11 mắt)
SO_MAT_MOT_BEN_TOI_THIEU_GOC_90 = 6          # Số mắt sáng liền mạch tối thiểu ở nửa Trái (S9..S16) hoặc nửa Phải (S1..S8)
CHENH_LECH_MAT_GOC_90 = 3                    # Độ bất đối xứng tối thiểu giữa 2 nửa (tránh kích nhầm ở ngã tư + đối xứng)
DO_RONG_TOI_THIEU_GOC_90_MM = 60.0           # Bề rộng phủ mắt Hall liền mạch tối thiểu (mm) của vạch vuông góc 90°
DO_LECH_TAM_TOI_THIEU_GOC_90_MM = 15.0       # Tâm từ trường thực |pos_true| phải dịch về đúng phía cua >= 15mm (chặn kích nhầm khi xe đang ở tâm 0mm)
SO_KHUNG_XAC_NHAN_GOC_90 = 2                 # Xác nhận liên tiếp 2 khung hình để chống nhiễu 1 mẫu
THOI_GIAN_COOLDOWN_SAU_CUA_90 = 2.5          # Thời gian chờ (giây) sau khi cua 90° xong mới quét góc 90° kế tiếp
DAO_CHIEU_HUONG_CUA_90 = False               # Đặt True nếu muốn đảo ngược quy ước Trái/Phải ở góc cua 90°
DAO_CHIEU_LAI_KHI_LUI = False                # Dự phòng: đặt True nếu muốn đảo chiều đánh lái PID khi lùi (mặc định khớp ID 87 quay 180°)
DAO_CHIEU_GOC_90_KHI_LUI = False             # Dự phòng: đặt True nếu muốn đảo hướng Trái/Phải cua 90° riêng khi lùi
CHU_KY_DOC_CAM_BIEN_SAU = 2                  # Ưu tiên quét cảm biến dẫn hướng chính mỗi vòng (cảm biến phụ đọc mỗi 2 vòng -> tăng ~2x Hz!)

SO_THE_MUC_TIEU = 3              # Gặp đủ 3 thẻ trạm thường thì dừng hẳn xe
THOI_GIAN_DUNG_MOI_THE = 10.0    # Khi gặp các thẻ trạm khác thì dừng xe 10.0 giây rồi chạy lại
THOI_GIAN_ROI_THE_TOI_THIEU = 2.0  # Thời gian chạy thoát khỏi thẻ trước khi nhận lại cùng ID (giây)

QUANG_DUONG_MUC_TIEU_CM = 0.0    # 0.0 = Không giới hạn quãng đường
THOI_GIAN_GIAM_TOC_DUNG = 3.0    # Thời gian giảm tốc từ từ nếu dùng giới hạn quãng đường (giây)

# =====================================================================
# 3. BỘ THÔNG SỐ PID TỐI ƯU CHO VẬN TỐC 20 CM/S (ĐIỂM VÀNG TỪ CÁC LƯỢT CHẠY)
# =====================================================================
KP = 0.0035            # Hệ số Tỷ lệ tối ưu cho 20cm/s (rad/s trên mỗi mm lệch)
KI = 0.00020           # Hệ số Tích phân tối ưu cho 20cm/s (khử sai số xác lập, chống windup)
KD = 0.00135           # Hệ số Vi phân tối ưu cho 20cm/s (dập dao động / phanh góc mượt)

W_MAX = 0.24           # Giới hạn tốc độ góc tối đa ở V=20cm             /s (rad/s)
I_MAX = 0.035          # Giới hạn chống bão hòa tích phân Anti-Windup (rad/s)
DEADBAND_MM = 1.5      # Vùng chết quanh tâm (±1.5 mm)
ALPHA_LOC_D = 0.65     # Hệ số lọc thông thấp khâu D

# Trọng số ưu tiên mũi xe (ID 20) dẫn hướng chính khi tiến
TRONG_SO_TRUOC = 0.80
TRONG_SO_SAU = 0.20

DAO_CHIEU_LAI = False

LINE_LOSS_HOLD_SEC = 1.50
DUNG_XE_KHI_MAT_LINE_LAU = False
THOI_GIAN_DUNG_MAT_LINE = 4.0

TARGET_LOOP_HZ = 65.0
RFID_POLL_INTERVAL = 0.10  # Đọc thẻ RFID tốc độ 10Hz (~100ms/lần) để bắt nhạy 100% thẻ khi xe chạy
HISTORY_LEN = 350          # Lưu ~10 giây dữ liệu trên đồ thị thời gian thực
HALL_POSITIONS_MM = [-75.0 + 10.0 * i for i in range(16)]

LOG_TXT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pid_log.txt")
LOG_CSV_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pid_log.csv")


class BoDieuKhienPIDBamLine:
    """Bộ điều khiển PID chuyên dụng cho AGV bám vạch từ Hinson CNS-MGS-160N."""

    def __init__(
        self,
        kp: float = KP,
        ki: float = KI,
        kd: float = KD,
        w_max: float = W_MAX,
        i_max: float = I_MAX,
        deadband_mm: float = DEADBAND_MM,
        alpha_d: float = ALPHA_LOC_D,
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.w_max = w_max
        self.i_max = i_max
        self.deadband_mm = deadband_mm
        self.alpha_d = alpha_d

        self.integral = 0.0
        self.prev_error = None
        self.prev_mode = None
        self.d_filtered = 0.0
        self.last_t = None

        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0
        self.w_out = 0.0
        self.de_dt = 0.0

    def reset(self, now: float = None):
        self.integral = 0.0
        self.prev_error = None
        self.prev_mode = None
        self.d_filtered = 0.0
        self.last_t = now
        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0
        self.w_out = 0.0
        self.de_dt = 0.0

    def cap_nhat(
        self,
        error_mm: float,
        now: float = None,
        on_line: bool = True,
        sensor_mode: str = "2_CAM_BIEN",
    ) -> float:
        if now is None:
            now = time.perf_counter()

        if self.last_t is None:
            dt = 0.018
        else:
            dt = max(0.003, min(0.10, now - self.last_t))
        self.last_t = now

        if abs(error_mm) <= self.deadband_mm:
            e_eff = 0.0
        else:
            e_eff = (
                error_mm - math.copysign(self.deadband_mm, error_mm)
                if self.deadband_mm > 0
                else error_mm
            )

        # 1. Khâu Tỷ lệ (P) thích nghi hai vùng (Dual-Zone Gain Scheduling):
        if abs(e_eff) <= 10.0:
            kp_eff = self.kp * (0.80 + 0.20 * (abs(e_eff) / 10.0))
        else:
            kp_eff = self.kp
        self.p_term = kp_eff * e_eff

        # 2. Khâu Vi phân (D) có lọc thông thấp & chống gai đạo hàm khi chuyển mode cảm biến
        if self.prev_error is None or (self.prev_mode is not None and sensor_mode != self.prev_mode):
            raw_de_dt = 0.0
        else:
            raw_de_dt = (error_mm - self.prev_error) / dt
            raw_de_dt = max(-140.0, min(140.0, raw_de_dt))

        self.prev_error = error_mm
        self.prev_mode = sensor_mode

        self.d_filtered = (self.alpha_d * self.d_filtered) + (
            (1.0 - self.alpha_d) * raw_de_dt
        )
        self.de_dt = self.d_filtered
        self.d_term = self.kd * self.d_filtered if on_line else 0.0

        # 3. Khâu Tích phân (I) có chống bão hòa (Anti-Windup) & xả tức thời khi đổi dấu qua tâm
        if not on_line or e_eff == 0.0:
            self.integral *= 0.80
        else:
            if (error_mm * self.integral) < 0.0:
                self.integral = 0.0
            self.integral += e_eff * dt

        if self.ki > 0.0:
            max_int = self.i_max / self.ki
            self.integral = max(-max_int, min(max_int, self.integral))
            self.i_term = self.ki * self.integral
        else:
            self.i_term = 0.0

        # 4. Tổng hợp ngõ ra tốc độ góc W_pid (rad/s)
        w_raw = self.p_term + self.i_term + self.d_term
        self.w_out = max(-self.w_max, min(self.w_max, w_raw))
        return self.w_out


_last_valid_tr_mm = 0.0
_last_valid_tr_time = 0.0


def dieu_khien_lui_tra_pallet(ser_sensors, pid, dao_chieu):
    """Đọc mới ID 87 mỗi lần cập nhật hai bánh, theo quy ước lái chiều lùi."""
    first = True

    def rpm(speed):
        nonlocal first
        if first:
            modbus_rs485_AGV.lay_bo_loc_slave(SENSOR_SAU_ID).reset()
            pid.reset()
            first = False
        error = magnetic_sensor_2_AGV.doc_cam_bien_sau(ser_sensors, SENSOR_SAU_ID)
        info = modbus_rs485_AGV.lay_chi_tiet_slave(SENSOR_SAU_ID)
        if error is None or not info or not info["mask"]:
            raise RuntimeError("Mất line hoặc mất phản hồi cảm biến đuôi ID 87 khi lùi trả pallet")
        w = pid.cap_nhat(error, sensor_mode="DUOI_LUI")
        return DRIVER_AUTO_AGV.tinh_rpm_pid(speed, w, dao_chieu_lai=(not dao_chieu) ^ DAO_CHIEU_LAI_KHI_LUI)

    return rpm


def tinh_sai_so_hop_luc(
    e_truoc,
    e_sau,
    mask_tr: int,
    mask_sa: int,
    w_tr: float,
    w_sa: float,
    last_active_error: float,
    last_active_time: float,
    now: float,
):
    global _last_valid_tr_mm, _last_valid_tr_time

    tr_has_line = (e_truoc is not None) and (mask_tr > 0 or abs(e_truoc) >= 1.0)
    sa_has_line = (e_sau is not None) and (mask_sa > 0 or abs(e_sau) >= 1.0)

    if tr_has_line:
        _last_valid_tr_mm = float(e_truoc)
        _last_valid_tr_time = now

    if tr_has_line and sa_has_line:
        e_tr_f = float(e_truoc)
        e_sa_f = float(e_sau)
        if (e_tr_f * e_sa_f) < 0.0 and abs(e_sa_f) > 20.0:
            e_sa_clamped = math.copysign(min(abs(e_sa_f), 10.0), e_sa_f)
            err = (w_tr * e_tr_f) + (w_sa * e_sa_clamped)
        else:
            err = (w_tr * e_tr_f) + (w_sa * e_sa_f)
        return round(err, 2), True, "2_CAM_BIEN", err, now
    elif tr_has_line:
        err = float(e_truoc)
        return round(err, 2), True, "CHI_TRUOC", err, now
    elif sa_has_line:
        e_sa_f = float(e_sau)
        if (
            abs(_last_valid_tr_mm) >= 38.0
            and (now - _last_valid_tr_time) <= 1.20
            and (_last_valid_tr_mm * e_sa_f) < 0.0
        ):
            return round(_last_valid_tr_mm, 2), False, "GIU_HUONG_MUI_XE", _last_valid_tr_mm, last_active_time
        return round(e_sa_f, 2), True, "CHI_SAU", e_sa_f, now
    else:
        dt_lost = now - last_active_time
        if abs(last_active_error) >= 28.0 and dt_lost <= LINE_LOSS_HOLD_SEC:
            return round(last_active_error, 2), False, "GIU_HUONG_TIM_LINE", last_active_error, last_active_time
        return 0.0, False, "MAT_LINE", last_active_error, last_active_time


def phat_hien_goc_cua_90_cam_bien(
    info_cb,
    dao_chieu_huong: bool = False,
    so_mat_toi_thieu: int = SO_MAT_HALL_TOI_THIEU_GOC_90,
    so_mat_mot_ben: int = SO_MAT_MOT_BEN_TOI_THIEU_GOC_90,
    chenh_lech_toi_thieu: int = CHENH_LECH_MAT_GOC_90,
    do_rong_toi_thieu_mm: float = DO_RONG_TOI_THIEU_GOC_90_MM,
):
    """
    Phân tích 16 mắt cảm biến Hall (S1..S16, -75..+75mm) của cảm biến từ đang dẫn hướng
    (Đầu xe ID 20 khi đi TIẾN, hoặc Đuôi xe ID 87 khi đi LÙI) để phát hiện line vuông góc
    (góc cua 90°) nằm bên TRÁI hay bên PHẢI theo chiều di chuyển.

    Quy ước vật lý đã kiểm chứng thực tế từ log chạy xe AGV:
      - Đầu xe ID 20 (chiều TIẾN) và Đuôi xe ID 87 (lắp xoay 180° hướng ra đuôi, chiều LÙI)
        đều có cùng quy ước theo CHIỀU DI CHUYỂN:
        + Nửa dương S9..S16 (+5..+75mm, hall_bits[8:16]) : Bên TRÁI theo chiều di chuyển ("TRAI")
        + Nửa âm    S1..S8  (-75..-5mm, hall_bits[0:8])  : Bên PHẢI theo chiều di chuyển ("PHAI")

    Điều kiện phân biệt góc cua 90° với lệch mép line thẳng thông thường:
      - Line thẳng bị lệch mép chỉ sáng 2..4 mắt Hall (bề rộng 10..40mm) và không nối từ tâm ra mép.
      - Line vuông góc 90° trải dài từ vùng tâm (S6..S11) ra tận mép ngoài (S1..S3 hoặc S14..S16):
        tổng mắt sáng >= 6, một bên >= 5 mắt, chênh lệch 2 bên >= 3 mắt, bề rộng phủ >= 50mm.

    Trả về: (huong, mo_ta) với huong in ("TRAI", "PHAI", "").
    """
    if not info_cb:
        return "", ""

    bits = info_cb.get("hall_bits")
    if not bits or len(bits) != 16:
        return "", ""

    # 1. Tìm dải mắt Hall LIỀN MẠCH dài nhất (0 khe hở 0 ở giữa):
    #    - Góc cua 90° thực tế luôn tạo 1 dải băng từ LIỀN NHAU từ vùng tâm ra tận mép ngoài
    #      (VD thực tế từ log: 11111111|10000000 dài 9 mắt hoặc 00000000|11111111 dài 8 mắt).
    #    - Cảm biến đuôi ID 87 thường có thùy nhiễu phụ ở xa (M6/M7 tạo 2 cụm tách rời kiểu 11000111|10000000):
    #      kiểm tra dải liền mạch sẽ LOẠI BỎ 100% lỗi kích hoạt cua 90° giả trên đoạn thẳng!
    best_start = -1
    best_end = -1
    best_len = 0
    cur_start = -1
    for idx, b in enumerate(bits):
        if b == 1:
            if cur_start < 0:
                cur_start = idx
            cur_len = idx - cur_start + 1
            if cur_len > best_len:
                best_len = cur_len
                best_start = cur_start
                best_end = idx
        else:
            cur_start = -1

    run_span_mm = (best_end - best_start) * 10.0 if best_len >= 2 else 0.0
    if best_len < so_mat_toi_thieu or run_span_mm < do_rong_toi_thieu_mm:
        return "", ""

    # 2. Kiểm tra số mắt CÙNG CỰC TỪ (loại trừ trường hợp thùy nhiễu ngược cực fringe lobe dính sát vạch thẳng ở ID 87):
    pts_same_pole = info_cb.get("pts_same_pole")
    if pts_same_pole is not None and pts_same_pole < so_mat_toi_thieu:
        return "", ""

    # 3. Chính dải liền mạch này phải đi sâu vào vùng tâm (S7..S10: idx 6..9, -15..+15mm)
    #    và kéo dài ra tận mép ngoài (S1..S3 hoặc S14..S16) -> loại trừ hoàn toàn dải nhiễu mép S1..S6!
    co_vung_tam = (best_start <= 9) and (best_end >= 6)
    if not co_vung_tam:
        return "", ""

    mep_am = best_start <= 2       # Dải liền mạch chạm S1, S2 hoặc S3 (-75..-55mm)
    mep_duong = best_end >= 13     # Dải liền mạch chạm S14, S15 hoặc S16 (+55..+75mm)

    neg_in_run = max(0, min(7, best_end) - best_start + 1) if best_start <= 7 else 0
    pos_in_run = max(0, best_end - max(8, best_start) + 1) if best_end >= 8 else 0

    # 4. Xác nhận tâm từ trường thực (pos_true) cũng phải dịch chuyển về ĐÚNG phía cua (>= 15mm)
    #    (Khi đi thẳng trên line, dù Hall có thùy nhiễu dính cạnh thì pos_true vẫn ở quanh 0mm!)
    pos_true = info_cb.get("pos_true")

    huong = ""
    if (
        pos_in_run >= so_mat_mot_ben
        and (pos_in_run - neg_in_run) >= chenh_lech_toi_thieu
        and mep_duong
        and (pos_true is None or pos_true >= DO_LECH_TAM_TOI_THIEU_GOC_90_MM)
    ):
        huong = "TRAI"
    elif (
        neg_in_run >= so_mat_mot_ben
        and (neg_in_run - pos_in_run) >= chenh_lech_toi_thieu
        and mep_am
        and (pos_true is None or pos_true <= -DO_LECH_TAM_TOI_THIEU_GOC_90_MM)
    ):
        huong = "PHAI"

    if not huong:
        return "", ""

    if dao_chieu_huong:
        huong = "PHAI" if huong == "TRAI" else "TRAI"

    bits_str = "".join(str(b) for b in bits[0:8]) + "|" + "".join(str(b) for b in bits[8:16])
    pts_note = f", CùngCực={pts_same_pole}" if pts_same_pole is not None else ""
    mo_ta = (
        f"Hall[{bits_str}] (LiềnMạch={best_len}[S{best_start+1}..S{best_end+1}], "
        f"Phải/Âm={neg_in_run}, Trái/Dương={pos_in_run}, Rộng={run_span_mm:.0f}mm{pts_note})"
    )
    return huong, mo_ta


# Giữ tên hàm cũ để tương thích ngược
phat_hien_goc_cua_90_dau_xe = phat_hien_goc_cua_90_cam_bien


def phat_hien_nga_ba_cam_bien(
    info_cb,
    so_mat_toi_thieu: int = SO_MAT_HALL_TOI_THIEU_NGA_BA,
    so_mat_moi_ben: int = SO_MAT_MOI_BEN_NGA_BA,
    do_rong_toi_thieu_mm: float = DO_RONG_TOI_THIEU_NGA_BA_MM,
):
    """
    Phát hiện NGÃ BA (vạch ngang chữ T cắt ngang cả 2 nửa Trái và Phải của cảm biến từ 16 mắt,
    dùng cho cảm biến đuôi ID 87 khi lùi rời trạm 13032004).
    Trả về: (co_nga_ba: bool, mo_ta: str).
    """
    if not info_cb:
        return False, ""

    bits = info_cb.get("hall_bits")
    if not bits or len(bits) != 16:
        return False, ""

    best_start = -1
    best_end = -1
    best_len = 0
    cur_start = -1
    for idx, b in enumerate(bits):
        if b == 1:
            if cur_start < 0:
                cur_start = idx
            cur_len = idx - cur_start + 1
            if cur_len > best_len:
                best_len = cur_len
                best_start = cur_start
                best_end = idx
        else:
            cur_start = -1

    run_span_mm = (best_end - best_start) * 10.0 if best_len >= 2 else 0.0
    if best_len < so_mat_toi_thieu or run_span_mm < do_rong_toi_thieu_mm:
        return False, ""

    pts_same_pole = info_cb.get("pts_same_pole")
    if pts_same_pole is not None and pts_same_pole < so_mat_toi_thieu:
        return False, ""

    co_vung_tam = (best_start <= 9) and (best_end >= 6)
    if not co_vung_tam:
        return False, ""

    neg_in_run = max(0, min(7, best_end) - best_start + 1) if best_start <= 7 else 0
    pos_in_run = max(0, best_end - max(8, best_start) + 1) if best_end >= 8 else 0
    if neg_in_run < so_mat_moi_ben or pos_in_run < so_mat_moi_ben:
        return False, ""

    bits_str = "".join(str(b) for b in bits[0:8]) + "|" + "".join(str(b) for b in bits[8:16])
    pts_note = f", CùngCực={pts_same_pole}" if pts_same_pole is not None else ""
    mo_ta = (
        f"Hall[{bits_str}] (NgãBa LiềnMạch={best_len}[S{best_start+1}..S{best_end+1}], "
        f"Phải/Âm={neg_in_run}, Trái/Dương={pos_in_run}, Rộng={run_span_mm:.0f}mm{pts_note})"
    )
    return True, mo_ta


class BoVanHanhAGVPID:
    """
    Quản lý vòng lặp đọc Cảm biến từ + RFID + tính PID + điều khiển Driver ở luồng nền tốc độ cao,
    đồng thời cung cấp dữ liệu thread-safe cho giao diện Matplotlib thời gian thực.
    """

    def __init__(
        self,
        ser_sensors,
        ser_driver,
        bo_driver,
        kp,
        ki,
        kd,
        v_thang,
        v_cua,
        quang_duong_muc_tieu,
        thoi_gian_giam_toc,
        w_max_val,
        deadband_val,
        dao_chieu,
        so_the_muc_tieu=SO_THE_MUC_TIEU,
        thoi_gian_dung_the=THOI_GIAN_DUNG_MOI_THE,
        quang_duong_lui_cm=QUANG_DUONG_LUI_CM,
        v_lui=VAN_TOC_LUI_CM_S,
        v_queo=VAN_TOC_BANH_QUEO_CM_S,
        thoi_gian_queo_90=THOI_GIAN_QUEO_TRAI_90_GIAY,
        bat_cua_90=BAT_CHE_DO_CUA_90_TU_DONG,
        quang_duong_tien_goc_90_cm=QUANG_DUONG_TIEN_TRUOC_KHI_CUA_90_CM,
        quang_duong_lui_goc_90_cm=QUANG_DUONG_LUI_TRUOC_KHI_CUA_90_CM,
        v_tien_goc_90=VAN_TOC_TIEN_GOC_90_CM_S,
        dao_chieu_goc_90=DAO_CHIEU_HUONG_CUA_90,
        dry_run=False,
        com_driver=COM_DRIVER,
        station=None,
    ):
        self.ser_sensors = ser_sensors
        self.ser_driver = ser_driver
        self.bo_driver = bo_driver
        self.dry_run = dry_run
        self.com_driver = com_driver
        self.station = station
        self.fault = None

        self.kp_val = kp
        self.ki_val = ki
        self.kd_val = kd
        self.v_thang = v_thang
        self.v_cua = v_cua
        self.quang_duong_muc_tieu = quang_duong_muc_tieu
        self.thoi_gian_giam_toc = thoi_gian_giam_toc
        self.w_max_val = w_max_val
        self.deadband_val = deadband_val
        self.dao_chieu = dao_chieu
        self.so_the_muc_tieu = max(1, int(so_the_muc_tieu))
        self.thoi_gian_dung_the = max(0.5, float(thoi_gian_dung_the))

        # Thông số kịch bản thẻ 20092004: Lùi 1m -> Quẹo trái 90 độ -> Đi tiếp theo line
        self.quang_duong_lui_cm = max(10.0, float(quang_duong_lui_cm))
        self.v_lui = min(VAN_TOC_TOI_DA, max(1.0, float(v_lui)))
        self.v_queo = min(20.0, max(2.0, float(v_queo)))
        self.thoi_gian_queo_90 = max(0.5, float(thoi_gian_queo_90))

        # Thông số tự động phát hiện & cua góc 90 độ (Tiến: Đầu ID 20 | Lùi: Đuôi ID 87)
        self.bat_cua_90 = bool(bat_cua_90)
        self.quang_duong_tien_goc_90_cm = max(5.0, float(quang_duong_tien_goc_90_cm))
        self.quang_duong_lui_goc_90_cm = max(5.0, float(quang_duong_lui_goc_90_cm))
        self.v_tien_goc_90 = min(VAN_TOC_TOI_DA, max(2.0, float(v_tien_goc_90)))
        self.dao_chieu_goc_90 = bool(dao_chieu_goc_90)

        self.pid = BoDieuKhienPIDBamLine(
            kp=kp,
            ki=ki,
            kd=kd,
            w_max=w_max_val,
            i_max=I_MAX,
            deadband_mm=deadband_val,
            alpha_d=ALPHA_LOC_D,
        )

        self.lock = threading.Lock()
        self.running = False
        self.thread = None
        self.da_hoan_tat_5m = False
        self.da_hoan_tat_3_the = False

        # Bộ đệm lịch sử để vẽ đồ thị Matplotlib thời gian thực
        self.t_buf = collections.deque(maxlen=HISTORY_LEN)
        self.e_tr_buf = collections.deque(maxlen=HISTORY_LEN)
        self.e_sa_buf = collections.deque(maxlen=HISTORY_LEN)
        self.e_pid_buf = collections.deque(maxlen=HISTORY_LEN)
        self.rpm_2006_buf = collections.deque(maxlen=HISTORY_LEN)
        self.rpm_2007_buf = collections.deque(maxlen=HISTORY_LEN)
        self.p_buf = collections.deque(maxlen=HISTORY_LEN)
        self.i_buf = collections.deque(maxlen=HISTORY_LEN)
        self.d_buf = collections.deque(maxlen=HISTORY_LEN)
        self.w_buf = collections.deque(maxlen=HISTORY_LEN)

        # Trạng thái tức thời hiển thị lên GUI
        self.cur_hz = 0.0
        self.cur_dist_cm = 0.0
        self.cur_v_cm_s = 0.0
        self.cur_e_tr = 0.0
        self.cur_e_sa = 0.0
        self.cur_e_pid = 0.0
        self.cur_de_dt = 0.0
        self.cur_p = 0.0
        self.cur_i = 0.0
        self.cur_d = 0.0
        self.cur_w = 0.0
        self.cur_rpm_2006 = 0
        self.cur_rpm_2007 = 0
        self.cur_trang_thai = "ĐANG KHỞI ĐỘNG..."
        self.cur_mode = "2_CAM_BIEN"
        self.cur_tag = "CHƯA GẶP THẺ"
        self.so_the_da_gap = 0
        self.danh_sach_the_da_gap = []  # List[(stt, tag_id, rel_t, dist_cm)]
        self.dang_dung_tai_the = False
        self.thoi_gian_con_lai_dung_the = 0.0
        self.che_do_20092004 = ""
        self.tien_do_20092004 = ""
        self.chieu_chay_lui = False
        self.che_do_goc_90 = ""
        self.huong_cua_90 = ""
        self.tien_do_goc_90 = ""
        self.so_goc_90_da_cua = 0
        self.driver_connected = (self.bo_driver is not None) or self.dry_run

        # Thống kê phiên chạy
        self.t_start = time.perf_counter()
        self.tong_mau_pid = 0
        self.tong_abs_e = 0.0
        self.tong_sq_e = 0.0
        self.max_abs_e = 0.0
        self.so_lan_doi_dau = 0
        self.mau_bam_tam = 0
        self.mau_lech_vua = 0
        self.mau_lech_nang = 0
        self.mau_mat_line = 0
        self.max_overshoot_after_cross = 0.0

        self.f_txt = open(LOG_TXT_PATH, mode="w", encoding="utf-8", buffering=1)
        self.f_csv = open(LOG_CSV_PATH, mode="w", encoding="utf-8", newline="", buffering=1)
        self.csv_writer = csv.writer(self.f_csv)
        self.csv_writer.writerow([
            "time_s",
            "hz",
            "dist_cm",
            "e_truoc_mm",
            "raw_truoc_mm",
            "mask_truoc",
            "e_sau_mm",
            "raw_sau_mm",
            "mask_sau",
            "error_pid_mm",
            "de_dt_mm_s",
            "P_rad_s",
            "I_rad_s",
            "D_rad_s",
            "W_pid_rad_s",
            "v_cm_s",
            "rpm_2006",
            "rpm_2007",
            "mode",
            "rfid_tag",
            "tag_count",
        ])

        mission = "HOME → RUN → lấy pallet → trả pallet → dừng" if station else "Thẻ 20092004 → lùi theo line"
        header_info = (
            "=" * 118 + "\n"
            f"PHIÊN CHẠY AGV BÁM LINE 2 CHIỀU PID + GÓC CUA 90° TỰ ĐỘNG (TIẾN: ĐẦU ID 20 | LÙI: ĐUÔI ID 87) + RFID - {time.strftime('%Y-%m-%d %H:%M:%S')}\n"
            f"Thông số PID : KP={kp:.5f} | KI={ki:.5f} | KD={kd:.5f} | W_MAX={w_max_val:.2f} rad/s | Deadband=±{deadband_val:.1f} mm\n"
            f"Góc cua 90°  : {'BẬT' if self.bat_cua_90 else 'TẮT'} | Tiến thêm {self.quang_duong_tien_goc_90_cm*10:.0f}mm (ID 20) / Lùi thêm {self.quang_duong_lui_goc_90_cm*10:.0f}mm (ID 87) @ {self.v_tien_goc_90:.1f}cm/s -> Xoay 90° | Ngưỡng Hall: >= {SO_MAT_HALL_TOI_THIEU_GOC_90} mắt\n"
            f"{mission}\n"
            f"File Log     : {LOG_TXT_PATH}\n"
            f"File CSV     : {LOG_CSV_PATH}\n"
            + "=" * 118
        )
        print(header_info)
        self.f_txt.write(header_info + "\n")

    def bat_dau(self):
        self.running = True
        self.t_start = time.perf_counter()
        self.thread = threading.Thread(target=self._van_hanh, daemon=True)
        self.thread.start()

    def _bao_tram(self, message):
        with self.lock:
            self.cur_trang_thai = message
        print(f"[AGV] {message}", flush=True)
        self.f_txt.write(f"[AGV] {message}\n")

    def _van_hanh(self):
        try:
            self._vong_lap_chinh()
        except Exception as exc:
            if self.running:
                self.fault = str(exc)
                self._bao_tram(f"DỪNG XE | {exc}")
        finally:
            try:
                if self.bo_driver:
                    self.bo_driver.dung_khan_cap()
                if self.station and self.station.lift:
                    self.station.lift.stop()
            finally:
                self.running = False

    def dung_va_luu_log(self):
        self.running = False
        if self.thread is not None and self.thread.is_alive():
            self.thread.join()

        if self.bo_driver is not None:
            self.bo_driver.dung_khan_cap()
        elif self.ser_driver is not None:
            DRIVER_AUTO_AGV.dung_xe(self.ser_driver)

        total_Duration = max(0.001, time.perf_counter() - self.t_start)
        mae = (self.tong_abs_e / self.tong_mau_pid) if self.tong_mau_pid > 0 else 0.0
        rmse = math.sqrt(self.tong_sq_e / self.tong_mau_pid) if self.tong_mau_pid > 0 else 0.0
        pct_tam = (self.mau_bam_tam * 100.0 / self.tong_mau_pid) if self.tong_mau_pid > 0 else 0.0
        pct_vua = (self.mau_lech_vua * 100.0 / self.tong_mau_pid) if self.tong_mau_pid > 0 else 0.0
        pct_nang = (self.mau_lech_nang * 100.0 / self.tong_mau_pid) if self.tong_mau_pid > 0 else 0.0
        osc_per_min = (self.so_lan_doi_dau * 60.0 / total_Duration) if total_Duration > 0 else 0.0

        goi_y = []
        if self.tong_mau_pid < 10:
            goi_y.append("Chưa có đủ dữ liệu cảm biến trên vạch từ (hãy đặt xe lên line từ để thu thập log).")
        else:
            if self.so_lan_doi_dau >= 6 and self.max_overshoot_after_cross >= 18.0:
                goi_y.append(
                    f"Xe có hiện tượng dao động / vọt lố qua tâm ({self.so_lan_doi_dau} lần đổi dấu, biên độ lố {self.max_overshoot_after_cross:.1f}mm) -> Nên GIẢM KP xuống ~{self.kp_val*0.8:.4f} hoặc TĂNG KD lên ~{self.kd_val*1.4:.4f}."
                )
            if pct_nang > 25.0 and self.so_lan_doi_dau <= 2:
                goi_y.append(
                    f"Xe phản ứng hơi yếu khi lệch lớn (tỷ lệ |e|>30mm chiếm {pct_nang:.1f}%, ít đổi dấu) -> Nên TĂNG KP lên ~{self.kp_val*1.25:.4f}."
                )
            if mae <= 8.0 and pct_tam >= 75.0:
                goi_y.append("Độ bám tâm rất tốt (MAE <= 8mm, trên 75% thời gian nằm trong vùng ±10mm)!")
            if not goi_y:
                goi_y.append("Hệ thống phản ứng cân bằng. Hãy gửi/đọc pid_log.txt để tinh chỉnh sâu hơn theo từng khúc cua.")

        if self.danh_sach_the_da_gap:
            chuoi_the_log = " | ".join(
                f"Thẻ #{stt}: ID={tid} (t={t_gap:.1f}s, S={s_gap:.1f}cm)"
                for stt, tid, t_gap, s_gap in self.danh_sach_the_da_gap
            )
        else:
            chuoi_the_log = "Chưa gặp thẻ RFID nào"

        summary_text = (
            "\n" + "=" * 118 + "\n"
            "BẢNG TỔNG KẾT HÀNH TRÌNH PID + ĐỌC THẺ RFID (TỰ ĐỘNG LƯU VÀO pid_log.txt)\n"
            + "-" * 118 + "\n"
            f"  - Thời gian & Quãng đường: {total_Duration:.2f} giây | Tổng quãng đường: {self.cur_dist_cm:.1f} cm | Số góc cua 90° đã xử lý: {self.so_goc_90_da_cua}\n"
            f"  - Kết quả quét thẻ RFID  : Đã gặp {self.so_the_da_gap} thẻ -> {chuoi_the_log}\n"
            f"  - Mẫu thu thập           : Trên line = {self.tong_mau_pid} mẫu | Ngoài line = {self.mau_mat_line} mẫu\n"
            f"  - Thông số vừa chạy      : KP = {self.kp_val:.5f} | KI = {self.ki_val:.5f} | KD = {self.kd_val:.5f} | V_max = {self.v_thang:.1f} cm/s\n"
            f"  - Sai số trung bình (MAE): {mae:.2f} mm | Sai số hiệu dụng (RMSE): {rmse:.2f} mm | Lệch cực đại (Max |e|): {self.max_abs_e:.1f} mm\n"
            f"  - Phân bố độ lệch        : Bám tâm (<=10mm): {pct_tam:.1f}% | Lệch vừa (10..30mm): {pct_vua:.1f}% | Lệch nặng (>30mm): {pct_nang:.1f}%\n"
            f"  - Dao động qua tâm 0mm   : {self.so_lan_doi_dau} lần đổi dấu (~{osc_per_min:.1f} lần/phút) | Vọt lố cực đại sau qua tâm: {self.max_overshoot_after_cross:.1f} mm\n"
            f"  - Giao tiếp Modbus COM7  : OK = {modbus_rs485_AGV.thong_ke_modbus['ok']} | Timeout = {modbus_rs485_AGV.thong_ke_modbus['timeout']} | CRC Err = {modbus_rs485_AGV.thong_ke_modbus['crc_err']}\n"
            f"  - Gợi ý Tune PID         : {' '.join(goi_y)}\n"
            + "=" * 118 + "\n"
        )
        print(summary_text)
        try:
            self.f_txt.write(summary_text)
            self.f_txt.close()
            self.f_csv.close()
        except Exception:
            pass

        if self.ser_sensors is not None and self.ser_sensors.is_open:
            self.ser_sensors.close()
        if self.station and self.station.lift:
            self.station.lift.port.close()
        if self.ser_driver is not None and self.ser_driver.is_open:
            self.ser_driver.close()
        print(f"Đã đóng cổng COM và lưu toàn bộ log vào: {LOG_TXT_PATH}")

    def _vong_lap_chinh(self):
        global _last_valid_tr_mm, _last_valid_tr_time
        van_toc_co_so = self.v_thang
        the_hien_tai = "CHƯA GẶP THẺ"

        # Xóa bộ nhớ thẻ RFID cũ (nếu đầu đọc RFID còn giữ mã 20092004 từ lần chạy trước)
        RFID_AGV.xoa_bo_nho_the_rfid(self.ser_sensors)
        ma_the_ton_dong = RFID_AGV.doc_the_rfid(self.ser_sensors) if not self.station else ""
        info_rfid_init = dict(RFID_AGV.chi_tiet_rfid_gan_nhat)
        header_rfid_idle = (
            info_rfid_init["r1000"],
            info_rfid_init["r1001"],
            info_rfid_init["r1002"],
        )

        # Biến quản lý trạng thái đọc thẻ RFID
        so_the_da_gap = 0
        so_the_tram_thuong = 0
        dang_dung_tai_the = False
        thoi_diem_bat_dau_dung_the = 0.0
        self.t_start = time.perf_counter()
        thoi_diem_bat_dau_chay = self.t_start
        hoan_tat_du_3_the = False

        if ma_the_ton_dong:
            # Nếu ngay tại t=0.00s (xe chưa lăn bánh) mà đầu đọc RFID vẫn đang lưu mã thẻ cũ từ lần chạy trước:
            # Khóa mã cũ này lại để xe BẮT ĐẦU ĐI TIẾN BÁM LINE chứ không bị lùi ngay khi vừa bật chương trình!
            ma_the_vua_dung = ma_the_ton_dong
            da_roi_khoi_the = False
            dem_khong_the_lien_tiep = 0
            msg_latch = (
                f"[RFID] Phát hiện đầu đọc RFID đang lưu sẵn mã cũ '{ma_the_ton_dong}' từ lần chạy trước "
                f"(Reg1000..1002={header_rfid_idle}). Bỏ qua mã cũ -> Xe bắt đầu ĐI TIẾN bám line!\n"
            )
            print(msg_latch.strip())
            self.f_txt.write(msg_latch)
        else:
            ma_the_vua_dung = ""
            da_roi_khoi_the = True
            dem_khong_the_lien_tiep = 0

        last_loop_t = self.t_start
        last_rfid_time = 0.0
        ma_the_truoc = ""
        last_print_time = 0.0
        last_log_time = 0.0
        last_driver_retry_t = 0.0
        chu_ky_muc_tieu = 1.0 / TARGET_LOOP_HZ
        window_timestamps = collections.deque(maxlen=60)

        fail_truoc = 0
        fail_sau = 0
        fail_rfid = 0
        next_probe_truoc = 0.0
        next_probe_sau = 0.0
        next_probe_rfid = 0.0

        e_truoc_val = None
        raw_truoc_val = 0.0
        e_sau_val = None
        raw_sau_val = 0.0
        last_active_error = 0.0
        last_active_time = self.t_start

        quang_duong_da_di_cm = 0.0
        da_bat_dau_giam_toc = False
        thoi_diem_bat_dau_giam_toc = None
        van_toc_luc_bat_dau_giam_toc = self.v_thang

        # Biến quản lý kịch bản thẻ 20092004:
        #   chieu_chay_lui = False -> đang chạy bám line PID chiều TIẾN (Đầu xe ID 20 dẫn hướng & quét cua 90°)
        #   chieu_chay_lui = True  -> đã quét thẻ 20092004 -> đang LÙI LIÊN TỤC THEO LINE (Đuôi xe ID 87 dẫn hướng & quét cua 90°)
        #   che_do_20092004 = "PHANH_CHUYEN_CHIEU_LUI" -> dừng êm 0.5s để đổi chiều từ Tiến sang Lùi liên tục
        chieu_chay_lui = False
        che_do_20092004 = ""
        t_bat_dau_buoc_20092004 = 0.0
        tien_do_20092004 = ""

        # Biến quản lý xử lý GÓC CUA 90° TỰ ĐỘNG:
        #   - Khi TIẾN (chieu_chay_lui=False): Cảm biến ĐẦU XE (ID 20) phát hiện -> Tiến thêm -> Xoay 90°
        #   - Khi LÙI  (chieu_chay_lui=True) : Cảm biến ĐUÔI XE (ID 87) phát hiện -> Lùi thêm  -> Xoay 90°
        #   "" -> bình thường (đang quét 16 mắt Hall tìm line vuông góc)
        #   "DI_THEM_GOC_90" -> đã xác định hướng cua (TRAI/PHAI), đang đi thẳng thêm (tiến/lùi) vào tâm xoay
        #   "PHANH_TRUOC_XOAY_90" -> dừng 0.35s để triệt quán tính
        #   "XOAY_90" -> xoay 90° theo đúng hướng (TRAI/PHAI) đã xác định rồi trả về PID bám line cùng chiều
        che_do_goc_90 = ""
        huong_cua_90 = ""
        tien_do_goc_90 = ""
        t_bat_dau_buoc_goc_90 = 0.0
        s_da_tien_goc_90_cm = 0.0
        goc_da_xoay_goc_90_do = 0.0
        thoi_diem_het_cooldown_goc_90 = 0.0
        dem_goc_90 = 0
        huong_ung_vien_90 = ""
        s_ung_vien_goc_90_cm = 0.0
        dang_giam_toc_the = False
        che_do_lui_tim_nga_ba = False
        chuyen_tien_sau_xoay_90 = False
        che_do_chuyen_tien_nga_ba = False
        t_bat_dau_chuyen_tien_nga_ba = 0.0
        dem_nga_ba = 0
        s_ung_vien_nga_ba_cm = 0.0
        van_toc_thuc = 0.0
        loop_idx = 0

        dau_truoc_do = 0
        cur_peak_after_cross = 0.0
        next_lift_check = 0.0

        while self.running:
            loop_idx += 1
            t0 = time.perf_counter()
            dt_step = max(0.0, min(0.10, t0 - last_loop_t))
            last_loop_t = t0
            rel_t = t0 - self.t_start
            seek_home = self.station is not None and self.station.expected == RFID_AGV.TAG_HOME
            if self.station and t0 >= next_lift_check:
                self.station.check_rear()
                if self.bo_driver and self.bo_driver.loi_ket_noi:
                    raise OSError(self.bo_driver.last_error)
                next_lift_check = t0 + 0.25

            # 0. Nếu chưa mở được cổng Driver (COM8), tự động thử kết nối lại mỗi 1.0 giây
            if not self.dry_run and self.bo_driver is None and (t0 - last_driver_retry_t >= 1.0):
                last_driver_retry_t = t0
                ser_drv = DRIVER_AUTO_AGV.ket_noi_driver(self.com_driver, BAUDRATE, in_loi=False)
                if ser_drv is not None:
                    self.ser_driver = ser_drv
                    self.bo_driver = DRIVER_AUTO_AGV.BoDieuKhienDriverPID(
                        ser_drv, slave_id=DRIVER_AUTO_AGV.SLAVE_ID
                    )
                    self.bo_driver.bat_dau()
                    thoi_diem_bat_dau_chay = t0
                    msg_reconn = f"\n[DRIVER] >>> ĐÃ KẾT NỐI ĐƯỢC DRIVER ({self.com_driver})! BẮT ĐẦU CHẠY XE! <<<\n"
                    print(msg_reconn)
                    self.f_txt.write(msg_reconn)

            # 1. Đọc RFID định kỳ (~10Hz) trên COM7 (chỉ xét thẻ mới khi xe đang chạy PID tiến bình thường, không trong giữa pha cua 90°)
            if (
                (self.station or che_do_goc_90 == "")
                and (t0 - last_rfid_time >= RFID_POLL_INTERVAL)
                and (fail_rfid < 15 or t0 >= next_probe_rfid)
            ):
                last_rfid_time = t0
                ma_the_moi = RFID_AGV.doc_the_rfid(self.ser_sensors)
                if ma_the_moi is not None:
                    fail_rfid = 0
                    info_rfid = RFID_AGV.chi_tiet_rfid_gan_nhat
                    cur_header_rfid = (
                        info_rfid["r1000"],
                        info_rfid["r1001"],
                        info_rfid["r1002"],
                    )

                    if self.station:
                        if ma_the_moi != ma_the_truoc and ma_the_moi in RFID_AGV.THE_GIAM_TOC:
                            dang_giam_toc_the = True
                            self._bao_tram(f"Đọc được thẻ giảm tốc {ma_the_moi} → giảm còn {VAN_TOC_GIAM_TOC:.0f} cm/s")
                        ma_the_truoc = ma_the_moi
                        if ma_the_moi and ma_the_moi == self.station.expected:
                            if self.bo_driver:
                                if self.bo_driver.loi_ket_noi:
                                    raise OSError(self.bo_driver.last_error)
                                self.bo_driver.cap_nhat_rpm(0, 0)
                            so_the_da_gap += 1
                            the_hien_tai = ma_the_moi
                            with self.lock:
                                self.cur_tag = ma_the_moi
                                self.so_the_da_gap = so_the_da_gap
                                self.cur_v_cm_s = 0
                                self.cur_rpm_2006 = self.cur_rpm_2007 = 0
                                self.danh_sach_the_da_gap.append((so_the_da_gap, ma_the_moi, rel_t, quang_duong_da_di_cm))
                            self._bao_tram(RFID_AGV.mo_ta_the(ma_the_moi))
                            quang_duong_da_di_cm += self.station.run(ma_the_moi, lambda: self.running, self._bao_tram)
                            if self.station.expected is None:
                                self.cur_dist_cm = quang_duong_da_di_cm
                                self._bao_tram("Đã trả pallet – dừng kết thúc")
                                break
                            if not self.running:
                                break
                            if self.bo_driver:
                                self.bo_driver.bat_dau()
                            thoi_diem_bat_dau_chay = last_loop_t = last_active_time = time.perf_counter()
                            self.pid.reset(last_loop_t)
                            modbus_rs485_AGV.lay_bo_loc_slave(SENSOR_TRUOC_ID).reset()
                            modbus_rs485_AGV.lay_bo_loc_slave(SENSOR_SAU_ID).reset()
                            _last_valid_tr_mm = last_active_error = 0.0
                            _last_valid_tr_time = 0.0
                            e_truoc_val = e_sau_val = None
                            che_do_goc_90 = huong_ung_vien_90 = ""
                            dem_goc_90 = 0
                            dang_giam_toc_the = False
                            if ma_the_moi == RFID_AGV.TAG_TRA_PALLET:
                                chieu_chay_lui = True
                                che_do_lui_tim_nga_ba = True
                                chuyen_tien_sau_xoay_90 = False
                                che_do_chuyen_tien_nga_ba = False
                                dem_nga_ba = 0
                                s_ung_vien_nga_ba_cm = 0.0
                                thoi_diem_het_cooldown_goc_90 = last_loop_t + 0.5
                                self._bao_tram("Xong trạm 13032004 → Lùi bám line tìm ngã ba (cảm biến đuôi ID 87) để rẽ về HOME")
                            else:
                                chieu_chay_lui = False
                                che_do_lui_tim_nga_ba = False
                                chuyen_tien_sau_xoay_90 = False
                                che_do_chuyen_tien_nga_ba = False
                                thoi_diem_het_cooldown_goc_90 = last_loop_t + THOI_GIAN_COOLDOWN_SAU_CUA_90
                            continue
                    elif (not dang_dung_tai_the) and (not hoan_tat_du_3_the) and (che_do_20092004 == ""):
                        if ma_the_moi == "":
                            dem_khong_the_lien_tiep += 1
                            if dem_khong_the_lien_tiep >= 2:
                                da_roi_khoi_the = True
                                ma_the_vua_dung = ""
                        else:
                            # Nếu đầu đọc có trả về thanh ghi 1001/1002 (cường độ sóng RSSI / cờ thẻ):
                            # Khi 1001 == 0 và 1002 == 0 nghĩa là thẻ cũ đã rời khỏi vùng đọc -> mở khóa da_roi_khoi_the
                            if (
                                not da_roi_khoi_the
                                and (t0 - thoi_diem_bat_dau_chay) >= THOI_GIAN_ROI_THE_TOI_THIEU
                                and cur_header_rfid != header_rfid_idle
                                and (info_rfid["r1001"] > 0 or info_rfid["r1002"] > 0 or info_rfid["r1000"] > 0)
                            ):
                                da_roi_khoi_the = True

                            if (
                                not da_roi_khoi_the
                                and info_rfid["r1001"] == 0
                                and info_rfid["r1002"] == 0
                                and (header_rfid_idle[1] > 0 or header_rfid_idle[2] > 0)
                            ):
                                dem_khong_the_lien_tiep += 1
                                if dem_khong_the_lien_tiep >= 2:
                                    da_roi_khoi_the = True
                                    header_rfid_idle = cur_header_rfid

                            # Điều kiện kích hoạt thẻ mới:
                            #   1. Mã thẻ khác với mã thẻ vừa dừng/khóa trước đó
                            #   2. Hoặc đã rời khỏi thẻ trước đó (da_roi_khoi_the=True) và xe đã chạy tiến >= THOI_GIAN_ROI_THE_TOI_THIEU
                            la_the_moi = (ma_the_moi != ma_the_vua_dung) or (
                                da_roi_khoi_the
                                and (t0 - thoi_diem_bat_dau_chay) >= THOI_GIAN_ROI_THE_TOI_THIEU
                            )

                            if la_the_moi and (ma_the_moi == TAG_LUI_THEO_LINE and chieu_chay_lui):
                                # Nếu xe ĐANG LÙI LIÊN TỤC và đi ngang lại chính thẻ 20092004:
                                # Giữ nguyên trạng thái lùi liên tục theo line (không dừng hay kích hoạt lại)
                                ma_the_vua_dung = ma_the_moi
                                da_roi_khoi_the = False
                                header_rfid_idle = cur_header_rfid
                            elif la_the_moi:
                                dem_khong_the_lien_tiep = 0
                                so_the_da_gap += 1
                                the_hien_tai = ma_the_moi
                                ma_the_vua_dung = ma_the_moi
                                da_roi_khoi_the = False
                                header_rfid_idle = cur_header_rfid
                                ten_mo_ta = "LÙI THEO LINE" if ma_the_moi == TAG_LUI_THEO_LINE else "THẺ TRẠM"

                                with self.lock:
                                    self.so_the_da_gap = so_the_da_gap
                                    self.cur_tag = ma_the_moi
                                    self.danh_sach_the_da_gap.append(
                                        (so_the_da_gap, ma_the_moi, rel_t, quang_duong_da_di_cm)
                                    )

                                # KỊCH BẢN ĐẶC BIỆT KHI QUÉT ĐƯỢC THẺ 20092004:
                                # Dừng êm 0.5s -> LÙI LIÊN TỤC THEO LINE (Cảm biến ĐUÔI ID 87 dẫn hướng PID & quét góc cua 90°)
                                if ma_the_moi == TAG_LUI_THEO_LINE:
                                    che_do_20092004 = "PHANH_CHUYEN_CHIEU_LUI"
                                    t_bat_dau_buoc_20092004 = t0
                                    thong_bao_the = (
                                        "\n" + "=" * 98 + "\n"
                                        f"[RFID] >>> QUÉT ĐƯỢC THẺ ID: {ma_the_moi} ({ten_mo_ta}) TẠI S = {quang_duong_da_di_cm:.1f} cm <<<\n"
                                        f"[RFID] >>> Dừng êm {THOI_GIAN_PHANH_CHUYEN_BUOC:.1f}s rồi CHUYỂN SANG LÙI LIÊN TỤC THEO LINE (V_lùi={self.v_lui:.1f} cm/s)! <<<\n"
                                        f"[RFID] >>> CẢM BIẾN ĐUÔI XE (ID 87) SẼ ĐẢM NHẬN BÁM LINE PID & QUÉT GÓC CUA 90°! <<<\n"
                                        + "=" * 98
                                    )
                                    print(thong_bao_the)
                                    self.f_txt.write(thong_bao_the + "\n")
                                else:
                                    so_the_tram_thuong += 1
                                    if so_the_da_gap >= self.so_the_muc_tieu:
                                        hoan_tat_du_3_the = True
                                        dang_dung_tai_the = False
                                        thong_bao_the = (
                                            "\n" + "=" * 95 + "\n"
                                            f"[RFID] >>> PHÁT HIỆN THẺ #{so_the_da_gap}/{self.so_the_muc_tieu} | ID THẺ: {ma_the_moi} ({ten_mo_ta}) <<<\n"
                                            f"[RFID] >>> ĐÃ GẶP ĐỦ {self.so_the_muc_tieu} THẺ RFID! DỪNG HẲN XE TẠI S = {quang_duong_da_di_cm:.1f} cm (t = {rel_t:.2f}s)! <<<\n"
                                            + "=" * 95
                                        )
                                        print(thong_bao_the)
                                        self.f_txt.write(thong_bao_the + "\n")
                                    else:
                                        dang_dung_tai_the = True
                                        thoi_diem_bat_dau_dung_the = t0
                                        thong_bao_the = (
                                            "\n" + "=" * 95 + "\n"
                                            f"[RFID] >>> PHÁT HIỆN THẺ #{so_the_da_gap}/{self.so_the_muc_tieu} | ID THẺ: {ma_the_moi} ({ten_mo_ta}) <<<\n"
                                            f"[RFID] >>> Dừng xe {self.thoi_gian_dung_the:.0f} giây tại thẻ {ma_the_moi}, sau đó sẽ tự động chạy tiếp PID...\n"
                                            + "=" * 95
                                        )
                                        print(thong_bao_the)
                                        self.f_txt.write(thong_bao_the + "\n")

                                if self.bo_driver is not None:
                                    self.bo_driver.cap_nhat_rpm(0, 0, tien=True)
                                elif self.ser_driver is not None:
                                    DRIVER_AUTO_AGV.dung_xe(self.ser_driver)
                else:
                    fail_rfid += 1
                    if self.station and fail_rfid >= 3:
                        raise OSError("Đầu đọc RFID mất phản hồi")
                    if fail_rfid >= 15:
                        next_probe_rfid = t0 + 1.5

            # 2 & 3. Đọc 2 Cảm biến từ Trước (ID 20) & Sau (ID 87):
            #   - Tự động ưu tiên quét MỖI VÒNG cho cảm biến đang dẫn hướng theo chiều chạy:
            #     + Chiều TIẾN (chieu_chay_lui=False): Đọc ĐẦU XE (ID 20) mỗi vòng, ĐUÔI XE (ID 87) mỗi 2 vòng (hoặc mỗi vòng khi ID 20 mất line).
            #     + Chiều LÙI  (chieu_chay_lui=True) : Đọc ĐUÔI XE (ID 87) mỗi vòng, ĐẦU XE (ID 20) mỗi 2 vòng (hoặc mỗi vòng khi ID 87 mất line).
            #   - Trong pha cua 90°: dồn tối đa băng thông COM7 cho cảm biến dẫn hướng chính (cảm biến phụ đọc mỗi 4 vòng).
            if not chieu_chay_lui:
                # --- CHIỀU TIẾN: Ưu tiên ĐẦU XE (ID 20) ---
                if fail_truoc < 25 or t0 >= next_probe_truoc:
                    res_tr = magnetic_sensor_AGV.doc_cam_bien_truoc(
                        self.ser_sensors, SENSOR_TRUOC_ID, loc_nhieu=True, tra_ve_raw=True
                    )
                    if res_tr is not None:
                        e_truoc_val, raw_truoc_val = res_tr
                        fail_truoc = 0
                    else:
                        fail_truoc += 1
                        if fail_truoc >= 25:
                            next_probe_truoc = t0 + 1.0

                info_tr = modbus_rs485_AGV.lay_chi_tiet_slave(SENSOR_TRUOC_ID)
                mask_tr = info_tr["mask"] if info_tr else 0

                now_mid = time.perf_counter()
                if che_do_goc_90 != "":
                    can_doc_sau = (loop_idx % 4 == 0) or (e_sau_val is None)
                elif mask_tr == 0 or fail_truoc > 0 or e_sau_val is None:
                    can_doc_sau = True
                else:
                    can_doc_sau = (loop_idx % max(1, CHU_KY_DOC_CAM_BIEN_SAU) == 0)

                if can_doc_sau and (fail_sau < 25 or now_mid >= next_probe_sau):
                    res_sa = magnetic_sensor_2_AGV.doc_cam_bien_sau(
                        self.ser_sensors, SENSOR_SAU_ID, loc_nhieu=True, tra_ve_raw=True
                    )
                    if res_sa is not None:
                        e_sau_val, raw_sau_val = res_sa
                        fail_sau = 0
                    else:
                        fail_sau += 1
                        if fail_sau >= 25:
                            next_probe_sau = now_mid + 1.0

                info_sa = modbus_rs485_AGV.lay_chi_tiet_slave(SENSOR_SAU_ID)
                mask_sa = info_sa["mask"] if info_sa else 0
            else:
                # --- CHIỀU LÙI LIÊN TỤC: Ưu tiên ĐUÔI XE (ID 87) ---
                if fail_sau < 25 or t0 >= next_probe_sau:
                    res_sa = magnetic_sensor_2_AGV.doc_cam_bien_sau(
                        self.ser_sensors, SENSOR_SAU_ID, loc_nhieu=True, tra_ve_raw=True
                    )
                    if res_sa is not None:
                        e_sau_val, raw_sau_val = res_sa
                        fail_sau = 0
                    else:
                        fail_sau += 1
                        if fail_sau >= 25:
                            next_probe_sau = t0 + 1.0

                info_sa = modbus_rs485_AGV.lay_chi_tiet_slave(SENSOR_SAU_ID)
                mask_sa = info_sa["mask"] if info_sa else 0

                now_mid = time.perf_counter()
                if che_do_goc_90 != "":
                    can_doc_truoc = (loop_idx % 4 == 0) or (e_truoc_val is None)
                elif mask_sa == 0 or fail_sau > 0 or e_truoc_val is None:
                    can_doc_truoc = True
                else:
                    can_doc_truoc = (loop_idx % max(1, CHU_KY_DOC_CAM_BIEN_SAU) == 0)

                if can_doc_truoc and (fail_truoc < 25 or now_mid >= next_probe_truoc):
                    res_tr = magnetic_sensor_AGV.doc_cam_bien_truoc(
                        self.ser_sensors, SENSOR_TRUOC_ID, loc_nhieu=True, tra_ve_raw=True
                    )
                    if res_tr is not None:
                        e_truoc_val, raw_truoc_val = res_tr
                        fail_truoc = 0
                    else:
                        fail_truoc += 1
                        if fail_truoc >= 25:
                            next_probe_truoc = now_mid + 1.0

                info_tr = modbus_rs485_AGV.lay_chi_tiet_slave(SENSOR_TRUOC_ID)
                mask_tr = info_tr["mask"] if info_tr else 0

            valid_e_tr = e_truoc_val if (e_truoc_val is not None and fail_truoc < 5) else None
            valid_e_sa = e_sau_val if (e_sau_val is not None and fail_sau < 5) else None

            now_pid = time.perf_counter()

            # Chọn cảm biến dẫn hướng chủ đạo theo chiều chạy hiện tại:
            #   - TIẾN: Cảm biến ĐẦU XE (ID 20)
            #   - LÙI : Cảm biến ĐUÔI XE (ID 87)
            if not chieu_chay_lui:
                info_lead = info_tr
                mask_lead = mask_tr
                valid_e_lead = valid_e_tr
                fail_lead = fail_truoc
                ten_cb_lead = "CẢM BIẾN ĐẦU XE (ID 20)"
                quang_duong_them_90_cm = self.quang_duong_tien_goc_90_cm
                dao_huong_goc_90_eff = self.dao_chieu ^ self.dao_chieu_goc_90
            else:
                info_lead = info_sa
                mask_lead = mask_sa
                valid_e_lead = valid_e_sa
                fail_lead = fail_sau
                ten_cb_lead = "CẢM BIẾN ĐUÔI XE (ID 87)"
                quang_duong_them_90_cm = self.quang_duong_lui_goc_90_cm
                dao_huong_goc_90_eff = self.dao_chieu ^ self.dao_chieu_goc_90 ^ DAO_CHIEU_GOC_90_KHI_LUI

            # 3B. Phát hiện NGÃ BA (khi lùi rời trạm 13032004) hoặc GÓC CUA 90° (TIẾN: Đầu ID 20 | LÙI: Đuôi ID 87)
            if (
                che_do_lui_tim_nga_ba
                and (che_do_goc_90 == "")
                and (not che_do_chuyen_tien_nga_ba)
                and (now_pid >= thoi_diem_het_cooldown_goc_90)
                and (fail_sau < 3)
            ):
                co_nga_ba, chi_tiet_nga_ba = phat_hien_nga_ba_cam_bien(info_sa)
                if co_nga_ba:
                    dem_nga_ba += 1
                    s_ung_vien_nga_ba_cm += max(0.0, van_toc_thuc) * dt_step
                    if dem_nga_ba >= SO_KHUNG_XAC_NHAN_NGA_BA:
                        che_do_goc_90 = "DI_THEM_GOC_90"
                        huong_mac_dinh = HUONG_XOAY_DUOI_NGA_BA_VE_HOME
                        huong_cua_90 = (
                            ("PHAI" if huong_mac_dinh == "TRAI" else "TRAI")
                            if dao_huong_goc_90_eff
                            else huong_mac_dinh
                        )
                        chuyen_tien_sau_xoay_90 = True
                        t_bat_dau_buoc_goc_90 = now_pid
                        s_da_tien_goc_90_cm = min(5.0, s_ung_vien_nga_ba_cm)
                        goc_da_xoay_goc_90_do = 0.0
                        dem_nga_ba = 0
                        s_ung_vien_nga_ba_cm = 0.0
                        ten_huong_log = "TRÁI" if huong_cua_90 == "TRAI" else "PHẢI"
                        msg_nb = (
                            "\n" + "=" * 98 + "\n"
                            f"[NGÃ BA VỀ HOME] >>> CẢM BIẾN ĐUÔI XE (ID 87) PHÁT HIỆN NGÃ BA TẠI S = {quang_duong_da_di_cm:.1f} cm! <<<\n"
                            f"[NGÃ BA VỀ HOME]     Chi tiết: {chi_tiet_nga_ba}\n"
                            f"[NGÃ BA VỀ HOME]     Lùi thêm {quang_duong_them_90_cm*10.0:.0f}mm rồi XOAY ĐUÔI 90° SANG {ten_huong_log} "
                            f"(@ 7cm/s) để đi TIẾN sang nhánh chưa đi (00000010 → HOME)!\n"
                            + "=" * 98
                        )
                        print(msg_nb)
                        self.f_txt.write(msg_nb + "\n")
                else:
                    dem_nga_ba = 0
                    s_ung_vien_nga_ba_cm = 0.0
            elif (
                self.bat_cua_90
                and not (seek_home and fail_rfid)
                and (not che_do_chuyen_tien_nga_ba)
                and (che_do_goc_90 == "")
                and (che_do_20092004 == "")
                and (not dang_dung_tai_the)
                and (not hoan_tat_du_3_the)
                and (now_pid >= thoi_diem_het_cooldown_goc_90)
                and (fail_lead < 3)
            ):
                huong_phat_hien, chi_tiet_hall = phat_hien_goc_cua_90_cam_bien(
                    info_lead,
                    dao_chieu_huong=dao_huong_goc_90_eff,
                )
                if huong_phat_hien != "":
                    if huong_phat_hien == huong_ung_vien_90:
                        dem_goc_90 += 1
                    else:
                        huong_ung_vien_90 = huong_phat_hien
                        dem_goc_90 = 1
                        s_ung_vien_goc_90_cm = 0.0
                    s_ung_vien_goc_90_cm += max(0.0, van_toc_thuc) * dt_step

                    if dem_goc_90 >= SO_KHUNG_XAC_NHAN_GOC_90:
                        che_do_goc_90 = "DI_THEM_GOC_90"
                        huong_cua_90 = huong_ung_vien_90
                        t_bat_dau_buoc_goc_90 = now_pid
                        # Bù chính xác quãng đường đã đi trong 1-2 khung xác nhận đầu tiên
                        s_da_tien_goc_90_cm = min(5.0, s_ung_vien_goc_90_cm)
                        goc_da_xoay_goc_90_do = 0.0
                        dem_goc_90 = 0
                        huong_ung_vien_90 = ""
                        s_ung_vien_goc_90_cm = 0.0
                        ten_huong_log = "TRÁI" if huong_cua_90 == "TRAI" else "PHẢI"
                        ten_hanh_dong_di = "LÙI THẲNG THÊM" if chieu_chay_lui else "ĐI THẲNG THÊM"
                        ten_chieu_log = "LÙI" if chieu_chay_lui else "TIẾN"
                        msg_c90 = (
                            "\n" + "=" * 98 + "\n"
                            f"[GÓC CUA 90° - CHIỀU {ten_chieu_log}] >>> {ten_cb_lead} PHÁT HIỆN LINE VUÔNG GÓC BÊN {ten_huong_log} TẠI S = {quang_duong_da_di_cm:.1f} cm! <<<\n"
                            f"[GÓC CUA 90°]     Chi tiết: {chi_tiet_hall}\n"
                            f"[GÓC CUA 90°]     Bước 1/2: Bắt đầu {ten_hanh_dong_di} {quang_duong_them_90_cm*10.0:.0f}mm "
                            f"({quang_duong_them_90_cm:.1f}cm @ {self.v_tien_goc_90:.1f}cm/s) rồi XOAY 90° SANG {ten_huong_log}!\n"
                            + "=" * 98
                        )
                        print(msg_c90)
                        self.f_txt.write(msg_c90 + "\n")
                else:
                    dem_goc_90 = 0
                    huong_ung_vien_90 = ""
                    s_ung_vien_goc_90_cm = 0.0

            if not chieu_chay_lui:
                error_pid, on_line, che_do_cam_bien, last_active_error, last_active_time = (
                    tinh_sai_so_hop_luc(
                        e_truoc=valid_e_tr,
                        e_sau=valid_e_sa,
                        mask_tr=mask_tr,
                        mask_sa=mask_sa,
                        w_tr=TRONG_SO_TRUOC,
                        w_sa=TRONG_SO_SAU,
                        last_active_error=last_active_error,
                        last_active_time=last_active_time,
                        now=now_pid,
                    )
                )
            else:
                # Khi chạy LÙI liên tục theo line:
                #   - Cảm biến dẫn hướng chính (0.90) là ĐUÔI XE (ID 87: valid_e_sa)
                #   - Cảm biến phụ theo sau (0.10) là ĐẦU XE (ID 20: đảo dấu -valid_e_tr để đồng bộ hệ trục chiều lùi!)
                e_phu_lui = (-valid_e_tr) if (valid_e_tr is not None) else None
                error_pid, on_line, che_do_cam_bien, last_active_error, last_active_time = (
                    tinh_sai_so_hop_luc(
                        e_truoc=valid_e_sa,
                        e_sau=e_phu_lui,
                        mask_tr=mask_sa,
                        mask_sa=mask_tr,
                        w_tr=TRONG_SO_TRUOC,
                        w_sa=TRONG_SO_SAU,
                        last_active_error=last_active_error,
                        last_active_time=last_active_time,
                        now=now_pid,
                    )
                )

            # Kiểm tra đếm ngược thời gian dừng 10s tại thẻ RFID thường
            thoi_gian_con_lai_dung = 0.0
            if dang_dung_tai_the:
                da_dung_duoc = now_pid - thoi_diem_bat_dau_dung_the
                if da_dung_duoc >= self.thoi_gian_dung_the:
                    dang_dung_tai_the = False
                    thoi_diem_bat_dau_chay = now_pid
                    last_active_time = now_pid
                    self.pid.reset(now=now_pid)
                    RFID_AGV.xoa_bo_nho_the_rfid(self.ser_sensors)
                    msg_resume = (
                        f"\n[RFID] >>> Đã dừng đủ {self.thoi_gian_dung_the:.0f}s tại Thẻ #{so_the_da_gap} "
                        f"(ID: {ma_the_vua_dung}). Xe tiếp tục chạy bám line PID! <<<"
                    )
                    print(msg_resume)
                    self.f_txt.write(msg_resume + "\n")
                else:
                    thoi_gian_con_lai_dung = max(0.0, self.thoi_gian_dung_the - da_dung_duoc)

            # =================================================================
            # 4. XỬ LÝ THẺ 20092004 / GÓC CUA 90° (TIẾN HOẶC LÙI) / BÁM LINE PID
            # =================================================================
            chieu_tien_driver = not chieu_chay_lui
            rpm_2006 = 0
            rpm_2007 = 0
            hoan_tat_dung = hoan_tat_du_3_the

            if che_do_20092004 == "PHANH_CHUYEN_CHIEU_LUI":
                # Dừng êm 0.5s để chuyển sang chế độ LÙI LIÊN TỤC THEO LINE (Đuôi ID 87 dẫn hướng & quét góc cua 90°)
                self.pid.reset(now=now_pid)
                w_pid = 0.0
                van_toc_thuc = 0.0
                rpm_2006, rpm_2007 = 0, 0
                chieu_tien_driver = True
                tien_do_20092004 = "Dừng êm -> Chuyển sang LÙI LIÊN TỤC theo line..."
                if (now_pid - t_bat_dau_buoc_20092004) >= THOI_GIAN_PHANH_CHUYEN_BUOC:
                    chieu_chay_lui = True
                    che_do_20092004 = ""
                    tien_do_20092004 = "ĐANG LÙI LIÊN TỤC THEO LINE (Đuôi ID 87 quét cua 90°)"
                    thoi_diem_bat_dau_chay = now_pid
                    thoi_diem_het_cooldown_goc_90 = now_pid + 1.0
                    last_active_time = now_pid
                    last_active_error = 0.0
                    _last_valid_tr_mm = 0.0
                    _last_valid_tr_time = now_pid
                    dem_goc_90 = 0
                    huong_ung_vien_90 = ""
                    s_ung_vien_goc_90_cm = 0.0
                    self.pid.reset(now=now_pid)
                    modbus_rs485_AGV.lay_bo_loc_slave(SENSOR_TRUOC_ID).reset()
                    modbus_rs485_AGV.lay_bo_loc_slave(SENSOR_SAU_ID).reset()
                    RFID_AGV.xoa_bo_nho_the_rfid(self.ser_sensors)
                    msg_bat_dau_lui = (
                        f"\n[THẺ {TAG_LUI_THEO_LINE}] -> Bắt đầu LÙI LIÊN TỤC THEO LINE (V_lùi={self.v_lui:.1f} cm/s)! "
                        f"Cảm biến ĐUÔI XE (ID 87) đã tiếp nhận dẫn hướng PID & phát hiện góc cua 90°! <<<\n"
                    )
                    print(msg_bat_dau_lui)
                    self.f_txt.write(msg_bat_dau_lui + "\n")

            elif che_do_chuyen_tien_nga_ba:
                # Dừng êm 0.5s sau khi xoay xong ngã ba rồi đổi chiều sang ĐI TIẾN về HOME (00000010 -> 22072004)
                self.pid.reset(now=now_pid)
                w_pid = 0.0
                van_toc_thuc = 0.0
                rpm_2006, rpm_2007 = 0, 0
                chieu_tien_driver = True
                tien_do_goc_90 = "Ngã ba xong -> Dừng êm chuyển sang ĐI TIẾN về HOME..."
                if (now_pid - t_bat_dau_chuyen_tien_nga_ba) >= THOI_GIAN_PHANH_CHUYEN_BUOC:
                    che_do_chuyen_tien_nga_ba = False
                    che_do_lui_tim_nga_ba = False
                    chieu_chay_lui = False
                    dang_giam_toc_the = False
                    thoi_diem_bat_dau_chay = now_pid
                    thoi_diem_het_cooldown_goc_90 = now_pid + THOI_GIAN_COOLDOWN_SAU_CUA_90
                    last_active_time = now_pid
                    last_active_error = 0.0
                    _last_valid_tr_mm = 0.0
                    _last_valid_tr_time = now_pid
                    self.pid.reset(now=now_pid)
                    modbus_rs485_AGV.lay_bo_loc_slave(SENSOR_TRUOC_ID).reset()
                    modbus_rs485_AGV.lay_bo_loc_slave(SENSOR_SAU_ID).reset()
                    self._bao_tram("Đã vào nhánh chưa đi tại ngã ba → ĐI TIẾN về HOME (22072004)")

            elif che_do_goc_90 != "":
                # Đang xử lý GÓC CUA 90° (Tiến: Đầu ID 20 | Lùi: Đuôi ID 87):
                # Giữ bộ PID ở trạng thái reset để cảm biến không bẻ lái sớm trong đoạn đi thẳng vào tâm xoay!
                self.pid.reset(now=now_pid)
                w_pid = 0.0
                ten_huong_90 = "TRÁI" if huong_cua_90 == "TRAI" else "PHẢI"
                ten_chieu_90 = "LÙI" if chieu_chay_lui else "TIẾN"

                if che_do_goc_90 == "DI_THEM_GOC_90":
                    chieu_tien_driver = not chieu_chay_lui
                    van_toc_thuc = self.v_tien_goc_90
                    rpm_di_90 = DRIVER_AUTO_AGV.van_toc_sang_rpm(van_toc_thuc)
                    rpm_2006, rpm_2007 = rpm_di_90, rpm_di_90

                    da_kich_hoat_di_90 = self.dry_run or (
                        self.bo_driver is not None
                        and self.bo_driver.da_khoi_dong
                        and (self.bo_driver.applied_tien == chieu_tien_driver)
                    )
                    if da_kich_hoat_di_90:
                        s_da_tien_goc_90_cm += van_toc_thuc * dt_step

                    tien_do_goc_90 = (
                        f"GÓC 90° [{ten_chieu_90}-{ten_huong_90}]: {ten_chieu_90} "
                        f"{min(quang_duong_them_90_cm, s_da_tien_goc_90_cm)*10.0:.0f}"
                        f"/{quang_duong_them_90_cm*10.0:.0f} mm"
                    )

                    if s_da_tien_goc_90_cm >= quang_duong_them_90_cm:
                        che_do_goc_90 = "PHANH_TRUOC_XOAY_90"
                        t_bat_dau_buoc_goc_90 = now_pid
                        van_toc_thuc = 0.0
                        rpm_2006, rpm_2007 = 0, 0
                        msg_di_xong = (
                            f"\n[GÓC CUA 90° - {ten_chieu_90}] -> Đã {ten_chieu_90.lower()} thẳng đủ "
                            f"{s_da_tien_goc_90_cm*10.0:.0f}mm ({s_da_tien_goc_90_cm:.1f}cm)! "
                            f"Phanh êm {THOI_GIAN_PHANH_TRUOC_XOAY_90:.2f}s rồi XOAY 90° SANG {ten_huong_90}..."
                        )
                        print(msg_di_xong)
                        self.f_txt.write(msg_di_xong + "\n")

                elif che_do_goc_90 == "PHANH_TRUOC_XOAY_90":
                    chieu_tien_driver = not chieu_chay_lui
                    van_toc_thuc = 0.0
                    rpm_2006, rpm_2007 = 0, 0
                    tien_do_goc_90 = (
                        f"GÓC 90° [{ten_chieu_90}-{ten_huong_90}]: Dừng tại "
                        f"{quang_duong_them_90_cm*10.0:.0f}mm -> Chuẩn bị xoay..."
                    )
                    if (now_pid - t_bat_dau_buoc_goc_90) >= THOI_GIAN_PHANH_TRUOC_XOAY_90:
                        che_do_goc_90 = "XOAY_90"
                        t_bat_dau_buoc_goc_90 = now_pid
                        goc_da_xoay_goc_90_do = 0.0
                        rpm_q_log = DRIVER_AUTO_AGV.van_toc_sang_rpm(self.v_queo)
                        banh_2007_log = (huong_cua_90 == "TRAI") ^ self.dao_chieu ^ chieu_chay_lui
                        r2006_log, r2007_log = (0, rpm_q_log) if banh_2007_log else (rpm_q_log, 0)
                        msg_xoay = (
                            f"\n[GÓC CUA 90° - {ten_chieu_90}] -> Bước 2/2: Bắt đầu XOAY 90° SANG {ten_huong_90} "
                            f"(Chiều={'LÙI' if chieu_chay_lui else 'TIẾN'}, Reg 2006={r2006_log} RPM, Reg 2007={r2007_log} RPM, "
                            f"Thời gian mục tiêu={self.thoi_gian_queo_90:.2f}s)..."
                        )
                        print(msg_xoay)
                        self.f_txt.write(msg_xoay + "\n")

                elif che_do_goc_90 == "XOAY_90":
                    chieu_tien_driver = not chieu_chay_lui
                    van_toc_thuc = self.v_queo * 0.5
                    rpm_queo = DRIVER_AUTO_AGV.van_toc_sang_rpm(self.v_queo)
                    # Quy ước xoay 90° khớp tuyệt đối với động học thực tế 2 chiều:
                    #   - Khi TIẾN (tien=True) : TRÁI (ID 20 S9..S16) -> 2006=0, 2007=rpm | PHẢI (ID 20 S1..S8) -> 2006=rpm, 2007=0
                    #   - Khi LÙI  (tien=False): TRÁI (ID 87 S9..S16, Phải thân xe) -> 2006=rpm, 2007=0 (đuôi quét sang phải thân xe)
                    #                            PHẢI (ID 87 S1..S8, Trái thân xe)  -> 2006=0, 2007=rpm (đuôi quét sang trái thân xe)
                    banh_2007_chay = (huong_cua_90 == "TRAI") ^ self.dao_chieu ^ chieu_chay_lui
                    if banh_2007_chay:
                        rpm_2006, rpm_2007 = 0, rpm_queo
                    else:
                        rpm_2006, rpm_2007 = rpm_queo, 0

                    da_kich_hoat_xoay_90 = self.dry_run or (
                        self.bo_driver is not None
                        and self.bo_driver.da_khoi_dong
                        and (self.bo_driver.applied_tien == chieu_tien_driver)
                    )
                    if da_kich_hoat_xoay_90:
                        toc_do_goc_do_s = 90.0 / self.thoi_gian_queo_90
                        goc_da_xoay_goc_90_do += toc_do_goc_do_s * dt_step

                    tien_do_goc_90 = (
                        f"GÓC 90° [{ten_chieu_90}-{ten_huong_90}]: XOAY {min(90.0, goc_da_xoay_goc_90_do):.1f}° / 90.0°"
                    )

                    so_mat_lead = (
                        info_lead.get("pts_same_pole", info_lead.get("hall_count", 0))
                        if info_lead
                        else 0
                    )
                    bat_duoc_line_moi_90 = (
                        BAT_LINE_SOM_KHI_QUEO_90
                        and (goc_da_xoay_goc_90_do >= 90.0 * TY_LE_GOC_TOI_THIEU_BAT_LINE)
                        and (mask_lead > 0)
                        and (valid_e_lead is not None)
                        and (abs(valid_e_lead) <= 20.0)
                        and (1 <= so_mat_lead <= 5)
                    )
                    if goc_da_xoay_goc_90_do >= 90.0 or bat_duoc_line_moi_90:
                        ten_cb_ngan = "Sa" if chieu_chay_lui else "Tr"
                        ly_do_xong_90 = (
                            f"bắt tâm line mới ({ten_cb_ngan}={valid_e_lead:+.1f}mm, {so_mat_lead} mắt tại góc {goc_da_xoay_goc_90_do:.1f}°)"
                            if bat_duoc_line_moi_90
                            else f"đủ góc 90.0° ({self.thoi_gian_queo_90:.2f}s)"
                        )
                        che_do_goc_90 = ""
                        dang_giam_toc_the = False
                        self.so_goc_90_da_cua += 1
                        tien_do_goc_90 = f"Đã cua 90° [{ten_chieu_90}-{ten_huong_90}] (#{self.so_goc_90_da_cua}) -> Đang bám line"
                        thoi_diem_het_cooldown_goc_90 = now_pid + THOI_GIAN_COOLDOWN_SAU_CUA_90
                        thoi_diem_bat_dau_chay = now_pid
                        last_active_time = now_pid
                        last_active_error = 0.0
                        _last_valid_tr_mm = 0.0
                        _last_valid_tr_time = now_pid
                        self.pid.reset(now=now_pid)
                        modbus_rs485_AGV.lay_bo_loc_slave(SENSOR_TRUOC_ID).reset()
                        modbus_rs485_AGV.lay_bo_loc_slave(SENSOR_SAU_ID).reset()
                        if chuyen_tien_sau_xoay_90:
                            chuyen_tien_sau_xoay_90 = False
                            che_do_chuyen_tien_nga_ba = True
                            t_bat_dau_chuyen_tien_nga_ba = now_pid
                            msg_xong_90 = (
                                f"\n[NGÃ BA VỀ HOME] -> Hoàn tất xoay 90° ({ly_do_xong_90})! "
                                f"Phanh êm {THOI_GIAN_PHANH_CHUYEN_BUOC:.2f}s rồi chuyển sang ĐI TIẾN về HOME! <<<\n"
                            )
                        else:
                            msg_xong_90 = (
                                f"\n[GÓC CUA 90° - {ten_chieu_90}] -> Hoàn tất XOAY 90° {ten_huong_90} ({ly_do_xong_90})! "
                                f"Xe tiếp tục bám line PID theo chiều {ten_chieu_90}! <<<\n"
                            )
                        print(msg_xong_90)
                        self.f_txt.write(msg_xong_90 + "\n")

            elif dang_dung_tai_the or hoan_tat_du_3_the:
                self.pid.reset(now=now_pid)
                w_pid = 0.0
                van_toc_thuc = 0.0
                rpm_2006, rpm_2007 = 0, 0
                chieu_tien_driver = not chieu_chay_lui
            else:
                w_pid = self.pid.cap_nhat(
                    error_pid, now=now_pid, on_line=on_line, sensor_mode=che_do_cam_bien
                )

                # 5. Tính vận tốc dài mục tiêu theo chiều TIẾN hoặc LÙI & khởi hành êm
                if che_do_lui_tim_nga_ba:
                    v_muc_tieu_chieu = min(self.v_lui, VAN_TOC_LUI_TIM_NGA_BA_CM_S)
                elif chieu_chay_lui:
                    v_muc_tieu_chieu = self.v_lui
                else:
                    v_muc_tieu_chieu = min(van_toc_co_so, VAN_TOC_GIAM_TOC) if dang_giam_toc_the else van_toc_co_so
                v_cua_chieu = min(v_muc_tieu_chieu, self.v_cua)

                if self.station and (not on_line or (seek_home and fail_rfid)):
                    van_toc_thuc = 0.0
                elif DUNG_XE_KHI_MAT_LINE_LAU and not on_line and (now_pid - last_active_time) > THOI_GIAN_DUNG_MAT_LINE:
                    van_toc_thuc = 0.0
                elif GIAM_TOC_TUDONG_KHI_CUA and abs(error_pid) > 18.0:
                    if self.station and not chieu_chay_lui:
                        van_toc_thuc = v_cua_chieu
                    else:
                        ty_le_cua = min(1.0, (abs(error_pid) - 18.0) / 38.0)
                        van_toc_thuc = v_muc_tieu_chieu - ty_le_cua * max(0.0, v_muc_tieu_chieu - v_cua_chieu)
                else:
                    van_toc_thuc = v_muc_tieu_chieu

                # Khởi hành êm (Soft-start) trong 1.0s đầu hoặc sau khi dừng trạm / đổi chiều / quẹo xong
                dt_tu_luc_chay = now_pid - thoi_diem_bat_dau_chay
                if dt_tu_luc_chay < THOI_GIAN_KHOI_HANH_EM and van_toc_thuc > 5.0:
                    ty_le_start = max(0.0, min(1.0, dt_tu_luc_chay / THOI_GIAN_KHOI_HANH_EM))
                    van_toc_thuc = 5.0 + (van_toc_thuc - 5.0) * ty_le_start

                van_toc_thuc = min(VAN_TOC_TOI_DA, max(0.0, van_toc_thuc))

                if (
                    self.quang_duong_muc_tieu > 0.0
                    and quang_duong_da_di_cm >= self.quang_duong_muc_tieu
                ):
                    if not da_bat_dau_giam_toc:
                        da_bat_dau_giam_toc = True
                        thoi_diem_bat_dau_giam_toc = now_pid
                        van_toc_luc_bat_dau_giam_toc = max(1.0, van_toc_thuc)
                        msg_target = (
                            f"\n[>>>] ĐÃ ĐẠT ĐỦ {quang_duong_da_di_cm:.1f} cm ({self.quang_duong_muc_tieu/100.0:.1f}m) tại t={rel_t:.2f}s! "
                            f"Bắt đầu GIẢM TỐC TỪ TỪ về 0 trong {self.thoi_gian_giam_toc:.1f}s..."
                        )
                        print(msg_target)
                        self.f_txt.write(msg_target + "\n")

                    dt_decel = now_pid - thoi_diem_bat_dau_giam_toc
                    if dt_decel >= self.thoi_gian_giam_toc:
                        van_toc_thuc = 0.0
                        w_pid = 0.0
                        hoan_tat_dung = True
                    else:
                        he_so_con_lai = 0.5 * (1.0 + math.cos(math.pi * (dt_decel / self.thoi_gian_giam_toc)))
                        van_toc_thuc = van_toc_luc_bat_dau_giam_toc * he_so_con_lai
                        w_pid = w_pid * he_so_con_lai

                # Khi LÙI (tien=False) với cảm biến đuôi ID 87 lắp xoay 180°:
                #   e_sa > 0 (S9..S16 = Phải thân xe = Trái theo chiều lùi) -> cần bánh 2006 lùi nhanh hơn 2007 (dao_chieu_lai đảo ngược so với chiều tiến!)
                dao_chieu_pid_eff = (
                    (not self.dao_chieu) ^ DAO_CHIEU_LAI_KHI_LUI
                    if chieu_chay_lui
                    else self.dao_chieu
                )
                rpm_2006, rpm_2007 = DRIVER_AUTO_AGV.tinh_rpm_pid(
                    van_toc_thuc, w_pid, dao_chieu_lai=dao_chieu_pid_eff
                )
                chieu_tien_driver = not chieu_chay_lui

            # 6. Gửi tốc độ 2 bánh + chiều Tiến/Lùi xuống Driver COM8
            if self.bo_driver is not None:
                self.bo_driver.cap_nhat_rpm(rpm_2006, rpm_2007, tien=chieu_tien_driver)

            driver_ok = (self.bo_driver is not None and not self.bo_driver.loi_ket_noi)
            driver_active = self.dry_run or (self.bo_driver is not None and self.bo_driver.da_khoi_dong)
            if (
                driver_active
                and van_toc_thuc > 0.0
                and (not dang_dung_tai_the)
                and (che_do_20092004 == "")
                and (che_do_goc_90 != "XOAY_90")
            ):
                quang_duong_da_di_cm += van_toc_thuc * dt_step

            # 7. Nhãn trạng thái
            ten_huong_90_ui = "TRÁI" if huong_cua_90 == "TRAI" else "PHẢI"
            nhan_chieu_ui = "[LÙI|ĐUÔI ID87]" if chieu_chay_lui else "[TIẾN|ĐẦU ID20]"
            if not self.dry_run and not driver_ok:
                trang_thai = f"LỖI MẤT KẾT NỐI DRIVER ({self.com_driver}) - XE ĐỨNG IM!"
            elif che_do_20092004 == "PHANH_CHUYEN_CHIEU_LUI":
                trang_thai = f"THẺ {TAG_LUI_THEO_LINE}: DỪNG CHUYỂN SANG LÙI LIÊN TỤC THEO LINE"
            elif che_do_goc_90 == "DI_THEM_GOC_90":
                hanh_dong_90_ui = "LÙI THẲNG THÊM" if chieu_chay_lui else "ĐI THẲNG THÊM"
                trang_thai = (
                    f"{nhan_chieu_ui} GÓC 90° ({ten_huong_90_ui}): {hanh_dong_90_ui} "
                    f"{min(quang_duong_them_90_cm, s_da_tien_goc_90_cm)*10.0:.0f}/{quang_duong_them_90_cm*10.0:.0f}mm"
                )
            elif che_do_goc_90 == "PHANH_TRUOC_XOAY_90":
                trang_thai = f"{nhan_chieu_ui} GÓC 90° ({ten_huong_90_ui}): DỪNG TẠI {quang_duong_them_90_cm*10.0:.0f}mm -> CHUẨN BỊ XOAY"
            elif che_do_goc_90 == "XOAY_90":
                trang_thai = f"{nhan_chieu_ui} GÓC 90° ({ten_huong_90_ui}): XOAY 90° {ten_huong_90_ui} ({min(90.0, goc_da_xoay_goc_90_do):.0f}°/90°)"
            elif hoan_tat_du_3_the:
                trang_thai = f"ĐÃ DỪNG HẲN - ĐỦ {so_the_da_gap}/{self.so_the_muc_tieu} THẺ (ID CUỐI: {the_hien_tai})"
            elif dang_dung_tai_the:
                trang_thai = (
                    f"DỪNG THẺ #{so_the_da_gap}/{self.so_the_muc_tieu} [ID: {the_hien_tai}] "
                    f"(Còn {thoi_gian_con_lai_dung:.1f}s)"
                )
            elif hoan_tat_dung:
                trang_thai = f"ĐÃ DỪNG ÊM (SAU {self.quang_duong_muc_tieu/100.0:.0f}M)"
            elif da_bat_dau_giam_toc:
                trang_thai = f"GIẢM TỐC SAU {self.quang_duong_muc_tieu/100.0:.0f}M ({van_toc_thuc:.1f}cm/s)"
            elif van_toc_thuc <= 0.0:
                trang_thai = "DỪNG XE"
            elif not on_line and che_do_cam_bien == "GIU_HUONG_TIM_LINE":
                tim_trai = (error_pid > 0) ^ self.dao_chieu
                trang_thai = f"{nhan_chieu_ui} TÌM LINE TRÁI" if tim_trai else f"{nhan_chieu_ui} TÌM LINE PHẢI"
            elif not on_line:
                trang_thai = f"{nhan_chieu_ui} MẤT LINE (0mm)"
            elif abs(error_pid) <= self.deadband_val:
                trang_thai = f"{nhan_chieu_ui} ĐI THẲNG (TÂM)"
            elif (w_pid > 0) ^ self.dao_chieu:
                trang_thai = f"{nhan_chieu_ui} LÁI TRÁI (PID)"
            else:
                trang_thai = f"{nhan_chieu_ui} LÁI PHẢI (PID)"

            if seek_home:
                trang_thai = f"TÌM HOME | {trang_thai}"

            # 8. Thống kê PID (chỉ thống kê khi xe đang bám line)
            if (not dang_dung_tai_the) and (not hoan_tat_du_3_the) and (che_do_20092004 == "") and (che_do_goc_90 == ""):
                if on_line:
                    self.tong_mau_pid += 1
                    abs_e = abs(error_pid)
                    self.tong_abs_e += abs_e
                    self.tong_sq_e += error_pid * error_pid
                    if abs_e > self.max_abs_e:
                        self.max_abs_e = abs_e

                    if abs_e <= 10.0:
                        self.mau_bam_tam += 1
                    elif abs_e <= 30.0:
                        self.mau_lech_vua += 1
                    else:
                        self.mau_lech_nang += 1

                    if abs_e >= 3.5:
                        dau_hien_tai = 1 if error_pid > 0 else -1
                        if dau_truoc_do != 0 and dau_hien_tai != dau_truoc_do:
                            self.so_lan_doi_dau += 1
                            if cur_peak_after_cross > self.max_overshoot_after_cross:
                                self.max_overshoot_after_cross = cur_peak_after_cross
                            cur_peak_after_cross = abs_e
                        else:
                            if abs_e > cur_peak_after_cross:
                                cur_peak_after_cross = abs_e
                        dau_truoc_do = dau_hien_tai
                else:
                    self.mau_mat_line += 1

            # 9. Tính tần số vòng lặp thực tế (Hz)
            t_now = time.perf_counter()
            window_timestamps.append(t_now)
            if len(window_timestamps) >= 2:
                dt_win = window_timestamps[-1] - window_timestamps[0]
                hz = (len(window_timestamps) - 1) / dt_win if dt_win > 0 else 0.0
            else:
                hz = 0.0

            e_tr_log = e_truoc_val if e_truoc_val is not None else 0.0
            e_sa_log = e_sau_val if e_sau_val is not None else 0.0

            # Đẩy dữ liệu vào bộ đệm Matplotlib
            with self.lock:
                self.t_buf.append(rel_t)
                self.e_tr_buf.append(e_tr_log)
                self.e_sa_buf.append(e_sa_log)
                self.e_pid_buf.append(error_pid)   
                self.rpm_2006_buf.append(rpm_2006)
                self.rpm_2007_buf.append(rpm_2007)
                self.p_buf.append(self.pid.p_term)
                self.i_buf.append(self.pid.i_term)
                self.d_buf.append(self.pid.d_term)
                self.w_buf.append(w_pid)

                self.cur_hz = hz
                self.cur_dist_cm = quang_duong_da_di_cm
                self.cur_v_cm_s = -van_toc_thuc if not chieu_tien_driver else van_toc_thuc
                self.cur_e_tr = e_tr_log
                self.cur_e_sa = e_sa_log
                self.cur_e_pid = error_pid
                self.cur_de_dt = self.pid.de_dt
                self.cur_p = self.pid.p_term
                self.cur_i = self.pid.i_term
                self.cur_d = self.pid.d_term
                self.cur_w = w_pid
                self.cur_rpm_2006 = rpm_2006
                self.cur_rpm_2007 = rpm_2007
                self.cur_trang_thai = trang_thai
                self.cur_mode = che_do_cam_bien
                self.cur_tag = the_hien_tai
                self.so_the_da_gap = so_the_da_gap
                self.dang_dung_tai_the = dang_dung_tai_the
                self.thoi_gian_con_lai_dung_the = thoi_gian_con_lai_dung
                self.che_do_20092004 = che_do_20092004
                self.tien_do_20092004 = tien_do_20092004
                self.chieu_chay_lui = chieu_chay_lui
                self.che_do_goc_90 = che_do_goc_90
                self.huong_cua_90 = huong_cua_90
                self.tien_do_goc_90 = tien_do_goc_90
                self.driver_connected = driver_ok or self.dry_run

            # 10. Ghi log chi tiết (mỗi 80ms)
            if (t_now - last_log_time) >= 0.080 or hoan_tat_dung:
                last_log_time = t_now
                v_signed = -van_toc_thuc if not chieu_tien_driver else van_toc_thuc
                self.csv_writer.writerow([
                    f"{rel_t:.3f}",
                    f"{hz:.1f}",
                    f"{quang_duong_da_di_cm:.2f}",
                    f"{e_tr_log:.2f}",
                    f"{raw_truoc_val:.0f}",
                    mask_tr,
                    f"{e_sa_log:.2f}",
                    f"{raw_sau_val:.0f}",
                    mask_sa,
                    f"{error_pid:.2f}",
                    f"{self.pid.de_dt:.1f}",
                    f"{self.pid.p_term:.4f}",
                    f"{self.pid.i_term:.4f}",
                    f"{self.pid.d_term:.4f}",
                    f"{w_pid:.4f}",
                    f"{v_signed:.2f}",
                    rpm_2006,
                    rpm_2007,
                    che_do_cam_bien,
                    the_hien_tai,
                    so_the_da_gap,
                ])

                bits_lead_log = info_lead.get("hall_bits") if info_lead else None
                hall_log_str = (
                    ("".join(str(b) for b in bits_lead_log[0:8]) + "|" + "".join(str(b) for b in bits_lead_log[8:16]))
                    if bits_lead_log and len(bits_lead_log) == 16
                    else "-----------------"
                )
                pts_sp_log = info_lead.get("pts_same_pole", 0) if info_lead else 0
                log_line = (
                    f"[{time.strftime('%H:%M:%S')}.{int((t_now % 1)*1000):03d}] "
                    f"t={rel_t:>6.2f}s | S={quang_duong_da_di_cm:>6.1f}cm | Thẻ:{so_the_da_gap}({the_hien_tai}) | "
                    f"Tr:{e_tr_log:>+6.1f}(M{mask_tr}) Sa:{e_sa_log:>+6.1f}(M{mask_sa}) H:{hall_log_str}(P{pts_sp_log}) | "
                    f"e:{error_pid:>+6.1f}mm | W:{w_pid:>+6.3f} | "
                    f"V:{v_signed:>+5.2f} | 2006/2007:{rpm_2006:>3}/{rpm_2007:<3} | {trang_thai}"
                )
                self.f_txt.write(log_line + "\n")

            # 11. In ra màn hình Console mỗi 200ms
            if (t_now - last_print_time) >= 0.20 or hoan_tat_dung:
                last_print_time = t_now
                v_signed = -van_toc_thuc if not chieu_tien_driver else van_toc_thuc
                print(
                    f"[{time.strftime('%H:%M:%S')}] Thẻ:{so_the_da_gap} (ID:{the_hien_tai}) | "
                    f"S:{quang_duong_da_di_cm:>5.1f}cm | V:{v_signed:>+5.2f}cm/s | "
                    f"Tr:{e_tr_log:>+5.1f} Sa:{e_sa_log:>+5.1f} -> e:{error_pid:>+5.1f}mm | "
                    f"RPM:{rpm_2006:>3}/{rpm_2007:<3} | {trang_thai}"
                )

            if hoan_tat_dung:
                if self.bo_driver is not None:
                    self.bo_driver.cap_nhat_rpm(0, 0, tien=True)
                if hoan_tat_du_3_the:
                    ds_id = ", ".join(
                        f"#{stt}:{tid}" for stt, tid, _, _ in self.danh_sach_the_da_gap
                    )
                    print(
                        f"\n[HOÀN TẤT] Xe đã gặp đủ {so_the_da_gap}/{self.so_the_muc_tieu} thẻ RFID ({ds_id}) và DỪNG HẲN tại S = {quang_duong_da_di_cm:.1f} cm!"
                    )
                    self.da_hoan_tat_3_the = True
                else:
                    print(
                        f"\n[HOÀN TẤT] Xe đã chạy đủ {self.quang_duong_muc_tieu/100.0:.1f}m và giảm tốc dừng êm ái tại tổng quãng đường S = {quang_duong_da_di_cm:.1f} cm!"
                    )
                    self.da_hoan_tat_5m = True
                self.running = False
                break

            elapsed = time.perf_counter() - t0
            remain = chu_ky_muc_tieu - elapsed
            if remain > 0.0005:
                time.sleep(remain)


def hien_thi_do_thi_pid(bo_agv: BoVanHanhAGVPID):
    """Giao diện Matplotlib thời gian thực giám sát trực tiếp PID, thẻ RFID, 2 cảm biến từ và tốc độ 2 bánh."""
    plt.style.use(
        "seaborn-v0_8-darkgrid"
        if "seaborn-v0_8-darkgrid" in plt.style.available
        else "default"
    )
    fig, (ax_err, ax_rpm, ax_bar) = plt.subplots(
        3, 1, figsize=(12.6, 8.2), gridspec_kw={"height_ratios": [2.2, 1.6, 1.15]}
    )
    fig.canvas.manager.set_window_title(
        "AGV | HOME → lấy pallet → trả pallet" if bo_agv.station else "AGV | PID hai chiều + RFID"
    )

    # 1. Đồ thị Sai số Cảm biến Trước, Sau & Sai số tổng hợp PID
    ax_err.set_title(
        "1. ĐỘ LỆCH VẠCH TỪ (TRƯỚC ID 20, SAU ID 87), SAI SỐ PID & TRẠNG THÁI THẺ RFID (ID 15)",
        fontsize=10.5,
        fontweight="bold",
    )
    ax_err.set_ylabel("Độ lệch (mm)")
    ax_err.set_xlim(0.0, 10.0)
    ax_err.set_ylim(-82, 82)
    ax_err.axhline(0, color="black", linestyle="-", linewidth=1.1, alpha=0.6)
    ax_err.axhspan(-10, 10, color="#d4edda", alpha=0.35, label="Vùng bám tâm tốt (±10 mm)")

    (line_tr,) = ax_err.plot([], [], color="#0275d8", linewidth=1.8, alpha=0.85, label="Trước ID 20 (mm)")
    (line_sa,) = ax_err.plot([], [], color="#f0ad4e", linewidth=1.6, linestyle="--", alpha=0.80, label="Sau ID 87 (mm)")
    (line_pid,) = ax_err.plot([], [], color="#28a745", linewidth=2.6, label="Sai số e_PID (0.9*Trước + 0.1*Sau)")
    ax_err.legend(loc="upper right", fontsize=8.5, ncol=4, framealpha=0.92)

    info_box = ax_err.text(
        0.012,
        0.95,
        "Đang khởi tạo vòng lặp PID + RFID...",
        transform=ax_err.transAxes,
        fontsize=8.8,
        fontweight="bold",
        verticalalignment="top",
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#f8f9fa", edgecolor="#343a40", alpha=0.93),
    )

    rfid_box = ax_err.text(
        0.988,
        0.18,
        "THẺ RFID: Chưa gặp thẻ",
        transform=ax_err.transAxes,
        fontsize=9.5,
        fontweight="bold",
        horizontalalignment="right",
        verticalalignment="bottom",
        bbox=dict(boxstyle="round,pad=0.45", facecolor="#e7f1ff", edgecolor="#0275d8", alpha=0.95),
    )

    # 2. Đồ thị Tốc độ 2 bánh xe (RPM 2006 vs RPM 2007)
    rpm_chuan = DRIVER_AUTO_AGV.van_toc_sang_rpm(bo_agv.v_thang)
    ax_rpm.set_title(
        "2. ĐÁP ỨNG ĐỘNG CƠ 2 BÁNH TỪ BỘ ĐIỀU KHIỂN PID (REG 2006 vs REG 2007)",
        fontsize=10.2,
        fontweight="bold",
    )
    ax_rpm.set_ylabel("Tốc độ (RPM)")
    ax_rpm.set_xlim(0.0, 10.0)
    ax_rpm.set_ylim(-15, max(350, int(rpm_chuan * 1.95)))
    ax_rpm.axhline(
        rpm_chuan,
        color="gray",
        linestyle=":",
        linewidth=1.0,
        label=f"RPM chuẩn {bo_agv.v_thang:.1f} cm/s ({rpm_chuan} RPM)",
    )

    (line_rpm2006,) = ax_rpm.plot([], [], color="#d9534f", linewidth=2.2, label="Kênh Reg 2006 (RPM)")
    (line_rpm2007,) = ax_rpm.plot([], [], color="#0275d8", linewidth=2.2, label="Kênh Reg 2007 (RPM)")
    ax_rpm.legend(loc="upper right", fontsize=8.5, ncol=3, framealpha=0.92)

    pid_terms_box = ax_rpm.text(
        0.012,
        0.92,
        "",
        transform=ax_rpm.transAxes,
        fontsize=9.0,
        fontweight="bold",
        verticalalignment="top",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#fff3cd", edgecolor="#856404", alpha=0.92),
    )

    # 3. Thanh 16 mắt cảm biến Hall S1..S16 & Vị trí tức thời
    ax_bar.set_title(
        "3. THANH 16 MẮT HALL S1..S16 (-75mm .. +75mm) & TRẠNG THÁI ĐÁNH LÁI TỨC THỜI",
        fontsize=10.0,
        fontweight="bold",
    )
    ax_bar.set_xlim(-82, 82)
    ax_bar.set_ylim(-1.05, 1.05)
    ax_bar.set_yticks([])
    ax_bar.set_xticks(HALL_POSITIONS_MM)
    ax_bar.set_xticklabels([f"S{i+1}\n{int(p)}" for i, p in enumerate(HALL_POSITIONS_MM)], fontsize=7.5)
    ax_bar.set_xlabel("Tọa độ 16 mắt cảm biến Hall (mm) — Đóng cửa sổ đồ thị hoặc nhấn Ctrl+C để dừng xe an toàn")

    ax_bar.axvspan(-10, 10, color="#d4edda", alpha=0.55)
    ax_bar.axvline(0, color="black", linestyle="-", linewidth=1.2)

    ax_bar.plot(HALL_POSITIONS_MM, [0.55] * 16, "o", markersize=7.5, color="#ced4da", alpha=0.7)
    (hall_on_tr,) = ax_bar.plot([], [], "o", markersize=9.5, color="#ff3b30", label="Mắt Hall Trước (ID 20)")
    ax_bar.plot(HALL_POSITIONS_MM, [-0.55] * 16, "o", markersize=7.5, color="#ced4da", alpha=0.7)
    (hall_on_sa,) = ax_bar.plot([], [], "o", markersize=9.5, color="#ff9500", label="Mắt Hall Sau (ID 87)")

    (marker_tr,) = ax_bar.plot([0], [0.22], marker="v", markersize=13, color="#0275d8", label="Mũi xe (ID 20)")
    (marker_sa,) = ax_bar.plot([0], [-0.22], marker="^", markersize=13, color="#f0ad4e", label="Đuôi xe (ID 87)")
    (marker_pid,) = ax_bar.plot([0], [0.0], marker="o", markersize=14, color="#28a745", label="Tâm e_PID")
    ax_bar.legend(loc="upper right", fontsize=7.8, ncol=5)

    state_label = ax_bar.text(
        0.015,
        0.78,
        "",
        transform=ax_bar.transAxes,
        fontsize=10.0,
        fontweight="bold",
    )

    plt.tight_layout()

    def cap_nhat_gui(_frame):
        with bo_agv.lock:
            if not bo_agv.t_buf:
                info_box.set_text("Chưa có mẫu PID")
                state_label.set_text(f"TRẠNG THÁI XE: {bo_agv.cur_trang_thai}")
                if bo_agv.so_the_da_gap:
                    rfid_box.set_text(f"THẺ RFID: {bo_agv.cur_tag} ({RFID_AGV.mo_ta_the(bo_agv.cur_tag)})")
                return

            t_list = list(bo_agv.t_buf)
            tr_list = list(bo_agv.e_tr_buf)
            sa_list = list(bo_agv.e_sa_buf)
            pid_list = list(bo_agv.e_pid_buf)
            r2006_list = list(bo_agv.rpm_2006_buf)
            r2007_list = list(bo_agv.rpm_2007_buf)

            hz = bo_agv.cur_hz
            dist_cm = bo_agv.cur_dist_cm
            v_cm_s = bo_agv.cur_v_cm_s
            e_tr = bo_agv.cur_e_tr
            e_sa = bo_agv.cur_e_sa
            e_pid = bo_agv.cur_e_pid
            de_dt = bo_agv.cur_de_dt
            p_val = bo_agv.cur_p
            i_val = bo_agv.cur_i
            d_val = bo_agv.cur_d
            w_val = bo_agv.cur_w
            r2006 = bo_agv.cur_rpm_2006
            r2007 = bo_agv.cur_rpm_2007
            trang_thai = bo_agv.cur_trang_thai
            cur_tag = bo_agv.cur_tag
            so_the = bo_agv.so_the_da_gap
            ds_the = list(bo_agv.danh_sach_the_da_gap)
            dang_dung_the = bo_agv.dang_dung_tai_the
            con_lai_s = bo_agv.thoi_gian_con_lai_dung_the
            che_do_2009 = bo_agv.che_do_20092004
            tien_do_2009 = bo_agv.tien_do_20092004
            dang_lui_line = bo_agv.chieu_chay_lui
            che_do_90 = bo_agv.che_do_goc_90
            tien_do_90 = bo_agv.tien_do_goc_90
            drv_ok = bo_agv.driver_connected

        t_latest = t_list[-1]
        x_min = max(0.0, t_latest - 10.0)
        x_max = max(10.0, t_latest + 0.25)
        ax_err.set_xlim(x_min, x_max)
        ax_rpm.set_xlim(x_min, x_max)

        line_tr.set_data(t_list, tr_list)
        line_sa.set_data(t_list, sa_list)
        line_pid.set_data(t_list, pid_list)

        line_rpm2006.set_data(t_list, r2006_list)
        line_rpm2007.set_data(t_list, r2007_list)

        info_tr = modbus_rs485_AGV.lay_chi_tiet_slave(SENSOR_TRUOC_ID)
        if info_tr and info_tr.get("hall_bits"):
            xs_tr = [HALL_POSITIONS_MM[i] for i, b in enumerate(info_tr["hall_bits"]) if b]
            hall_on_tr.set_data(xs_tr, [0.55] * len(xs_tr))
        else:
            hall_on_tr.set_data([], [])

        info_sa = modbus_rs485_AGV.lay_chi_tiet_slave(SENSOR_SAU_ID)
        if info_sa and info_sa.get("hall_bits"):
            xs_sa = [HALL_POSITIONS_MM[i] for i, b in enumerate(info_sa["hall_bits"]) if b]
            hall_on_sa.set_data(xs_sa, [-0.55] * len(xs_sa))
        else:
            hall_on_sa.set_data([], [])

        marker_tr.set_data([e_tr], [0.22])
        marker_sa.set_data([e_sa], [-0.22])
        marker_pid.set_data([e_pid], [0.0])

        info_box.set_text(
            f"Thời gian: {t_latest:>5.1f}s | Quãng đường S: {dist_cm:>5.1f} cm | Số thẻ đã gặp: {so_the} | Vận tốc: {v_cm_s:+.2f} cm/s ({hz:.1f} Hz)\n"
            f"Trước (ID 20) : {e_tr:>+6.1f} mm | Sau (ID 87): {e_sa:>+6.1f} mm | Sai số e_PID: {e_pid:>+6.1f} mm (de/dt: {de_dt:>+5.0f} mm/s)"
        )

        if ds_the:
            lich_su_the = " -> ".join(f"#{stt}:{tid}" for stt, tid, _, _ in ds_the)
        else:
            lich_su_the = "Chưa quét được thẻ nào"

        if not drv_ok:
            rfid_box.set_text(
                f"[!] LỖI KHÔNG MỞ ĐƯỢC DRIVER ({bo_agv.com_driver}) - ĐANG THỬ KẾT NỐI LẠI...\n"
                f"Kiểm tra cáp USB-RS485 {bo_agv.com_driver} hoặc đóng cửa sổ Python cũ đang chạy ngầm!"
            )
        elif che_do_2009 != "":
            rfid_box.set_text(
                f"THẺ {TAG_LUI_THEO_LINE} (LÙI LIÊN TỤC THEO LINE): {tien_do_2009}\n"
                f"Lịch sử thẻ: {lich_su_the}"
            )
        elif che_do_90 != "":
            rfid_box.set_text(
                f"XỬ LÝ GÓC CUA 90° ({'ĐUÔI ID 87' if dang_lui_line else 'ĐẦU ID 20'}): {tien_do_90}\n"
                f"Lịch sử thẻ: {lich_su_the}"
            )
        elif dang_dung_the:
            rfid_box.set_text(
                f"ĐANG DỪNG TẠI THẺ #{so_the} - ID: {cur_tag} (Còn {con_lai_s:.1f}s)\n"
                f"Lịch sử thẻ: {lich_su_the}"
            )
        elif dang_lui_line:
            rfid_box.set_text(
                f"CHẾ ĐỘ LÙI LIÊN TỤC THEO LINE (THẺ {TAG_LUI_THEO_LINE}) | ĐUÔI ID 87 QUÉT CUA 90°\n"
                f"Lịch sử thẻ: {lich_su_the}"
            )
        else:
            ghi_chu = tien_do_90 or tien_do_2009
            rfid_box.set_text(
                f"THẺ RFID GẦN NHẤT: {cur_tag} {f'({ghi_chu})' if ghi_chu else ''}\n"
                f"Lịch sử thẻ: {lich_su_the}"
            )

        pid_terms_box.set_text(
            f"Chi tiết PID  : P = {p_val:>+6.3f} | I = {i_val:>+6.3f} | D = {d_val:>+6.3f}  ==>  W_pid = {w_val:>+6.3f} rad/s\n"
            f"Tốc độ 2 bánh : Reg 2006 = {r2006:>3} RPM | Reg 2007 = {r2007:>3} RPM | Chênh lệch dRPM = {r2007 - r2006:>+4} RPM"
        )

        state_label.set_text(f"TRẠNG THÁI XE: {trang_thai}")
        if not drv_ok:
            state_label.set_color("#d9534f")
        elif che_do_2009 != "" or che_do_90 != "" or "DỪNG" in trang_thai or "GIẢM TỐC" in trang_thai:
            state_label.set_color("#0275d8")
        elif abs(e_pid) <= 10.0:
            state_label.set_color("#28a745")
        else:
            state_label.set_color("#d9534f")

    _ani = FuncAnimation(fig, cap_nhat_gui, interval=60, blit=False, cache_frame_data=False)
    plt.show()


def mo_phong_tuyen_rfid():
    """Phát lại các sự kiện giả định trên sơ đồ, không kết nối phần cứng."""
    home = RFID_AGV.TAG_HOME
    take = RFID_AGV.TAG_LAY_PALLET
    tra = RFID_AGV.TAG_TRA_PALLET
    # Các sự kiện ngã ba, bắt lại line và RFID dưới đây đều là dữ liệu mô phỏng.
    tuyen = (
        "00000001", "CUA", take, "LUI_TAKE", "NGA_BA_TAKE", "THANG",
        "CUA", "THANG", "00000002", "CUA", "THANG",
        "00000004", "CUA", "THANG", "00000005", tra,
        "LUI_RETURN", "NGA_BA_RETURN", "THANG", "00000010", "CUA", "THANG", home,
    )
    mo_ta = {
        "THANG": "Bắt lại line thẳng | 30 cm/s",
        "CUA": "Cua 90° | 7 cm/s",
        take: f"{take} TAKE | Dừng, lấy pallet",
        tra: f"{tra} RETURN | Dừng, trả pallet",
        "LUI_TAKE": "Lùi khỏi TAKE, chờ cảm biến từ đuôi ID 87 gặp ngã ba",
        "NGA_BA_TAKE": "ID 87 gặp ngã ba | Rẽ sang nhánh chưa đi, hướng 00000002 | 7 cm/s",
        "LUI_RETURN": "Lùi khỏi RETURN, chờ cảm biến từ đuôi ID 87 gặp ngã ba",
        "NGA_BA_RETURN": "ID 87 gặp ngã ba | Rẽ sang nhánh chưa đi, hướng 00000010 về HOME | 7 cm/s",
        home: f"{home} HOME | Dừng",
    }
    print("[MÔ PHỎNG] Chỉ phát sự kiện trên sơ đồ. Nhấn Ctrl+C để thoát.")
    print(mo_ta[home])
    try:
        while True:
            if input("Nhập RUN tại HOME: ").strip() != "RUN":
                continue
            print("Rời HOME | 30 cm/s")
            for su_kien in tuyen:
                if su_kien in RFID_AGV.THE_GIAM_TOC:
                    print(f"{su_kien} | Giảm tốc, giữ 20 cm/s đến trạm hoặc góc cua")
                else:
                    print(mo_ta[su_kien])
    except (EOFError, KeyboardInterrupt):
        print("\nĐã kết thúc mô phỏng.")


def main():
    if os.name == "nt":
        for stream in (sys.stdout, sys.stderr):
            if hasattr(stream, "reconfigure"):
                try:
                    stream.reconfigure(encoding="utf-8")
                except Exception:
                    pass

    parser = argparse.ArgumentParser(
        description="AGV bám line PID: HOME → RUN → lấy pallet → trả pallet → dừng"
    )
    parser.add_argument("--com-lift", "--lift-port", default="COM12", help="Cổng USB-TTL của STM32 (mặc định: %(default)s)")
    lift_mode = parser.add_mutually_exclusive_group()
    lift_mode.add_argument("--check-rfid", action="store_true",
                           help="Đọc và hiển thị thẻ thật trên cổng cảm biến khi xe đứng yên")
    lift_mode.add_argument("--simulate-route", action="store_true",
                           help="Mô phỏng ngoại tuyến tuyến RFID HOME, TAKE, RETURN, HOME")
    lift_mode.add_argument("--check-lift", action="store_true", help="Chỉ gửi lệnh dừng S và đọc công tắc STM32 một lần, rồi thoát")
    lift_mode.add_argument("--recover-lift", action="store_true",
                           help="Dừng bánh, nâng xy lanh ở PA0, thu càng đến PA1 rồi thoát")
    lift_mode.add_argument("--finish-drop", action="store_true",
                           help="Từ PA0: hạ xy lanh, lùi bám line 1 m từ vị trí hiện tại, chờ xác nhận rồi nâng và thu về PA1")
    parser.add_argument("--legacy-rfid", action="store_true", help="Chạy chương trình RFID cũ")
    distance = parser.add_mutually_exclusive_group()
    distance.add_argument("--back-seconds", type=float, help="Số giây đã hiệu chuẩn để lùi 1 m; mặc định 100 / tốc độ (cm/s)")
    distance.add_argument("--pulses-per-meter", type=int, help="Dừng sau số xung encoder đã đo trên 1 m (PA6)")
    parser.add_argument("--com-sensors", type=str, default=COM_SENSORS, help=f"Cổng COM cảm biến từ + RFID (mặc định: {COM_SENSORS})")
    parser.add_argument("--com-driver", type=str, default=COM_DRIVER, help=f"Cổng COM Driver động cơ (mặc định: {COM_DRIVER})")
    parser.add_argument("--kp", type=float, default=KP, help=f"Hệ số KP (mặc định: {KP})")
    parser.add_argument("--ki", type=float, default=KI, help=f"Hệ số KI (mặc định: {KI})")
    parser.add_argument("--kd", type=float, default=KD, help=f"Hệ số KD (mặc định: {KD})")
    parser.add_argument("--v", type=float, default=VAN_TOC_DI_THANG, help=f"Vận tốc đi thẳng cm/s, tối đa {VAN_TOC_TOI_DA} (mặc định: {VAN_TOC_DI_THANG})")
    parser.add_argument("--v-cua", type=float, default=VAN_TOC_VAO_CUA, help=f"Vận tốc vào cua cm/s (mặc định: {VAN_TOC_VAO_CUA})")
    parser.add_argument("--back-dist", type=float, default=QUANG_DUONG_LUI_CM, help=f"Quãng đường đi lùi khi gặp thẻ 20092004 (cm, mặc định: {QUANG_DUONG_LUI_CM}cm = 1m)")
    parser.add_argument("--back-v", type=float, default=VAN_TOC_LUI_CM_S, help=f"Vận tốc đi lùi cm/s (mặc định: {VAN_TOC_LUI_CM_S})")
    parser.add_argument("--turn-v", type=float, default=VAN_TOC_BANH_QUEO_CM_S, help=f"Vận tốc bánh khi quẹo trái 90 độ cm/s (mặc định: {VAN_TOC_BANH_QUEO_CM_S})")
    parser.add_argument("--turn-time", type=float, default=THOI_GIAN_QUEO_TRAI_90_GIAY, help=f"Thời gian quẹo 90 độ (giây, mặc định: {THOI_GIAN_QUEO_TRAI_90_GIAY}s)")
    parser.add_argument("--corner-dist", type=float, default=QUANG_DUONG_TIEN_TRUOC_KHI_CUA_90_CM, help=f"Quãng đường tiến thêm sau khi ĐẦU XE (ID 20) phát hiện góc cua 90° (cm, mặc định: {QUANG_DUONG_TIEN_TRUOC_KHI_CUA_90_CM}cm)")
    parser.add_argument("--corner-back-dist", type=float, default=QUANG_DUONG_LUI_TRUOC_KHI_CUA_90_CM, help=f"Quãng đường lùi thêm sau khi ĐUÔI XE (ID 87) phát hiện góc cua 90° khi lùi (cm, mặc định: {QUANG_DUONG_LUI_TRUOC_KHI_CUA_90_CM}cm)")
    parser.add_argument("--corner-v", type=float, default=VAN_TOC_TIEN_GOC_90_CM_S, help=f"Vận tốc đi thẳng vào tâm góc cua 90° (cm/s, mặc định: {VAN_TOC_TIEN_GOC_90_CM_S})")
    parser.add_argument("--no-corner90", action="store_true", help="Tắt chế độ tự động phát hiện & cua góc 90 độ")
    parser.add_argument("--invert-corner", action="store_true", help="Đảo ngược hướng Trái/Phải khi phát hiện góc cua 90°")
    parser.add_argument("--max-tags", type=int, default=SO_THE_MUC_TIEU, help=f"Số thẻ trạm thường cần gặp để dừng hẳn (mặc định: {SO_THE_MUC_TIEU})")
    parser.add_argument("--tag-stop", type=float, default=THOI_GIAN_DUNG_MOI_THE, help=f"Thời gian dừng xe tại thẻ thường (giây, mặc định: {THOI_GIAN_DUNG_MOI_THE}s)")
    parser.add_argument("--dist", type=float, default=QUANG_DUONG_MUC_TIEU_CM, help="Giới hạn quãng đường tối đa (cm, mặc định 0 = không giới hạn)")
    parser.add_argument("--ramp-down", type=float, default=THOI_GIAN_GIAM_TOC_DUNG, help=f"Thời gian giảm tốc từ từ nếu dùng --dist (s, mặc định: {THOI_GIAN_GIAM_TOC_DUNG}s)")
    parser.add_argument("--w-max", type=float, default=W_MAX, help=f"Giới hạn tốc độ góc W_max rad/s (mặc định: {W_MAX})")
    parser.add_argument("--deadband", type=float, default=DEADBAND_MM, help=f"Vùng chết tâm mm (mặc định: {DEADBAND_MM})")
    parser.add_argument("--invert-steer", action="store_true", help="Đảo chiều đánh lái Trái/Phải")
    parser.add_argument("--dry-run", action="store_true", help="Chỉ đọc cảm biến + tính PID + ghi log, không quay động cơ")
    parser.add_argument("--no-gui", action="store_true", help="Chạy không mở cửa sổ đồ thị Matplotlib")
    args = parser.parse_args()
    if args.check_rfid:
        RFID_AGV.test_doc_rfid_doc_lap(args.com_sensors.strip())
        return
    if args.simulate_route:
        mo_phong_tuyen_rfid()
        return

    com_sensors = os.path.normcase(args.com_sensors.strip())
    com_driver = os.path.normcase(args.com_driver.strip())
    com_lift = os.path.normcase(args.com_lift.strip())
    if args.finish_drop and (args.dry_run or args.legacy_rfid):
        parser.error("--finish-drop cần driver và STM32 ở chế độ pallet")
    if args.check_lift or args.recover_lift:
        if com_lift in (com_sensors, com_driver):
            parser.error("Cổng USB-TTL phải riêng với hai cổng RS485")
        if args.recover_lift and (args.dry_run or args.legacy_rfid or com_driver == com_sensors):
            parser.error("--recover-lift cần cổng driver riêng và chạy độc lập với --dry-run/--legacy-rfid")
        try:
            with serial.Serial(com_lift, 9600, timeout=0.25, write_timeout=0.25) as port:
                port.reset_input_buffer()
                lift = pallet_AGV.Lift(port)
                if args.recover_lift:
                    wheels = DRIVER_AUTO_AGV.ket_noi_driver(com_driver, BAUDRATE)
                    if wheels is None:
                        parser.exit(1, f"Chưa thể xác nhận dừng bánh trên {com_driver}.\n")
                    with wheels:
                        DRIVER_AUTO_AGV.dung_xe(wheels, verify=True)
                        time.sleep(0.5)
                        lift.prepare_for_route(print)
                    return
                mask, _, _ = lift.read()
                print(f"STM32 {com_lift}: {pallet_AGV.input_levels(mask)}")
                if not mask & pallet_AGV.REAR:
                    parser.exit(1, "Càng chưa báo chạm công tắc đuôi.\n")
        except KeyboardInterrupt:
            parser.exit(1, "Đã ngắt thao tác cơ cấu.\n")
        except (OSError, ValueError, RuntimeError) as exc:
            parser.exit(1, f"Lỗi khi kiểm tra hoặc điều khiển cơ cấu: {exc}\n")
        return
    if not args.legacy_rfid:
        if len({com_sensors, com_driver, com_lift}) != 3:
            parser.error("Cần 3 cổng COM riêng cho cảm biến, driver và USB-TTL")
        if args.dist:
            parser.error("--dist dành cho --legacy-rfid")
        if args.back_seconds is not None and not 0 < args.back_seconds <= 120:
            parser.error("--back-seconds phải lớn hơn 0 và tối đa 120 giây")
        if args.pulses_per_meter is not None and not 0 < args.pulses_per_meter <= 0x7fffffff:
            parser.error("--pulses-per-meter cần số xung dương đã hiệu chuẩn")
        if not sys.stdin or not sys.stdin.isatty():
            parser.error("Hãy chạy trong Terminal tương tác để nhập RUN tại HOME")
    kp_val = args.kp
    ki_val = args.ki
    kd_val = args.kd
    v_thang = min(VAN_TOC_TOI_DA, max(0.5, args.v))
    if not args.legacy_rfid:
        v_thang = min(30.0, v_thang)
    v_cua = min(v_thang, max(0.5, args.v_cua))
    quang_duong_muc_tieu = max(0.0, args.dist)
    thoi_gian_giam_toc = max(0.5, args.ramp_down)
    w_max_val = args.w_max
    deadband_val = args.deadband
    dao_chieu = DAO_CHIEU_LAI or args.invert_steer
    so_the_muc_tieu = max(1, args.max_tags)
    thoi_gian_dung_the = max(0.5, args.tag_stop)

    print(f"[*] Các cổng COM đang cắm trên máy: {DRIVER_AUTO_AGV.liet_ke_cong_com()}")

    # 1. Mở cổng RS485 cho cụm cảm biến (COM7)
    ser_sensors = modbus_rs485_AGV.ket_noi_rs485_nhanh(
        com_sensors, BAUDRATE, timeout=0.035
    )
    if ser_sensors is None:
        print(f"[!] Lỗi: Không thể mở cổng Cảm biến ({com_sensors}). Hãy tắt cửa sổ đang giữ {com_sensors} (nếu có).")
        return

    # 2. Mở cổng RS485 riêng cho Driver (COM8)
    ser_driver = None
    bo_driver = None
    if not args.dry_run:
        ser_driver = DRIVER_AUTO_AGV.ket_noi_driver(com_driver, BAUDRATE, in_loi=True)
        if ser_driver is None:
            if not args.legacy_rfid:
                ser_sensors.close()
                parser.exit(1, f"Không mở được cổng driver {com_driver}\n")
            print(
                f"[!] CẢNH BÁO: Chưa mở được cổng Driver ({com_driver})! "
                f"Hệ thống sẽ tự động thử kết nối lại {com_driver} mỗi 1 giây..."
            )
        else:
            print(f"[OK] Đã kết nối cổng Driver động cơ ({com_driver}) thành công!")
            bo_driver = DRIVER_AUTO_AGV.BoDieuKhienDriverPID(
                ser_driver, slave_id=DRIVER_AUTO_AGV.SLAVE_ID, stop_on_error=not args.legacy_rfid
            )
    station = None
    if not args.legacy_rfid:
        lift = None
        try:
            if not args.dry_run:
                DRIVER_AUTO_AGV.dung_xe(ser_driver, verify=True)
                time.sleep(0.5)
                port = serial.Serial(com_lift, 9600, timeout=0.25, write_timeout=0.25)
                lift = pallet_AGV.Lift(port)
                port.reset_input_buffer()
            pid_lui = BoDieuKhienPIDBamLine(kp=kp_val, ki=ki_val, kd=kd_val, w_max=w_max_val,
                                             deadband_mm=deadband_val)
            station = pallet_AGV.Station(lift, bo_driver, min(10.0, v_thang), args.pulses_per_meter,
                                         reverse_rpm=dieu_khien_lui_tra_pallet(ser_sensors, pid_lui, dao_chieu),
                                         back_seconds=args.back_seconds)
            if args.finish_drop:
                station.finish_interrupted_drop(print)
                lift.port.close()
                ser_driver.close()
                ser_sensors.close()
                print("Đã kết thúc phục hồi. Xe đứng tại chỗ.")
                return
            if lift:
                mask, _, _ = lift.read()
                if mask & pallet_AGV.FRONT:
                    if input("Càng đang ở đầu xe. Nếu còn vướng pallet, thoát và dùng --finish-drop. "
                             "Chỉ nhập NANG khi càng đã trống để nâng và thu: ").strip() != "NANG":
                        raise RuntimeError("Càng chưa được xác nhận trống, xe giữ dừng")
                lift.prepare_for_route(print)
            station.check_rear()
        except (KeyboardInterrupt, EOFError, OSError, ValueError, RuntimeError) as exc:
            if lift:
                lift.port.close()
            if ser_driver:
                ser_driver.close()
            ser_sensors.close()
            if isinstance(exc, KeyboardInterrupt):
                parser.exit(1, "Đã ngắt khởi động cơ cấu.\n")
            parser.exit(1, f"Chưa thể chạy đến HOME: {exc}\n")

    bo_agv = BoVanHanhAGVPID(
        ser_sensors=ser_sensors,
        ser_driver=ser_driver,
        bo_driver=bo_driver,
        kp=kp_val,
        ki=ki_val,
        kd=kd_val,
        v_thang=v_thang,
        v_cua=v_cua,
        quang_duong_muc_tieu=quang_duong_muc_tieu,
        thoi_gian_giam_toc=thoi_gian_giam_toc,
        w_max_val=w_max_val,
        deadband_val=deadband_val,
        dao_chieu=dao_chieu,
        so_the_muc_tieu=so_the_muc_tieu,
        thoi_gian_dung_the=thoi_gian_dung_the,
        quang_duong_lui_cm=args.back_dist,
        v_lui=args.back_v,
        v_queo=args.turn_v,
        thoi_gian_queo_90=args.turn_time,
        bat_cua_90=(BAT_CHE_DO_CUA_90_TU_DONG and not args.no_corner90),
        quang_duong_tien_goc_90_cm=args.corner_dist,
        quang_duong_lui_goc_90_cm=args.corner_back_dist,
        v_tien_goc_90=min(args.corner_v, v_thang, 7.0) if station else args.corner_v,
        dao_chieu_goc_90=(DAO_CHIEU_HUONG_CUA_90 or args.invert_corner),
        dry_run=args.dry_run,
        com_driver=com_driver,
        station=station,
    )
    if bo_driver:
        bo_driver.bat_dau()
    bo_agv.bat_dau()

    try:
        if args.no_gui:
            while bo_agv.running:
                time.sleep(0.1)
        else:
            hien_thi_do_thi_pid(bo_agv)
    except KeyboardInterrupt:
        print("\n[!] Nhận lệnh dừng (Ctrl+C). Đang phanh dừng xe an toàn...")
    finally:
        bo_agv.dung_va_luu_log()
    if bo_agv.fault:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
