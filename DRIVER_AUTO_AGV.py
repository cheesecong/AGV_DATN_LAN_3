import threading
import time
import serial
import serial.tools.list_ports

SLAVE_ID = 10
WHEEL_RADIUS_CM = 9.0
PI = 3.141592653589793
KHOANG_CACH_2_BANH = 58.0  # cm
MAX_RPM = 3000

_lenh_huong_da_gui = ""
_van_toc_da_gui = -1.0
_thoi_gian_gui_cuoi = 0.0
_da_khoi_dong_tien = False
_last_rpm_2006 = -1
_last_rpm_2007 = -1


def liet_ke_cong_com() -> str:
    """Trả về chuỗi danh sách các cổng COM đang kết nối trên máy tính."""
    try:
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            return "Không tìm thấy cổng COM nào!"
        return ", ".join(f"{p.device} ({p.description})" for p in ports)
    except Exception:
        return "Không xác định"


def ModbusCRC(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def ket_noi_driver(com_port, baudrate=115200, in_loi=True):
    """Mở cổng COM riêng cho mạch Driver động cơ."""
    try:
        ser = serial.Serial(
            port=com_port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.025,
            write_timeout=0.15,
        )
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        return ser
    except Exception as e:
        if in_loi:
            print(f"[!] Lỗi mở cổng Driver ({com_port}): {e}")
            print(f"    -> Các cổng COM hiện có trên máy: {liet_ke_cong_com()}")
        return None


class DriverAckTimeout(TimeoutError):
    """Đã gửi lệnh nhưng chưa nhận đúng ACK của thanh ghi."""


def _wait_write_ack(ser, header, value):
    deadline = time.monotonic() + 0.10
    pending = bytearray()
    recent = bytearray()
    reg = int.from_bytes(header[2:4], "big")
    while time.monotonic() < deadline:
        chunk = ser.read(min(64, ser.in_waiting) or max(1, 8 - len(pending)))
        pending.extend(chunk)
        recent.extend(chunk)
        del recent[:-16]
        while len(pending) >= 2:
            func = pending[1]
            if func not in (0x10, 0x90):
                del pending[0]
                continue
            size = 8 if func == 0x10 else 5
            if len(pending) < size:
                break
            packet = pending[:size]
            if int.from_bytes(packet[-2:], "little") != ModbusCRC(packet[:-2]):
                del pending[0]
                continue
            del pending[:size]
            if packet[0] == header[0] and func == 0x90:
                raise OSError(f"Driver báo lỗi Modbus {packet[2]} khi ghi {reg}={value}")
            if packet[:-2] == header:
                return
            # ACK hợp lệ nhưng thuộc lệnh khác: tiếp tục chờ đúng thanh ghi.
    raise DriverAckTimeout(f"Driver chưa xác nhận thanh ghi {reg}={value}, RX={recent.hex(' ') or 'rỗng'}")


def WriteRegister16(ser, slaveID, reg, value, doc_phan_hoi=True):
    """
    Gửi lệnh Modbus FC16 (0x10) ghi 1 thanh ghi xuống Driver (ID 10)
    và chờ đọc gói phản hồi 8-byte từ Driver để chống xung đột bus RS485 tuyệt đối.
    """
    value = int(max(0, min(65535, value)))

    frame = bytearray(11)
    frame[0] = slaveID
    frame[1] = 0x10
    frame[2] = (reg >> 8) & 0xFF
    frame[3] = reg & 0xFF
    frame[4] = 0x00
    frame[5] = 0x01
    frame[6] = 0x02
    frame[7] = (value >> 8) & 0xFF
    frame[8] = value & 0xFF

    crc = ModbusCRC(frame[:9])
    frame[9] = crc & 0xFF
    frame[10] = (crc >> 8) & 0xFF

    if ser.in_waiting:
        ser.read(ser.in_waiting)
    try:
        sent = ser.write(frame)
    except serial.SerialTimeoutException as exc:
        raise OSError(f"Write timeout sau {ser.write_timeout:g}s, thanh ghi {reg}={value}") from exc
    if sent != len(frame):
        raise OSError(f"Ghi thiếu khung thanh ghi {reg}={value}: {sent}/{len(frame)} byte")

    if doc_phan_hoi:
        # ACK xác nhận driver đã nhận khung. Đọc ngay, có timeout của cổng.
        _wait_write_ack(ser, frame[:6], value)
        time.sleep(0.0025)
    else:
        ser.flush()


def van_toc_sang_rpm(van_toc_cm_s: float) -> int:
    """Chuyển đổi vận tốc dài bánh xe (cm/s) sang tốc độ động cơ (RPM, hộp số 1:30)."""
    if van_toc_cm_s <= 0.0:
        return 0
    rpm = int(round(van_toc_cm_s * 30.0 * 60.0 / (2.0 * PI * WHEEL_RADIUS_CM)))
    return max(0, min(MAX_RPM, rpm))


def tinh_rpm_pid(van_toc_xe: float, w_pid: float, dao_chieu_lai: bool = False):
    """
    Tính toán tốc độ 2 bánh (rpm_2006, rpm_2007) từ:
      - van_toc_xe (cm/s): Vận tốc dài mục tiêu của tâm xe.
      - w_pid (rad/s): Ngõ ra từ bộ điều khiển PID.
        Quy ước chuẩn khớp với thực tế phần cứng:
          + error > 0 (vạch lệch Phải -> cần RẼ PHẢI 'f') => w_pid > 0 => rpm_2006 < rpm_2007
          + error < 0 (vạch lệch Trái -> cần RẼ TRÁI 'a') => w_pid < 0 => rpm_2006 > rpm_2007
          + error = 0 (đi thẳng 'w')                      => w_pid = 0 => rpm_2006 == rpm_2007
    """
    if van_toc_xe <= 0.0:
        return 0, 0

    w_eff = -w_pid if dao_chieu_lai else w_pid
    delta_v = w_eff * (KHOANG_CACH_2_BANH / 2.0)

    v_2006 = van_toc_xe - delta_v
    v_2007 = van_toc_xe + delta_v

    if v_2006 < 0.0:
        v_2006 = 0.0
    if v_2007 < 0.0:
        v_2007 = 0.0

    rpm_2006 = van_toc_sang_rpm(v_2006)
    rpm_2007 = van_toc_sang_rpm(v_2007)
    return rpm_2006, rpm_2007


def _gui_chuoi_khoi_dong_tien(ser, slaveID, rpm_2006, rpm_2007, delay=0.006, tien=True):
    """
    Gửi đầy đủ chuỗi thanh ghi khởi tạo (2000 -> 2013):
      - Luôn tắt thanh ghi chiều ngược lại về 0 TRƯỚC khi bật chiều mới lên 1
        (tránh 2004 và 2005 cùng bằng 1 làm Driver giữ nguyên chiều Lùi cũ).
      - tien=True  (Chiều Tiến): Reg 2005 = 0 -> Reg 2004 = 1
      - tien=False (Chiều Lùi) : Reg 2004 = 0 -> Reg 2005 = 1
    """
    ser.reset_input_buffer()
    if tien:
        dir_seq = [(2005, 0), (2004, 1)]
    else:
        dir_seq = [(2004, 0), (2005, 1)]

    seq = [
        (2000, 1),
        (2000, 0),
        (2001, 1),
        (2002, 1),
        (2003, 1),
        *dir_seq,
        (2006, rpm_2006),
        (2007, rpm_2007),
        (2008, 0),
        (2009, 1),
        (2010, 0),
        (2011, 0),
        (2012, 0),
        (2013, 0),
    ]
    for reg, val in seq:
        WriteRegister16(ser, slaveID, reg, val, doc_phan_hoi=True)
        if delay > 0:
            time.sleep(delay)
    if ser.in_waiting:
        ser.reset_input_buffer()


def _gui_cap_nhat_rpm_nhanh(ser, slaveID, rpm_2006, rpm_2007, delay=0.003, tien=True):
    """
    Cập nhật nhanh tốc độ 2 bánh (2006, 2007), đồng thời luôn khóa chuẩn thanh ghi chiều
    (2004/2005) và chốt lệnh (2000, 2009) để Driver không bao giờ bị kẹt chiều Lùi cũ.
    """
    WriteRegister16(ser, slaveID, 2000, 1, doc_phan_hoi=True)
    if delay > 0:
        time.sleep(delay)
    WriteRegister16(ser, slaveID, 2000, 0, doc_phan_hoi=True)
    if delay > 0:
        time.sleep(delay)

    if tien:
        WriteRegister16(ser, slaveID, 2005, 0, doc_phan_hoi=True)
        WriteRegister16(ser, slaveID, 2004, 1, doc_phan_hoi=True)
    else:
        WriteRegister16(ser, slaveID, 2004, 0, doc_phan_hoi=True)
        WriteRegister16(ser, slaveID, 2005, 1, doc_phan_hoi=True)

    WriteRegister16(ser, slaveID, 2006, rpm_2006, doc_phan_hoi=True)
    if delay > 0:
        time.sleep(delay)
    WriteRegister16(ser, slaveID, 2007, rpm_2007, doc_phan_hoi=True)
    if delay > 0:
        time.sleep(delay)
    WriteRegister16(ser, slaveID, 2009, 1, doc_phan_hoi=True)
    if delay > 0:
        time.sleep(delay)
    if ser.in_waiting:
        ser.reset_input_buffer()


class BoDieuKhienDriverPID:
    """
    Luồng điều khiển Driver độc lập trên cổng COM8:
    - Giúp vòng lặp đọc cảm biến từ + tính PID trên COM7 luôn chạy ~55-60Hz (0ms bị chặn bởi COM8).
    - Hỗ trợ cả chiều TIẾN (tien=True) và chiều LÙI (tien=False). Khi đổi chiều Tiến <-> Lùi,
      tự động phanh dừng và gửi lại chuỗi 15 thanh ghi khởi tạo (2000..2013) để đảo thanh ghi 2004/2005.
    """

    def __init__(
        self,
        ser,
        slave_id=SLAVE_ID,
        rpm_deadband=2,
        heartbeat_interval=0.25,
        stop_on_error=False,
    ):
        self.ser = ser
        self.slave_id = slave_id
        self.rpm_deadband = rpm_deadband
        self.heartbeat_interval = heartbeat_interval
        self.stop_on_error = stop_on_error

        self._lock = threading.Lock()
        self._event = threading.Event()
        self._running = False
        self._thread = None

        self._target_2006 = 0
        self._target_2007 = 0
        self._target_tien = True
        self._want_stop = True

        self.applied_2006 = 0
        self.applied_2007 = 0
        self.applied_tien = True
        self.so_lan_cap_nhat = 0
        self.da_khoi_dong = False
        self.loi_ket_noi = False
        self.last_error = ""

    def bat_dau(self):
        if self.ser is None:
            return
        # Ngay khi mở cổng COM8, xóa sạch cờ Lùi cũ (nếu có từ lần chạy trước) về trạng thái dừng an toàn
        try:
            dung_xe(self.ser, self.slave_id, delay=0.005)
        except Exception:
            pass
        self._running = True
        self._thread = threading.Thread(target=self._vong_lap_driver, daemon=True)
        self._thread.start()

    def cap_nhat_rpm(self, rpm_2006: int, rpm_2007: int, tien: bool = True):
        """
        Được gọi từ vòng lặp PID (không gây block cổng COM7).
        - tien=True : Chạy tiến / quẹo tiến (Reg 2004=1, Reg 2005=0)
        - tien=False: Chạy lùi (Reg 2004=0, Reg 2005=1)
        """
        rpm_2006 = max(0, min(MAX_RPM, int(rpm_2006)))
        rpm_2007 = max(0, min(MAX_RPM, int(rpm_2007)))
        tien = bool(tien)
        with self._lock:
            changed = (
                abs(rpm_2006 - self._target_2006) >= self.rpm_deadband
                or abs(rpm_2007 - self._target_2007) >= self.rpm_deadband
                or (tien != self._target_tien)
                or not self.da_khoi_dong
            )
            self._target_2006 = rpm_2006
            self._target_2007 = rpm_2007
            self._target_tien = tien
            self._want_stop = (rpm_2006 == 0 and rpm_2007 == 0)
        if changed:
            self._event.set()

    def dung_khan_cap(self, verify=False):
        """Dừng xe an toàn, xóa cờ chiều Lùi và kết thúc luồng Driver."""
        with self._lock:
            self._target_2006 = 0
            self._target_2007 = 0
            self._target_tien = True
            self._want_stop = True
        self._running = False
        self._event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join()
        dung_xe(self.ser, self.slave_id, delay=0.008, verify=verify)
        self.applied_2006 = 0
        self.applied_2007 = 0
        self.applied_tien = True
        self.da_khoi_dong = False

    def _vong_lap_driver(self):
        last_send_t = 0.0
        last_sent_2006 = 0
        last_sent_2007 = 0
        last_sent_tien = None

        while self._running:
            self._event.wait(timeout=0.025)
            self._event.clear()
            if not self._running:
                break

            with self._lock:
                r2006 = self._target_2006
                r2007 = self._target_2007
                tien_req = self._target_tien
                stop_req = self._want_stop

            now = time.perf_counter()

            try:
                if stop_req:
                    if self.da_khoi_dong or last_sent_2006 != 0 or last_sent_2007 != 0:
                        dung_xe(self.ser, self.slave_id, delay=0.006, verify=self.stop_on_error)
                        self.da_khoi_dong = False
                        last_sent_2006 = 0
                        last_sent_2007 = 0
                        last_sent_tien = None
                        self.applied_2006 = 0
                        self.applied_2007 = 0
                        last_send_t = time.perf_counter()
                    continue

                # Nếu chưa khởi động HOẶC vừa đổi chiều Tiến <-> Lùi thì gửi lại đủ 15 thanh ghi
                if (not self.da_khoi_dong) or (tien_req != last_sent_tien):
                    if last_sent_tien is not None and (tien_req != last_sent_tien):
                        dung_xe(self.ser, self.slave_id, delay=0.006, verify=self.stop_on_error)
                        time.sleep(0.04)
                    _gui_chuoi_khoi_dong_tien(
                        self.ser, self.slave_id, r2006, r2007, delay=0.006, tien=tien_req
                    )
                    self.da_khoi_dong = True
                    self.loi_ket_noi = False
                    last_sent_2006 = r2006
                    last_sent_2007 = r2007
                    last_sent_tien = tien_req
                    self.applied_2006 = r2006
                    self.applied_2007 = r2007
                    self.applied_tien = tien_req
                    self.so_lan_cap_nhat += 1
                    last_send_t = time.perf_counter()
                else:
                    diff_2006 = abs(r2006 - last_sent_2006)
                    diff_2007 = abs(r2007 - last_sent_2007)
                    need_heartbeat = (now - last_send_t) >= self.heartbeat_interval

                    if (
                        diff_2006 >= self.rpm_deadband
                        or diff_2007 >= self.rpm_deadband
                        or need_heartbeat
                    ):
                        _gui_cap_nhat_rpm_nhanh(
                            self.ser, self.slave_id, r2006, r2007, delay=0.003, tien=tien_req
                        )
                        self.loi_ket_noi = False
                        last_sent_2006 = r2006
                        last_sent_2007 = r2007
                        self.applied_2006 = r2006
                        self.applied_2007 = r2007
                        self.applied_tien = tien_req
                        self.so_lan_cap_nhat += 1
                        last_send_t = time.perf_counter()
            except Exception as e:
                self.last_error = f"Driver {self.ser.port}: {e}"
                self.loi_ket_noi = True
                self.da_khoi_dong = False
                print(self.last_error)
                if self.stop_on_error:
                    self._running = False
                    dung_xe(self.ser, self.slave_id)
                    break
                time.sleep(0.05)


def dieu_khien_pid(
    ser,
    van_toc_xe: float,
    w_pid: float,
    slaveID=SLAVE_ID,
    dao_chieu_lai: bool = False,
):
    global _da_khoi_dong_tien, _thoi_gian_gui_cuoi, _last_rpm_2006, _last_rpm_2007

    if van_toc_xe <= 0.0:
        dung_xe(ser, slaveID)
        return 0, 0

    rpm_2006, rpm_2007 = tinh_rpm_pid(van_toc_xe, w_pid, dao_chieu_lai=dao_chieu_lai)
    hien_tai = time.perf_counter()

    if not _da_khoi_dong_tien:
        _gui_chuoi_khoi_dong_tien(ser, slaveID, rpm_2006, rpm_2007, delay=0.006, tien=True)
        _da_khoi_dong_tien = True
        _last_rpm_2006 = rpm_2006
        _last_rpm_2007 = rpm_2007
        _thoi_gian_gui_cuoi = hien_tai
    elif (
        abs(rpm_2006 - _last_rpm_2006) >= 2
        or abs(rpm_2007 - _last_rpm_2007) >= 2
        or (hien_tai - _thoi_gian_gui_cuoi) >= 0.30
    ):
        _gui_cap_nhat_rpm_nhanh(ser, slaveID, rpm_2006, rpm_2007, delay=0.003, tien=True)
        _last_rpm_2006 = rpm_2006
        _last_rpm_2007 = rpm_2007
        _thoi_gian_gui_cuoi = hien_tai

    return rpm_2006, rpm_2007


def dieu_khien_if_else(ser, van_toc_xe, W_bo_cua, lenh_huong, slaveID=SLAVE_ID, delay=0.015):
    """Giữ tương thích ngược với chế độ IF-ELSE cũ."""
    global _lenh_huong_da_gui, _van_toc_da_gui, _thoi_gian_gui_cuoi

    Toc_do_dong_co = van_toc_sang_rpm(van_toc_xe)
    V_left = van_toc_xe - (W_bo_cua * KHOANG_CACH_2_BANH / 2.0)
    V_right = van_toc_xe + (W_bo_cua * KHOANG_CACH_2_BANH / 2.0)

    Toc_do_dong_co_left = van_toc_sang_rpm(V_left)
    Toc_do_dong_co_right = van_toc_sang_rpm(V_right)

    if lenh_huong == "w":
        rpm_2006, rpm_2007 = Toc_do_dong_co, Toc_do_dong_co
    elif lenh_huong == "f":
        rpm_2006, rpm_2007 = Toc_do_dong_co_left, Toc_do_dong_co_right
    elif lenh_huong == "a":
        rpm_2006, rpm_2007 = Toc_do_dong_co_right, Toc_do_dong_co_left
    else:
        dung_xe(ser, slaveID)
        return 0, 0

    hien_tai = time.time()

    if lenh_huong != _lenh_huong_da_gui or van_toc_xe != _van_toc_da_gui:
        _gui_chuoi_khoi_dong_tien(ser, slaveID, rpm_2006, rpm_2007, delay=delay, tien=True)
        _lenh_huong_da_gui = lenh_huong
        _van_toc_da_gui = van_toc_xe
        _thoi_gian_gui_cuoi = hien_tai
    elif hien_tai - _thoi_gian_gui_cuoi >= 0.4:
        _gui_cap_nhat_rpm_nhanh(ser, slaveID, rpm_2006, rpm_2007, delay=0.003, tien=True)
        _thoi_gian_gui_cuoi = hien_tai

    return rpm_2006, rpm_2007


def dung_xe(ser, slaveID=SLAVE_ID, delay=0.006, verify=False):
    """
    Dừng động cơ an toàn, xóa cả 2 thanh ghi chiều Tiến (2004=0) & Lùi (2005=0),
    đưa tốc độ (2006=0, 2007=0) và PHÁT XUNG CHỐT LỆNH (2009=1) để Driver không lưu chiều Lùi cũ.
    """
    global _lenh_huong_da_gui, _van_toc_da_gui, _da_khoi_dong_tien, _last_rpm_2006, _last_rpm_2007
    if ser is not None and getattr(ser, "is_open", False):
        error = None
        try:
            for reg, val in (
                (2000, 1),
                (2000, 0),
                (2004, 0),
                (2005, 0),
                (2006, 0),
                (2007, 0),
                (2009, 1),
            ):
                try:
                    WriteRegister16(ser, slaveID, reg, val, doc_phan_hoi=True)
                except DriverAckTimeout as exc:
                    if verify and reg in (2004, 2005, 2006, 2007) and val == 0:
                        try:
                            WriteRegister16(ser, slaveID, reg, 0)
                        except OSError as retry_error:
                            error = retry_error
                    else:
                        error = exc
                except OSError as exc:
                    error = exc
                if delay > 0:
                    time.sleep(delay)
            if ser.in_waiting:
                ser.reset_input_buffer()
        except Exception as exc:
            error = exc
        if verify and error is not None:
            raise error
    elif verify:
        raise OSError("Cổng driver đã đóng")
    _lenh_huong_da_gui = ""
    _van_toc_da_gui = -1.0
    _da_khoi_dong_tien = False
    _last_rpm_2006 = -1
    _last_rpm_2007 = -1
