import time
from pymodbus.client import ModbusSerialClient
import modbus_rs485_AGV

# 1. CẤU HÌNH GIAO TIẾP
COM_PORT = 'COM7'
BAUDRATE = 115200
RFID_ID  = 15

# 2. KHAI BÁO BẢNG LỆNH (Để ngoài hàm để main_AGV.py có thể import sang dùng chung)
TAG_LUI_1M_QUEO_TRAI = "20092004"  # Quét thẻ 20092004 -> Lùi 1m -> Quẹo trái 90 độ -> Đi tiếp theo line
TAG_QUEO_TRAI = "20092004"
TAG_QUEO_PHAI = "13032004"
TAG_DI_THANG  = "22072004"
TAG_HOME, TAG_LAY_PALLET, TAG_TRA_PALLET = TAG_DI_THANG, TAG_QUEO_TRAI, TAG_QUEO_PHAI
THE_GIAM_TOC = frozenset(("00000001", "00000002", "00000004", "00000005", "00000010"))

SO_THE_DUNG_HAN = 3
THOI_GIAN_DUNG_MOI_THE_GIAY = 10.0

# Lưu thông tin chi tiết lần đọc RFID gần nhất (gồm cả thanh ghi trạng thái/cường độ 1000..1002)
chi_tiet_rfid_gan_nhat = {
    "r1000": 0,
    "r1001": 0,
    "r1002": 0,
    "tag_raw": "",
}


def mo_ta_the(ma_the: str) -> str:
    """Trả về ghi chú hành động của thẻ."""
    if ma_the == TAG_LAY_PALLET:
        return "LẤY PALLET"
    if ma_the == TAG_TRA_PALLET:
        return "TRẢ PALLET"
    if ma_the == TAG_HOME:
        return "HOME"
    if ma_the in THE_GIAM_TOC:
        return "THẺ GIẢM TỐC"
    return "THẺ TRẠM"


def xoa_bo_nho_the_rfid(client_or_ser, rfid_id=RFID_ID):
    """
    Gửi lệnh xóa bộ đệm mã thẻ cũ đang lưu trong đầu đọc RFID (ID 15) về 0
    (thử ghi 0 vào thanh ghi 1000 và 1003..1010 bằng FC16/FC06, nếu đầu đọc hỗ trợ sẽ xóa ngay mã cũ).
    """
    ser, lock, _ = modbus_rs485_AGV.lay_serial_va_lock(client_or_ser)
    if ser is None:
        return
    with lock:
        try:
            # 1. Thử ghi 0 vào 8 thanh ghi 1003..1010 (FC16 - 0x10)
            frame = bytearray([
                rfid_id & 0xFF,
                0x10,
                (1003 >> 8) & 0xFF,
                1003 & 0xFF,
                0x00,
                0x08,
                0x10,
                *([0x00] * 16),
            ])
            crc = modbus_rs485_AGV.modbus_crc16(bytes(frame))
            frame.append(crc & 0xFF)
            frame.append((crc >> 8) & 0xFF)
            if ser.in_waiting:
                ser.read(ser.in_waiting)
            ser.write(frame)
            ser.flush()
            time.sleep(0.015)
            if ser.in_waiting:
                ser.read(ser.in_waiting)

            # 2. Thử ghi 0 vào thanh ghi cờ 1000 (FC06 - 0x06)
            frame06 = bytearray([
                rfid_id & 0xFF,
                0x06,
                (1000 >> 8) & 0xFF,
                1000 & 0xFF,
                0x00,
                0x00,
            ])
            crc06 = modbus_rs485_AGV.modbus_crc16(bytes(frame06))
            frame06.append(crc06 & 0xFF)
            frame06.append((crc06 >> 8) & 0xFF)
            ser.write(frame06)
            ser.flush()
            time.sleep(0.015)
            if ser.in_waiting:
                ser.read(ser.in_waiting)
        except Exception:
            pass


# ==========================================================
# HÀM CON ĐỂ CHƯƠNG TRÌNH CHÍNH (MAIN_AGV.PY) GỌI SANG
# ==========================================================
def doc_the_rfid(client, rfid_id=RFID_ID):
    """
    Đọc nhanh thanh ghi đầu đọc RFID (ID 15) có chống xung đột RS485:
    - Ưu tiên đọc 11 thanh ghi 1000..1010 để lấy cả thanh ghi trạng thái/RSSI (1000..1002)
      và 8 thanh ghi dữ liệu thẻ (1003..1010).
    - Trả về:
        + Chuỗi 8 số (VD: "20092004") nếu có dữ liệu thẻ.
        + Chuỗi rỗng "" nếu không có thẻ (sum == 0).
        + None nếu xảy ra lỗi đường truyền Modbus.
    """
    regs11 = modbus_rs485_AGV.doc_input_registers_nhanh(
        client_or_ser=client,
        slave_id=rfid_id,
        address=1000,
        count=11,
        timeout=0.035,
    )
    if regs11 is not None and len(regs11) == 11:
        r1000, r1001, r1002 = regs11[0], regs11[1], regs11[2]
        regs_tag = regs11[3:11]
        chi_tiet_rfid_gan_nhat["r1000"] = r1000
        chi_tiet_rfid_gan_nhat["r1001"] = r1001
        chi_tiet_rfid_gan_nhat["r1002"] = r1002
        if sum(regs_tag) > 0:
            tag_str = "".join(str(x) for x in regs_tag)
            chi_tiet_rfid_gan_nhat["tag_raw"] = tag_str
            return tag_str
        else:
            chi_tiet_rfid_gan_nhat["tag_raw"] = ""
            return ""

    regs = modbus_rs485_AGV.doc_input_registers_nhanh(
        client_or_ser=client,
        slave_id=rfid_id,
        address=1003,
        count=8,
        timeout=0.035,
    )
    if regs is not None and len(regs) == 8:
        if sum(regs) > 0:
            tag_str = "".join(str(x) for x in regs)
            chi_tiet_rfid_gan_nhat["tag_raw"] = tag_str
            return tag_str
        else:
            chi_tiet_rfid_gan_nhat["tag_raw"] = ""
            return ""

    return None  # Lỗi đọc Modbus


# ==========================================================
# CHẾ ĐỘ CHỈ TEST ĐẦU ĐỌC RFID ĐỘC LẬP (KHÔNG CHẠY XE)
# ==========================================================
def test_doc_rfid_doc_lap(port=COM_PORT):
    ser = modbus_rs485_AGV.ket_noi_rs485_nhanh(port, BAUDRATE, timeout=0.035)
    if ser is None:
        print(f"[!] Lỗi: Không thể mở cổng {port}")
        return

    print(" Đã kết nối RS485 thành công.")
    print(" Đang chờ thẻ RFID...")
    print("=" * 40)

    last_tag_read = ""

    try:
        while True:
            ma_the_hien_tai = doc_the_rfid(ser, RFID_ID)

            if ma_the_hien_tai is None:
                print(f"[{time.strftime('%H:%M:%S')}] LỖI ĐỌC MODBUS RFID (ID {RFID_ID})")
            elif ma_the_hien_tai != "":
                if ma_the_hien_tai != last_tag_read:
                    info = chi_tiet_rfid_gan_nhat
                    print(
                        f"[{time.strftime('%H:%M:%S')}] Quét được ID thẻ: {ma_the_hien_tai} ({mo_ta_the(ma_the_hien_tai)}) "
                        f"| Reg1000..1002=({info['r1000']}, {info['r1001']}, {info['r1002']})"
                    )
                    print("-" * 40)
                    last_tag_read = ma_the_hien_tai
            else:
                last_tag_read = ""

            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\n Đã dừng chương trình.")
    finally:
        if ser.is_open:
            ser.close()


def main():
    """
    Mặc định khi chạy file này sẽ khởi chạy chương trình chính (main_AGV.py):
    Chạy tuyến HOME, lấy pallet và trả pallet. --only-rfid chỉ kiểm tra đầu đọc.
    """
    import sys
    if "--only-rfid" in sys.argv:
        sys.argv.remove("--only-rfid")
        test_doc_rfid_doc_lap()
    else:
        import main_AGV
        main_AGV.main()


if __name__ == "__main__":
    main()
