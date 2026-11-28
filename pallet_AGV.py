"""Điều phối trạm HOME, lấy và trả pallet trên AGV."""
import os
import sys
import time

import DRIVER_AUTO_AGV as driver
from RFID_AGV import TAG_HOME, TAG_LAY_PALLET, TAG_TRA_PALLET

FRONT, REAR, PHOTO = 1, 2, 4
POLL = 0.035


def input_levels(mask):
    return (f"PA0 đầu xe={int(bool(mask & FRONT))}, PA1 đuôi xe={int(bool(mask & REAR))}, "
            f"PA2 quang={int(bool(mask & PHOTO))}")


class Lift:
    def __init__(self, port):
        self.port = port

    def send(self, command):
        code = ord(command)
        self.port.write(bytes((ord("@"), code, code ^ 255)))

    def read(self, command="S"):
        self.send(command)
        reply = self.port.read_until(b"\n", 64)
        fields = reply.split()
        if (not reply.endswith(b"\n") or len(fields) != 5 or fields[0] != b"P2"
                or fields[1] not in (b"!", command.encode("ascii"))):
            raise OSError(f"Phản hồi UART không hợp lệ (lệnh {command}, phản hồi {reply!r})")
        mask, done, pulses = map(int, fields[2:])
        if not 0 <= mask <= 7 or done not in (0, 1) or not 0 <= pulses <= 0xffffffff:
            raise OSError("Trạng thái công tắc/encoder STM32 không hợp lệ")
        if fields[1] == b"!":
            raise OSError(f"STM32 đang giữ lỗi (!). {input_levels(mask)}. "
                          "Khung P2 không cho biết nguyên nhân ban đầu.")
        if mask & 3 == 3:
            raise OSError("Hai công tắc đầu và đuôi cùng tác động")
        return mask, bool(done), pulses

    def stop(self):
        self.send("X")

    def move_axis(self, command, label, running, report):
        report(label)
        deadline = time.monotonic() + 31
        while running():
            mask, done, _ = self.read(command)
            if command in ("U", "D") and not mask & FRONT:
                raise RuntimeError("Càng rời công tắc đầu xe khi xy lanh hoạt động")
            if done:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(label)
            time.sleep(POLL)
        else:
            raise InterruptedError("Đã yêu cầu dừng")
        time.sleep(0.05)
        mask, _, _ = self.read()
        limit = REAR if command == "R" else FRONT
        if not mask & limit:
            raise RuntimeError(f"Công tắc hành trình mất tín hiệu sau bước {label}")

    def raise_and_retract(self, running, report):
        mask, _, _ = self.read()
        if not mask & FRONT:
            raise RuntimeError(f"Cần PA0=1 để nâng xy lanh. {input_levels(mask)}")
        self.move_axis("U", "Nâng hết hành trình xy lanh", running, report)
        self.move_axis("R", "Thu càng về công tắc đuôi xe", running, report)
        report("Đã thu càng, PA1 đuôi xe=1")

    def prepare_for_route(self, report):
        """Chỉ gọi sau khi driver đã xác nhận lệnh dừng bánh."""
        try:
            mask, _, _ = self.read()
            if mask & REAR:
                report("Càng đang ở đuôi xe, PA1=1.")
                return
            self.raise_and_retract(lambda: True, report)
        finally:
            self.stop()


class Station:
    def __init__(self, lift, wheels, speed, pulses_per_m=None, *, reverse_rpm=None, back_seconds=None):
        self.lift = lift
        self.wheels = wheels
        self.speed = speed
        self.pulses_per_m = pulses_per_m
        self.reverse_rpm = reverse_rpm
        self.back_seconds = back_seconds if back_seconds is not None else 100 / speed
        self.expected = TAG_HOME

    def check_rear(self):
        if self.lift and not (self.lift.read()[0] & REAR):
            raise RuntimeError("Càng chưa chạm công tắc đuôi xe PA1")

    def brake(self):
        if self.wheels:
            self.wheels.dung_khan_cap(verify=True)
            time.sleep(0.5)

    def wait_run(self, running, report):
        prompt = "Đã dừng tại HOME. Nhập RUN rồi nhấn Enter trong Terminal."
        if os.name == "posix":
            import select
            import termios

            fd = sys.stdin.fileno()
            termios.tcflush(fd, termios.TCIFLUSH)
            report(prompt)
            while running():
                self.check_rear()
                if not select.select([fd], [], [], 0.08)[0]:
                    continue
                # Terminal SSH ở chế độ dòng trả về một lệnh sau khi nhấn Enter.
                line = os.read(fd, 65536)
                if not line:
                    raise InterruptedError("Terminal đã đóng khi đang chờ RUN tại HOME")
                if line.endswith(b"\n") and line.strip() == b"RUN":
                    self.check_rear()
                    if running():
                        return
                    break
                print("Đang chờ RUN + Enter.", flush=True)
            raise InterruptedError("Đã dừng tại HOME")

        import msvcrt
        # Chỉ nhận các ký tự gõ sau khi xe đã dừng tại HOME.
        while msvcrt.kbhit():
            msvcrt.getwch()
        report(prompt)
        line = ""
        while running():
            self.check_rear()
            while msvcrt.kbhit():
                char = msvcrt.getwch()
                if char in ("\x00", "\xe0"):
                    msvcrt.getwch()
                elif char in ("\r", "\n"):
                    print()
                    if line.strip() == "RUN":
                        return
                    print("Đang chờ RUN + Enter.")
                    line = ""
                elif char == "\b" and line:
                    line = line[:-1]
                    print("\b \b", end="", flush=True)
                elif char.isprintable():
                    line += char
                    print(char, end="", flush=True)
            time.sleep(0.08)
        raise InterruptedError("Đã dừng tại HOME")

    def run(self, tag, running, report):
        if not tag or tag != self.expected:
            raise ValueError("Sai thứ tự thẻ trạm")
        try:
            self.brake()
        except OSError as exc:
            if tag == TAG_HOME:
                raise RuntimeError(f"Chưa xác nhận dừng tại HOME nên chưa nhận RUN. {exc}") from exc
            raise
        if tag == TAG_HOME:
            self.wait_run(running, report)
            self.expected = TAG_LAY_PALLET
            return 0.0

        pickup = tag == TAG_LAY_PALLET
        if not self.wheels:  # --dry-run, chỉ minh họa các bước khi nhận thẻ thật
            report("[DRY-RUN] Ra → hạ → tiến đến cảm biến quang → dừng → nâng → thu"
                   if pickup else "[DRY-RUN] Ra → hạ → lùi bám line 1 m → dừng → nâng → thu đến PA1")
            self.expected = TAG_TRA_PALLET if pickup else TAG_HOME
            return 0.0

        travelled = self._transfer(pickup, running, report)
        self.expected = TAG_TRA_PALLET if pickup else TAG_HOME
        return travelled

    def finish_interrupted_drop(self, report):
        self.brake()
        self._transfer(False, lambda: True, report, already_extended=True)

    def _transfer(self, pickup, running, report, already_extended=False):
        def sample(command="S"):
            if not running():
                raise InterruptedError("Đã yêu cầu dừng")
            return self.lift.read(command)

        ser, slave = self.wheels.ser, self.wheels.slave_id
        try:
            if already_extended:
                if not sample()[0] & FRONT:
                    raise RuntimeError("Phục hồi trả pallet cần càng đang ở công tắc đầu xe PA0=1")
            else:
                self.check_rear()
                self.lift.move_axis("F", "Đưa càng ra công tắc đầu xe", running, report)
            self.lift.move_axis("D", "Hạ hết hành trình xy lanh", running, report)
            mask, _, origin = sample()
            if not mask & FRONT:
                raise RuntimeError("Càng chưa ở đầu xe trước khi tiến/lùi")
            if pickup and mask & PHOTO:
                raise RuntimeError("Quang đã báo pallet trước khi tiến. Kiểm tra vị trí/cực tính cảm biến.")
            if pickup:
                report("Tiến đến khi quang báo pallet")
                rpm = driver.van_toc_sang_rpm(self.speed)
                rpms = (rpm, rpm)
            else:
                report("Lùi bám line 1 m theo encoder" if self.pulses_per_m
                       else f"Lùi bám line ước tính 1 m trong {self.back_seconds:g} giây")
                rpms = self.reverse_rpm(self.speed)
            driver._gui_chuoi_khoi_dong_tien(ser, slave, *rpms, tien=pickup)
            start = refresh = last_pulse = time.monotonic()
            previous = origin
            while True:
                mask, _, count = sample()
                now = time.monotonic()
                if not mask & FRONT:
                    raise RuntimeError("Càng rời công tắc đầu xe trong khi xe di chuyển")
                if pickup:
                    if mask & PHOTO:
                        break
                    if now - start >= 20:
                        raise TimeoutError("Quá 20 giây mà quang chưa thấy pallet")
                    target = rpms
                else:
                    if self.pulses_per_m:
                        pulses = (count - origin) & 0xffffffff
                        if pulses > self.pulses_per_m * 1.1 + 1:
                            raise RuntimeError("Bộ đếm encoder nhảy bất thường khi lùi")
                        if pulses >= self.pulses_per_m:
                            break
                        if count != previous:
                            previous, last_pulse = count, now
                        if now - last_pulse > 2 or now - start > 200 / self.speed + 3:
                            raise TimeoutError("Xe chưa lùi đủ 1 m theo encoder")
                    elif now - start >= self.back_seconds:
                        break
                    target = self.reverse_rpm(self.speed)
                if target != rpms or now - refresh >= self.wheels.heartbeat_interval:
                    driver._gui_cap_nhat_rpm_nhanh(ser, slave, *target, tien=pickup)
                    rpms = target
                    refresh = now
                time.sleep(POLL)
            driver.dung_xe(ser, slave, verify=True)
            if pickup:
                report("Đã nhận PA2=1 khi tiến và đã gửi lệnh dừng bánh có xác nhận")
            else:
                report("Đã dừng bánh sau đoạn lùi trả pallet")
            time.sleep(0.5)
            mask, _, final = sample()
            if not mask & FRONT:
                raise RuntimeError("Mất công tắc đầu xe sau khi phanh")
            if already_extended:
                if input("Kiểm tra càng đã ra hoàn toàn khỏi pallet. Nếu đã thoát, nhập NANG rồi Enter: ").strip() != "NANG":
                    raise RuntimeError("Đã giữ dừng sau khi lùi, xy lanh vẫn hạ")
            self.lift.raise_and_retract(running, report)
            if self.pulses_per_m:
                return 100 * ((final - origin) & 0xffffffff) / self.pulses_per_m
            return self.speed * (now - start)
        finally:
            try:
                driver.dung_xe(ser, slave)
            finally:
                self.lift.stop()
