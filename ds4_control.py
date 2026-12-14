"""
Điều khiển Xe Cân Bằng STM32 + ESP32-C6 bằng tay cầm PS4 DualShock 4 qua Laptop.

Cách dùng:
  1. Kết nối DualShock 4 vào Laptop (Bluetooth hoặc dây USB).
  2. Kết nối Wi-Fi Laptop vào mạng: XeCanBang_C6 (mật khẩu: 12345678).
  3. Cài thư viện (chỉ làm 1 lần):  py -m pip install pygame
  4. Chạy script:                    py ds4_control.py
"""

import time
import urllib.request
import pygame

ESP32_IP = "192.168.50.1"
DEFAULT_LEVEL = 7   # Thang 1..10 (Mức 7/10 => MAX_V = 14, MAX_W = 48; mỗi nấc +/-2 tốc độ)
DEADZONE = 0.15     # Vòng chết cần analog tránh trôi khi thả tay
SEND_INTERVAL = 0.08  # Giới hạn tần suất gửi HTTP (80ms) tránh nghẽn ESP32

LEFT_Y_AXIS = 1     # Cần Trái lên/xuống -> Tiến/Lùi
RIGHT_X_AXIS = 2    # Cần Phải trái/phải -> Rẽ Trái/Phải (chuẩn SDL2/pygame trên DS4 Windows)


def send_drive(v: int, w: int) -> None:
    url = f"http://{ESP32_IP}/drive?v={v}&w={w}"
    try:
        with urllib.request.urlopen(url, timeout=0.35) as resp:
            resp.read()
    except Exception:
        pass


def send_action(act: str) -> None:
    url = f"http://{ESP32_IP}/action?act={act}"
    try:
        with urllib.request.urlopen(url, timeout=0.5) as resp:
            resp.read()
    except Exception:
        pass


def apply_deadzone(val: float, dz: float = DEADZONE) -> float:
    if abs(val) < dz:
        return 0.0
    sign = 1.0 if val > 0 else -1.0
    return sign * (abs(val) - dz) / (1.0 - dz)


def main() -> None:
    pygame.init()
    pygame.joystick.init()

    if pygame.joystick.get_count() == 0:
        print("[LOI] Khong tim thay tay cam DualShock 4!")
        print("Hay cam day USB hoac bat Bluetooth ket noi tay cam truoc, roi chay lai.")
        return

    joy = pygame.joystick.Joystick(0)
    joy.init()
    pygame.event.pump()

    is_hidapi_ps4 = (joy.get_numhats() == 0 and joy.get_numbuttons() >= 15)
    right_x_axis = 4 if joy.get_numaxes() == 5 else RIGHT_X_AXIS
    l1_btn, r1_btn = (9, 10) if is_hidapi_ps4 else (4, 5)

    speed_level = DEFAULT_LEVEL
    max_v = speed_level * 2
    max_w = 27 + speed_level * 3

    print(f"Da ket noi tay cam: {joy.get_name()} ({joy.get_numaxes()} truc)")
    print(f"Muc toc do mac dinh: {speed_level}/10 (MAX_V={max_v}, MAX_W={max_w})")
    print("Huong dan:")
    print("  - Can Analog Trai (Len/Xuong): Tien / Lui")
    print("  - Can Analog Phai (Trai/Phai): Re Trai / Re Phai")
    print("  - L1 / R1: Giam / Tang 1 nac toc do (thang 1-10, moi nac +-2)")
    print("  - Cum phim mui ten (D-Pad): Tien / Lui / Re nhanh")
    print("  - Nut X (Cross) hoac O (Circle): Phanh dung khan cap (0, 0)")
    print("  - Nut Tam giac (Triangle): Bat / Tat dong co")
    if is_hidapi_ps4:
        print("  - Nut Vuong (Square): Test dong co 2 giay")
    print("  - Nhan Ctrl+C trong cua so nay de thoat.\n")

    last_v, last_w = 0, 0
    last_sent = 0.0
    motor_off = False
    btn_prev = {}

    def pressed_once(btn_idx: int) -> bool:
        if joy.get_numbuttons() <= btn_idx:
            return False
        cur = joy.get_button(btn_idx)
        trig = bool(cur and not btn_prev.get(btn_idx, 0))
        btn_prev[btn_idx] = cur
        return trig

    try:
        while True:
            pygame.event.pump()

            # Đổi nấc tốc độ 1..10 bằng L1 / R1 (mỗi nấc +-2 MAX_V, +-3 MAX_W)
            if pressed_once(l1_btn):
                speed_level = max(1, speed_level - 1)
                max_v = speed_level * 2
                max_w = 27 + speed_level * 3
                print(f"\n[TOC DO] Muc {speed_level}/10 (MAX_V={max_v}, MAX_W={max_w})")
            if pressed_once(r1_btn):
                speed_level = min(10, speed_level + 1)
                max_v = speed_level * 2
                max_w = 27 + speed_level * 3
                print(f"\n[TOC DO] Muc {speed_level}/10 (MAX_V={max_v}, MAX_W={max_w})")

            # 1. Tách 2 cần: Cần Trái Y (Tiến/Lùi) + Cần Phải X (Rẽ Trái/Phải)
            raw_y = joy.get_axis(LEFT_Y_AXIS) if joy.get_numaxes() > LEFT_Y_AXIS else 0.0
            raw_x = joy.get_axis(right_x_axis) if joy.get_numaxes() > right_x_axis else 0.0

            nx = apply_deadzone(raw_x)
            ny = apply_deadzone(-raw_y)  # Đẩy lên (-1) -> Tiến (+1)

            v = int(round(ny * max_v))
            w = int(round(nx * max_w))

            # 2. Hỗ trợ thêm cụm phím mũi tên D-Pad
            if joy.get_numhats() > 0:
                hx, hy = joy.get_hat(0)
                if hx != 0 or hy != 0:
                    v = hy * max_v
                    w = hx * int(round(max_w * 0.94))
            elif is_hidapi_ps4:
                d_up = joy.get_button(11)
                d_dn = joy.get_button(12)
                d_lf = joy.get_button(13)
                d_rt = joy.get_button(14)
                if d_up or d_dn or d_lf or d_rt:
                    v = (d_up - d_dn) * max_v
                    w = (d_rt - d_lf) * int(round(max_w * 0.94))

            # 3. Nút X / O (Button 0 hoặc 1): Dừng khẩn cấp (0, 0)
            if joy.get_numbuttons() >= 2 and (joy.get_button(0) or joy.get_button(1)):
                v, w = 0, 0

            # 4. Nút Triangle (Button 3): Bật/Tắt động cơ; Nút Square (Button 2 trên HIDAPI): Test 2s
            if pressed_once(3):
                motor_off = not motor_off
                act = "motor_off" if motor_off else "motor_on"
                send_action(act)
                print(f"\n[ACTION] {act}")
            if is_hidapi_ps4 and pressed_once(2):
                send_action("test")
                print("\n[ACTION] test motor (2s)")

            # 5. Gửi lệnh sang ESP32 (chỉ gửi khi đổi giá trị + giới hạn 80ms, riêng lệnh dừng gửi ngay)
            now = time.monotonic()
            changed = (v != last_v or w != last_w)
            is_stop = (v == 0 and w == 0)

            if changed and ((is_stop) or (now - last_sent >= SEND_INTERVAL)):
                last_v, last_w = v, w
                last_sent = now
                send_drive(v, w)
                print(f"\rMuc {speed_level}/10 | Tien/Lui: {v:4d} | Re: {w:4d}   ", end="", flush=True)

            time.sleep(0.02)  # Vòng lặp 50 Hz nhẹ nhàng

    except KeyboardInterrupt:
        print("\nDang dung xe va thoat...")
    finally:
        send_drive(0, 0)
        pygame.quit()


if __name__ == "__main__":
    main()
