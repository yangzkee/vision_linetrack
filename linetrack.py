from maix import camera, display, image, uart, time
import math

# 初始化串口（参考 uart.py）
serial0 = uart.UART("/dev/ttyS0", 115200)

# --- 麦轮控制参数 ---
VX_BASE = 40.0   # 基础前进速度
KP_POS = 0.45    # 位置误差权重（决定横移平移力度）
KP_ROT = 0.70    # 角度误差权重（决定转向找正力度）
# --- 时间控制参数 (每秒发送 3 次) ---
last_send_time = 0
SEND_INTERVAL = 100  # 毫秒单位 (1000ms/3)

cam = camera.Camera(320, 240)
disp = display.Display()

threshold = 2000

while 1:
    img = cam.read()

    lines = img.find_lines(threshold=2000)
    best_line = None
    max_score = -1

    for a in lines:
        # 过滤掉出现在画面上半部分（远处）的干扰线
        if max(a.y1(), a.y2()) < 100:
            continue
            
        # 综合评分：长度越长、越靠近画面底部 (Y值越大) 的线分数越高
        score = a.length() + a.y1()+ 0.2 * a.x1()
        
        if score > max_score:
            max_score = score
            best_line = a

    if best_line:
        a = best_line
        img.draw_line(a.x1(), a.y1(), a.x2(), a.y2(), image.COLOR_RED, 2)
        theta = a.theta()
        rho = a.rho()
        angle_in_radians = math.radians(theta)
        x = int(math.cos(angle_in_radians) * rho)
        y = int(math.sin(angle_in_radians) * rho)
        img.draw_line(0, 0, x, y, image.COLOR_GREEN, 2)
        img.draw_string(x, y, "theta: " + str(theta) + "," + "x1: " + str(a.x1()), image.COLOR_GREEN)

    # --- 频率控制逻辑 ---
    current_time = time.time_ms()
    if current_time - last_send_time >= SEND_INTERVAL:
        if best_line:
            # --- 麦轮控制逻辑开始 ---
            pos_err = best_line.x2() - 160
            theta = best_line.theta()
            theta_err = theta - 180 if theta > 90 else theta

            vx = pos_err * KP_POS
            vy = VX_BASE
            omega = theta_err * KP_ROT

            vx = max(-100, min(100, vx))
            vy = max(-100, min(100, vy))
            omega = max(-100, min(100, omega))

            # 转向和速度乘以 100 转换为整数发送，方便单片机端解析 (Vx:540 代表 5.40)
            cmd_str = "Vx:{} Vy:{} W:{}\r\n".format(int(vx*100), int(vy*100), int(omega*100))
            serial0.write_str(cmd_str)
            print("sent (3Hz):", cmd_str)
        else:
            # 未发现直线时持续发送整数格式的停止指令，确保频率与正常巡线一致
            stop_str = "Vx:0 Vy:0 W:0\r\n"
            serial0.write_str(stop_str)
            print("sent (3Hz, No Line):", stop_str)
        
        last_send_time = current_time

    disp.show(img)