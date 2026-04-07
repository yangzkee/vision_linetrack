from maix import camera, display, image, uart, time
import math

# 初始化串口
serial0 = uart.UART("/dev/ttyS0", 115200)

# --- 麦轮控制参数 ---
VY_STRAIGHT = 100.0  # 直线速度
VY_CURVE = 40.0     # 弯道/大角度速度
ANGLE_THRESHOLD = 8 # 角度阈值，小于该值认为是对准直线
KP_POS = 0.45    
KP_ROT = 0.70    
last_send_time = 0
SEND_INTERVAL = 50  
TURN_W = 70      # 基础转弯角速度

# --- 色块检测参数 ---
# 获取黑色线的阈值 (参考 findblob.py)
BLACK_THRESHOLDS = [[0, 40, -20, 20, -20, 20]]

# --- 状态机变量 ---
state = "TRACKING" # TRACKING, PRE_CORNER, PIVOTING
corner_push_count = 0  # 记录最后发送 Vy=20 的次数
recovery_count = 0    # 记录从 PRE_CORNER 回到 TRACKING 的连续帧数（用于消抖）
pivot_wait_time = 0   #记录旋转后的等待时间
turn_direction = 1    # 1为右转, -1为左转

cam = camera.Camera(320, 240)
disp = display.Display()

def send_cmd(vx, vy, w, label="sent"):
    # 按百分比 * 100 发送整数
    cmd_str = "Vx:{} Vy:{} W:{}\r\n".format(int(vx*100), int(vy*100), int(w*100))
    serial0.write_str(cmd_str)
    print("{}({}): {}".format(label, state, cmd_str.strip()))

while 1:
    img = cam.read()
    
    # 0. 色块分析 (用于检测左右拐角)
    blobs = img.find_blobs(BLACK_THRESHOLDS, area_threshold=1000, pixels_threshold=1000)
    target_blob = None
    b_center_x = 160 # 默认图像中心
    has_horizontal = False # 初始化标志位
    
    if blobs:
        # 找面积最大的色块，通常是当前的导航线
        target_blob = max(blobs, key=lambda b: b.pixels())
        xs = [p[0] for p in target_blob.corners()]
        b_left  = min(xs)
        b_right = max(xs)
        b_center_x = (b_left + b_right) // 2
        
        # --- 优化1：通过色块宽度辅助检测横线 ---
        if target_blob.w() > 140: 
            has_horizontal = True

    lines = img.find_lines(threshold=1500) # 优化2：降低阈值，应对高速模糊
    
    best_vertical = None
    max_score = -1

    # 1. 识别并归类直线
    for a in lines:
        theta = a.theta()
        is_vert = abs(theta) < 30 or abs(theta - 180) < 30
        is_horiz = abs(theta - 90) < 10
        
        if is_vert:
            score = a.length() + a.y1() + 0.2 * a.x1()
            if max(a.y1(), a.y2()) > 100:
                if score > max_score:
                    max_score = score
                    best_vertical = a
        
        if is_horiz:
            # 优化3：放宽纵向位置限制，只要看到横线就提前预警
            if max(a.y1(), a.y2()) > 20: 
                has_horizontal = True

    # 可视化显示
    if best_vertical:
        img.draw_line(best_vertical.x1(), best_vertical.y1(), best_vertical.x2(), best_vertical.y2(), image.COLOR_RED, 2)
    img.draw_string(10, 10, "State: " + state, image.COLOR_GREEN, scale=1.5)

    # 2. 状态机逻辑处理
    current_time = time.time_ms()
    if current_time - last_send_time >= SEND_INTERVAL:
        
        if state == "TRACKING":
            if best_vertical:
                pos_err = best_vertical.x2() - 160
                theta_err = best_vertical.theta() - 180 if best_vertical.theta() > 90 else best_vertical.theta()
                
                # 速度切换逻辑：对准直线且没看到横线时加速
                if abs(theta_err) < ANGLE_THRESHOLD and not has_horizontal:
                    vy = VY_STRAIGHT
                else:
                    vy = VY_CURVE
                    
                vx = pos_err * KP_POS
                w = theta_err * KP_ROT
                send_cmd(vx, vy, w)
                
                if has_horizontal:
                    # 使用 blob 中心判断拐角方向
                    if b_center_x < 160:
                        turn_direction = -1
                        print(">>> Detected Left Turn (blob_x:{})".format(b_center_x))
                    else:
                        turn_direction = 1
                        print(">>> Detected Right Turn (blob_x:{})".format(b_center_x))
                    
                    state = "PRE_CORNER"
                    corner_push_count = 0
            else:
                # 正常巡线状态下丢线，进入后退找线模式
                state = "LOST_LINE"
                print(">>> WARNING: Line Lost, Switching to LOST_LINE")

        elif state == "LOST_LINE":
            if best_vertical:
                # 找到线了，恢复巡线
                state = "TRACKING"
                send_cmd(0, 0, 0, "Found Line")
            else:
                # 没找到线，继续后退 (Vy = -10.0, 约等于 10cm/s)
                # 每 100ms 发送一次，直到找到线
                send_cmd(0, -10, 0, "Backing up")

        elif state == "PRE_CORNER":
            if best_vertical:
                # 获取当前角度偏差
                theta_err = (best_vertical.theta() - 180 if best_vertical.theta() > 90 else best_vertical.theta())
                
                # --- 消抖逻辑改进：需要连续 5 帧满足“直线且无干扰”才允许回到 TRACKING 加速 ---
                # 判据：没有检测到横向标志，且视野里虽然不一定只有一根线但竖向主线角度很正
                if (not has_horizontal and abs(theta_err) < 8):
                    recovery_count += 1
                else:
                    recovery_count = 0 # 只要看到横向特征或大偏差，计数器立刻清零

                # 只有连续 5 帧确认为直线，才恢复 TRACKING
                if recovery_count >= 5:
                    state = "TRACKING"
                    recovery_count = 0

                # 预备转弯期间，正常巡线 (不锁定旋转，由 KP_ROT 决定)
                pos_err = best_vertical.x2() - 160
                vx = pos_err * KP_POS
                vy = VY_CURVE
                w = theta_err * KP_ROT
                send_cmd(vx, vy, w, "Approach")
            else:
                # 竖线消失！进入“最后五次冲刺”逻辑
                if corner_push_count < 20:
                    send_cmd(0, 20, 0, "Last_Pushes")
                    corner_push_count += 1
                else:
                    state = "PIVOTING"
                    pivot_wait_time = 0 

        elif state == "PIVOTING":
            if best_vertical:
                state = "TRACKING"
                send_cmd(0, 0, 0, "Recovered")
            else:
                # 间歇性旋转逻辑：旋一次，停 0.5 秒给视觉识别
                if current_time - pivot_wait_time >= 500: # 500ms 等待期满
                    # 根据检测到的方向进行旋转
                    send_cmd(0, 0, TURN_W * turn_direction, "Rot_Pulse")
                    pivot_wait_time = current_time # 记录旋转动作的时间，开始计时
                else:
                    # 在等待 0.5 秒期间发送停止，让图像稳定
                    send_cmd(0, 0, 0, "Waiting")

        last_send_time = current_time

    disp.show(img)