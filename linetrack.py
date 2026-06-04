from maix import camera, display, image, uart, time
import math
import time as system_time

def get_beijing_time():
    """获取当前的北京时间字符串，参考 BJtime.py"""
    local_time = system_time.localtime(system_time.time())
    time_str = system_time.strftime("%Y-%m-%d %H:%M:%S", local_time)
    return time_str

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
PIVOT_RECOVERY_CONFIRM_FRAMES = 4  # 疑似找到主线后，连续确认 4 帧再退出旋转
FIRST_CORNER_FORCE_DIRECTION = -1  # 0不强制，-1第一个拐角左转，1第一个拐角右转
ALIGN_START_CMD = 0xA1
ALIGN_STOP_CMD = 0xA2
FIFTH_PIVOT_HOLD_CMD = 0xB1
RADAR_RETRACK_CMD = 0xC1
LINE_ALIGNED_CMD = 0xC2
OBSTACLE_SCAN_CMD = 0xC3
OBSTACLE_LEFT_CMD = 0xC4
OBSTACLE_RIGHT_CMD = 0xC5
FINAL_ROUTE_DONE_CMD = 0xC6
RED_STOP_LORA_CMD = 0xC7
RADAR_ALIGN_PUSH_FRAMES = 30
FIFTH_PIVOT_MIN_PULSES = 3
RADAR_RETRACK_STABLE_FRAMES = 5
RADAR_RETRACK_X_DEADBAND = 10
RADAR_RETRACK_ANGLE_DEADBAND = 5
RED_PUSH_FRAMES = 30
OBSTACLE_RESULT_DISPLAY_MS = 1000

# --- 色块检测参数 ---
# 获取黑色线的阈值 (参考 findblob.py)
BLACK_THRESHOLDS = [[0, 40, -20, 20, -20, 20]]
RED_THRESHOLDS = [[0, 80, 40, 100, -20, 80]]  # 红色色块阈值
EMERGENCY_STOP_AREA = (320 * 240) // 2       # 占据屏幕一半以上的面积 (约 38400)

# --- 状态机变量 ---
state = "TRACKING" # TRACKING, PRE_CORNER, PIVOTING
corner_push_count = 0  # 记录最后发送 Vy=20 的次数
recovery_count = 0    # 记录从 PRE_CORNER 回到 TRACKING 的连续帧数（用于消抖）
pivot_wait_time = 0   #记录旋转后的等待时间
pivot_recovery_count = 0  # 记录 PIVOTING 中疑似找到主线后的连续确认帧数
turn_direction = 1    # 1为右转, -1为左转
first_turn_direction = 0 # 记录第一个拐角方向，迷宫后直角弯强制沿同方向找线
post_maze_force_turn = False
global_corner_count = 0 # 与STM32同步的过弯计数器
red_stop_triggered = False # 用于控制红牌停车时，只发送一次 LORA 时间脉冲
red_push_count = 0
align_push_count = 0
fifth_pivot_hold = False
fifth_pivot_pulse_count = 0
radar_retrack_align_count = 0

cam = camera.Camera(320, 240)
disp = display.Display()
obstacle_scan_img = image.load("/root/obstacle/obstacle0.jpeg")
obstacle_left_img = image.load("/root/obstacle/obstacle_left.jpg")
obstacle_right_img = image.load("/root/obstacle/obstacle_right.jpg")
obstacle_display_img = None
obstacle_result_display_until = 0

def send_cmd(vx, vy, w, label="sent"):
    # 按百分比 * 100 发送整数
    cmd_str = "Vx:{} Vy:{} W:{}\r\n".format(int(vx*100), int(vy*100), int(w*100))
    serial0.write_str(cmd_str)
    print("{}({}): {}".format(label, state, cmd_str.strip()))

def send_talign(x_err, angle_err):
    cmd_str = "TALIGN:X:{} A:{}\r\n".format(int(x_err), int(angle_err * 100))
    serial0.write_str(cmd_str)
    print("TALIGN({}): {}".format(state, cmd_str.strip()))

def send_talign_lost():
    serial0.write_str("TALIGN:LOST\r\n")
    print("TALIGN({}): LOST".format(state))

def send_talign_done():
    serial0.write_str("TALIGN:DONE\r\n")
    print("TALIGN({}): DONE".format(state))

def send_line_aligned():
    serial0.write(bytes([LINE_ALIGNED_CMD]))
    print("LINE({}): 0xC2".format(state))

def show_normal_or_obstacle(camera_img):
    global obstacle_display_img, obstacle_result_display_until
    now = time.time_ms()
    if obstacle_display_img:
        if obstacle_result_display_until == 0 or now < obstacle_result_display_until:
            disp.show(obstacle_display_img)
            return
        obstacle_display_img = None
        obstacle_result_display_until = 0
    disp.show(camera_img)

while 1:
    # --- 响应单片机的请求 ---
    rx_data = serial0.read()
    if rx_data:
        if OBSTACLE_SCAN_CMD in rx_data:
            obstacle_display_img = obstacle_scan_img
            obstacle_result_display_until = 0
            print(">>> OBSTACLE_SCAN received, showing scan image")
        if OBSTACLE_LEFT_CMD in rx_data:
            obstacle_display_img = obstacle_left_img
            obstacle_result_display_until = time.time_ms() + OBSTACLE_RESULT_DISPLAY_MS
            print(">>> OBSTACLE_LEFT received, showing left image")
        if OBSTACLE_RIGHT_CMD in rx_data:
            obstacle_display_img = obstacle_right_img
            obstacle_result_display_until = time.time_ms() + OBSTACLE_RESULT_DISPLAY_MS
            print(">>> OBSTACLE_RIGHT received, showing right image")
        if FINAL_ROUTE_DONE_CMD in rx_data:
            post_maze_force_turn = True
            print(">>> FINAL_ROUTE_DONE received, forcing future turns to first direction")
        if ALIGN_START_CMD in rx_data:
            state = "ALIGN_BACKUP"
            corner_push_count = 0
            recovery_count = 0
            pivot_recovery_count = 0
            align_push_count = 0
            red_stop_triggered = False
            print(">>> ALIGN_START received, backing up before TALIGN")
        if ALIGN_STOP_CMD in rx_data:
            state = "ALIGN_FORWARD"
            corner_push_count = 0
            recovery_count = 0
            pivot_recovery_count = 0
            align_push_count = 0
            print(">>> ALIGN_STOP received, pushing forward before radar")
        if FIFTH_PIVOT_HOLD_CMD in rx_data:
            state = "PIVOTING"
            fifth_pivot_hold = True
            fifth_pivot_pulse_count = 1
            pivot_recovery_count = 0
            print(">>> FIFTH_PIVOT_HOLD received, ignoring line until pulse 3")
        if RADAR_RETRACK_CMD in rx_data:
            state = "RADAR_RETRACK"
            radar_retrack_align_count = 0
            corner_push_count = 0
            recovery_count = 0
            pivot_recovery_count = 0
            print(">>> RADAR_RETRACK received, searching line after obstacle")
        if 0x77 in rx_data or b'\x77' in rx_data:
            for _ in range(3):
                serial0.write_str("TIME:" + get_beijing_time() + "\n")
                time.sleep_ms(10)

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

    if state == "TALIGN" or global_corner_count >= 6:
        # 进入避障流程之后，一直使用放宽模式，不用再收紧
        lines = img.find_lines(threshold=600, theta_margin=40, rho_margin=30, x_stride=1)
    else:
        # 优化2：降低阈值，应对高速模糊
        lines = img.find_lines(threshold=1500)
    
    best_vertical = None
    max_score = -1

    # 1. 识别并归类直线
    for a in lines:
        theta = a.theta()
        if global_corner_count >= 6:
            # 放宽模式
            is_vert = abs(theta) < 50 or abs(theta - 180) < 50
            is_horiz = abs(theta - 90) < 40
            min_y_req = 60
        else:
            # 严格模式
            is_vert = abs(theta) < 30 or abs(theta - 180) < 30
            is_horiz = abs(theta - 90) < 10
            min_y_req = 100
        
        if is_vert:
            score = a.length() + a.y1() + 0.2 * a.x1()
            if max(a.y1(), a.y2()) > min_y_req:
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
        
        # --- 红色色块终点处理 ---
        # 首次看到红色后先向前盲推，再停住。
        red_blobs = img.find_blobs(RED_THRESHOLDS, area_threshold=5000, pixels_threshold=5000, merge=True)
        if red_stop_triggered:
            if red_push_count < RED_PUSH_FRAMES:
                send_cmd(0, 40, 0, "RED_PUSH")
                red_push_count += 1
            else:
                send_cmd(0, 0, 0, "RED_STOP")
            img.draw_string(10, 80, "RED FINISH", color=image.COLOR_RED, scale=2.0)
            img.draw_rect(0, 0, 320, 240, color=image.COLOR_RED, thickness=5)
            last_send_time = current_time
            disp.show(img)
            continue

        if red_blobs:
            total_red_area = sum([b.pixels() for b in red_blobs])
            if total_red_area >= EMERGENCY_STOP_AREA:
                red_stop_triggered = True
                red_push_count = 0
                serial0.write(bytes([RED_STOP_LORA_CMD]))
                print(">>> RED_STOP_LORA sent")
                send_cmd(0, 40, 0, "RED_PUSH")
                red_push_count += 1
                img.draw_string(10, 80, "RED FINISH", color=image.COLOR_RED, scale=2.0)
                img.draw_rect(0, 0, 320, 240, color=image.COLOR_RED, thickness=5)
                last_send_time = current_time
                disp.show(img)
                continue
            else:
                red_stop_triggered = False
                red_push_count = 0
        else:
            red_stop_triggered = False
            red_push_count = 0

        if state == "ALIGN_BACKUP":
            if align_push_count < RADAR_ALIGN_PUSH_FRAMES:
                send_cmd(0, -20, 0, "Align_Backup")
                align_push_count += 1
            else:
                state = "TALIGN"
                align_push_count = 0
                send_cmd(0, 0, 0, "Align_Backup_Done")

        elif state == "TALIGN":
            if best_vertical:
                x_err = ((best_vertical.x1() + best_vertical.x2()) // 2) - 160
                theta_err = best_vertical.theta() - 180 if best_vertical.theta() > 90 else best_vertical.theta()
                send_talign(x_err, theta_err)
            else:
                send_talign_lost()

        elif state == "ALIGN_FORWARD":
            if align_push_count < RADAR_ALIGN_PUSH_FRAMES:
                send_cmd(0, 20, 0, "Align_Forward")
                align_push_count += 1
            else:
                send_talign_done()
                state = "TRACKING"
                align_push_count = 0

        elif state == "RADAR_RETRACK":
            if best_vertical:
                pos_err = best_vertical.x2() - 160
                theta_err = best_vertical.theta() - 180 if best_vertical.theta() > 90 else best_vertical.theta()
                vx = pos_err * KP_POS
                vy = 10.0
                w = theta_err * KP_ROT
                send_cmd(vx, vy, w, "Radar_Retrack")

                if abs(pos_err) <= RADAR_RETRACK_X_DEADBAND and abs(theta_err) <= RADAR_RETRACK_ANGLE_DEADBAND:
                    radar_retrack_align_count += 1
                else:
                    radar_retrack_align_count = 0

                if radar_retrack_align_count >= RADAR_RETRACK_STABLE_FRAMES:
                    send_line_aligned()
                    state = "TRACKING"
                    radar_retrack_align_count = 0
            else:
                radar_retrack_align_count = 0
                send_cmd(0, -10, 0, "Radar_Retrack_Lost")

        elif state == "TRACKING":
            if best_vertical:
                pos_err = best_vertical.x2() - 160
                theta_err = best_vertical.theta() - 180 if best_vertical.theta() > 90 else best_vertical.theta()
                
                # 速度切换逻辑：对准直线且没看到横线时加速
                if global_corner_count >= 6:
                    vy = 20.0 # 放宽模式下，强制降速为20
                elif abs(theta_err) < ANGLE_THRESHOLD and not has_horizontal:
                    vy = VY_STRAIGHT
                else:
                    vy = VY_CURVE
                    
                vx = pos_err * KP_POS
                w = theta_err * KP_ROT
                send_cmd(vx, vy, w)
                
                if has_horizontal:
                    # 横线只决定本次候选转向；第一次真实 pivot 时再锁定全局方向。
                    if b_center_x < 160:
                        detected_direction = -1
                    else:
                        detected_direction = 1

                    if post_maze_force_turn and first_turn_direction != 0:
                        turn_direction = first_turn_direction
                        print(">>> Post-maze forced turn: {}".format(
                            "Left" if turn_direction < 0 else "Right"))
                    elif global_corner_count == 0 and FIRST_CORNER_FORCE_DIRECTION != 0:
                        turn_direction = FIRST_CORNER_FORCE_DIRECTION
                        print(">>> First corner forced: {}".format(
                            "Left" if turn_direction < 0 else "Right"))
                    else:
                        turn_direction = detected_direction
                        print(">>> Detected {} Turn (blob_x:{})".format(
                            "Left" if turn_direction < 0 else "Right", b_center_x))
                    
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
                vy = 20.0 if global_corner_count >= 6 else VY_CURVE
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
                    pivot_recovery_count = 0
                    global_corner_count += 1

        elif state == "PIVOTING":
            if fifth_pivot_hold and fifth_pivot_pulse_count < FIFTH_PIVOT_MIN_PULSES:
                pivot_recovery_count = 0
                if current_time - pivot_wait_time >= 500:
                    if first_turn_direction == 0:
                        first_turn_direction = turn_direction
                        print(">>> First pivot direction locked: {}".format(
                            "Left" if first_turn_direction < 0 else "Right"))
                    send_cmd(0, 0, TURN_W * turn_direction, "Fifth_Force_Rot")
                    pivot_wait_time = current_time
                    fifth_pivot_pulse_count += 1
                else:
                    send_cmd(0, 0, 0, "Fifth_Hold")
            else:
                if fifth_pivot_hold:
                    fifth_pivot_hold = False
                    pivot_recovery_count = 0
                    print(">>> Fifth pivot pulse 3 reached, line recovery enabled")

                if best_vertical:
                    pivot_recovery_count += 1
                    if pivot_recovery_count >= PIVOT_RECOVERY_CONFIRM_FRAMES:
                        state = "TRACKING"
                        pivot_recovery_count = 0
                        send_cmd(0, 0, 0, "Recovered")
                    else:
                        send_cmd(0, 0, 0, "Recover_Check")
                else:
                    pivot_recovery_count = 0
                    # 间歇性旋转逻辑：旋一次，停 0.5 秒给视觉识别
                    if current_time - pivot_wait_time >= 500: # 500ms 等待期满
                        # 根据检测到的方向进行旋转
                        if first_turn_direction == 0:
                            first_turn_direction = turn_direction
                            print(">>> First pivot direction locked: {}".format(
                                "Left" if first_turn_direction < 0 else "Right"))
                        send_cmd(0, 0, TURN_W * turn_direction, "Rot_Pulse")
                        pivot_wait_time = current_time # 记录旋转动作的时间，开始计时
                    else:
                        # 在等待 0.5 秒期间发送停止，让图像稳定
                        send_cmd(0, 0, 0, "Waiting")
        last_send_time = current_time

    show_normal_or_obstacle(img)
