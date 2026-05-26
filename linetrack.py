from maix import camera, display, image, uart, time
import time as system_time
import math

# 初始化串口
serial0 = uart.UART("/dev/ttyS0", 115200)

# --- 麦轮控制参数 ---
VY_STRAIGHT = 100.0  # 向前速度恒定为 20
VY_CURVE = 40.0     # 弯道速度设为 40
ANGLE_THRESHOLD = 30 # 角度阈值，小于该值认为是对准直线
KP_POS = 0.4
KP_ROT = 0.3
AFTER_MAZE_KP_POS = 0.5
AFTER_MAZE_KP_ROT = 0.2
last_send_time = 0
SEND_INTERVAL = 50  
TURN_W = 45      # 基础转弯角速度
ROUND_DETECT_MEMORY = 6
ROUND_LOCK_MS = 5000  # 圆弧迷宫锁定 5 秒
LOOSE_EXIT_STRAIGHT_FRAMES = 8  # 宽松模式下连续对正多少帧后退出

# --- 色块检测参数 (适当放宽黑色阈值以增强识别稳定性) ---
BLACK_THRESHOLDS = [[0, 35, -15, 15, -15, 15]]
RED_THRESHOLDS = [[0, 80, 40, 100, -20, 80]]  # 红色色块阈值
AREA_THRESHOLD = 600
PIXELS_THRESHOLD = 600
WIDTH_THRESHOLD = 100
EMERGENCY_STOP_AREA = (320 * 240) // 2       # 占据屏幕一半以上的面积 (约 38400)
RED_PUSH_FRAMES = 30
OBSTACLE_RESULT_DISPLAY_MS = 2000

# --- 状态机变量 ---
state = "TRACKING" # TRACKING, WAIT_FOR_CONFIRM, RADAR_RECOGNITION, PRE_CORNER, PIVOTING
current_beijing_time = "" # 用于存储北京时间的变量

def get_beijing_time():
    """获取当前的北京时间字符串"""
    lt = system_time.localtime()
    return "{:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}".format(
        lt[0], lt[1], lt[2], lt[3], lt[4], lt[5]
    )
flag_t = 0            # T字路口标志位
path_offset = 0       # 路径偏差参数
wait_start_time = 0   # 确认阶段开始时间
wait_total_frames = 0 # 统计总帧数
wait_ahead_frames = 0 # 统计前方有线的帧数
wait_left_frames = 0  # 统计左边有线的帧数
wait_right_frames = 0 # 统计右边有线的帧数
post_turn_blind = 0   # 转向后的物理驶离盲区帧数 (防止二次触发残影)
blind_seen_exit = False # 迷宫找出口时，盲区内是否看到过疑似出口
corner_push_count = 0  
pivot_wait_time = 0   
pivot_start_time = 0
pivot_rot_pulse_count = 0
turn_direction = 1    
first_corner_direction = 0 # 第一个普通拐角方向：1为右，-1为左
approach_latch = 0    # 预警锁死倒计时，防止闪烁导致车头扭动
backward_frames = 0   # 倒退帧计数器
lost_line_count = 0   # 彻底丢失所有先线的帧计数器
maze_curve_memory = 0 # 记录进入迷宫后，小车是否经历过长达0.5秒以上的大弧线(圆环)
maze_index = 0        # 迷宫进入计数器
straight_frames = 0   # 连续对正直线的帧数，用于提速判断
loose_exit_straight_frames = 0 # 宽松模式下连续对正直线的帧数，用于提前退出宽松模式
radar_already_done = False # 新增：记录当前迷宫是否已执行过雷达探测
round_lock_start_time = -1 # 记录圆弧迷宫锁定开始时间(ms)
radar_post_guard = False   # 雷达结束后，到驶出当前迷宫前的倒车复查保护
after_maze_tight_mode = False # 走出雷达迷宫后，到终点前使用开头的最紧寻线模式
after_radar_final_arc_pending = False # 雷达迷宫走出后，等待最后一个小圆弧特殊处理
after_radar_takeover_start_time = -1 # 雷达迷宫走出后，重新看到线并稳定巡线的起始时间
corner_detection_block_until = -1 # 暂时禁止拐角识别，只允许正常寻线
red_push_frames_remaining = 0     # 红色停车后继续前冲的剩余帧数
red_trigger_latched = False       # 红色触发锁，避免同一片红色反复触发
red_final_stop_active = False     # 红色盲冲完成后的最终静止锁
red_lora_sent = False             # 红色终点 LoRa 事件只上报一次
is_between_corner_and_maze = False # 标记：是否处于“第一个拐角之后、进入第一个迷宫之前”
is_first_zone = True               # 新增：标记是否处于“最开始的第一段直线路段” (对应 111 工程逻辑)
loose_exit_lora_sent = False       # 第一个宽松巡线段结束后 LoRa 事件只上报一次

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

def send_lora_event(label):
    serial0.write(bytes([0xA5] * 10))
    print("LORA_EVENT({}): {}".format(state, label))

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
    img = cam.read()
    current_time = time.time_ms()
    
    # 0. 左右区域检测 (根据测试，将触发线稍微往上提到 y=90)
    left_blobs = img.find_blobs(BLACK_THRESHOLDS, roi=(0, 90, 160, 150), 
                                area_threshold=AREA_THRESHOLD, 
                                pixels_threshold=PIXELS_THRESHOLD,
                                merge=True, margin=10)
    
    right_blobs = img.find_blobs(BLACK_THRESHOLDS, roi=(160, 90, 160, 150), 
                                 area_threshold=AREA_THRESHOLD, 
                                 pixels_threshold=PIXELS_THRESHOLD,
                                 merge=True, margin=10)
                                 
    # 0.1 顶部横向预警 (防止粗线在远处提前扯歪车头)
    top_left_blobs = img.find_blobs(BLACK_THRESHOLDS, roi=(0, 0, 160, 120), 
                                    area_threshold=AREA_THRESHOLD, 
                                    pixels_threshold=PIXELS_THRESHOLD,
                                    merge=True, margin=10)
    top_right_blobs = img.find_blobs(BLACK_THRESHOLDS, roi=(160, 0, 160, 120), 
                                     area_threshold=AREA_THRESHOLD, 
                                     pixels_threshold=PIXELS_THRESHOLD,
                                     merge=True, margin=10)
                                     
    top_max_left_w = max([b.w() for b in top_left_blobs]) if top_left_blobs else 0
    top_max_right_w = max([b.w() for b in top_right_blobs]) if top_right_blobs else 0
    
    approaching_junction = (top_max_left_w >= WIDTH_THRESHOLD) or (top_max_right_w >= WIDTH_THRESHOLD)
    
    max_left_w = 0
    if left_blobs:
        max_left_w = max(b.w() for b in left_blobs)
        
    max_right_w = 0
    if right_blobs:
        max_right_w = max(b.w() for b in right_blobs)
        
    has_left = max_left_w >= WIDTH_THRESHOLD
    has_right = max_right_w >= WIDTH_THRESHOLD
    
    # 0.2 远端前方检测 (全宽 ROI)
    # 为了避免与两侧横线干扰，前方检测检查屏幕最顶部小范围区域 (高度降为 60)
    # 前方检测框：从 x=50 到 x=270，左右各留白 50 像素
    ahead_blobs = img.find_blobs(BLACK_THRESHOLDS, roi=(50, 0, 220, 60), 
                                 area_threshold=500, merge=True)
    has_ahead = len(ahead_blobs) > 0

    # 针对第一个拐角后曲线的专门优化：
    # 当处于第一个拐角和第一个迷宫之间时 (is_between_corner_and_maze 为 True)，放宽限制捕获强曲线。
    # 其他时候 (包括迷宫内 flag_t=1 以及其他赛道路段) 都使用收紧后的 Tight 模式以防干扰。
    if is_first_zone or after_maze_tight_mode:
        # 完全匹配 111 工程：极度收紧，过滤一切杂讯，只找最粗最长的直线
        lines = img.find_lines(threshold=1500)
    elif is_between_corner_and_maze:
        # 再放宽一档：优先抓住小圆弧和弱直线碎片，减少第一个拐角后的漏检
        lines = img.find_lines(threshold=800, theta_margin=50, rho_margin=40, x_stride=1)
    else:
        # 其他时候（迷宫内及后续路段）：使用当前项目的默认平衡基准
        lines = img.find_lines(threshold=800)
    
    best_vertical = None
    max_score = -1

    # 1. 识别并归类直线
    for a in lines:
        theta = a.theta()
        
        # 【根据巡线阶段动态调整线段判定阈值】
        if is_between_corner_and_maze:
            # 再放宽一档：让更斜的小圆弧片段也能参与主线判断
            is_vert = abs(theta) < 65 or abs(theta - 180) < 65
            is_horiz = abs(theta - 90) < 45
            min_y_req = 40
        else:
            # 在初始直道 (is_first_zone) 或迷宫模式下，保持严苛标准
            is_vert = abs(theta) < 30 or abs(theta - 180) < 30
            is_horiz = abs(theta - 90) < 30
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

    # 1.5 迷宫记忆收集 (不再在这个实时环节强杀路口识别)
    # 巧妙利用偏角区分圆弧！不再强制过滤色块特征，如果是弧线产生的误触，就让它进站投票判定。
    global_theta_err = 0
    if best_vertical:
        global_theta_err = best_vertical.theta() - 180 if best_vertical.theta() > 90 else best_vertical.theta()
        
        # 从第二个迷宫开始，偏角大于 7 度才累积圆弧迷宫记忆；第一个迷宫整段禁用圆弧锁定
        if abs(global_theta_err) > 7:
            if flag_t == 1 and maze_index >= 2:
                maze_curve_memory += 1

    # 圆弧迷宫锁定计时：检测到圆弧后开始按真实时间计时
    if flag_t == 1 and maze_index >= 2 and maze_curve_memory > ROUND_DETECT_MEMORY:
        if round_lock_start_time < 0:
            round_lock_start_time = current_time
    elif flag_t == 0:
        round_lock_start_time = -1

    round_exit_ready = round_lock_start_time >= 0 and (current_time - round_lock_start_time >= ROUND_LOCK_MS)

    # 可视化显示
    # 可视化调试
    if best_vertical:
        img.draw_line(best_vertical.x1(), best_vertical.y1(), best_vertical.x2(), best_vertical.y2(), image.COLOR_RED, 2)
    
    img.draw_string(10, 10, "State:{} Flag:{} Param:{} Ahead:{}".format(state, flag_t, path_offset, has_ahead), image.COLOR_GREEN, scale=1.2)
    img.draw_string(10, 210, "L_W:{}".format(max_left_w), color=image.COLOR_GREEN)
    img.draw_string(170, 210, "R_W:{}".format(max_right_w), color=image.COLOR_BLUE)
    if approaching_junction and post_turn_blind == 0 and flag_t != 0 and maze_curve_memory <= ROUND_DETECT_MEMORY:
        approach_latch = 20 # 仅在直线迷宫路口(flag!=0且无弧线记忆)时锁定，防止闪烁！
    if approach_latch > 0:
        img.draw_string(160, 10, "APPROACH LOCK!", color=image.COLOR_RED, scale=1.2)
        
    # --- 迷宫识别可视化 ---
    if round_exit_ready:
        img.draw_string(10, 40, "EXIT READY!", color=image.COLOR_RED, scale=1.5)
    elif round_lock_start_time >= 0:
        remaining_ms = ROUND_LOCK_MS - (current_time - round_lock_start_time)
        if remaining_ms < 0:
            remaining_ms = 0
        img.draw_string(10, 40, "ROUND MAZE (Locked:{:.1f}s)".format(remaining_ms / 1000.0), color=image.COLOR_GREEN, scale=1.2)
        
    if has_left: img.draw_rect(0, 90, 160, 150, color=image.COLOR_GREEN, thickness=2)
    if has_right: img.draw_rect(160, 90, 160, 150, color=image.COLOR_BLUE, thickness=2)
    # 绘制远端检测框 (起点 50，宽 220，高 60)
    img.draw_rect(50, 0, 220, 60, color=image.COLOR_YELLOW if has_ahead else image.COLOR_GRAY, thickness=2)
    # 2. 状态机逻辑处理
    if current_time - last_send_time >= SEND_INTERVAL:
        if post_turn_blind > 0:
            post_turn_blind -= 1
            if post_turn_blind == 0 and blind_seen_exit and flag_t == 1 and path_offset != 0 and not radar_post_guard:
                blind_seen_exit = False
                if has_left or has_right:
                    state = "WAIT_FOR_CONFIRM"
                    approach_latch = 0
                    wait_start_time = current_time
                    wait_total_frames = 0
                    wait_ahead_frames = 0
                    wait_left_frames = 0
                    wait_right_frames = 0
                    send_cmd(0, 0, 0, "Blind_Exit_Confirm")
                    print(">>> Blind-zone exit candidate still visible, confirming without backing up...")
                else:
                    state = "BACKWARD_SEARCH"
                    backward_frames = 0
                    send_cmd(0, 0, 0, "Blind_Exit_Recheck")
                    print(">>> Blind-zone exit candidate left view, backing up to recheck...")
                last_send_time = current_time
                disp.show(img)
                continue
            
        # --- 紧急停止: 红色色块检测 ---
        # 只要红色色块面积超过一半，强制常发停车指令，不分状态
        red_blobs = img.find_blobs(RED_THRESHOLDS, area_threshold=5000, pixels_threshold=5000, merge=True)
        total_red_area = sum([b.pixels() for b in red_blobs])
        red_visible = total_red_area >= EMERGENCY_STOP_AREA
        if red_final_stop_active:
            send_cmd(0, 0, 0, "RED_FINAL_STOP")
            img.draw_string(10, 80, "FINAL STOP: RED!", color=image.COLOR_RED, scale=2.0)
            img.draw_rect(0, 0, 320, 240, color=image.COLOR_RED, thickness=5)
            last_send_time = current_time
            disp.show(img)
            continue
        if red_push_frames_remaining > 0:
            send_cmd(0, 40.0, 0, "RED_PUSH_FORWARD")
            img.draw_string(10, 80, "RED PUSH FORWARD", color=image.COLOR_RED, scale=2.0)
            img.draw_rect(0, 0, 320, 240, color=image.COLOR_RED, thickness=5)
            red_push_frames_remaining -= 1
            if red_push_frames_remaining == 0:
                red_final_stop_active = True
            last_send_time = current_time
            disp.show(img)
            continue
        if red_visible and not red_trigger_latched:
            if not red_lora_sent:
                send_lora_event("RED_VISIBLE")
                red_lora_sent = True
            send_cmd(0, 0, 0, "RED_STOP")
            img.draw_string(10, 80, "EMERGENCY STOP: RED!", color=image.COLOR_RED, scale=2.0)
            img.draw_rect(0, 0, 320, 240, color=image.COLOR_RED, thickness=5)
            red_push_frames_remaining = RED_PUSH_FRAMES
            red_trigger_latched = True
            last_send_time = current_time
            disp.show(img)
            continue
        if not red_visible and red_push_frames_remaining == 0 and not red_final_stop_active:
            red_trigger_latched = False

        if state == "TRACKING":
            if approach_latch > 0:
                approach_latch -= 1

            if after_radar_final_arc_pending and flag_t == 0 and best_vertical:
                if after_radar_takeover_start_time < 0:
                    after_radar_takeover_start_time = current_time
                elif current_time - after_radar_takeover_start_time >= 1000:
                    if first_corner_direction > 0:
                        serial0.write(bytes([0x88] * 10))
                        print(">>> Post-radar takeover: request RIGHT fixed arc sequence")
                    elif first_corner_direction < 0:
                        serial0.write(bytes([0x44] * 10))
                        print(">>> Post-radar takeover: request LEFT fixed arc sequence")
                    after_radar_final_arc_pending = False
                    after_radar_takeover_start_time = -1
                    corner_detection_block_until = current_time + 7000
            else:
                after_radar_takeover_start_time = -1
                
            if best_vertical or has_left or has_right:
                lost_line_count = 0
                
            if best_vertical:
                pos_err = best_vertical.x2() - 160
                theta_err = best_vertical.theta() - 180 if best_vertical.theta() > 90 else best_vertical.theta()

                if is_between_corner_and_maze:
                    if abs(theta_err) < 10 and abs(pos_err) < 20:
                        loose_exit_straight_frames += 1
                    else:
                        loose_exit_straight_frames = 0

                    if loose_exit_straight_frames >= LOOSE_EXIT_STRAIGHT_FRAMES:
                        is_between_corner_and_maze = False
                        loose_exit_straight_frames = 0
                        straight_frames = 0
                        if not loose_exit_lora_sent:
                            send_lora_event("LOOSE_EXIT")
                            loose_exit_lora_sent = True
                        print(">>> Exit loose mode: stable centered straight line detected")
                
                # 默认巡线速度 (根据用户要求：迷宫外直道提速 5 帧确认机制)
                vy = 20.0
                if flag_t == 0 and abs(theta_err) < 15 and abs(pos_err) < 20: 
                    straight_frames += 1
                else:
                    straight_frames = 0 # 只要歪了一丁点，立马重计
                
                if straight_frames >= 5: # 只有连续 5 帧对得很准，才允许飙到 80
                    vy = 80.0
                if is_between_corner_and_maze:
                    # 第一个拐角到第一个迷宫前使用更慢速度，配合宽松识别稳定通过小圆弧
                    vy = 15.0
                    straight_frames = 0
                elif after_maze_tight_mode:
                    vy = 15.0
                    straight_frames = 0
                active_kp_pos = AFTER_MAZE_KP_POS if after_maze_tight_mode else KP_POS
                active_kp_rot = AFTER_MAZE_KP_ROT if after_maze_tight_mode else KP_ROT
                vx = pos_err * active_kp_pos
                w = (best_vertical.theta() - 180 if best_vertical.theta() > 90 else best_vertical.theta()) * active_kp_rot
                
                # 用户要求：一旦上半屏幕提前发现了粗横线，在抵达停车警戒线之前彻底锁死 vx=0
                # 取消 w 的锁定，允许小车靠视觉调整车头朝向
                if approach_latch > 0:
                    vx = 0
                    
                send_cmd(vx, vy, w)

                if post_turn_blind > 0 and flag_t == 1 and path_offset != 0 and not radar_post_guard:
                    # 保留转向盲区，但在迷宫找出口时记录盲区内出现过的疑似出口
                    if (path_offset < 0 and has_right) or (path_offset > 0 and has_left):
                        blind_seen_exit = True
                    if round_exit_ready:
                        if (path_offset < 0 and has_left) or (path_offset > 0 and has_right):
                            blind_seen_exit = True
                
                if current_time >= corner_detection_block_until and (not after_radar_final_arc_pending or flag_t != 0) and (has_left or has_right) and post_turn_blind == 0:
                    # 只有可能会触发转弯的情况才需要停，直行的情况不用停 (flag_t=0时的十字路口)
                    will_turn = False
                    if has_left and has_right and not has_ahead: will_turn = True # T字
                    elif has_left and not has_ahead: will_turn = True # 左拐角
                    elif has_right and not has_ahead: will_turn = True # 右拐角
                    elif flag_t == 1 and path_offset != 0: # 寻找迷宫出口状态
                        # 1. 方形迷宫原有逻辑：反向寻找出口 (左进右出，右进左出)
                        if (path_offset < 0 and has_right) or (path_offset > 0 and has_left):
                            will_turn = True
                        
                        # 2. 圆弧迷宫特权：同向寻找出口 (左进左出，右进右出)
                        # 圆弧迷宫特权：锁定时间到后，允许同向出环
                        if round_exit_ready:
                            if (path_offset < 0 and has_left) or (path_offset > 0 and has_right):
                                will_turn = True
                            
                    if will_turn:
                        state = "WAIT_FOR_CONFIRM"
                        approach_latch = 0 # 进站清除锁死
                        wait_start_time = current_time
                        wait_total_frames = 0
                        wait_ahead_frames = 0
                        wait_left_frames = 0
                        wait_right_frames = 0
                        send_cmd(0, 0, 0, "Wait_Start")
                        print(">>> Potential Corner! Stopping for 1s to confirm...")
            else:
                if is_between_corner_and_maze:
                    loose_exit_straight_frames = 0
                # 竖线直接丢失的情况
                if post_turn_blind > 0 and flag_t == 1 and path_offset != 0 and not radar_post_guard:
                    # 竖线短暂丢失时，也记录盲区内出现过的疑似出口
                    if (path_offset < 0 and has_right) or (path_offset > 0 and has_left):
                        blind_seen_exit = True
                    if round_exit_ready:
                        if (path_offset < 0 and has_left) or (path_offset > 0 and has_right):
                            blind_seen_exit = True

                if current_time >= corner_detection_block_until and (not after_radar_final_arc_pending or flag_t != 0) and (has_left or has_right) and post_turn_blind == 0:
                    state = "WAIT_FOR_CONFIRM"
                    approach_latch = 0 # 进站清除锁死
                    wait_start_time = current_time
                    wait_total_frames = 0
                    wait_ahead_frames = 0
                    wait_left_frames = 0
                    wait_right_frames = 0
                else:
                    if approach_latch > 0:
                        approach_latch -= 1

                    if radar_post_guard:
                        lost_line_count = 0
                        send_cmd(0, 20.0, 0, "Radar_Guard_Forward")
                    else:
                        lost_line_count += 1
                        if lost_line_count > 10:
                            # 彻底丢失了所有的线超过约 0.5 秒，说明完全冲出了路口但没识别到横线
                            # 触发自动倒车寻线保护机制！
                            state = "BACKWARD_SEARCH"
                            backward_frames = 0
                            lost_line_count = 0
                        else:
                            # 1s 盲区内如果短暂丢失竖线，强制盲开直走，或者是真丢失也要发送直行/停止指令
                            # 根据要求，这里不许判定为路口，所以发直开脉冲
                            send_cmd(0, 20.0, 0, "Blind_Forward")
                    
        elif state == "WAIT_FOR_CONFIRM":
            # 统计这一秒内的每一帧情况
            wait_total_frames += 1
            if has_ahead: wait_ahead_frames += 1
            if has_left:  wait_left_frames += 1
            if has_right: wait_right_frames += 1
            
            send_cmd(0, 0, 0, "Wait_Recog")
            if current_time - wait_start_time >= 1000:
                # 1秒到，根据统计概率执行最终决策
                # 遵循用户要求：如果有 3/4 (75%) 以上的帧数探测到前方没线，认定为前方没线
                # 也就是说，如果前方有线的帧数占比 < 25%，则判定为没线
                ratio_ahead = wait_ahead_frames / wait_total_frames
                ratio_left = wait_left_frames / wait_total_frames
                ratio_right = wait_right_frames / wait_total_frames
                
                voted_ahead = ratio_ahead >= 0.25 # 只要有 25% 以上有线，就认为有线 (十字)
                voted_left = ratio_left >= 0.5    # 超过一半时间识别到才认为有
                voted_right = ratio_right >= 0.5
                
                should_turn = False
                
                if voted_left and voted_right:
                    if not voted_ahead:
                        # 确认为 T字 (前方没线，双边有线)
                        should_turn = True
                        if flag_t == 0: # 仅当真正从赛道外部“切入”迷宫时，增加迷宫计数器
                            turn_direction = -1
                            maze_index += 1
                            is_first_zone = False              # 安全兜底
                            is_between_corner_and_maze = False # 已经切入迷宫，结束放宽阈值模式
                            loose_exit_straight_frames = 0
                            blind_seen_exit = False
                            # 通知单片机：即将进入迷宫 (采用10字节脉冲，提高稳定性)
                            serial0.write(bytes([0x66] * 10))
                            path_offset -= 1
                        else:
                            # 已在迷宫内且未到出口条件时，T字路口始终按让 path_offset 逼近 0 的方向拐弯
                            turn_direction = 1 if path_offset < 0 else -1
                            path_offset += (1 if turn_direction == 1 else -1)
                        flag_t = 1
                        maze_curve_memory = 0 # 每次新进迷宫，清空弧线记忆！
                        round_lock_start_time = -1
                    else:
                        # 确认为 双侧线十字路口出口
                        if flag_t == 1 and path_offset != 0:
                            should_turn = True
                            if round_exit_ready:
                                # === 圆形迷宫逻辑：锁定 1.5 秒到后，左进左出 (同向) ===
                                turn_direction = -1 if path_offset < 0 else 1
                                path_offset = 0 # 直接归零出圈
                                maze_curve_memory = 0
                                round_lock_start_time = -1
                                blind_seen_exit = False
                            else:
                                # === 方形迷宫逻辑：无弧线，左进右出(反向抵消) ===
                                turn_direction = 1 if path_offset < 0 else -1
                                path_offset += (1 if turn_direction == 1 else -1)
                                if path_offset == 0:
                                    maze_curve_memory = 0
                                    round_lock_start_time = -1
                                    blind_seen_exit = False
                elif voted_left:
                    if not voted_ahead:
                        # 确认为 拐角
                        should_turn = True
                        turn_direction = -1
                        if flag_t == 0 and first_corner_direction == 0:
                            first_corner_direction = -1
                        if flag_t == 1: path_offset -= 1
                    elif flag_t == 1:
                        # 在迷宫中遇到了向左的单边十字路口（寻找出口）
                        if path_offset > 0:
                            # 方形：既然是迷宫中，原来右拐(>0)进来的，遇到左拐出，完美抵消
                            should_turn = True
                            turn_direction = -1
                            path_offset -= 1
                            if path_offset == 0: 
                                flag_t = 0
                                maze_curve_memory = 0
                                round_lock_start_time = -1
                                blind_seen_exit = False
                        elif path_offset < 0 and round_exit_ready:
                            # ！！！圆形红线出口条件：锁定 1.5 秒后，允许同向转出 ！！！
                            should_turn = True
                            turn_direction = -1
                            path_offset = 0 # 强制宣告出圈！
                            flag_t = 0
                            maze_curve_memory = 0
                            round_lock_start_time = -1
                            blind_seen_exit = False
                elif voted_right:
                    if not voted_ahead:
                        # 确认为 拐角
                        should_turn = True
                        turn_direction = 1
                        if flag_t == 0 and first_corner_direction == 0:
                            first_corner_direction = 1
                        if flag_t == 1: path_offset += 1
                    elif flag_t == 1:
                        # 在迷宫中遇到了向右的单边十字路口
                        if path_offset < 0:
                            # 方形抵消：原来左拐(<0)进，遇到右拐方向，正常抵消出
                            should_turn = True
                            turn_direction = 1
                            path_offset += 1
                            if path_offset == 0: 
                                flag_t = 0
                                maze_curve_memory = 0
                                round_lock_start_time = -1
                                blind_seen_exit = False
                        elif path_offset > 0 and round_exit_ready:
                            # ！！！圆形特权：原来右拐进来，锁定 1.5 秒后，遇到右单边同向转出 ！！！
                            should_turn = True
                            turn_direction = 1
                            path_offset = 0
                            flag_t = 0
                            maze_curve_memory = 0
                            round_lock_start_time = -1
                            blind_seen_exit = False
                
                if not voted_left and not voted_right:
                    # 1. 连前提竖线都没有 (彻底冲脱轨了) 
                    # 2. 或者在寻找出口状态下 (flag_t == 1)，必须极其严格，如果停下来没看到横线极有可能是冲过了单边十字，强制倒退复查
                    if (not voted_ahead or flag_t == 1) and not radar_post_guard:
                        state = "BACKWARD_SEARCH"
                        backward_frames = 0
                    else:
                        state = "TRACKING"
                        post_turn_blind = 20
                elif should_turn:
                    # 用户要求：第三次即将进入迷宫时，先进行雷达测障
                    # 增加 radar_already_done 判定，确保每个迷宫只测一次，防止在迷宫内反复探测
                    if maze_index == 3 and flag_t == 1 and not radar_already_done:
                        state = "RADAR_RECOGNITION"
                        radar_already_done = True 
                        # 连发10个0x55触发单片机雷达
                        serial0.write(bytes([0x55] * 10))
                        obstacle_display_img = obstacle_scan_img
                        obstacle_result_display_until = 0
                        print(">>> 3rd Maze Entrance: Requesting Radar Scan...")
                    else:
                        state = "PRE_CORNER"
                        corner_push_count = 0
                else:
                    state = "TRACKING"
                    post_turn_blind = 20 # 决定直行通过后，设置盲区 1秒(20帧) 把路口开过去，防止无限卡死在等待判定中

        # --- 全局串口指令处理 (如：响应单片机的时间请求) ---
        rx_data = serial0.read()
        if rx_data:
            # 方便确认 python 是否收到了雷达回传
            if state == "RADAR_RECOGNITION":
                print(">>> RX DATA (Radar Wait):", rx_data)

            if 0x77 in rx_data or b'\x77' in rx_data:
                # 收到单片机发出的 0x77 请求脉冲，执行“三连发”保证正确性
                for _ in range(3):
                    serial0.write_str("TIME:" + get_beijing_time() + "\n")
                    time.sleep_ms(10) # 留出 10ms 间隔给单片机解析
                print(">>> Time Triple-Synced to MCU: {}".format(get_beijing_time()))

        if state == "RADAR_RECOGNITION":
            # 连发停止指令确保小车站稳
            send_cmd(0, 0, 0, "Wait_Radar")
            # 读取单片机回传 (此处复用全局读取的 rx_data)
            if rx_data:
                # 兼容 bytes/int 匹配
                if 0x11 in rx_data or b'\x11' in rx_data:
                    obstacle_display_img = obstacle_left_img
                    obstacle_result_display_until = time.time_ms() + OBSTACLE_RESULT_DISPLAY_MS
                    # 障碍物在左，执行右转
                    if turn_direction == -1: # 修正账本：如果是从 T-junction 预设的左转进入，则需修正为右转 (+1)
                        path_offset += 2
                    turn_direction = 1 
                    print(">>> RADAR Result: Obstacle LEFT -> Turn RIGHT (Offset Fixed)")
                    radar_post_guard = True
                    blind_seen_exit = False
                    state = "PRE_CORNER"
                    corner_push_count = 0
                elif 0x99 in rx_data or b'\x99' in rx_data:
                    obstacle_display_img = obstacle_right_img
                    obstacle_result_display_until = time.time_ms() + OBSTACLE_RESULT_DISPLAY_MS
                    # 障碍物在右，执行左转
                    if turn_direction == 1:  # 修正账本：如果是从 拐角或特殊情况 预设的右转进入
                        path_offset -= 2
                    turn_direction = -1
                    print(">>> RADAR Result: Obstacle RIGHT -> Turn LEFT (Offset Fixed)")
                    radar_post_guard = True
                    blind_seen_exit = False
                    state = "PRE_CORNER"
                    corner_push_count = 0
        elif state == "BACKWARD_SEARCH":
            if backward_frames < 10: # 假设匀速倒退 15 帧 (0.75秒) 大约对应 0.1 米
                send_cmd(0, -20.0, 0, "Backward")
                backward_frames += 1
            else:
                # 倒退完毕，由于确定这里是路口，切回 TRACKING 可能会再次超调。
                # 直接跳转回 WAIT_FOR_CONFIRM 让它站在原地重新仔细看线！
                blind_seen_exit = False
                state = "WAIT_FOR_CONFIRM"
                approach_latch = 0 # 进站清除锁死
                wait_start_time = current_time
                wait_total_frames = 0
                wait_ahead_frames = 0
                wait_left_frames = 0
                wait_right_frames = 0


        elif state == "PRE_CORNER":
            # 无论是十字路口、T字路口还是普通拐角，
            # 由于停车确认时横线已经在屏幕中心 (y=120)，
            # 到小车真正适合转弯的转向中心点，物理距离是一个固定值。
            # 直接盲推固定帧数 (约35帧/1.75秒) ，同时如果能看到主线就微调角度，看不到就纯盲跑
            if corner_push_count < 22:
                # 纯盲推阶段：停止使用 best_vertical 微调，防止被粗线拐角的复杂边缘引偏
                # 因为此时车头已经距离拐角非常近，粗线向右拐时会导致右侧直线特征丢失，
                # 只有左侧边缘完整，从而误导 best_vertical 计算出向左的偏移。
                # 所以在此处直接干脆地彻底锁死直线盲推 25 帧！
                vx, vy, w = 0, 20.0, 0
                send_cmd(vx, vy, w, "Blind_Push")
                corner_push_count += 1
            else:
                state = "PIVOTING"
                pivot_wait_time = 0
                pivot_start_time = current_time
                pivot_rot_pulse_count = 0

        elif state == "PIVOTING":
            can_recover_from_line = False
            if after_maze_tight_mode:
                can_recover_from_line = best_vertical is not None
            else:
                can_recover_from_line = pivot_rot_pulse_count >= 1 and best_vertical and (current_time - pivot_start_time > 1000)

            if can_recover_from_line:
                state = "TRACKING"
                # 设置 1 秒 (20帧) 的物理驶离盲区
                post_turn_blind = 20 
                approach_latch = 0   # 清除一切进站时的锁死
                lost_line_count = 0  # 重置脱轨计时器
                # 如果这个转向使我们真正走出了迷宫，任务达成
                if flag_t == 0:
                    if radar_post_guard:
                        after_maze_tight_mode = True
                        is_between_corner_and_maze = False
                        loose_exit_straight_frames = 0
                        after_radar_final_arc_pending = True
                        after_radar_takeover_start_time = -1
                    radar_post_guard = False
                    blind_seen_exit = False
                    radar_already_done = False # 出迷宫后重置雷达标记
                    if maze_index == 0:
                        is_first_zone = False # 结束第一个直道区域
                        is_between_corner_and_maze = True # 开启第一个拐角后的曲线放宽模式
                        loose_exit_straight_frames = 0
                send_cmd(0, 0, 0, "Recovered")
            else:
                # 间歇性旋转逻辑：旋一次，停 2.5 秒给视觉识别
                if current_time - pivot_wait_time >= 2500: # 2500ms 等待期满
                    # 根据用户要求：仅第二次迷宫自转 30 度，其他时候 45 度
                    if after_maze_tight_mode:
                        current_w = 20
                    else:
                        current_w = 30 if maze_index == 2 else 45
                    if maze_index == 0 and pivot_rot_pulse_count == 0:
                        is_first_zone = False
                        is_between_corner_and_maze = True
                        loose_exit_straight_frames = 0
                    send_cmd(0, 0, current_w * turn_direction, "Rot_Pulse")
                    pivot_rot_pulse_count += 1
                    pivot_wait_time = current_time # 记录旋转动作的时间，开始计时
                else:
                    # 在等待 2.5 秒期间发送停止，让图像稳定
                    send_cmd(0, 0, 0, "Waiting")

        last_send_time = current_time

    show_normal_or_obstacle(img)
