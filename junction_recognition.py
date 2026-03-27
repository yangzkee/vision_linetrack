from maix import camera, display, image, uart, time

# --- 初始化硬件 ---
# 串口初始化（用于发送指令给 STM32）
# serial0 = uart.UART("/dev/ttyS0", 115200)

cam = camera.Camera(320, 240)
disp = display.Display()

# 极致黑色色块阈值 (L, A, B 分量)
BLACK_THRESHOLDS = [[0, 30, -10, 10, -10, 10]]
# 基础面积过滤 (稍微调小一些，因为现在主要靠宽度判定)
AREA_THRESHOLD = 1000
PIXELS_THRESHOLD = 1000
# 宽度占比过滤：如果这一侧看到的色块宽度超过网格宽度的 80% (160 * 0.8 = 128)，判定为有线
WIDTH_THRESHOLD = 128

def send_to_stm32(vx, vy, w):
    """
    发送指令给 STM32 的函数封装
    """
    cmd_str = "Vx:{} Vy:{} W:{}\r\n".format(int(vx*100), int(vy*100), int(w*100))
    # serial0.write_str(cmd_str)
    # print("Sent: " + cmd_str.strip())
    pass

while True:
    img = cam.read()
    
    # --- 0. 预处理 ---
    # 轻微模糊以消除传感器噪声和阴影边缘的抖动
    # img = img.blur(radius=1) # 如果 MaixPy v3 支持 blur，建议取消注释
    
    # --- 1. 分区域检测色块 ---
    # 定义左半边区域 (x, y, w, h) = (0, 0, 160, 240)
    # 定义右半边区域 (x, y, w, h) = (160, 0, 160, 240)
    
    left_blobs = img.find_blobs(BLACK_THRESHOLDS, roi=(0, 0, 160, 240), 
                                area_threshold=AREA_THRESHOLD, 
                                pixels_threshold=PIXELS_THRESHOLD,
                                merge=True, margin=10) # 开启合并，增加稳定性
    
    right_blobs = img.find_blobs(BLACK_THRESHOLDS, roi=(160, 0, 160, 240), 
                                 area_threshold=AREA_THRESHOLD, 
                                 pixels_threshold=PIXELS_THRESHOLD,
                                 merge=True, margin=10)
                                 
    # --- 2. 识别逻辑 (基于宽度判定) ---
    max_left_w = 0
    if left_blobs:
        max_left_w = max(b.w() for b in left_blobs)
        
    max_right_w = 0
    if right_blobs:
        max_right_w = max(b.w() for b in right_blobs)
        
    has_left = max_left_w >= WIDTH_THRESHOLD
    has_right = max_right_w >= WIDTH_THRESHOLD
    
    label = "None"
    color = image.COLOR_WHITE
    
    if has_left and has_right:
        label = "both"  # T字路口
        color = image.COLOR_YELLOW
        # 这里可以直接调用发送指令，例如触发 STM32 的某种特殊序列
        # send_to_stm32(0, 0, 70) 
        
    elif has_left:
        label = "Left"  # 左直角弯
        color = image.COLOR_GREEN
        # send_to_stm32(0, 0, -70)
        
    elif has_right:
        label = "Right" # 右直角弯
        color = image.COLOR_BLUE
        # send_to_stm32(0, 0, 70)
    else:
        label = "Forward"
        color = image.COLOR_WHITE
        # send_to_stm32(0, 20, 0) # 巡线
        
    # --- 3. 可视化绘制 ---
    # 绘制中间分割线
    img.draw_line(160, 0, 160, 240, color=image.COLOR_GRAY, thickness=1)
    
    # 标注识别结果和宽度调试信息
    img.draw_string(110, 20, label, color=color, scale=1.5)
    img.draw_string(10, 220, "L_W:{}".format(max_left_w), color=image.COLOR_GREEN, scale=1.0)
    img.draw_string(170, 220, "R_W:{}".format(max_right_w), color=image.COLOR_BLUE, scale=1.0)
    
    # 绘制检测框（如果满足宽度判定，对应侧边框变色）
    if has_left:
        img.draw_rect(0, 0, 160, 240, color=image.COLOR_GREEN, thickness=2)
    if has_right:
        img.draw_rect(160, 0, 160, 240, color=image.COLOR_BLUE, thickness=2)
        
    # 显示图像
    disp.show(img)
