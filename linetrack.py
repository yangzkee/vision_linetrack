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

# 黑色线条的 LAB 阈值 (需要根据环境光线微调)
BLACK_THRESHOLD = [(0, 40, -128, 127, -128, 127)]

# 预定义的感应区 (ROI) [x, y, w, h]
ROI_BOTTOM = (0, 160, 320, 80) # 近处：控制平移
ROI_TOP    = (0, 0, 320, 100)   # 远处：控制旋转 (前瞻)

while 1:
    img = cam.read()
    # 稍微模糊一下图像，让识别更稳
    img.gaussian(1)

    # 1. 寻找色块 (在两个区域分别寻找)
    blobs_bottom = img.find_blobs(BLACK_THRESHOLD, roi=ROI_BOTTOM, merge=True)
    blobs_top    = img.find_blobs(BLACK_THRESHOLD, roi=ROI_TOP, merge=True)

    best_blob_bottom = None
    best_blob_top = None

    if blobs_bottom:
        # 找面积最大的色块
        best_blob_bottom = max(blobs_bottom, key=lambda b: b.pixels())
        # 注意：Maix 库中使用的是 draw_rect，且参数为 x, y, w, h
        img.draw_rect(*best_blob_bottom.rect(), color=image.COLOR_RED)
        img.draw_cross(best_blob_bottom.cx(), best_blob_bottom.cy(), color=image.COLOR_RED)

    if blobs_top:
        best_blob_top = max(blobs_top, key=lambda b: b.pixels())
        img.draw_rect(*best_blob_top.rect(), color=image.COLOR_BLUE)
        img.draw_cross(best_blob_top.cx(), best_blob_top.cy(), color=image.COLOR_BLUE)

    # --- 频率控制逻辑 ---
    current_time = time.time_ms()
    if current_time - last_send_time >= SEND_INTERVAL:
        if best_blob_bottom:
            # 1. 计算【位置偏差】(基于底部色块)
            pos_err = best_blob_bottom.cx() - 160
            
            # 2. 计算【角度偏差】(基于远处色块的前瞻量)
            # 如果没有远处色块，默认角度误差为 0
            angle_err = 0
            if best_blob_top:
                angle_err = best_blob_top.cx() - 160
            
            # 3. 计算各个分量 (+x右, +y前, W旋转)
            vx = pos_err * KP_POS
            vy = VX_BASE
            omega = angle_err * KP_ROT

            # 限制输出范围 [-100, 100]
            vx = max(-100, min(100, vx))
            vy = max(-100, min(100, vy))
            omega = max(-100, min(100, omega))

            # 4. 串口发送整数格式
            cmd_str = "Vx:{} Vy:{} W:{}\r\n".format(int(vx*100), int(vy*100), int(omega*100))
            serial0.write_str(cmd_str)
            
            # 5. 在屏幕显示调试信息
            img.draw_string(10, 10, "POS:" + str(pos_err) + " ANG:" + str(angle_err), image.COLOR_GREEN, scale=1.5)
            print("sent (Blob):", cmd_str)
        else:
            # 丢线停止
            serial0.write_str("Vx:0 Vy:0 W:0\r\n")
            print("sent (No Blob)")
        
        last_send_time = current_time

    disp.show(img)