# -*- coding: utf-8 -*-
from maix import display, image, time
import time as t

# 初始化显示屏
disp = display.Display()

def get_time_str():
    # 获取系统当前的本地时间
    # 假设设备已通过 WiFi 或手动设置获取了正确的时间
    lt = t.localtime()
    # 格式化为 YYYY-MM-DD HH:MM:SS
    return "{:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}".format(
        lt[0], lt[1], lt[2], lt[3], lt[4], lt[5]
    )

print("Starting Beijing Time Display...")

# 死循环实时更新显示
while True:
    # 1. 获取时间字符串
    current_time = get_time_str()
    
    # 2. 终端打印输出，方便调试
    print("Current Beijing Time:", current_time)
    
    # 3. 在 320x240 的黑色背景画布上绘制时间
    # 每次循环新建一个空图以清屏
    img = image.Image(320, 240)
    
    # 绘制提示文字
    img.draw_string(20, 80, "Beijing Time:", image.COLOR_GREEN, scale=1.5)
    
    # 绘制具体的时间数字
    img.draw_string(20, 120, current_time, image.COLOR_WHITE, scale=1.5)
    
    # 提示：如果年份是 1970 左右，说明系统时间还未初始化
    if t.localtime()[0] <= 2000:
        img.draw_string(20, 180, "Year is 1970? Please sync time!", image.COLOR_RED, scale=1.2)
    
    # 4. 把绘制好的图推到显示端
    disp.show(img)
    
    # 5. 每秒更新一次
    t.sleep(1)
