import time

def get_beijing_time_local():
    # 获取本地时间，格式化输出
    # MaixCAM 系统通常默认就是 CST (GMT+8)
    local_time = time.localtime(time.time())
    time_str = time.strftime("%Y-%m-%d %H:%M:%S", local_time)
    print("当前北京时间 (系统):", time_str)
    return time_str

if __name__ == "__main__":
    get_beijing_time_local()
