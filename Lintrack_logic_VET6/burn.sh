#!/bin/bash

# 设置工程路径和目标文件名（根据你的 Makefile 提取）
TARGET="Lintrack_logic_VET6"
BINARY="build/$TARGET.bin"

# 检查当前目录
echo "==== 正在进入工程目录进行烧录 ===="

# 开始编译
echo "==== 正在编译工程 (make) ===="
make -j$(nproc 2>/dev/null || echo 4)
if [ $? -ne 0 ]; then
    echo "错误: 编译失败，请检查代码！"
    exit 1
fi

# 确保在 build 目录下有文件
if [ ! -f "$BINARY" ]; then
    echo "错误: 未找到 $BINARY 文件！"
    exit 1
fi

echo "==== 找到二进制文件: $BINARY ===="
echo "==== 开始通过 ST-Link 烧录 (地址: 0x08000000) ===="

# 使用 st-flash 进行烧录
st-flash write $BINARY 0x08000000

if [ $? -eq 0 ]; then
    echo "==== [成功] 烧录完成！ ===="
else
    echo "==== [失败] 请检查 ST-Link 是否连接或 USB 权限 ===="
    exit 1
fi
