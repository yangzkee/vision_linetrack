# vision_linetrack

基于 **MaixCam 视觉** 的麦克纳姆轮小车巡线项目。摄像头识别赛道直线后,通过串口把运动指令下发给一块 **STM32F102** 中转板,中转板再用 **DFLink 协议** 把指令转发给底层小车主控。

> 说明:本 README 由接手方补充。**仓库原有的 `.py` / `.c` 源码及其注释均未改动**,本文件只用于澄清原仓库中几处容易误导的说法、补齐缺失的上手文档。具体勘误见文末「已知误导点 / 勘误」一节。

## 系统结构与数据流

```
MaixCam (linetrack.py)
   │  摄像头识别赛道直线,算出 vx / vy / omega(范围约 0–100)
   │  串口 /dev/ttyS0 @ 115200,发送 ASCII 文本帧:
   │      "Vx:<int> Vy:<int> W:<int>\r\n"   (数值已 ×100,例如 Vx:540 表示 5.40)
   ▼
STM32F102 中转板 (check_radar/)
   │  USART2 接收并用 sscanf 解析 "Vx:%d Vy:%d W:%d"
   │  按百分比换算(Vmax=40)后调用 Dcar_SendVel()
   │  USART1 输出 DFLink/V2.0 协议帧
   ▼
底层小车主控(麦轮 + 惯导 ODOM)
```

此外 `check_radar/dcar_arc.py` 是一条**独立的上位机控制链路**(运行在香橙派等 Linux 设备上),用 `pyserial` 直接通过 USB(默认 `/dev/ttyACM0` @ 460800)对底层主控发 DFLink 指令,并能读取 ODOM 惯导反馈坐标。它和上面那条「摄像头巡线」链路是两套独立用途,不要混淆。

## 仓库结构

| 路径 | 说明 |
|------|------|
| `linetrack.py` | **主程序**:MaixCam 上的视觉巡线 + 麦轮指令下发 |
| `uart.py` | 串口收发**测试/示例脚本**(回环测试),非主流程 |
| `111.py` | 二进制帧打包**测试/草稿脚本**,非主流程(文件名无实际含义) |
| `check_radar/` | STM32F102 中转板工程(CubeMX + Makefile,可用 ARM GNU 工具链编译) |
| `check_radar/dcar_arc.py` | 独立的上位机 DFLink 控制客户端(含 ODOM 反馈),运行在 Linux/香橙派 |
| `check_radar/Core/Src/dcar_ctrl.c` | STM32 端 DFLink 协议帧构造与发送 |

> 注意:其它分支(如 `planB_VET6`、`Lintrack_logic_VET6/` 相关)里包含完整的 CMSIS/DSP 库,体积较大,是本仓库整体偏大的主要原因。`main` 分支本身较小。

## 运行 / 编译

### 1. MaixCam 巡线(linetrack.py)

在 MaixCam 设备上运行,依赖其自带的 `maix` 运行时(`camera` / `display` / `uart` 等)。
摄像头分辨率 320×240,默认串口 `/dev/ttyS0` @ 115200,约 10Hz 下发指令。

### 2. STM32F102 中转板(check_radar)

需要 ARM GNU 工具链(`arm-none-eabi-*` 在 PATH 中)与 `st-flash`(stlink):

```bash
cd check_radar
make -j            # 编译,产物 build/check_radar.bin
./burn.sh          # 编译并通过 ST-Link 烧录到 0x08000000
```

### 3. 上位机 DFLink 客户端(dcar_arc.py)

运行在 Linux/香橙派,依赖 `pyserial`:

```bash
pip install pyserial
python check_radar/dcar_arc.py /dev/ttyACM0
```

## 标定系数说明(经验值)

`dcar_arc.py` / `dcar_ctrl.c` 里的换算系数是**实测标定值**,在两端保持一致:

| 常量 | 值 | 含义 |
|------|----|------|
| `SCALE_POSITION` | 23810 | 位置缩放(原为 10000,因实测 1m 只走 0.42m,修正为 10000/0.42≈23810) |
| `SCALE_VELOCITY` | 100 | 速度缩放 |
| `SCALE_VELOCITY_SENDVEL` | 38 | `sendVel` 专用线速度缩放(以代码中的 38 为准,见勘误) |
| `SCALE_ROTATION` | 10000 | 旋转缩放 |
| `SCALE_ANGLE` | 100 | 角度缩放 |

更换轮径、减速比或底盘后,这些系数需要重新标定。

## 已知误导点 / 勘误

以下是原仓库中**容易误导接手者**的地方。为不改动源码本体,这里集中澄清,源文件中的原注释保持原样:

1. **`check_radar/dcar_arc.py` 顶部 docstring 写的用法 `python dcar_with_odom.py` 是旧文件名** —— 实际文件就叫 `dcar_arc.py`,仓库中**不存在** `dcar_with_odom.py`。请按 `python check_radar/dcar_arc.py <port>` 运行。
2. **`dcar_arc.py` 注释提到的协议文档 `所有指令帧说明.md` 在本仓库中不存在**(任何分支都没有)。DFLink 帧格式目前只能参考 `dcar_arc.py` / `dcar_ctrl.c` 里的常量与构帧代码。
3. **`SCALE_VELOCITY_SENDVEL = 38` 的行内注释**自我推导出的结果是「≈32」,与实际取值 38 对不上。该值为**实测标定结果**,以代码中的 `38` 为准,注释中的推导过程仅供参考。
4. **`111.py`、`uart.py` 是测试/草稿脚本**,不是主流程的一部分,可忽略或作为串口调试参考。
5. **`linetrack.py` 的角度纠偏 `theta_err = theta - 180 if theta > 90 else theta`(约第 57 行)是经验逻辑**,只针对当前赛道朝向调过参,换场景可能需要重新调整,不是通用实现。
6. `check_radar/Core/Inc/dcar_ctrl.h` 中部分参数单位注释带有「(m 或 rad,取决于协议理解)」等不确定措辞,实际行为以 `dcar_arc.py` 中对应函数的换算为准。

## 来源

本仓库迁移自原始仓库 `Steven928519/vision_linetrack`,为离职交接保留。除新增本 README 外,代码与提交历史保持原样。
