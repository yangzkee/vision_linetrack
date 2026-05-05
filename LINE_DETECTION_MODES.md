# 线识别模式说明

这份说明整理了 `linetrack.py` 在当前提交 `cd4c4ae` 下使用的线识别松紧模式。

## `find_lines` 模式

| 模式 | 松紧程度 | 触发条件 | 执行位置 | `find_lines` 参数 | 竖线判定 | 横线判定 | 最低 y 要求 | 速度 | 用途 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 第一段直线紧模式 | 最紧 | `is_first_zone == True` | 最开始的第一段直道，且第一个普通拐角还没完成之前 | `threshold=1500` | `abs(theta) < 30` 或 `abs(theta - 180) < 30` | `abs(theta - 90) < 30` | `max(y1, y2) > 100` | 默认直道提速逻辑 | 强力过滤杂讯，只跟随很明显、很粗、很长的线段。 |
| 拐角后到迷宫前宽松模式 | 最松 | `is_first_zone == False` 且 `is_between_corner_and_maze == True` | 第一个普通拐角完成后，到进入第一个迷宫之前 | `threshold=450, theta_margin=50, rho_margin=40, x_stride=1` | `abs(theta) < 65` 或 `abs(theta - 180) < 65` | `abs(theta - 90) < 45` | `max(y1, y2) > 40` | `15` | 尽量抓住弯道、小圆弧和弱直线碎片，减少第一个拐角后的漏检。 |
| 默认平衡模式 | 中等 | `is_first_zone == False` 且 `is_between_corner_and_maze == False` | 迷宫内部以及后续赛道路段 | `threshold=800` | `abs(theta) < 30` 或 `abs(theta - 180) < 30` | `abs(theta - 90) < 30` | `max(y1, y2) > 100` | 默认直道提速逻辑 | 保持中等灵敏度，兼顾识别稳定性和抗干扰能力。 |

## 状态切换点

| 事件 | 状态变化 | 对识别模式的影响 |
| --- | --- | --- |
| 程序启动 | `is_first_zone = True`，`is_between_corner_and_maze = False` | 使用第一段直线紧模式。 |
| 第一个普通拐角转过去并恢复识别到线 | `is_first_zone = False`，`is_between_corner_and_maze = True` | 打开拐角后到迷宫前的宽松模式。 |
| 宽松模式下连续 8 帧识别到线居中且角度接近垂直 | `is_between_corner_and_maze = False` | 提前退出宽松模式，回到默认平衡模式。 |
| 从赛道外进入迷宫 | `is_first_zone = False`，`is_between_corner_and_maze = False` | 关闭宽松模式，切换到默认平衡模式。 |

提前退出宽松模式的判定条件：

| 条件 | 当前数值 |
| --- | --- |
| 线位置接近屏幕中央 | `abs(pos_err) < 20` |
| 线角度接近垂直 | `abs(theta_err) < 10` |
| 连续稳定帧数 | `8` 帧 |

## 迷宫出口盲区复查

这个逻辑只在迷宫内找出口时启用，也就是 `flag_t == 1` 且 `path_offset != 0`。

| 阶段 | 行为 |
| --- | --- |
| 转弯后仍处在 `post_turn_blind` 盲区 | 不立刻停车确认，继续保留原来的锁死保护。 |
| 盲区内看到符合出口方向的左右线 | 只记录 `blind_seen_exit = True`，表示盲区里看到过疑似出口。 |
| `post_turn_blind` 自然结束 | 如果 `blind_seen_exit == True`，进入 `BACKWARD_SEARCH`，倒车后再切回 `WAIT_FOR_CONFIRM` 复查。 |
| 非迷宫状态或不在找出口状态 | 不启用这个逻辑，保持原来的盲区行为。 |

## 圆弧迷宫识别

这个逻辑只在迷宫状态下累计，也就是必须满足 `flag_t == 1`。

| 条件 | 当前数值 |
| --- | --- |
| 角度偏差触发 | `abs(global_theta_err) > 7` |
| 累计圆弧记忆次数 | `ROUND_DETECT_MEMORY = 6` |
| 圆弧出口锁定时间 | `ROUND_LOCK_MS = 5000` 毫秒 |

## 雷达后保护期

雷达扫描结束并收到 `0x11` 或 `0x99` 后，会开启 `radar_post_guard`。这个保护从雷达结果返回开始，到这个雷达后的整段迷宫真正驶出为止。

保护期内：

| 行为 | 处理 |
| --- | --- |
| 盲区内看到疑似出口 | 不记录 `blind_seen_exit`。 |
| 停车确认没看到左右线 | 不进入 `BACKWARD_SEARCH`。 |
| 短暂丢线 | 不进入倒车寻线，继续向前盲开。 |
| 迷宫真正驶出 | 解除 `radar_post_guard`，恢复正常倒车复查。 |

## 色块检测参数

这些参数不属于 `find_lines`，而是用于左右、上方、前方黑色色块检测，辅助判断拐角和路口。

| 参数 | 数值 | 用途 |
| --- | --- | --- |
| `BLACK_THRESHOLDS` | `[[0, 35, -15, 15, -15, 15]]` | 黑色线条/色块阈值。 |
| `AREA_THRESHOLD` | `600` | 左右和上方 ROI 中，色块最小面积阈值。 |
| `PIXELS_THRESHOLD` | `600` | 左右和上方 ROI 中，色块最小像素阈值。 |
| `WIDTH_THRESHOLD` | `100` | 判断 `has_left`、`has_right`、以及接近路口时的宽度阈值。 |
| 前方检测面积阈值 | `500` | 前方 ROI 中前向黑线检测的最小面积阈值。 |

## 对应代码位置

| 逻辑 | 位置 |
| --- | --- |
| 黑色色块阈值 | `linetrack.py:21-26` |
| `find_lines` 模式选择 | `linetrack.py:120-131` |
| 角度和 y 位置分类 | `linetrack.py:140-150` |
| 宽松模式提前退出判断 | `linetrack.py:238-248` |
| 迷宫出口盲区复查 | `linetrack.py:213-223`、`linetrack.py:283-289`、`linetrack.py:322-328` |
| 第一个拐角后开启宽松模式 | `linetrack.py:570-575` |
| 进入迷宫时关闭宽松模式 | `linetrack.py:381-386` |
