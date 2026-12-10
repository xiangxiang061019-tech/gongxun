# 夹爪三点校准

夹爪使用 HX-30HM 总线舵机的实际位置反馈校准三个机械参考点：

| 点位 | 编号 | 用途 |
|---|---:|---|
| `closed` | 0 | 夹紧 |
| `center` | 1 | 中位对准 |
| `open` | 2 | 打开 |

中位点必须位于打开点和夹紧点之间。两个相邻原始位置至少相差 16
个计数，约等于 `16 / 4096 × 360° = 1.4°`。顺序可以递增，也可以递减，
由机械安装方向决定。

## 命令

所有命令仍使用 RK `0x05` 固定 16 字节载荷：

| 操作码 | 名称 | 载荷 |
|---:|---|---|
| 20 | `GRIPPER_APPLY` | `[1]=点位 [8..9]=速度` |
| 21 | `GRIPPER_CAL_ENTER` | 进入校准模式 |
| 22 | `GRIPPER_CAL_EXIT` | 退出并重新保持力矩 |
| 23 | `GRIPPER_CAL_CAPTURE` | `[1]=点位` |
| 24 | `GRIPPER_CAL_SET_POINTS` | `[1]=0x07 [4..5]=夹紧 [6..7]=中位 [8..9]=打开` |
| 25 | `GRIPPER_CAL_CLEAR` | 清除三点 |
| 26 | `GRIPPER_TORQUE` | `[1]=0 释放力矩，1 保持力矩` |

原有操作码 `9` 仍用于直接发送 `0..4095` 原始位置，原有
`0x87` 夹爪状态帧长度保持 40 字节不变。

## 状态帧

新增上行帧 `0x89`，固定 16 字节 payload，每 200 ms 发送一次：

| 偏移 | 内容 |
|---:|---|
| 0 | flags：bit0 校准模式，bit1 三点有效，bit2 力矩保持，bit3 三点已采集 |
| 1 | 已采集点位掩码 |
| 2 | 最近结果码 |
| 3 | 最近错误码 |
| 4..5 | 当前舵机原始位置 |
| 6..7 | 夹紧位置 |
| 8..9 | 中位位置 |
| 10..11 | 打开位置 |
| 12..13 | 当前位置数据年龄，ms |
| 14 | 状态帧 schema，当前为 1 |
| 15 | 顺序：0 未知，1 递增，2 递减 |

结果码：0 空闲、1 进入校准、2 退出、3 捕获、4 恢复参数、5 应用点位、
6 清除、7 拒绝、8 力矩命令完成。错误码：0 无、1 模式错误、2 无位置、
3 数据过期、4 舵机仍在运动、5 三点顺序错误、6 点位非法、7 位置越界。

长时间运行时，上层应保存这份参数并在下位机启动后发送操作码 24 恢复。
当前下位机不擦写内部 Flash，避免校准保存时阻塞实时任务和看门狗。

## 命令行步骤

```powershell
python tools/gripper_calibration.py --port COM12 enter
python tools/gripper_calibration.py --port COM12 torque off
```

手动把机构摆到夹紧位置，保持舵机静止后捕获：

```powershell
python tools/gripper_calibration.py --port COM12 capture closed
python tools/gripper_calibration.py --port COM12 capture center
python tools/gripper_calibration.py --port COM12 capture open
python tools/gripper_calibration.py --port COM12 save
```

如果改用发送目标位置调整，可执行：

```powershell
python tools/gripper_calibration.py --port COM12 raw 1200 --speed 80
```

退出校准后测试三点：

```powershell
python tools/gripper_calibration.py --port COM12 exit
python tools/gripper_calibration.py --port COM12 apply closed
python tools/gripper_calibration.py --port COM12 apply center
python tools/gripper_calibration.py --port COM12 apply open
```

重启下位机后恢复已保存的点位：

```powershell
python tools/gripper_calibration.py --port COM12 restore
```
