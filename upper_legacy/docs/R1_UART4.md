# R1 串口4上位机部署

## 硬件连线

| R1 `/dev/ttyS7` | S2 底板“串口4” U12 | STM32 引脚 |
| --- | --- | --- |
| TX | 第 3 脚 RX | PA1 / UART4_RX |
| RX | 第 4 脚 TX | PA0 / UART4_TX |
| GND | 第 2 脚 GND | GND |

串口参数为 460800、8N1。USART3 / PB10、PB11 继续用于 X42S 电机总线。

## R1 权限与依赖

```bash
sudo usermod -aG dialout youyeetoo
sudo apt-get install -y python3-tk python3-serial
```

重新登录后检查：

```bash
id
ls -l /dev/ttyS7
```

## 部署位置

```text
/home/youyeetoo/IndustrialTraining/upper
```

启动完整界面：

```bash
cd /home/youyeetoo/IndustrialTraining/upper
./start_upper_r1.sh
```

启动参数默认使用本地视觉接口 `127.0.0.1:8091` 和底盘串口
`/dev/ttyS7`。可用环境变量覆盖：

```bash
UPPER_SERIAL_PORT=/dev/ttyS7 \
UPPER_SERIAL_BAUD=460800 \
UPPER_BOARD_HOST=127.0.0.1 \
./start_upper_r1.sh
```

## 协议烟测

只监听，不发送任何字节：

```bash
python3 tools/r1_protocol_smoke.py --seconds 5
```

发送失能零速度心跳，不使能底盘：

```bash
python3 tools/r1_protocol_smoke.py --seconds 2 --send-zero
```

成功条件：

- 收到 `0x81` 底盘状态和/或 `0x8B` 导航状态；
- `crc_errors=0`、`bad_versions=0`；
- 发送零速度心跳后，`0x81.flags` 出现 bit0 `LINK_ALIVE`。

2026-11-21 实机验证结果：

```text
UART4/R1: 460800 8N1, full duplex
0x81 / 0x8B / 0x86 / 0x87 / 0x88 frames received
CRC errors: 0
bad versions: 0
0x81.flags: 0x0001 (LINK_ALIVE)
```

当时 OPS 和电机总线尚未就绪，因此 `OPS_VALID`、`MOTOR_READY`
位仍为 0；协议联通不等于允许运动。

## 固件构建与烧录

下位机工程：

```text
C:\Users\xiang\Desktop\project\02Lower\MDK-ARM\S2.uvprojx
```

构建目标为 `S2`。烧录后 UART4 使用 DMA1 Stream2（RX）和
DMA1 Stream4（TX），协议仍为：

```text
A5 5A | version | type | seq(u16 LE) | len(u16 LE) | payload | CRC16/CCITT-FALSE(u16 LE)
```
