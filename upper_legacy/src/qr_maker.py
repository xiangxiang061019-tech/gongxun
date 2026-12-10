# -*- coding: utf-8 -*-
"""智能搬运任务码 · 二维码生成器（**零第三方依赖**）。

为什么不用 qrcode 库
════════════════════════════════════════════════════════════════════════
上位机页面可能被三种方式启动（start_upper.cmd 会依次尝试 py -3 / python /
内置运行时），它们的 site-packages 各不相同 —— 实测「内置 DSH 运行时」里
**没有 qrcode**。页面依赖它就等于「换个启动方式就崩」。
所以这里自带编码器：只用标准库（含 zlib 写 PNG），放哪都能跑。

规格出处（不靠猜）
════════════════════════════════════════════════════════════════════════
· 命题《02-2027年第十届 智能+工程创新赛道竞赛命题与运行.pdf》第 6 页：
  「每个赛场内侧垂直安装 1 个 A4 大小的二维码板（横放）…二维码位于板的
   中间，尺寸为 80×80mm（包含边框）」
· 命题第 4 页任务码结构：四组三位数 + 号连接；颜色编号 红1 黄2 蓝3 绿4
  黑5 浅蓝6。
· 官方样张反解（解析 PDF 第 16 页那张二维码位图，逐模块比对）：
  Version 1 (21×21) / 纠错 M / 掩码 2，内容 452+321+254+312，
  用同参数重绘后逐模块差异 **0 / 441**（其余 15 种纠错×掩码组合都有
  56~132 个模块不同）。
· 80mm 含不含静区 —— 用几何量测定：幻灯片里 A4 板图宽 351.0pt 代表
  297mm，其上 80mm 方框实测 94.9pt；而二维码位图墨迹铺满整幅、不含静区
  → 官方把「21 模块码体」整幅放进 80mm，模块边长 = 80/21 = 3.8095mm。
  静区由 A4 白边天然提供（80mm 居中放在 297×210mm 上，四周留白
  108.5 / 65mm，远超 ISO/IEC 18004 要求的 4 模块）。

本文件的表全部是 ISO/IEC 18004 附录里的规格常量（脚本从成熟实现导出，
避免手抄笔误），编码算法在本文件内自行实现。
"""
from __future__ import annotations

import argparse
import os
import struct
import sys
import zlib
from typing import Optional, Sequence

# ── 纠错等级（内部按 RS_BLOCK_TABLE 的行序 L/M/Q/H = 0/1/2/3）─────────────
EC_L = 0
EC_M = 1
EC_Q = 2
EC_H = 3
EC_NAMES = {0: 'L', 1: 'M', 2: 'Q', 3: 'H'}
EC_ORDER = {'L': 0, 'M': 1, 'Q': 2, 'H': 3}

# ★ 格式信息里写的**不是**上面的行序，而是 ISO/IEC 18004 表 25 的两位指示符
#   （L=01, M=00, Q=11, H=10）。写错会让解码器把纠错等级认成别的等级。
#   坑：最初直接把 EC_L..EC_H 写进格式信息 → M 变成 01（=L），格式信息值 0x7DAA
#   而官方样张是 0x5E7C，逐格比对差 21 格。修正后与参考库逐位一致。
EC_FORMAT_ID = {0: 1, 1: 0, 2: 3, 3: 2}

# ── 编码模式 ───────────────────────────────────────────────────────────────
MODE_NUMBER = 1
MODE_ALPHA_NUM = 2
MODE_BYTE = 4

ALPHA_NUM_CHARS = '0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ $%*+-./:'
ALPHA_NUM_MAP = {c: i for i, c in enumerate(ALPHA_NUM_CHARS)}

# 字符计数指示符位数（ISO/IEC 18004 表 3）
CHAR_COUNT_BITS = {
    MODE_NUMBER: (10, 12, 14),
    MODE_ALPHA_NUM: (9, 11, 13),
    MODE_BYTE: (8, 16, 16),
}

# 块结构表：每行 4 个条目，顺序为 L / M / Q / H；条目是
# (块数, 块总码字数, 块数据码字数) 的重复，见 ISO/IEC 18004 表 13-22。
RS_BLOCK_TABLE = ((1, 26, 19),
 (1, 26, 16),
 (1, 26, 13),
 (1, 26, 9),
 (1, 44, 34),
 (1, 44, 28),
 (1, 44, 22),
 (1, 44, 16),
 (1, 70, 55),
 (1, 70, 44),
 (2, 35, 17),
 (2, 35, 13),
 (1, 100, 80),
 (2, 50, 32),
 (2, 50, 24),
 (4, 25, 9),
 (1, 134, 108),
 (2, 67, 43),
 (2, 33, 15, 2, 34, 16),
 (2, 33, 11, 2, 34, 12),
 (2, 86, 68),
 (4, 43, 27),
 (4, 43, 19),
 (4, 43, 15),
 (2, 98, 78),
 (4, 49, 31),
 (2, 32, 14, 4, 33, 15),
 (4, 39, 13, 1, 40, 14),
 (2, 121, 97),
 (2, 60, 38, 2, 61, 39),
 (4, 40, 18, 2, 41, 19),
 (4, 40, 14, 2, 41, 15),
 (2, 146, 116),
 (3, 58, 36, 2, 59, 37),
 (4, 36, 16, 4, 37, 17),
 (4, 36, 12, 4, 37, 13),
 (2, 86, 68, 2, 87, 69),
 (4, 69, 43, 1, 70, 44),
 (6, 43, 19, 2, 44, 20),
 (6, 43, 15, 2, 44, 16),
 (4, 101, 81),
 (1, 80, 50, 4, 81, 51),
 (4, 50, 22, 4, 51, 23),
 (3, 36, 12, 8, 37, 13),
 (2, 116, 92, 2, 117, 93),
 (6, 58, 36, 2, 59, 37),
 (4, 46, 20, 6, 47, 21),
 (7, 42, 14, 4, 43, 15),
 (4, 133, 107),
 (8, 59, 37, 1, 60, 38),
 (8, 44, 20, 4, 45, 21),
 (12, 33, 11, 4, 34, 12),
 (3, 145, 115, 1, 146, 116),
 (4, 64, 40, 5, 65, 41),
 (11, 36, 16, 5, 37, 17),
 (11, 36, 12, 5, 37, 13),
 (5, 109, 87, 1, 110, 88),
 (5, 65, 41, 5, 66, 42),
 (5, 54, 24, 7, 55, 25),
 (11, 36, 12, 7, 37, 13),
 (5, 122, 98, 1, 123, 99),
 (7, 73, 45, 3, 74, 46),
 (15, 43, 19, 2, 44, 20),
 (3, 45, 15, 13, 46, 16),
 (1, 135, 107, 5, 136, 108),
 (10, 74, 46, 1, 75, 47),
 (1, 50, 22, 15, 51, 23),
 (2, 42, 14, 17, 43, 15),
 (5, 150, 120, 1, 151, 121),
 (9, 69, 43, 4, 70, 44),
 (17, 50, 22, 1, 51, 23),
 (2, 42, 14, 19, 43, 15),
 (3, 141, 113, 4, 142, 114),
 (3, 70, 44, 11, 71, 45),
 (17, 47, 21, 4, 48, 22),
 (9, 39, 13, 16, 40, 14),
 (3, 135, 107, 5, 136, 108),
 (3, 67, 41, 13, 68, 42),
 (15, 54, 24, 5, 55, 25),
 (15, 43, 15, 10, 44, 16),
 (4, 144, 116, 4, 145, 117),
 (17, 68, 42),
 (17, 50, 22, 6, 51, 23),
 (19, 46, 16, 6, 47, 17),
 (2, 139, 111, 7, 140, 112),
 (17, 74, 46),
 (7, 54, 24, 16, 55, 25),
 (34, 37, 13),
 (4, 151, 121, 5, 152, 122),
 (4, 75, 47, 14, 76, 48),
 (11, 54, 24, 14, 55, 25),
 (16, 45, 15, 14, 46, 16),
 (6, 147, 117, 4, 148, 118),
 (6, 73, 45, 14, 74, 46),
 (11, 54, 24, 16, 55, 25),
 (30, 46, 16, 2, 47, 17),
 (8, 132, 106, 4, 133, 107),
 (8, 75, 47, 13, 76, 48),
 (7, 54, 24, 22, 55, 25),
 (22, 45, 15, 13, 46, 16),
 (10, 142, 114, 2, 143, 115),
 (19, 74, 46, 4, 75, 47),
 (28, 50, 22, 6, 51, 23),
 (33, 46, 16, 4, 47, 17),
 (8, 152, 122, 4, 153, 123),
 (22, 73, 45, 3, 74, 46),
 (8, 53, 23, 26, 54, 24),
 (12, 45, 15, 28, 46, 16),
 (3, 147, 117, 10, 148, 118),
 (3, 73, 45, 23, 74, 46),
 (4, 54, 24, 31, 55, 25),
 (11, 45, 15, 31, 46, 16),
 (7, 146, 116, 7, 147, 117),
 (21, 73, 45, 7, 74, 46),
 (1, 53, 23, 37, 54, 24),
 (19, 45, 15, 26, 46, 16),
 (5, 145, 115, 10, 146, 116),
 (19, 75, 47, 10, 76, 48),
 (15, 54, 24, 25, 55, 25),
 (23, 45, 15, 25, 46, 16),
 (13, 145, 115, 3, 146, 116),
 (2, 74, 46, 29, 75, 47),
 (42, 54, 24, 1, 55, 25),
 (23, 45, 15, 28, 46, 16),
 (17, 145, 115),
 (10, 74, 46, 23, 75, 47),
 (10, 54, 24, 35, 55, 25),
 (19, 45, 15, 35, 46, 16),
 (17, 145, 115, 1, 146, 116),
 (14, 74, 46, 21, 75, 47),
 (29, 54, 24, 19, 55, 25),
 (11, 45, 15, 46, 46, 16),
 (13, 145, 115, 6, 146, 116),
 (14, 74, 46, 23, 75, 47),
 (44, 54, 24, 7, 55, 25),
 (59, 46, 16, 1, 47, 17),
 (12, 151, 121, 7, 152, 122),
 (12, 75, 47, 26, 76, 48),
 (39, 54, 24, 14, 55, 25),
 (22, 45, 15, 41, 46, 16),
 (6, 151, 121, 14, 152, 122),
 (6, 75, 47, 34, 76, 48),
 (46, 54, 24, 10, 55, 25),
 (2, 45, 15, 64, 46, 16),
 (17, 152, 122, 4, 153, 123),
 (29, 74, 46, 14, 75, 47),
 (49, 54, 24, 10, 55, 25),
 (24, 45, 15, 46, 46, 16),
 (4, 152, 122, 18, 153, 123),
 (13, 74, 46, 32, 75, 47),
 (48, 54, 24, 14, 55, 25),
 (42, 45, 15, 32, 46, 16),
 (20, 147, 117, 4, 148, 118),
 (40, 75, 47, 7, 76, 48),
 (43, 54, 24, 22, 55, 25),
 (10, 45, 15, 67, 46, 16),
 (19, 148, 118, 6, 149, 119),
 (18, 75, 47, 31, 76, 48),
 (34, 54, 24, 34, 55, 25),
 (20, 45, 15, 61, 46, 16))

# 校正图形中心坐标（版本 1..40）。版本 1 无校正图形。
PATTERN_POSITION_TABLE = [[],
 [6, 18],
 [6, 22],
 [6, 26],
 [6, 30],
 [6, 34],
 [6, 22, 38],
 [6, 24, 42],
 [6, 26, 46],
 [6, 28, 50],
 [6, 30, 54],
 [6, 32, 58],
 [6, 34, 62],
 [6, 26, 46, 66],
 [6, 26, 48, 70],
 [6, 26, 50, 74],
 [6, 30, 54, 78],
 [6, 30, 56, 82],
 [6, 30, 58, 86],
 [6, 34, 62, 90],
 [6, 28, 50, 72, 94],
 [6, 26, 50, 74, 98],
 [6, 30, 54, 78, 102],
 [6, 28, 54, 80, 106],
 [6, 32, 58, 84, 110],
 [6, 30, 58, 86, 114],
 [6, 34, 62, 90, 118],
 [6, 26, 50, 74, 98, 122],
 [6, 30, 54, 78, 102, 126],
 [6, 26, 52, 78, 104, 130],
 [6, 30, 56, 82, 108, 134],
 [6, 34, 60, 86, 112, 138],
 [6, 30, 58, 86, 114, 142],
 [6, 34, 62, 90, 118, 146],
 [6, 30, 54, 78, 102, 126, 150],
 [6, 24, 50, 76, 102, 128, 154],
 [6, 28, 54, 80, 106, 132, 158],
 [6, 32, 58, 84, 110, 136, 162],
 [6, 26, 54, 82, 110, 138, 166],
 [6, 30, 58, 86, 114, 142, 170]]

# 二维码四个角上的「定位图形」相关常量
G15 = 1335
G18 = 7973
G15_MASK = 21522

# 补位码字（ISO/IEC 18004 8.4.9）
PAD0 = 0xEC
PAD1 = 0x11


# ══ 伽罗华域 GF(256)（本原多项式 x^8+x^4+x^3+x^2+1 = 0x11D）═════════════
def _build_gf():
    exp = [0] * 512
    log = [0] * 256
    x = 1
    for i in range(255):
        exp[i] = x
        log[x] = i
        x <<= 1
        if x & 0x100:
            x ^= 0x11D
    for i in range(255, 512):
        exp[i] = exp[i - 255]
    return exp, log


GF_EXP, GF_LOG = _build_gf()


def _gf_mul(a: int, b: int) -> int:
    if a == 0 or b == 0:
        return 0
    return GF_EXP[GF_LOG[a] + GF_LOG[b]]


def _rs_generator(n: int) -> list:
    """生成 n 次 RS 生成多项式（系数从高次到低次，首项恒为 1）。"""
    poly = [1]
    for i in range(n):
        # 乘上 (x - a^i)，在 GF(256) 里减法即加法
        nxt = [0] * (len(poly) + 1)
        for j, c in enumerate(poly):
            nxt[j] ^= c
            nxt[j + 1] ^= _gf_mul(c, GF_EXP[i])
        poly = nxt
    return poly


def _rs_encode(data: Sequence[int], ecc_len: int) -> list:
    """对 data 求 ecc_len 个纠错码字。"""
    gen = _rs_generator(ecc_len)
    rem = [0] * ecc_len
    for byte in data:
        factor = byte ^ rem[0]
        rem = rem[1:] + [0]
        if factor:
            for i, g in enumerate(gen[1:], start=0):
                rem[i] ^= _gf_mul(g, factor)
    return rem


# ══ 位缓冲 ═════════════════════════════════════════════════════════════════
class _Bits:
    """MSB 优先的位缓冲。"""

    def __init__(self):
        self.bits: list = []

    def put(self, value: int, length: int) -> None:
        for i in range(length - 1, -1, -1):
            self.bits.append((value >> i) & 1)

    def __len__(self) -> int:
        return len(self.bits)

    def to_bytes(self) -> list:
        out = []
        for i in range(0, len(self.bits), 8):
            byte = 0
            for b in self.bits[i:i + 8]:
                byte = (byte << 1) | b
            out.append(byte)
        return out

# ══ 版本 / 容量 ════════════════════════════════════════════════════════════
def _ec_index(ec) -> int:
    """纠错等级可以是 0..3 或 'L'/'M'/'Q'/'H'。"""
    if isinstance(ec, str):
        try:
            return EC_ORDER[ec.upper()]
        except KeyError:
            raise ValueError('未知纠错等级 %r（应为 L/M/Q/H）' % (ec,))
    if ec not in (0, 1, 2, 3):
        raise ValueError('纠错等级应为 0..3 或 L/M/Q/H，得到 %r' % (ec,))
    return int(ec)


def block_specs(version: int, ec) -> list:
    """返回该 (版本, 纠错) 的块划分：[(总码字数, 数据码字数), ...]。"""
    if not 1 <= version <= 40:
        raise ValueError('版本应在 1..40，得到 %r' % (version,))
    row = RS_BLOCK_TABLE[(version - 1) * 4 + _ec_index(ec)]
    specs = []
    for i in range(0, len(row), 3):
        count, total, data_count = row[i], row[i + 1], row[i + 2]
        specs.extend([(total, data_count)] * count)
    return specs


def data_codewords(version: int, ec) -> int:
    """该 (版本, 纠错) 可用的数据码字总数。"""
    return sum(dc for _, dc in block_specs(version, ec))


def matrix_size(version: int) -> int:
    """版本 n 的模块边长 = 17 + 4n。"""
    return 17 + 4 * version


def pick_mode(text: str) -> int:
    """按内容挑最省的编码模式（数字 < 字符数字 < 字节）。"""
    if text and all('0' <= c <= '9' for c in text):
        return MODE_NUMBER
    if text and all(c in ALPHA_NUM_MAP for c in text):
        return MODE_ALPHA_NUM
    return MODE_BYTE


def _char_count_bits(mode: int, version: int) -> int:
    band = 0 if version <= 9 else (1 if version <= 26 else 2)
    return CHAR_COUNT_BITS[mode][band]


def _payload_len(mode: int, text: str) -> int:
    """字符计数指示符里要写的「字符数」（字节模式 = UTF-8 字节数）。"""
    if mode == MODE_BYTE:
        return len(text.encode('utf-8'))
    return len(text)


def _data_bit_len(mode: int, text: str) -> int:
    if mode == MODE_NUMBER:
        groups, rest = divmod(len(text), 3)
        return groups * 10 + {0: 0, 1: 4, 2: 7}[rest]
    if mode == MODE_ALPHA_NUM:
        pairs, rest = divmod(len(text), 2)
        return pairs * 11 + (6 if rest else 0)
    return 8 * len(text.encode('utf-8'))


def fit_version(text: str, ec=EC_M, want: int = 1) -> int:
    """挑一个装得下 text 的最小版本，从 want 起往上试。

    ★ 注意模式差异：任务码 156+123+516+231 是 15 个字符、含 '+'，
      落在**字符数字模式**（V1 容量 20 字符）里，V1 就装得下；
      若误按字节模式算（V1 只有 14 字节）会以为装不下而白白升版本。
    """
    mode = pick_mode(text)
    payload = _payload_len(mode, text)
    data_bits = _data_bit_len(mode, text)
    for version in range(max(1, want), 41):
        if payload >= (1 << _char_count_bits(mode, version)):
            continue                      # 这个版本段的计数字段放不下
        need = 4 + _char_count_bits(mode, version) + data_bits
        if need <= data_codewords(version, ec) * 8:
            return version
    raise ValueError('内容太长，V40 也装不下：%r' % (text,))


# ══ 码字组装 ═══════════════════════════════════════════════════════════════
def _build_codewords(text: str, mode: int, version: int, ec) -> list:
    """模式 + 计数 + 数据 + 终止符 + 补齐 → 数据码字；再算纠错并交织。"""
    bits = _Bits()
    bits.put(mode, 4)
    bits.put(_payload_len(mode, text), _char_count_bits(mode, version))
    if mode == MODE_NUMBER:
        for i in range(0, len(text), 3):
            chunk = text[i:i + 3]
            bits.put(int(chunk), {1: 4, 2: 7, 3: 10}[len(chunk)])
    elif mode == MODE_ALPHA_NUM:
        for i in range(0, len(text) - 1, 2):
            bits.put(ALPHA_NUM_MAP[text[i]] * 45 + ALPHA_NUM_MAP[text[i + 1]], 11)
        if len(text) % 2:
            bits.put(ALPHA_NUM_MAP[text[-1]], 6)
    else:
        for byte in text.encode('utf-8'):
            bits.put(byte, 8)

    cap_bits = data_codewords(version, ec) * 8
    if len(bits) > cap_bits:
        raise ValueError('数据超出 V%d-%s 容量' % (version, EC_NAMES[_ec_index(ec)]))

    for _ in range(min(4, cap_bits - len(bits))):     # 终止符
        bits.put(0, 1)
    while len(bits) % 8:                              # 补到字节边界
        bits.put(0, 1)

    data = bits.to_bytes()
    needed = cap_bits // 8
    pads = (PAD0, PAD1)
    i = 0
    while len(data) < needed:                         # 交替补位码字
        data.append(pads[i % 2])
        i += 1

    specs = block_specs(version, ec)
    blocks, ecc_blocks, pos = [], [], 0
    for total, data_count in specs:
        chunk = data[pos:pos + data_count]
        pos += data_count
        blocks.append(chunk)
        ecc_blocks.append(_rs_encode(chunk, total - data_count))

    out = []
    longest = max(len(b) for b in blocks)
    for i in range(longest):
        for b in blocks:
            if i < len(b):
                out.append(b[i])
    longest_e = max(len(b) for b in ecc_blocks)
    for i in range(longest_e):
        for b in ecc_blocks:
            if i < len(b):
                out.append(b[i])
    return out


# ══ 矩阵布局 ═══════════════════════════════════════════════════════════════
class _Matrix:
    """None = 空位（可以放数据）；True/False = 已定的功能模块。"""

    def __init__(self, version: int):
        self.version = int(version)
        self.size = matrix_size(self.version)
        self.m = [[None] * self.size for _ in range(self.size)]

    # ── 功能图形 ──────────────────────────────────────────────────────────
    def _probe(self, row: int, col: int) -> None:
        """定位图形 + 分隔带（一起画，-1..7 的范围天然留出 1 模块白边）。"""
        for r in range(-1, 8):
            for c in range(-1, 8):
                rr, cc = row + r, col + c
                if not (0 <= rr < self.size and 0 <= cc < self.size):
                    continue
                dark = ((0 <= r <= 6 and c in (0, 6)) or
                        (0 <= c <= 6 and r in (0, 6)) or
                        (2 <= r <= 4 and 2 <= c <= 4))
                self.m[rr][cc] = bool(dark)

    def _alignment(self) -> None:
        centers = PATTERN_POSITION_TABLE[self.version - 1]
        for row in centers:
            for col in centers:
                if self.m[row][col] is not None:
                    continue                   # 与定位图形重叠 → 跳过
                for r in range(-2, 3):
                    for c in range(-2, 3):
                        dark = (r in (-2, 2) or c in (-2, 2) or (r == 0 and c == 0))
                        self.m[row + r][col + c] = bool(dark)

    def _timing(self) -> None:
        for r in range(8, self.size - 8):
            if self.m[r][6] is None:
                self.m[r][6] = (r % 2 == 0)
        for c in range(8, self.size - 8):
            if self.m[6][c] is None:
                self.m[6][c] = (c % 2 == 0)

    def _function_patterns(self) -> None:
        self._probe(0, 0)
        self._probe(0, self.size - 7)
        self._probe(self.size - 7, 0)
        self._alignment()
        self._timing()
        # 恒黑模块
        self.m[self.size - 8][8] = True

    # ── 格式 / 版本信息 ───────────────────────────────────────────────────
    @staticmethod
    def _bch(data: int, g: int) -> int:
        d = data
        while _bit_len(d) - _bit_len(g) >= 0:
            d ^= g << (_bit_len(d) - _bit_len(g))
        return d

    def _type_info(self, ec: int, mask: int) -> None:
        """15 位格式信息，按 ISO/IEC 18004 的两处位置写入。

        ★ 必须在 place() **之前**调用：格式信息区（第 8 行 / 第 8 列的两段）
          不在定位图形与分隔带的覆盖范围内，若等到 place() 之后再写，
          这些格子会被 place() 当成空位塞进数据位 → **整个数据流右移**，
          表现是「换任何掩码，数据位差异格数都不变」。修正顺序后与参考库逐位一致。
        """
        data = (EC_FORMAT_ID[ec] << 3) | mask
        bits = ((data << 10) | self._bch(data << 10, G15)) ^ G15_MASK
        for i in range(15):
            dark = ((bits >> i) & 1) == 1
            if i < 6:
                self.m[i][8] = dark
            elif i < 8:
                self.m[i + 1][8] = dark
            else:
                self.m[self.size - 15 + i][8] = dark
        for i in range(15):
            dark = ((bits >> i) & 1) == 1
            if i < 8:
                self.m[8][self.size - i - 1] = dark
            elif i < 9:
                self.m[8][15 - i - 1 + 1] = dark
            else:
                self.m[8][15 - i - 1] = dark
        self.m[self.size - 8][8] = True

    def _version_info(self) -> None:
        """版本 ≥ 7 才有 18 位版本信息。"""
        if self.version < 7:
            return
        bits = (self.version << 12) | self._bch(self.version << 12, G18)
        for i in range(18):
            dark = ((bits >> i) & 1) == 1
            self.m[i // 3][i % 3 + self.size - 8 - 3] = dark
        for i in range(18):
            dark = ((bits >> i) & 1) == 1
            self.m[i % 3 + self.size - 8 - 3][i // 3] = dark

    # ── 数据落位 ──────────────────────────────────────────────────────────
    def place(self, codewords: Sequence[int], mask: int) -> None:
        """Z 字形自右下角起填充，边走边打掩码。"""
        funcs = MASK_FUNCS[mask]
        inc = -1
        row = self.size - 1
        bit_index = 7
        byte_index = 0
        data_len = len(codewords)
        for col in range(self.size - 1, 0, -2):
            if col <= 6:
                col -= 1                       # 跳过第 6 列（时序图形）
            while True:
                for c in (col, col - 1):
                    if self.m[row][c] is None:
                        dark = False
                        if byte_index < data_len:
                            dark = ((codewords[byte_index] >> bit_index) & 1) == 1
                        if funcs(row, c):
                            dark = not dark
                        self.m[row][c] = dark
                        bit_index -= 1
                        if bit_index == -1:
                            byte_index += 1
                            bit_index = 7
                row += inc
                if row < 0 or row >= self.size:
                    row -= inc
                    inc = -inc
                    break

    def grid(self) -> list:
        return [[1 if v else 0 for v in row] for row in self.m]


def _bit_len(data: int) -> int:
    n = 0
    while data:
        n += 1
        data >>= 1
    return n


def mask_func(pattern: int):
    """8 个掩码函数（ISO/IEC 18004 表 10）。i = 行, j = 列。"""
    return MASK_FUNCS[pattern]


MASK_FUNCS = (
    lambda i, j: (i + j) % 2 == 0,
    lambda i, j: i % 2 == 0,
    lambda i, j: j % 3 == 0,
    lambda i, j: (i + j) % 3 == 0,
    lambda i, j: (i // 2 + j // 3) % 2 == 0,
    lambda i, j: (i * j) % 2 + (i * j) % 3 == 0,
    lambda i, j: ((i * j) % 2 + (i * j) % 3) % 2 == 0,
    lambda i, j: ((i + j) % 2 + (i * j) % 3) % 2 == 0,
)


# ══ 掩码惩罚分（ISO/IEC 18004 8.8.2，规则 N1~N4）═══════════════════════════
def _penalty(grid: list) -> int:
    size = len(grid)
    score = 0

    # N1：同色连续 ≥5
    for line in list(grid) + [list(col) for col in zip(*grid)]:
        run_color, run_len = line[0], 1
        for v in line[1:]:
            if v == run_color:
                run_len += 1
            else:
                if run_len >= 5:
                    score += 3 + (run_len - 5)
                run_color, run_len = v, 1
        if run_len >= 5:
            score += 3 + (run_len - 5)

    # N2：2×2 同色块
    for r in range(size - 1):
        for c in range(size - 1):
            v = grid[r][c]
            if v == grid[r][c + 1] == grid[r + 1][c] == grid[r + 1][c + 1]:
                score += 3

    # N3：出现 1:1:3:1:1 的类定位图形
    pat_a = [1, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0]
    pat_b = [0, 0, 0, 0, 1, 0, 1, 1, 1, 0, 1]
    for line in list(grid) + [list(col) for col in zip(*grid)]:
        for i in range(size - 10):
            window = line[i:i + 11]
            if window == pat_a or window == pat_b:
                score += 40

    # N4：黑白比例偏离 50%
    dark = sum(sum(row) for row in grid)
    ratio = dark * 100 // (size * size)
    score += abs(ratio - 50) // 5 * 10
    return score


# ══ 对外主函数 ═════════════════════════════════════════════════════════════
def encode(text: str, ec=EC_M, version: Optional[int] = None,
           mask: Optional[int] = None) -> list:
    """把文本编成模块矩阵（1 = 黑，0 = 白），**不含静区**。

    version=None 自动挑最小版本；mask=None 按 ISO 惩罚分自选（推荐），
    指定 mask 时按官方样张复刻用（官样是 V1 / M / mask 2）。
    """
    if not text:
        raise ValueError('内容不能为空')
    ec_i = _ec_index(ec)
    ver = int(version) if version else fit_version(text, ec_i)
    mode = pick_mode(text)
    codewords = _build_codewords(text, mode, ver, ec_i)

    def build(mask_i: int) -> list:
        mx = _Matrix(ver)
        mx._function_patterns()
        mx._version_info()
        mx._type_info(ec_i, mask_i)      # ★ 必须先于 place()：先占位再填数据
        mx.place(codewords, mask_i)
        return mx.grid()

    if mask is not None:
        return build(int(mask) % 8)

    best, best_score = None, None
    for m in range(8):
        grid = build(m)
        score = _penalty(grid)
        if best_score is None or score < best_score:
            best, best_score = grid, score
    return best


def encode_info(text: str, ec=EC_M, version: Optional[int] = None,
                mask: Optional[int] = None) -> dict:
    """跟 encode 一样，但把实际用到的参数一起返回（给界面显示用）。"""
    ec_i = _ec_index(ec)
    ver = int(version) if version else fit_version(text, ec_i)
    mode = pick_mode(text)
    codewords = _build_codewords(text, mode, ver, ec_i)
    chosen = int(mask) % 8 if mask is not None else None
    grid = encode(text, ec_i, ver, mask)
    if chosen is None:                      # 反推出自动选中的掩码
        for m in range(8):
            mx = _Matrix(ver)
            mx._function_patterns()
            mx._version_info()
            mx._type_info(ec_i, m)
            mx.place(codewords, m)
            if mx.grid() == grid:
                chosen = m
                break
    return {
        'grid': grid,
        'version': ver,
        'ec': EC_NAMES[ec_i],
        'mask': chosen,
        'mode': {MODE_NUMBER: '数字', MODE_ALPHA_NUM: '字符数字',
                 MODE_BYTE: '字节'}[mode],
        'size': matrix_size(ver),
        'codewords': len(codewords),
    }


# ══ 任务码校验 / 生成 ══════════════════════════════════════════════════════
COLOR_NAMES = {1: '红', 2: '黄', 3: '蓝', 4: '绿', 5: '黑', 6: '浅蓝'}

OFFICIAL = '452+321+254+312'          # 官方样张内容
EXAMPLES = ('452+321+254+312', '156+123+516+231')


def parse_code(code: str):
    """拆成四组三位数；格式不对返回 None。"""
    parts = [p.strip() for p in (code or '').strip().split('+')]
    if len(parts) != 4:
        return None
    if not all(p.isdigit() and len(p) == 3 for p in parts):
        return None
    return parts


def validate(code: str, pos_max: int = 3, strict: bool = True):
    """校验任务码结构。返回 (是否通过, 错误列表, 提示列表)。

    ★ pos_max 默认 3：解析 PDF 第 13 页明确「粗加工区和暂存区用圆环确定摆放的
      精度，内有数字标识，**每轮抽签确定物料的摆放位置 1、2、3**」→ 任务码第 2、
      4 组只可能是 1..3，不存在 4/5/6。命题 PDF 表 3 里的 1~6 环是**评分用的
      环数**（摆偏了落在外圈扣分），不是任务码能取的值。

    只有下面这几类问题是**错误**（有命题原文支撑，会拦住生成）：
      · 形状不对：必须是四组三位数字、用 + 连接；
      · 第 1、3 组是颜色编号（1..6），第 2、4 组是放置位置（1..pos_max）；
      · 两批的颜色集合相同且每批三色互异
        —— 命题「每种颜色两个」「确定需搬运的三种不同颜色的物料」，
           6 个物料正好是三种颜色各两个，两批各取其一。

    下面这一类只是**提示**（不进 errors、不拦生成）：
      · 某一批里出现重复的放置位置。抽签定的是「填满 1、2、3」的一一对应，
        所以正常任务码每批都是 {1,2,3} 的一个排列；重复只是可疑，不拦。
    """
    errors, notes = [], []
    parts = parse_code(code)
    if parts is None:
        return False, ['任务码必须是四组三位数字，用 + 连接，例如 156+123+516+231'], notes

    colors1 = [int(c) for c in parts[0]]
    positions1 = [int(c) for c in parts[1]]
    colors2 = [int(c) for c in parts[2]]
    positions2 = [int(c) for c in parts[3]]

    for tag, digits in (('第 1 组', colors1), ('第 3 组', colors2)):
        bad = [d for d in digits if not 1 <= d <= 6]
        if bad:
            errors.append('%s 是颜色编号，只能是 1..6（红1 黄2 蓝3 绿4 黑5 浅蓝6），出现 %s'
                          % (tag, bad))
    for tag, digits in (('第 2 组', positions1), ('第 4 组', positions2)):
        bad = [d for d in digits if not 1 <= d <= pos_max]
        if bad:
            errors.append('%s 是放置位置，只能是 1..%d（解析 PDF：摆放位置每轮抽签定为 1、2、3），'
                          '出现 %s' % (tag, pos_max, bad))

    if sorted(colors1) != sorted(colors2) and not errors:
        msg = ('第 1、3 组颜色集合不同（%s vs %s）—— 按命题「三种颜色物料每种两个」，'
               '两批颜色应相同、只是顺序不同' % (colors1, colors2))
        (errors if strict else notes).append(msg)

    if sorted(positions1) != sorted(positions2):
        notes.append('第 2、4 组放置位置集合不同（%s vs %s）' % (positions1, positions2))
    for tag, digits in (('第 2 组', positions1), ('第 4 组', positions2)):
        if len(set(digits)) < len(digits):
            notes.append('%s 出现重复的放置位置（%s）—— 摆放位置由抽签定为 1、2、3 的一一对应，'
                         '通常三个位置互不相同' % (tag, digits))

    for tag, digits in (('第 1 组', colors1), ('第 3 组', colors2)):
        if len(set(digits)) < len(digits):
            notes.append('%s 出现重复颜色（%s）—— 命题说三种不同颜色的物料，'
                         '通常三个颜色互不相同' % (tag, digits))
    return not errors, errors, notes


def describe(code: str) -> str:
    """把任务码翻译成中文说明（界面上给人看）。"""
    parts = parse_code(code)
    if parts is None:
        return ''
    c1, p1, c2, p2 = parts
    n1 = '、'.join('%s(%s)' % (d, COLOR_NAMES.get(int(d), '?')) for d in c1)
    n2 = '、'.join('%s(%s)' % (d, COLOR_NAMES.get(int(d), '?')) for d in c2)
    return ('第一批：%s → 放到 %s 号位；第二批：%s → 放到 %s 号位'
            % (n1, '、'.join(p1), n2, '、'.join(p2)))


def random_code(pos_max: int = 3, rng=None) -> str:
    """按命题结构随机生成一个任务码（颜色互异、位置为 1..3 的一个排列）。

    抽取方式与现场一致：三色物料每种两个 → 两批颜色集合相同、顺序不同；
    摆放位置由抽签定为 1、2、3 的一一对应，也各自打乱顺序。
    """
    import random as _random
    r = rng or _random
    colors = r.sample(range(1, 7), 3)
    slots = r.sample(range(1, pos_max + 1), min(3, pos_max))
    c2, p2 = list(colors), list(slots)
    r.shuffle(c2)
    r.shuffle(p2)
    return '%s+%s+%s+%s' % (''.join(map(str, colors)), ''.join(map(str, slots)),
                           ''.join(map(str, c2)), ''.join(map(str, p2)))


# ══ PNG 输出（纯标准库：zlib + struct，1 位灰度最清晰）══════════════════════
def _png_1bit(rows: Sequence[Sequence[int]]) -> bytes:
    """rows: 每行 1 = 黑、0 = 白。输出 1 位灰度 PNG（0=黑 1=白）。

    ★ 逐像素循环，只适合小图（旧路径，保留以便对照）。
      A4 300dpi 板面是 3508×2480 = 870 万像素，走这里要 0.5 秒，
      所以 board_png / qr_png 走下面的整数打包快路径。
    """
    height = len(rows)
    width = len(rows[0]) if height else 0
    stride = (width + 7) // 8
    raw = bytearray()
    for row in rows:
        raw.append(0)                       # 每行的过滤器字节
        acc = 0
        nbits = 0
        for x in range(width):
            acc = (acc << 1) | (0 if row[x] else 1)   # 0=黑
            nbits += 1
            if nbits == 8:
                raw.append(acc)
                acc = nbits = 0
        if nbits:
            raw.append(acc << (8 - nbits))
    return _png_wrap(raw, width, height)


def _png_wrap(raw: bytes, width: int, height: int) -> bytes:
    """把「每行 1 个过滤器字节 + 已打包的扫描线」包成 PNG。"""
    def chunk(tag: bytes, data: bytes) -> bytes:
        return (struct.pack('>I', len(data)) + tag + data +
                struct.pack('>I', zlib.crc32(tag + data) & 0xFFFFFFFF))
    ihdr = struct.pack('>IIBBBBB', width, height, 1, 0, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', ihdr) +
            chunk(b'IDAT', zlib.compress(bytes(raw), 9)) + chunk(b'IEND', b''))


def _white_int(width: int) -> int:
    """一行全白的位模式（1 位灰度里 1 = 白，像素 0 占最高位）。

    ★ 行尾不足一字节的填充位必须留 0（与 _png_1bit 的循环一致）：
      所以白像素是 bit W-1 … W-width，其中 W = stride*8。
    """
    stride = (width + 7) // 8
    W = stride * 8
    return ((1 << width) - 1) << (W - width)


def _png_scanlines(values: Sequence[int], width: int, height: int) -> bytes:
    """values 是每行的位模式整数，**像素 0 在该行第一个字节的最高位**
    （即像素 x 占 bit `stride*8 - 1 - x`，与 _png_1bit 的逐像素循环一致）。

    ★ 为什么是「高位=左端」：`.to_bytes(stride,'big')` 把整数的最高位
      写进第 0 个字节的最高位。所以想按 PNG 的顺序（左起第一像素在
      第一个字节 MSB）输出，整数里就必须让像素 0 占最高位。
      早期版本写成「像素 0 在最低位再左移补齐」，出来的图是左右镜像的
      —— 解码有时仍能成功，只有逐字节比对才抓得住（见 _qr_png_verify.py）。
    """
    stride = (width + 7) // 8
    raw = bytearray()
    for v in values:
        raw.append(0)                      # 每行的过滤器字节
        raw += v.to_bytes(stride, 'big')   # 高位在前，像素 0 自动落在 MSB
    return _png_wrap(bytes(raw), width, height)


def _runs_mask(runs, W: int) -> int:
    """把「黑像素区间」列表拼成位模式整数（像素 x 占 bit W-1-x）。

    runs 是 [(start, end), …]，按像素计、互不重叠；W = stride*8。
    一个区间 [s,e) 覆盖 bit W-e … W-s-1，共 e-s 位。
    """
    v = 0
    for s, e in runs:
        if e > s:
            v |= ((1 << (e - s)) - 1) << (W - e)
    return v


def _strip_dark_mask(grid_row, px: int, total_mods: int, quiet: int,
                     *, W: int, x0: int = 0) -> int:
    """一行模块 → 该扫描线的**黑像素掩码**（像素 x 占 bit W-1-x）。

    ★ 像素 x 归属模块的判据必须与逐像素版完全一致：
      mx = x * total_mods // px - quiet。反解出模块 m 覆盖
      x ∈ [ceil(m*px/total), ceil((m+1)*px/total))，两边在整数上等价，
      所以这里按模块切片拼区间，结果和逐像素循环逐位相同 —— 但只做
      total_mods 次移位，不做 px 次循环。x0 是整块在页面上的左起点
      （板面用；只出二维码本身时 x0=0）。
    """
    n = len(grid_row) if grid_row else 0
    runs = []
    for m in range(total_mods):
        a = -(-m * px // total_mods)                  # ceil
        b = -(-(m + 1) * px // total_mods)
        if b <= a:
            continue
        k = m - quiet
        if 0 <= k < n and grid_row[k]:
            runs.append((x0 + a, x0 + b))
    return _runs_mask(runs, W)


def _qr_rows(grid: list, target_px: int, quiet: int) -> list:
    """把模块矩阵放大到 target_px 见方（含 quiet 个模块静区）。

    保留逐像素版（返回 0/1 列表）供小图与对照使用；大批量出图走
    qr_png / board_png 的位打包快路径。
    """
    n = len(grid)
    total_mods = n + 2 * quiet
    if target_px < total_mods:
        target_px = total_mods
    rows = []
    for y in range(target_px):
        my = y * total_mods // target_px - quiet
        row = [0] * target_px
        if 0 <= my < n:
            src = grid[my]
            for x in range(target_px):
                mx = x * total_mods // target_px - quiet
                if 0 <= mx < n and src[mx]:
                    row[x] = 1
        rows.append(row)
    return rows


def qr_png(grid: list, *, px: int = 945, quiet: int = 4) -> bytes:
    """只出二维码本身（含静区），px = 输出边长像素。

    快路径：整行 = 全白再挖掉黑模块，纯大整数位运算。
    """
    n = len(grid)
    quiet = int(quiet)
    px = int(px)
    total_mods = n + 2 * quiet
    if px < total_mods:
        px = total_mods
    W = ((px + 7) // 8) * 8
    white = _white_int(px)
    cache: dict[int, int] = {}
    values = []
    for y in range(px):
        m = y * total_mods // px - quiet
        dark = cache.get(m)
        if dark is None:
            dark = _strip_dark_mask(grid[m] if 0 <= m < n else [],
                                    px, total_mods, quiet, W=W)
            cache[m] = dark
        values.append(white & ~dark)
    return _png_scanlines(values, px, px)


def mm_to_px(mm: float, dpi: int) -> int:
    return int(round(mm / 25.4 * dpi))


def board_geometry(*, dpi: int = 300, page_mm=(297.0, 210.0), qr_mm=80.0,
                   quiet_modules: int = 0):
    """算 A4 横放板面上二维码的位置与像素尺寸。

    ★ 命题「80×80mm（包含边框）」→ 80mm 量的是**码体**（官方样张的墨迹
      铺满整幅、不含静区，用几何量测定过）。静区由 A4 白边天然提供：
      80mm 居中放在 297×210mm 上，四周留白 108.5 / 65mm，远超 4 模块。
    """
    page_w = mm_to_px(page_mm[0], dpi)
    page_h = mm_to_px(page_mm[1], dpi)
    side = mm_to_px(qr_mm, dpi)
    x = (page_w - side) // 2
    y = (page_h - side) // 2
    return {'dpi': dpi, 'page_w': page_w, 'page_h': page_h,
            'side': side, 'x': x, 'y': y, 'qr_mm': qr_mm,
            'quiet_modules': quiet_modules}


def board_rows(grid: list, *, dpi: int = 300, quiet: int = 0, **kw) -> list:
    """整张 A4 横放板（白底 + 居中二维码），返回位图行（1=黑）。

    逐像素版：小图或需要 0/1 列表时用；出图走 board_png 的快路径。
    """
    geo = board_geometry(dpi=dpi, quiet_modules=quiet, **kw)
    n = len(grid)
    px, x0, y0 = geo['side'], geo['x'], geo['y']
    rows = [[0] * geo['page_w'] for _ in range(geo['page_h'])]
    for py in range(y0, y0 + px):
        my = (py - y0) * n // px
        src = grid[my]
        row = rows[py]
        for pxx in range(x0, x0 + px):
            mx = (pxx - x0) * n // px
            if src[mx]:
                row[pxx] = 1
    return rows


def board_png(grid: list, *, dpi: int = 300, quiet: int = 0) -> bytes:
    """整张 A4 横放板 PNG（1 位灰度）。

    ★ 快路径：板面 96% 是白底，只有中间 80mm 见方那块有黑块。
      所以按行拼位模式 —— 二维码块外的行直接一条全白的整数，
      块内的行用 _strip_dark_mask 算一次再平移到 x0。
      这样 300dpi（3508×2480）从 0.55 秒降到几毫秒。
    """
    geo = board_geometry(dpi=dpi, quiet_modules=quiet)
    n = len(grid)
    page_w, page_h = geo['page_w'], geo['page_h']
    px, x0, y0 = geo['side'], geo['x'], geo['y']

    W = ((page_w + 7) // 8) * 8
    white = _white_int(page_w)
    values = []
    cache: dict[int, int] = {}
    for py in range(page_h):
        if not (y0 <= py < y0 + px):
            values.append(white)
            continue
        my = (py - y0) * n // px
        dark = cache.get(my)
        if dark is None:
            # x0 直接交给 _strip_dark_mask：位模式里像素 x 占 bit W-1-x，
            # 所以整块只需在拼区间时加上左起点，不需要事后移位。
            dark = _strip_dark_mask(grid[my] if 0 <= my < n else [],
                                    px, n, 0, W=W, x0=x0)
            cache[my] = dark
        values.append(white & ~dark)
    return _png_scanlines(values, page_w, page_h)


def board_pdf(grid: list, *, page_mm=(297.0, 210.0), qr_mm=80.0) -> bytes:
    """矢量 PDF：每个模块一个填充矩形，与打印机分辨率无关。

    ★ 纯手工生成 PDF（不依赖 reportlab）—— 页面可能跑在只有标准库的
      解释器里，多一个依赖就多一种崩法。
    """
    w_pt = page_mm[0] / 25.4 * 72.0
    h_pt = page_mm[1] / 25.4 * 72.0
    side = qr_mm / 25.4 * 72.0
    x0 = (w_pt - side) / 2.0
    y0 = (h_pt - side) / 2.0
    n = len(grid)
    step = side / n
    parts = []
    parts.append('%%PDF-1.4\n')
    content = ['1 1 1 rg', '0 0 %f %f re f' % (w_pt, h_pt), '0 0 0 rg']
    for r in range(n):
        for c in range(n):
            if not grid[r][c]:
                continue
            # PDF 原点在左下角，位图第 0 行在最上面
            x = x0 + c * step
            y = y0 + (n - 1 - r) * step
            content.append('%f %f %f %f re' % (x, y, step, step))
    content.append('f')
    content = '\n'.join(content).encode('ascii')

    objs = []
    objs.append(b'<< /Type /Catalog /Pages 2 0 R >>')
    objs.append(b'<< /Type /Pages /Kids [3 0 R] /Count 1 >>')
    objs.append(('<< /Type /Page /Parent 2 0 R /MediaBox [0 0 %f %f] '
                 '/Contents 4 0 R /Resources << >> >>' % (w_pt, h_pt)).encode('ascii'))
    objs.append(b'<< /Length ' + str(len(content)).encode() + b' >>\nstream\n'
                + content + b'\nendstream')

    out = bytearray(b'%PDF-1.4\n')
    offsets = []
    for i, body in enumerate(objs, start=1):
        offsets.append(len(out))
        out += ('%d 0 obj\n' % i).encode('ascii') + body + b'\nendobj\n'
    xref = len(out)
    out += ('xref\n0 %d\n' % (len(objs) + 1)).encode('ascii')
    out += b'0000000000 65535 f \n'
    for off in offsets:
        out += ('%010d 00000 n \n' % off).encode('ascii')
    out += ('trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n'
            % (len(objs) + 1, xref)).encode('ascii')
    return bytes(out)


# ══ 命令行（生成器本体也能单独用）══════════════════════════════════════════
def _selftest() -> int:
    """内置自检：官方样张 + 结构 + 尺寸 + PNG/PDF 可解析。"""
    print('二维码生成器自检（零第三方依赖）')
    info = encode_info(OFFICIAL, ec='M', version=1, mask=2)
    ok = True
    checks = []
    checks.append(('官样尺寸 21×21', info['size'] == 21))
    checks.append(('官样版本 V1', info['version'] == 1))
    checks.append(('官样纠错 M', info['ec'] == 'M'))
    checks.append(('官样掩码 2', info['mask'] == 2))
    grid = info['grid']
    # 三个定位图形
    def probe(r, c):
        for i in range(7):
            for j in range(7):
                want = (i in (0, 6) or j in (0, 6) or (2 <= i <= 4 and 2 <= j <= 4))
                if grid[r + i][c + j] != (1 if want else 0):
                    return False
        return True
    checks.append(('三个定位图形正确',
                   probe(0, 0) and probe(0, 14) and probe(14, 0)))
    checks.append(('时序图形正确',
                   all(grid[6][i] == (1 if i % 2 == 0 else 0)
                       for i in range(8, 13))))
    checks.append(('恒黑模块在位', grid[21 - 8][8] == 1))
    auto = encode_info(OFFICIAL)
    checks.append(('自动挑版本 == V1', auto['version'] == 1))
    checks.append(('自动掩码在 0..7', 0 <= auto['mask'] <= 7))
    v1 = encode_info('156+123+516+231')
    checks.append(('示例码也是 V1', v1['version'] == 1))
    png = board_png(grid, dpi=300)
    checks.append(('A4 PNG 签名正确', png[:8] == b'\x89PNG\r\n\x1a\n'))
    geo = board_geometry(dpi=300)
    checks.append(('A4 300dpi 尺寸正确', geo['page_w'] == 3508 and geo['page_h'] == 2480))
    checks.append(('80mm @300dpi = 945px', geo['side'] == 945))
    pdf = board_pdf(grid)
    checks.append(('PDF 头尾正确', pdf.startswith(b'%PDF-1.4') and pdf.rstrip().endswith(b'%%EOF')))
    okv, errs, _ = validate(OFFICIAL)
    checks.append(('官方样张校验通过', okv and not errs))
    okv2, errs2, _ = validate('156+123+516+231')
    checks.append(('命题示例校验通过', okv2 and not errs2))
    bad_ok, bad_errs, _ = validate('156+123+123+231')
    checks.append(('非法码被拒', (not bad_ok) and bool(bad_errs)))
    rc = random_code()
    checks.append(('随机码合法', validate(rc)[0]))

    for name, good in checks:
        print('  %s %s' % ('OK  ' if good else 'FAIL', name))
        ok = ok and good
    print('  %s 生成器自检%s' % ('✅' if ok else '❌', '通过' if ok else '失败'))
    return 0 if ok else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='智能搬运标准二维码板生成器（零依赖）')
    ap.add_argument('--code', action='append', default=[],
                    help='任务码，可重复；默认用官方样张与命题示例')
    ap.add_argument('--random', type=int, default=0, metavar='N', help='随机生成 N 个')
    ap.add_argument('--pos-max', type=int, default=3,
                    help='放置位置上限（默认 3：加工区/暂存区只有 1、2、3 号位）')
    ap.add_argument('--out', default='.', help='输出目录')
    ap.add_argument('--dpi', type=int, default=300)
    ap.add_argument('--mask', type=int, default=None, help='强制掩码 0..7（复刻官样用 2）')
    ap.add_argument('--pdf', action='store_true', help='同时输出矢量 PDF')
    ap.add_argument('--selftest', action='store_true')
    args = ap.parse_args(argv)

    if args.selftest:
        return _selftest()

    codes = list(args.code)
    for _ in range(args.random):
        codes.append(random_code(args.pos_max))
    if not codes:
        codes = list(EXAMPLES)

    os.makedirs(args.out, exist_ok=True)
    bad = []
    for code in codes:
        ok, errors, notes = validate(code, args.pos_max)
        if not ok:
            bad.append(code)
            print('❌ %s：%s' % (code, '；'.join(errors)))
            continue
        info = encode_info(code, ec='M', version=1, mask=args.mask)
        stem = code.replace('+', '_')
        png_path = os.path.join(args.out, 'qr_%s.png' % stem)
        with open(png_path, 'wb') as f:
            f.write(board_png(info['grid'], dpi=args.dpi))
        print('✅ %s → %s（V%d-%s 掩码%s，%d×%d 模块，模块边长 %.4f mm）'
              % (code, png_path, info['version'], info['ec'], info['mask'],
                 info['size'], info['size'], 80.0 / info['size']))
        if args.pdf:
            with open(os.path.join(args.out, 'qr_%s.pdf' % stem), 'wb') as f:
                f.write(board_pdf(info['grid']))
        for note in notes:
            print('   ※ %s' % note)
    if bad:
        print('有问题的：%s' % bad)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
