# -*- coding: utf-8 -*-
"""rk_protocol 常量同步检查工具（不是代码生成器，只做“对表”）。

常量来源（唯一权威）：
    下位机固件  `02Lower/APP/rk/rk_protocol.h`
    机械臂动作码/状态码  `02Lower/APP/arm.h`
上位机唯一实现：
    `上位机/src/rk/rk_protocol.py`

改协议字段时两边必须同时改：先改固件头文件 → 再改 rk/rk_protocol.py →
跑本脚本对表（或把本脚本里的 EXPECTED 一起改，并在提交说明里写清楚原因）。

用法（在 上位机/ 目录下）：
    python tools/gen_rk_protocol.py                     # 自动找固件头文件并对照
    python tools/gen_rk_protocol.py --header <路径>      # 指定固件头文件
    python tools/gen_rk_protocol.py --list              # 只打印上位机侧常量表
    python tools/gen_rk_protocol.py --dump              # 打印对照表（不校验）

退出码：0 = 全部一致（或没找到头文件时只做提示）；1 = 发现不一致。
"""
import argparse
import os
import re
import sys

# 上位机侧应当与固件一致的关键常量：固件宏名 -> rk.rk_protocol 属性名
EXPECTED = [
    ('RK_PROTOCOL_VERSION', 'PROTO_VER'),
    ('RK_PROTOCOL_MAX_PAYLOAD', 'MAX_PAYLOAD'),
    ('RK_ARM_CMD_PAYLOAD_SIZE', 'ARM_CMD_PAYLOAD_LEN'),
    ('RK_ARM_MULTI_PAYLOAD_SIZE', 'ARM_MULTI_PAYLOAD_LEN'),
    ('RK_ARM_STATUS_PAYLOAD_SIZE', 'ARM_STATUS_LEN'),
    ('RK_GRIPPER_STATUS_PAYLOAD_SIZE', 'GRIPPER_STATUS_LEN'),
    ('RK_STATUS_PAYLOAD_SIZE', 'CHASSIS_STATUS_LEN'),
    ('RK_DIAG_STATUS_PAYLOAD_SIZE', 'DIAG_STATUS_LEN'),
    ('RK_MSG_DIAG_STATUS', 'MSG_DIAG_STATUS'),
    ('RK_CMD_VELOCITY_PAYLOAD_SIZE', 'CMD_VELOCITY_PAYLOAD_LEN'),
    ('RK_CMD_TARGET_PAYLOAD_SIZE', 'CMD_TARGET_PAYLOAD_LEN'),
    ('RK_OPS_TEXT_MAX', 'OPS_TEXT_MAX'),
    ('RK_OPS_CMD_MAX', 'OPS_CMD_MAX'),
]

# 固件源码可能所在位置（开发机约定；找不到就用 --header 手动指定）
HEADER_CANDIDATES = [
    os.environ.get('RK_PROTOCOL_H', ''),
    # 当前主工作区的固件（tools/ → 上位机/ → TEST/ → Desktop/ → project/...）
    os.path.join('..', '..', '..', 'project', 'IndustrialTraining',
                 '02Lower', 'APP', 'rk', 'rk_protocol.h'),
    os.path.join('..', '..', 'project', 'IndustrialTraining',
                 '02Lower', 'APP', 'rk', 'rk_protocol.h'),
    os.path.join('..', '..', '02Lower', 'APP', 'rk', 'rk_protocol.h'),
    os.path.join('..', '02Lower', 'APP', 'rk', 'rk_protocol.h'),
    os.path.join('02Lower', 'APP', 'rk', 'rk_protocol.h'),
    # 历史固件备份（仅便利候选，不代表权威路径）
    os.path.join('..', '..', 'DeepSeek', 'backup_20261112',
                 'arch_v3_queues_event', 'rk_protocol.h'),
]

_DEFINE_RE = re.compile(
    r'^#define\s+(\w+)\s+\(?\s*(0[xX][0-9a-fA-F]+|\d+)\s*U?\s*\)?', re.M)


def find_header(explicit=''):
    """按显式路径 → 环境变量 → 约定候选顺序找固件头文件。"""
    if explicit:
        return explicit if os.path.isfile(explicit) else ''
    here = os.path.dirname(os.path.abspath(__file__))
    for cand in HEADER_CANDIDATES:
        if not cand:
            continue
        path = cand if os.path.isabs(cand) else os.path.normpath(
            os.path.join(here, cand))
        if os.path.isfile(path):
            return path
    return ''


def parse_header(path):
    """把固件头文件里的 #define 整型常量（十进制/十六进制）解析成 dict。

    带表达式的宏（例如多行拼接的 RK_PROTOCOL_MAX_FRAME_SIZE）不在对表范围，
    只跳过、不报错。
    """
    with open(path, 'r', encoding='utf-8', errors='replace') as fh:
        text = fh.read()
    return {name: int(value, 0) for name, value in _DEFINE_RE.findall(text)}


def load_local_module():
    """导入上位机侧的 rk.rk_protocol（开发时 src/ 在 sys.path）。"""
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.normpath(os.path.join(here, '..', 'src'))
    if src not in sys.path:
        sys.path.insert(0, src)
    from rk import rk_protocol  # noqa: E402
    return rk_protocol


def dump_table(proto_mod):
    print('%-38s %-26s %s' % ('固件宏', '上位机常量', '值'))
    print('-' * 78)
    for macro, attr in EXPECTED:
        print('%-38s %-26s %s' % (macro, 'rk_protocol.' + attr,
                                   getattr(proto_mod, attr, '?')))


def check(proto_mod, header_path):
    defines = parse_header(header_path)
    print('固件头文件：%s' % header_path)
    print('-' * 78)
    bad = []
    for macro, attr in EXPECTED:
        local = getattr(proto_mod, attr, None)
        remote = defines.get(macro)
        if remote is None:
            print('  ? %-36s 固件头文件里没有这个宏，跳过' % macro)
            continue
        mark = 'OK ' if local == remote else '!! '
        print('  %s %-36s 固件=%-6s 上位机=%-6s (%s)'
              % (mark, macro, remote, local, attr))
        if local != remote:
            bad.append((macro, attr, remote, local))
    if bad:
        print('\n发现 %d 处不一致，先把 rk/rk_protocol.py 对齐固件再继续：'
              % len(bad))
        for macro, attr, remote, local in bad:
            print('  - %s：固件 %s / 上位机 %s（%s）'
                  % (macro, remote, local, attr))
        return 1
    print('\n全部一致：rk/rk_protocol.py 与固件头文件同步。')
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description='rk_protocol 常量与固件头文件对表')
    ap.add_argument('--header', default='', help='固件 rk_protocol.h 路径')
    ap.add_argument('--list', action='store_true', help='只打印上位机侧常量表')
    ap.add_argument('--dump', action='store_true', help='打印对照表（不校验）')
    args = ap.parse_args(argv)

    proto_mod = load_local_module()
    if args.list:
        dump_table(proto_mod)
        return 0
    if args.dump:
        dump_table(proto_mod)
        path = find_header(args.header)
        print('\n固件头文件：%s' % (path or '未找到（用 --header 指定）'))
        return 0

    path = find_header(args.header)
    if not path:
        print('没找到固件头文件 rk_protocol.h。\n'
              '请用 --header 指定（例如 02Lower/APP/rk/rk_protocol.h），\n'
              '或设置环境变量 RK_PROTOCOL_H。\n'
              '注意：常量来源是固件，不是本脚本；本脚本只做对照。')
        dump_table(proto_mod)
        return 0
    return check(proto_mod, path)


if __name__ == '__main__':
    sys.exit(main())
