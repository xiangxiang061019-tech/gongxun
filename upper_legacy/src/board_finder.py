# -*- coding: utf-8 -*-
"""R1 板子发现页。

移植自 ``上位机_板子查找`` 工具包（``R1-Finder.exe`` / ``r1.ps1``），改成纯 Python：
不依赖 paramiko，直接调用系统自带 ``ssh.exe``。发现逻辑与原工具一致 ——
扫本机挂着的所有 /24 的 22 端口，再逐个用密钥登录核对 ``hostname`` 是否命中关键字。

``π`` 是手机热点，每次开启都可能换网段，所以这里**不写死地址**，一律现场扫描。

所有网络操作都在后台线程执行，通过队列回传消息，不阻塞 Tk 主循环。
本模块只做发现 / 连接 / 执行命令，不碰底盘与 OPS9 的任何协议。
"""

from __future__ import annotations

import os
import queue
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tkinter import messagebox, ttk

_here = Path(__file__).resolve().parent
if str(_here) not in sys.path:
    sys.path.insert(0, str(_here))

import ui_theme as T
import ssh_terminal as term

# ── 默认参数（与原工具包一致） ───────────────────────────────────────────────
DEFAULT_USER = "youyeetoo"
DEFAULT_HOST_KEYWORD = "R1"
DEFAULT_PASSWORD = ""
DEFAULT_PORT = 22
SSH_TIMEOUT_S = 6
SCAN_WORKERS = 128
SCAN_TIMEOUT_S = 0.35

# 虚拟 / 无关网卡：名字里含这些词的一律跳过（第二遍才带上）
VIRTUAL_HINTS = ("vmware", "hyper-v", "vethernet", "virtual", "wi-fi direct",
                 "bluetooth", "loopback", "docker", "wsl", "tap", "tun")

# 板子详情命令：主机名 / 无线地址 / 运行时长 / 型号
INFO_CMD = (
    "echo 主机名: $(hostname); "
    "echo 地址: $(ip -4 -br addr | grep wl | tr -s ' '); "
    "echo 运行: $(uptime -p); "
    "cat /proc/device-tree/model"
)


# ── 纯函数区（不依赖 Tk，便于离线自检） ──────────────────────────────────────

def find_ssh() -> str | None:
    """定位 ssh.exe。"""
    exe = shutil.which("ssh")
    if exe:
        return exe
    for cand in (r"C:\Windows\System32\OpenSSH\ssh.exe",
                 r"C:\Windows\SysWOW64\OpenSSH\ssh.exe"):
        if os.path.isfile(cand):
            return cand
    return None


def default_key_file() -> str:
    return os.path.join(os.path.expanduser("~"), ".ssh", "id_ed25519")


def state_dir() -> Path:
    """可写的持久状态目录（存 known_hosts）。

    优先 ``%LOCALAPPDATA%\\UnifiedUpper``：打包成 onefile 时脚本目录是临时解压目录，
    每次启动都不一样，放那里会丢掉 known_hosts（每回都要重新接受主机指纹）。
    只有在 LOCALAPPDATA 不可写时才退回脚本目录。
    """
    candidates = []
    local = os.environ.get("LOCALAPPDATA")
    if local:
        candidates.append(Path(local) / "UnifiedUpper")
    candidates.append(Path(tempfile.gettempdir()) / "UnifiedUpper")
    candidates.append(Path(__file__).resolve().parent)

    for cand in candidates:
        try:
            cand.mkdir(parents=True, exist_ok=True)
            probe = cand / ".__wtest"
            probe.write_text("x", encoding="ascii")
            probe.unlink()
            return cand
        except Exception:
            continue
    return Path(__file__).resolve().parent


def parse_ipconfig(text: str):
    """解析 ipconfig 输出 → [(网卡名, [IPv4...]), ...]。

    ipconfig 的段落头**顶格**（第 0 列）且以冒号结尾；属性行都带缩进。
    只靠「以冒号结尾」判断会把 `连接特定的 DNS 后缀 . . . :` 也当成段落头，
    所以这里用缩进区分。单独抽出来是为了能离线自检。
    """
    sections = []
    name = None
    ips: list[str] = []
    for raw in text.splitlines():
        if not raw.strip():
            continue
        stripped = raw.strip()
        indented = raw[:1] in (" ", "\t")
        # 顶格 + 以冒号结尾 = 网卡段落头
        if not indented and stripped.endswith(":"):
            if name is not None:
                sections.append((name, ips))
            name = stripped[:-1].strip()
            ips = []
            continue
        m = re.search(r"IPv4[^:]*:\s*([0-9]+\.[0-9]+\.[0-9]+\.[0-9]+)", stripped, re.I)
        if m and name is not None:
            ips.append(m.group(1))
    if name is not None:
        sections.append((name, ips))
    return sections


def subnet_prefix(ip: str) -> str | None:
    parts = ip.split(".")
    if len(parts) != 4:
        return None
    return ".".join(parts[:3]) + "."


def usable(ip: str) -> bool:
    """排除回环 / APIPA / 常见虚拟网段。"""
    if ip.startswith(("127.", "169.254.")):
        return False
    if re.match(r"^172\.(1[6-9]|2[0-9]|3[01])\.", ip):
        return False
    return True


def local_prefixes(include_virtual: bool = False):
    """本机 IPv4 所在的 /24 前缀。两遍策略：先物理网卡，再补虚拟网卡。"""
    try:
        raw = subprocess.run(["ipconfig"], capture_output=True, timeout=12).stdout
    except Exception:
        return []
    text = raw.decode("gbk", "replace") if isinstance(raw, bytes) else str(raw)

    out: list[str] = []
    for name, ips in parse_ipconfig(text):
        lower = name.lower()
        is_virtual = any(h in lower for h in VIRTUAL_HINTS)
        if is_virtual and not include_virtual:
            continue
        for ip in ips:
            if not usable(ip):
                continue
            pre = subnet_prefix(ip)
            if pre and pre not in out:
                out.append(pre)
    return out


def probe_port(ip: str, port: int = DEFAULT_PORT, timeout: float = SCAN_TIMEOUT_S) -> bool:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect((ip, port))
        return True
    except Exception:
        return False
    finally:
        try:
            s.close()
        except Exception:
            pass


def scan_prefix(prefix: str, port: int = DEFAULT_PORT, workers: int = SCAN_WORKERS):
    """扫描一个 /24 里开指定端口的主机，返回按数值排序的地址列表。"""
    ips = ["%s%d" % (prefix, i) for i in range(1, 255)]
    found = []
    with ThreadPoolExecutor(max_workers=workers) as pool:
        for ip, ok in zip(ips, pool.map(lambda a: probe_port(a, port), ips)):
            if ok:
                found.append(ip)
    found.sort(key=lambda a: [int(x) for x in a.split(".")])
    return found


def build_ssh_args(ip, user, command, *, key_file, known_hosts, port=DEFAULT_PORT,
                   batch=True, connect_timeout=SSH_TIMEOUT_S, auth="key"):
    """拼 ssh 参数。单独抽出来便于自检。

    ``auth="key"``      —— 公钥模式，BatchMode 禁用交互（默认）
    ``auth="password"`` —— 密码模式，走 SSH_ASKPASS；必须关掉 BatchMode 并禁用公钥
    """
    args = [
        "-o", "StrictHostKeyChecking=accept-new",
        "-o", "UserKnownHostsFile=%s" % known_hosts,
        "-o", "ConnectTimeout=%d" % connect_timeout,
    ]
    if auth == "password":
        args += [
            "-o", "BatchMode=no",
            "-o", "PubkeyAuthentication=no",
            "-o", "PreferredAuthentications=password,keyboard-interactive",
            "-o", "NumberOfPasswordPrompts=1",
        ]
    else:
        if batch:
            args += ["-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes"]
        if key_file:
            args += ["-i", key_file]
    if port and port != DEFAULT_PORT:
        args += ["-p", str(port)]
    args.append("%s@%s" % (user, ip))
    if command:
        args.append(command)
    return args


def askpass_helper(state: Path | None = None) -> str:
    """生成（或复用）一个从环境变量取密码的 askpass 助手。

    助手只 echo ``%UNIFIED_UPPER_SSH_PW%``，**密码本身不落盘** —— 比把明文
    写进脚本文件更安全。ssh 作为子进程启动助手时会继承本进程环境，能读到变量。
    """
    base = state or state_dir()
    helper = base / "askpass.cmd"
    body = "@echo off\r\necho %UNIFIED_UPPER_SSH_PW%\r\n"
    try:
        if not helper.is_file() or helper.read_text(encoding="ascii", errors="replace") != body:
            helper.write_text(body, encoding="ascii")
    except Exception:
        helper = Path(tempfile.gettempdir()) / "unified_upper_askpass.cmd"
        helper.write_text(body, encoding="ascii")
    return str(helper)


def ssh_run(ip, user, command, *, key_file, known_hosts, port=DEFAULT_PORT,
            timeout=15, ssh_exe=None, auth="key", password=None):
    """跑一条远程命令，返回 (returncode, stdout, stderr)。"""
    exe = ssh_exe or find_ssh()
    if not exe:
        return 127, "", "未找到 ssh.exe"
    args = build_ssh_args(ip, user, command, key_file=key_file,
                          known_hosts=known_hosts, port=port, auth=auth)

    env = None
    if auth == "password":
        if not password:
            return 1, "", "密码模式但未提供密码"
        env = dict(os.environ)
        env["SSH_ASKPASS"] = askpass_helper()
        env["SSH_ASKPASS_REQUIRE"] = "force"
        env["DISPLAY"] = ":0"          # ssh 靠它判断"可以弹窗问密码"
        env["UNIFIED_UPPER_SSH_PW"] = password

    try:
        proc = subprocess.run([exe] + args, capture_output=True, timeout=timeout,
                              env=env,
                              creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except subprocess.TimeoutExpired:
        return 124, "", "超时"
    except Exception as exc:
        return 1, "", str(exc)
    out = proc.stdout.decode("utf-8", "replace")
    err = proc.stderr.decode("utf-8", "replace")
    return proc.returncode, out, err


def is_board(ip, user, *, key_file, known_hosts, keyword=DEFAULT_HOST_KEYWORD,
             port=DEFAULT_PORT, ssh_exe=None, auth="key", password=None):
    """登录核对主机名是否命中关键字。"""
    rc, out, _err = ssh_run(ip, user, "hostname", key_file=key_file,
                            known_hosts=known_hosts, port=port, timeout=12,
                            ssh_exe=ssh_exe, auth=auth, password=password)
    if rc != 0:
        return False
    return keyword.lower() in out.lower()


def discover(user, *, key_file, known_hosts, keyword=DEFAULT_HOST_KEYWORD,
             port=DEFAULT_PORT, seeds=(), emit=None, ssh_exe=None, stop=None,
             auth="key", password=None):
    """完整发现流程：种子地址 → 扫描物理网卡 /24 → 再扫虚拟网卡 /24。

    ``emit`` 收进度文本；``stop`` 是可选的停止标志（callable，返回 True 即中止）。
    返回 ``(ip, scanned_prefixes)``，没找到时 ip 为 None。
    """
    def say(msg):
        if emit:
            emit(msg)

    def aborted():
        return bool(stop and stop())

    ssh_exe = ssh_exe or find_ssh()
    if not ssh_exe:
        say("[x] 未找到 ssh.exe，无法核对板子身份")
        return None, []

    scanned: list[str] = []

    def verify(ip):
        return is_board(ip, user, key_file=key_file, known_hosts=known_hosts,
                        keyword=keyword, port=port, ssh_exe=ssh_exe,
                        auth=auth, password=password)

    # 1) 种子地址（可选）
    for ip in seeds:
        if aborted():
            return None, scanned
        if probe_port(ip, port):
            say("[*] 核对种子地址 %s ..." % ip)
            if verify(ip):
                say("[+] 找到板子: %s" % ip)
                return ip, scanned

    # 2) 两遍扫描
    for include_virtual in (False, True):
        if aborted():
            return None, scanned
        prefixes = [p for p in local_prefixes(include_virtual) if p not in scanned]
        if include_virtual and not prefixes:
            break
        for pre in prefixes:
            if aborted():
                return None, scanned
            scanned.append(pre)
            label = "虚拟网卡" if include_virtual else "网卡"
            say("[*] 扫描 %s0/24（%s）..." % (pre, label))
            hosts = scan_prefix(pre, port)
            say("    开 %d 端口: %s" % (port, "、".join(hosts) if hosts else "无"))
            for ip in hosts:
                if aborted():
                    return None, scanned
                say("[*] 核对 %s (ssh hostname) ..." % ip)
                if verify(ip):
                    say("[+] 找到板子: %s" % ip)
                    return ip, scanned

    return None, scanned


# ── 页面 ─────────────────────────────────────────────────────────────────────

class App:
    """R1 板子发现页。``embedded=True`` 时嵌进统一窗口的标签页。"""

    def __init__(self, root, *, embedded=False):
        self.root = root
        self.window = root.winfo_toplevel()
        self.closed = False
        self.after_id = None
        self._embedded = embedded

        if not embedded:
            self.window.title("R1 板子发现")
            self.window.geometry("1280x860")
            self.window.minsize(960, 660)
            T.dpi_aware()
            T.apply_theme(self.window)

        # 运行时状态
        self.q: queue.Queue = queue.Queue()
        self.busy = False
        self.stop_flag = threading.Event()
        self.worker = None
        self.board_ip = ""
        self.scanned: list[str] = []
        self.cfg_dir = state_dir()
        self.known_hosts = str(self.cfg_dir / "known_hosts")

        self._build_ui()
        self.after_id = self.root.after(100, self.poll)

    # ── UI ───────────────────────────────────────────────────────────────────

    def _build_ui(self):
        root = self.root

        # ── 参数卡 ────────────────────────────────────────────────────────────
        cfg_shell = tk.Frame(root, bg=T.BORDER_SOFT, bd=0)
        cfg_shell.pack(fill="x", padx=10, pady=(8, 5))
        cfg = tk.Frame(cfg_shell, bg=T.SURFACE)
        cfg.pack(fill="x", padx=1, pady=1)

        head = tk.Frame(cfg, bg=T.SURFACE)
        head.pack(fill="x", padx=14, pady=(9, 2))
        tk.Label(head, text="R1 板子发现", bg=T.SURFACE, fg=T.ACCENT,
                 font=("Microsoft YaHei UI", 10, "bold")).pack(side="left")
        tk.Label(head, text="扫本机所在网段 → SSH 核对主机名 → 大字显示地址",
                 bg=T.SURFACE, fg=T.TEXT_FAINT, font=T.FONT_LBL).pack(side="left", padx=(10, 0))

        row = tk.Frame(cfg, bg=T.SURFACE)
        row.pack(fill="x", padx=14, pady=(4, 4))

        def field(parent, label, var, width, values=None, entry=None):
            tk.Label(parent, text=label, bg=T.SURFACE, fg=T.TEXT_DIM,
                     font=T.FONT_LBL).pack(side="left", padx=(0, 5))
            if values:
                w = ttk.Combobox(parent, textvariable=var, width=width, values=values,
                                 state="readonly", style="TCombobox")
            else:
                w = ttk.Entry(parent, textvariable=var, width=width, style="TEntry")
                if entry:
                    entry.append(w)
            w.pack(side="left", padx=(0, 14))
            return w

        self.user_var = tk.StringVar(value=DEFAULT_USER)
        field(row, "用户", self.user_var, 12)

        self.key_var = tk.StringVar(value=default_key_file())
        entry_widgets = []
        field(row, "密钥", self.key_var, 26, entry=entry_widgets)

        self.keyword_var = tk.StringVar(value=DEFAULT_HOST_KEYWORD)
        field(row, "关键字", self.keyword_var, 6)

        self.port_var = tk.StringVar(value=str(DEFAULT_PORT))
        field(row, "端口", self.port_var, 6)

        row2 = tk.Frame(cfg, bg=T.SURFACE)
        row2.pack(fill="x", padx=14, pady=(0, 11))

        self.auth_var = tk.StringVar(value="key")
        tk.Label(row2, text="认证", bg=T.SURFACE, fg=T.TEXT_DIM,
                 font=T.FONT_LBL).pack(side="left", padx=(0, 5))
        for text, val in (("公钥", "key"), ("密码", "password")):
            ttk.Radiobutton(row2, text=text, value=val, variable=self.auth_var,
                            command=self._on_auth_change).pack(side="left", padx=(0, 10))

        self.pw_label = tk.Label(row2, text="密码", bg=T.SURFACE, fg=T.TEXT_DIM,
                                 font=T.FONT_LBL)
        self.pw_label.pack(side="left", padx=(6, 5))
        self.pw_var = tk.StringVar(value=DEFAULT_PASSWORD)
        self.pw_entry = ttk.Entry(row2, textvariable=self.pw_var, width=14,
                                  style="TEntry", show="*")
        self.pw_entry.pack(side="left", padx=(0, 10))

        self.show_pw_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(row2, text="显示", variable=self.show_pw_var,
                        command=self._on_toggle_pw).pack(side="left", padx=(0, 16))

        self.seed_var = tk.StringVar(value="")
        field(row2, "种子地址（可空）", self.seed_var, 16)

        self._on_auth_change()

        # ── 操作行 ────────────────────────────────────────────────────────────
        act = tk.Frame(root, bg=T.BG)
        act.pack(fill="x", padx=10, pady=(0, 6))

        self.btn_find = ttk.Button(act, text="发现板子", style="Accent.TButton",
                                   command=self.on_find)
        self.btn_find.pack(side="left", padx=(0, 6))

        self.btn_stop = ttk.Button(act, text="停止", style="TButton",
                                   command=self.on_stop, state="disabled")
        self.btn_stop.pack(side="left", padx=(0, 14))

        self.progress = ttk.Progressbar(act, mode="indeterminate", length=200)

        self.status = tk.Label(act, text="点「发现板子」开始扫描", bg=T.BG,
                               fg=T.TEXT_DIM, font=T.FONT_STATUS, anchor="w")
        self.status.pack(side="left", fill="x", expand=True)

        # ── 地址卡 ────────────────────────────────────────────────────────────
        ip_shell = tk.Frame(root, bg=T.BORDER_SOFT, bd=0)
        ip_shell.pack(fill="x", padx=10, pady=(0, 6))
        ip_card = tk.Frame(ip_shell, bg=T.SURFACE)
        ip_card.pack(fill="x", padx=1, pady=1)

        ip_inner = tk.Frame(ip_card, bg=T.SURFACE)
        ip_inner.pack(fill="x", padx=14, pady=11)

        left = tk.Frame(ip_inner, bg=T.SURFACE)
        left.pack(side="left", fill="x", expand=True)
        tk.Label(left, text="板子 IP", bg=T.SURFACE, fg=T.TEXT_DIM,
                 font=T.FONT_LBL).pack(anchor="w")
        self.ip_label = tk.Label(left, text="—", bg=T.SURFACE, fg=T.TEXT_FAINT,
                                 font=("Consolas", 26, "bold"), anchor="w")
        self.ip_label.pack(anchor="w")

        right = tk.Frame(ip_inner, bg=T.SURFACE)
        right.pack(side="right")
        self.btn_copy = ttk.Button(right, text="复制 IP", style="TButton",
                                   command=self.on_copy)
        self.btn_copy.pack(side="left", padx=(0, 6))
        self.btn_term = ttk.Button(right, text="连接终端", style="Success.TButton",
                                   command=self.on_terminal)
        self.btn_term.pack(side="left", padx=(0, 6))
        self.btn_term_ext = ttk.Button(right, text="外部终端", style="Ghost.TButton",
                                       command=self.on_open_external_terminal)
        self.btn_term_ext.pack(side="left", padx=(0, 6))
        self.btn_info = ttk.Button(right, text="查看详情", style="Info.TButton",
                                   command=self.on_info)
        self.btn_info.pack(side="left")

        # ── 底部：SSH 终端 / 发现日志（子标签页） ─────────────────────────────
        bottom_shell = tk.Frame(root, bg=T.BORDER_SOFT, bd=0)
        bottom_shell.pack(fill="both", expand=True, padx=10, pady=(0, 7))
        bottom = tk.Frame(bottom_shell, bg=T.SURFACE)
        bottom.pack(fill="both", expand=True, padx=1, pady=1)

        self.sub = ttk.Notebook(bottom)
        self.sub.pack(fill="both", expand=True, padx=2, pady=2)

        term_tab = tk.Frame(self.sub, bg=T.SURFACE)
        log_tab = tk.Frame(self.sub, bg=T.SURFACE)
        self.sub.add(term_tab, text="  SSH 终端  ")
        self.sub.add(log_tab, text="  发现日志  ")

        # ── SSH 终端标签 ─────────────────────────────────────────────────────
        head = tk.Frame(term_tab, bg=T.SURFACE)
        head.pack(fill="x", padx=12, pady=(7, 0))
        bar_t = tk.Frame(head, bg=T.ACCENT, width=3, height=12)
        bar_t.pack(side="left", padx=(0, 7))
        bar_t.pack_propagate(False)
        tk.Label(head, text="SSH 终端", bg=T.SURFACE, fg=T.TEXT,
                 font=T.FONT_LBL_S).pack(side="left")
        tk.Label(head, text="点终端区后直接键入；Ctrl+C 中断，exit 关闭会话",
                 bg=T.SURFACE, fg=T.TEXT_FAINT, font=T.FONT_LBL).pack(side="right")

        # 连接控制行（与上面的发现参数共用同一套用户/密钥/认证设置）
        ctl = tk.Frame(term_tab, bg=T.SURFACE)
        ctl.pack(fill="x", padx=8, pady=(4, 4))

        self.btn_term_connect = ttk.Button(ctl, text="连接终端", style="Success.TButton",
                                           command=self.on_terminal_connect)
        self.btn_term_connect.pack(side="left", padx=(0, 6))
        self.btn_term_disconnect = ttk.Button(ctl, text="断开", style="Danger.TButton",
                                              command=self.on_terminal_disconnect,
                                              state="disabled")
        self.btn_term_disconnect.pack(side="left", padx=(0, 12))

        # ★ 推流服务与 SSH 在一起：服务启动命令直接进这条终端会话。
        #   SSH 未连接时置灰；点击后命令与输出都显示在下方终端里。
        self.btn_stream = ttk.Button(ctl, text="启动推流服务", style="Warn.TButton",
                                     command=self.on_start_stream,
                                     state="disabled")
        self.btn_stream.pack(side="left", padx=(0, 12))
        self.stream_chip = T.make_chip(ctl, "推流未知", width=9, state="off")
        self.stream_chip.pack(side="left", padx=(0, 4))

        self.term_state = tk.StringVar(value="未连接")
        tk.Label(ctl, textvariable=self.term_state, bg=T.SURFACE, fg=T.TEXT_DIM,
                 font=T.FONT_MONO_S, anchor="w").pack(side="left", fill="x",
                                                      expand=True)

        ttk.Button(ctl, text="复制全部", style="Ghost.TButton",
                   command=self.on_term_copy_all).pack(side="right")
        ttk.Button(ctl, text="清屏", style="Ghost.TButton",
                   command=self.on_term_clear).pack(side="right", padx=(0, 6))

        # 快捷命令行：连着就送进会话，没连就单次执行
        cmd_row = tk.Frame(term_tab, bg=T.SURFACE)
        cmd_row.pack(fill="x", padx=8, pady=(0, 4))
        tk.Label(cmd_row, text="快捷命令", bg=T.SURFACE, fg=T.TEXT_DIM,
                 font=T.FONT_LBL).pack(side="left", padx=(0, 6))
        self.cmd_var = tk.StringVar(value="hostname; uname -a; uptime")
        self.cmd_entry = ttk.Entry(cmd_row, textvariable=self.cmd_var, style="TEntry")
        self.cmd_entry.pack(side="left", fill="x", expand=True, padx=(0, 6))
        self.cmd_entry.bind("<Return>", lambda _e: self.on_run_cmd())
        self.btn_run = ttk.Button(cmd_row, text="执行", style="Accent.TButton",
                                  command=self.on_run_cmd)
        self.btn_run.pack(side="left")

        term_body = tk.Frame(term_tab, bg=T.TERM_BG)
        term_body.pack(fill="both", expand=True, padx=8, pady=(0, 7))
        self.terminal = term.TerminalPanel(term_body, on_state=self._on_term_state,
                                           height=9)
        self.terminal.pack(fill="both", expand=True)
        self.terminal.known_hosts = self.known_hosts
        # ★ 反向指针：视觉页启动推流时要拿本页密码框里的 sudo 密码
        #   （vision_page._start_stream_in_session 读 term._board_page.pw_var）。
        #   不挂这个指针时那个查找永远落空，只能退回硬编码默认密码。
        self.terminal._board_page = self

        # ── 发现日志标签 ─────────────────────────────────────────────────────
        log_head = tk.Frame(log_tab, bg=T.SURFACE)
        log_head.pack(fill="x", padx=12, pady=(7, 0))
        bar_l = tk.Frame(log_head, bg=T.VIOLET, width=3, height=12)
        bar_l.pack(side="left", padx=(0, 7))
        bar_l.pack_propagate(False)
        tk.Label(log_head, text="发现日志", bg=T.SURFACE, fg=T.TEXT,
                 font=T.FONT_LBL_S).pack(side="left")
        tk.Label(log_head, text="扫描与核对过程", bg=T.SURFACE, fg=T.TEXT_FAINT,
                 font=T.FONT_LBL).pack(side="right")

        log_row = tk.Frame(log_tab, bg=T.SURFACE)
        log_row.pack(fill="both", expand=True, padx=8, pady=(4, 7))
        log_scroll = ttk.Scrollbar(log_row, orient="vertical")
        self.log_text = tk.Text(log_row, height=9, state="disabled")
        T.style_log_text(self.log_text, height=9)
        log_scroll.configure(command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=log_scroll.set)
        log_scroll.pack(side="right", fill="y")
        self.log_text.pack(fill="both", expand=True)

        self._log_visible = True
        self._compact = None
        self.window.bind("<Configure>", self._on_root_configure, add="+")

    # ── 终端联动 ─────────────────────────────────────────────────────────────

    def _terminal_params(self) -> dict:
        """把本页的发现参数转成终端需要的连接参数。"""
        p = self._params()
        return {
            "host": self.board_ip or self.seed_var.get().strip(),
            "user": p["user"],
            "auth": p["auth"],
            "password": p["password"],
            "key_file": p["key_file"],
            "known_hosts": p["known_hosts"],
            "port": p["port"],
        }

    def _on_term_state(self, text, color):
        self.term_state.set(text)
        closed = ("结束" in text or "断开" in text or "中断" in text)
        if closed:
            self.btn_term_connect.configure(state="normal")
            self.btn_term_disconnect.configure(state="disabled")
        # 推流按钮跟随 SSH 会话可用性：会话在，才能往里发命令
        try:
            self.btn_stream.configure(state="normal" if self.terminal.connected
                                      else "disabled")
        except Exception:
            pass
        # 通知视觉页（其 SSH 门禁每秒轮询，这里只做即时提示，可省）
        if closed:
            self._notify_stream_state()

    def _notify_stream_state(self):
        """把 SSH 会话状态广播出去（视觉页轮询为主，这里是即时信号）。"""
        try:
            vis = getattr(self.window, "vision", None)
            if vis is not None and hasattr(vis, "_sync_ssh_gate"):
                vis._sync_ssh_gate()
        except Exception:
            pass

    def on_start_stream(self):
        """在**当前 SSH 终端会话**里启动板子推流服务（dualstream）。

        ★ 与推流服务「在一起」的实现：命令写进终端 stdin，在板子上执行，
          输出回到同一终端 —— 用户看得见每一步，参数就是本页那套认证。
        板子重启后 dualstream 不会自动跑（除非 enable），现场最常见
        「上电后画面黑」，点这里拉起服务，再去视觉页开双路视频。
        """
        if not getattr(self.terminal, "connected", False):
            self.set_status("先连接 SSH 终端，才能启动推流服务", "warn")
            return
        pw = (self.pw_var.get() or "123456").strip() or "123456"
        cmd = ('echo %s | sudo -S -p "" systemctl start dualstream && '
               'sleep 1 && systemctl is-active dualstream' % pw)
        self.terminal._append("\n$ %s\n" % cmd, plain=True)
        ok = self.terminal._send(cmd.encode("utf-8") + b"\n")
        if ok:
            self.set_status("已在 SSH 会话中执行：systemctl start dualstream"
                            "（输出见终端；服务就绪后去视觉页开双路视频）", "ok")
            T.chip_paint(self.stream_chip, "warn")
            self.stream_chip.configure(text="推流启动中")
            # 15 秒后探测 8090 端口，刷新推流章
            def probe():
                import socket as _s
                host = self.board_ip or self.seed_var.get().strip()
                if not host:
                    return
                s = _s.socket()
                s.settimeout(2)
                try:
                    s.connect((host, 8090))
                    up = True
                except Exception:
                    up = False
                finally:
                    s.close()
                self.q.put(("stream_up" if up else "stream_down", None))
            threading.Timer(15.0, probe).start()
        else:
            self.set_status("写入 SSH 会话失败 —— 会话可能已断开", "err")

    def _paint_stream_chip(self, up: bool):
        try:
            if up:
                T.chip_paint(self.stream_chip, "on")
                self.stream_chip.configure(text="推流运行中")
            else:
                T.chip_paint(self.stream_chip, "err")
                self.stream_chip.configure(text="推流未就绪")
        except Exception:
            pass

    def on_terminal_connect(self):
        """用本页当前的参数连终端。"""
        self.terminal.set_params(self._terminal_params())
        p = self._terminal_params()
        if not p["host"]:
            messagebox.showwarning("还没有板子", "先点「发现板子」，或填写种子地址。",
                                   parent=self.window)
            return
        ok, err = self.terminal.connect(p["host"])
        if not ok:
            messagebox.showwarning("无法连接", err, parent=self.window)
            self.term_state.set(err)
            return
        self.btn_term_connect.configure(state="disabled")
        self.btn_term_disconnect.configure(state="normal")
        self.btn_stream.configure(state="normal")   # SSH 通了 → 推流按钮解锁
        self._notify_stream_state()
        self.sub.select(0)

    def on_terminal_disconnect(self):
        self.terminal.disconnect()
        self.btn_term_connect.configure(state="normal")
        self.btn_term_disconnect.configure(state="disabled")
        self.btn_stream.configure(state="disabled")   # 会话没了 → 推流按钮锁回
        T.chip_paint(self.stream_chip, "off")
        self.stream_chip.configure(text="推流未知")

    def on_term_copy_all(self):
        n = self.terminal.copy_all()
        self.term_state.set("已复制 %d 字符" % n)

    def on_term_clear(self):
        self.terminal.clear()

    def _on_root_configure(self, event):
        """矮窗口时收起快捷命令行，把空间让给终端。只改显隐，不动逻辑。"""
        if event.widget is not self.window:
            return
        try:
            height = self.window.winfo_height()
        except Exception:
            return
        compact = height < 820
        if compact == self._compact:
            return
        self._compact = compact
        self._log_visible = not compact
        try:
            if compact:
                self.cmd_entry.master.pack_forget()
            else:
                self.cmd_entry.master.pack(fill="x", padx=8, pady=(0, 4),
                                           before=self.terminal.master)
        except Exception:
            pass

    # ── 小工具 ───────────────────────────────────────────────────────────────

    def log(self, msg: str) -> None:
        self.log_text.configure(state="normal")
        self.log_text.insert("end", "%s %s\n" % (time.strftime("[%H:%M:%S]"), msg))
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > 800:
            self.log_text.delete("1.0", "%d.0" % (lines - 800))
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def emit(self, msg: str) -> None:
        self.q.put(("log", msg))

    def _out(self, text: str) -> None:
        """命令输出统一写进终端面板，用户不用在两处看结果。"""
        try:
            self.terminal._append(text)
        except Exception:
            pass

    def set_status(self, text: str, level: str = "dim") -> None:
        color = {"ok": T.SUCCESS, "err": T.DANGER, "warn": T.WARNING,
                 "busy": T.ACCENT, "dim": T.TEXT_DIM}.get(level, T.TEXT_DIM)
        self.status.configure(text=text, fg=color)

    def _params(self):
        try:
            port = int(self.port_var.get().strip() or DEFAULT_PORT)
        except ValueError:
            port = DEFAULT_PORT
        seeds = [s.strip() for s in re.split(r"[,;\s]+", self.seed_var.get()) if s.strip()]
        auth = self.auth_var.get()
        return {
            "user": self.user_var.get().strip() or DEFAULT_USER,
            "key_file": self.key_var.get().strip(),
            "known_hosts": self.known_hosts,
            "keyword": self.keyword_var.get().strip() or DEFAULT_HOST_KEYWORD,
            "port": port,
            "seeds": seeds,
            "auth": auth,
            "password": self.pw_var.get() if auth == "password" else None,
        }

    def _on_auth_change(self):
        """切到密码模式时把密钥框置灰，反之亦然。只改可用性，不改取值。"""
        password_mode = self.auth_var.get() == "password"
        state = "normal" if password_mode else "disabled"
        for w in (self.pw_entry,):
            try:
                w.configure(state=state)
            except Exception:
                pass
        try:
            self.key_var.set(self.key_var.get())  # 保持取值
        except Exception:
            pass

    def _on_toggle_pw(self):
        try:
            self.pw_entry.configure(show="" if self.show_pw_var.get() else "*")
        except Exception:
            pass

    def _set_busy(self, busy: bool) -> None:
        self.busy = busy
        state = "disabled" if busy else "normal"
        for w in (self.btn_find, self.btn_run, self.btn_info, self.btn_term, self.btn_copy):
            try:
                w.configure(state=state)
            except Exception:
                pass
        self.btn_stop.configure(state="normal" if busy else "disabled")
        if busy:
            self.progress.pack(side="left", padx=(0, 12))
            self.progress.start(12)
        else:
            self.progress.stop()
            self.progress.pack_forget()

    # ── 发现 ─────────────────────────────────────────────────────────────────

    def on_find(self) -> None:
        if self.busy:
            return
        p = self._params()
        if p["auth"] == "key" and not os.path.isfile(p["key_file"]):
            messagebox.showwarning(
                "密钥不存在",
                "找不到私钥：\n%s\n\n"
                "板子若没装公钥（比如刚重装系统），请切到「密码」认证方式登录一次，再补公钥。"
                % p["key_file"],
                parent=self.window)
        if p["auth"] == "password" and not p["password"]:
            messagebox.showwarning("缺少密码", "密码模式下需要填写密码。", parent=self.window)
            return
        if find_ssh() is None:
            messagebox.showerror("缺少 ssh",
                                 "未找到 ssh.exe。请启用 Windows「OpenSSH 客户端」功能。",
                                 parent=self.window)
            return

        self.board_ip = ""
        self.scanned = []
        self.ip_label.configure(text="扫描中…", fg=T.TEXT_DIM)
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")
        self.log("开始发现：用户=%s 关键字=%s 端口=%d 认证=%s"
                 % (p["user"], p["keyword"], p["port"],
                    "公钥" if p["auth"] == "key" else "密码"))
        self.set_status("正在扫描…", "busy")
        self._set_busy(True)
        self.stop_flag.clear()

        def work():
            try:
                ip, scanned = discover(
                    p["user"], key_file=p["key_file"], known_hosts=p["known_hosts"],
                    keyword=p["keyword"], port=p["port"], seeds=p["seeds"],
                    emit=self.emit, stop=self.stop_flag.is_set,
                    auth=p["auth"], password=p["password"])
                self.q.put(("found", ip, scanned))
            except Exception as exc:
                self.q.put(("log", "[x] 异常: %s: %s" % (type(exc).__name__, exc)))
                self.q.put(("found", None, []))

        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    def on_stop(self) -> None:
        if self.busy:
            self.stop_flag.set()
            self.set_status("正在停止…", "warn")
            self.log("[*] 已请求停止")

    def on_copy(self) -> None:
        if not self.board_ip:
            self.set_status("还没有找到板子", "warn")
            return
        try:
            self.window.clipboard_clear()
            self.window.clipboard_append(self.board_ip)
            self.set_status("已复制到剪贴板：%s" % self.board_ip, "ok")
        except Exception as exc:
            self.set_status("复制失败：%s" % exc, "err")

    def on_terminal(self) -> None:
        """按钮：直接连上内嵌终端（原来是开一个系统 cmd 窗口，现在并进来了）。"""
        if not self.board_ip:
            self.set_status("先点「发现板子」", "warn")
            return
        self.on_terminal_connect()

    def on_open_external_terminal(self) -> None:
        """另开一个系统 cmd 窗口 —— 需要跑 vim/top 这类全屏程序时用。"""
        if not self.board_ip:
            self.set_status("先点「发现板子」", "warn")
            return
        exe = find_ssh()
        if not exe:
            self.set_status("未找到 ssh.exe", "err")
            return
        p = self._params()
        opts = [exe,
                "-o", "StrictHostKeyChecking=accept-new",
                "-o", "UserKnownHostsFile=%s" % p["known_hosts"]]
        if p["auth"] == "key":
            opts += ["-i", p["key_file"]]
        inner = " ".join('"%s"' % o if " " in o else o for o in opts)
        inner += " %s@%s" % (p["user"], self.board_ip)
        try:
            subprocess.Popen('cmd.exe /k %s' % inner,
                             creationflags=getattr(subprocess, "CREATE_NEW_CONSOLE", 0))
            hint = "" if p["auth"] == "key" else "（密码模式：终端里会提示输入密码）"
            self.set_status("已打开外部 SSH 终端：%s %s" % (self.board_ip, hint), "ok")
        except Exception as exc:
            self.set_status("打开终端失败：%s" % exc, "err")

    def on_info(self) -> None:
        if not self.board_ip:
            self.set_status("先点「发现板子」", "warn")
            return
        if self.busy:
            return
        p = self._params()
        self._set_busy(True)
        self.set_status("正在读取板子详情…", "busy")
        self._out("\n=== 板子详情 %s ===\n" % self.board_ip)

        def work():
            rc, out, err = ssh_run(self.board_ip, p["user"], INFO_CMD,
                                   key_file=p["key_file"], known_hosts=p["known_hosts"],
                                   port=p["port"], timeout=20,
                                   auth=p["auth"], password=p["password"])
            self.q.put(("cmd_done", rc, out, err))

        threading.Thread(target=work, daemon=True).start()

    def on_run_cmd(self) -> None:
        if self.busy:
            return
        if not self.board_ip:
            self.set_status("先点「发现板子」", "warn")
            return
        cmd = self.cmd_var.get().strip()
        if not cmd:
            return
        p = self._params()
        self._set_busy(True)
        self.set_status("正在执行…", "busy")
        self._out("\n$ %s\n" % cmd)

        def work():
            rc, out, err = ssh_run(self.board_ip, p["user"], cmd,
                                   key_file=p["key_file"], known_hosts=p["known_hosts"],
                                   port=p["port"], timeout=40,
                                   auth=p["auth"], password=p["password"])
            self.q.put(("cmd_done", rc, out, err))

        threading.Thread(target=work, daemon=True).start()

    # ── 轮询 ─────────────────────────────────────────────────────────────────

    def poll(self) -> None:
        if self.closed:
            return
        while True:
            try:
                msg = self.q.get_nowait()
            except queue.Empty:
                break
            kind = msg[0]
            if kind == "log":
                self.log(msg[1])
            elif kind == "found":
                _ip, scanned = msg[1], msg[2]
                self.scanned = scanned
                self._set_busy(False)
                if _ip:
                    self.board_ip = _ip
                    self.ip_label.configure(text=_ip, fg=T.ACCENT)
                    detail = "已找到（扫过 %s）" % "、".join(p + "0/24" for p in scanned) \
                        if scanned else "已找到"
                    self.set_status(detail, "ok")
                else:
                    self.ip_label.configure(text="未找到", fg=T.DANGER)
                    self.set_status("没找到板子 —— 热点开了吗？板子开机了吗？", "err")
                    self.log("[x] 没找到 R1 板子")
            elif kind == "cmd_done":
                rc, out, err = msg[1], msg[2], msg[3]
                if out.strip():
                    self._out(out.rstrip() + "\n")
                if err.strip():
                    self._out("[stderr] " + err.rstrip() + "\n")
                self._out("[退出码 %s]\n" % rc)
                self._set_busy(False)
                self.set_status("命令完成（rc=%s）" % rc, "ok" if rc == 0 else "warn")
            elif kind == "stream_up":
                self._paint_stream_chip(True)
                self.log("[+] 推流端口 8090 已就绪，可以去视觉页开双路视频")
            elif kind == "stream_down":
                self._paint_stream_chip(False)
                self.log("[!] 15 秒后推流端口仍未就绪：查终端输出 / journalctl -u dualstream")
        self.after_id = self.root.after(100, self.poll)

    def restyle(self) -> None:
        """主题热切换后重刷本页的 tk 原生控件与终端配色。只改外观。"""
        try:
            T.restyle_legacy_widgets(self.root)
            T.style_log_text(self.log_text, height=int(self.log_text.cget('height')))
            self.terminal.restyle()
        except Exception:
            pass

    def shutdown(self) -> None:
        if self.closed:
            return
        self.closed = True
        self.stop_flag.set()
        try:
            self.terminal.shutdown()
        except Exception:
            pass
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None

    def close(self) -> None:
        self.shutdown()
        self.window.destroy()


# ── 自检（离线，不碰网络） ───────────────────────────────────────────────────

def run_selftest() -> None:
    # ipconfig 解析：多网卡 + 中文段落头 + 混杂条目
    sample = """
Windows IP 配置

以太网适配器 vEthernet (Default Switch):

   连接特定的 DNS 后缀 . . . . . . . :
   IPv4 地址 . . . . . . . . . . . . : 172.24.48.1
   子网掩码  . . . . . . . . . . . . : 255.255.240.0

无线局域网适配器 WLAN:

   连接特定的 DNS 后缀 . . . . . . . :
   IPv4 地址 . . . . . . . . . . . . : 10.33.211.137
   子网掩码  . . . . . . . . . . . . : 255.255.255.0
   默认网关. . . . . . . . . . . . . : 10.33.211.1

以太网适配器 蓝牙网络连接:

   IPv4 地址 . . . . . . . . . . . . : 169.254.10.20
"""
    sections = parse_ipconfig(sample)
    assert [n for n, _ in sections] == ["以太网适配器 vEthernet (Default Switch)",
                                        "无线局域网适配器 WLAN",
                                        "以太网适配器 蓝牙网络连接"], sections
    assert sections[1][1] == ["10.33.211.137"], sections[1]
    assert subnet_prefix("10.33.211.137") == "10.33.211."
    assert subnet_prefix("bad") is None

    assert usable("10.33.211.46") is True
    assert usable("127.0.0.1") is False
    assert usable("169.254.1.1") is False
    assert usable("172.24.48.1") is False

    # ssh 参数拼装
    args = build_ssh_args("10.33.211.46", "youyeetoo", "hostname",
                          key_file="K", known_hosts="KH")
    assert args[-2] == "youyeetoo@10.33.211.46", args
    assert args[-1] == "hostname", args
    assert "BatchMode=yes" in args and "IdentitiesOnly=yes" in args
    assert "UserKnownHostsFile=KH" in args and "-i" in args and "K" in args

    args2 = build_ssh_args("1.2.3.4", "u", "", key_file="K", known_hosts="KH", port=2222)
    assert args2[-1] == "u@1.2.3.4", args2
    assert "-p" in args2 and "2222" in args2

    # 密码模式：必须关掉 BatchMode、禁用公钥、不带 -i
    args3 = build_ssh_args("1.2.3.4", "u", "hostname", key_file="K",
                           known_hosts="KH", auth="password")
    assert "BatchMode=no" in args3, args3
    assert "BatchMode=yes" not in args3, args3
    assert "PubkeyAuthentication=no" in args3, args3
    assert "-i" not in args3, args3
    assert "PreferredAuthentications=password,keyboard-interactive" in args3, args3

    # askpass 助手：只含环境变量引用，不含明文密码
    helper = askpass_helper()
    assert os.path.isfile(helper), helper
    with open(helper, "r", encoding="ascii") as fh:
        body = fh.read()
    assert "UNIFIED_UPPER_SSH_PW" in body, body
    assert not DEFAULT_PASSWORD or DEFAULT_PASSWORD not in body, "askpass 助手不应含明文密码"

    # 地址排序
    got = sorted(["10.0.0.100", "10.0.0.9", "10.0.0.20"],
                 key=lambda a: [int(x) for x in a.split(".")])
    assert got == ["10.0.0.9", "10.0.0.20", "10.0.0.100"], got

    assert find_ssh() is not None, "未找到 ssh.exe"
    print("selftest ok: ipconfig parse / prefix / ssh args (key+password) / "
          "askpass / ip sort / ssh.exe")


def main():
    if "--selftest" in sys.argv:
        run_selftest()
        return
    root = tk.Tk()
    app = App(root)
    root.protocol("WM_DELETE_WINDOW", app.close)
    root.mainloop()


if __name__ == "__main__":
    main()
