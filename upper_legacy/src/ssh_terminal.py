# -*- coding: utf-8 -*-
"""内嵌 SSH 终端组件。

用系统自带 ``ssh.exe`` 加 ``-tt`` 强制分配伪终端，通过管道驱动一个**真交互式**
shell 会话（不是一条命令一个进程）。输出经 ANSI 解析后用 Tk Text 的 tag 上色。

为什么不用 paramiko：本机没装，而 Windows OpenSSH 的 ``-tt`` + 管道已验证可用
（见 ``probe_ssh_term.py``），且零额外依赖。

本模块提供两个层次：

* ``TerminalPanel`` —— 纯终端面板（显示区 + 键盘转发 + 连接/断开），
  可嵌进任何页面。连接参数由外部通过 ``set_params`` 提供，
  这样「R1 板子查找」页可以直接复用自己那套用户/密钥/认证设置。
* ``App`` —— 独立运行时的完整窗口（连接条 + 面板），便于单独调试。

只做「起 ssh 进程 / 转发键盘 / 解析输出」，不含任何业务协议逻辑。
"""

from __future__ import annotations

import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

_here = Path(__file__).resolve().parent
if str(_here) not in sys.path:
    sys.path.insert(0, str(_here))

import ui_theme as T

DEFAULT_USER = "youyeetoo"
DEFAULT_PASSWORD = ""
DEFAULT_PORT = 22

SCROLLBACK_LINES = 4000


def find_ssh() -> str | None:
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
    local = os.environ.get("LOCALAPPDATA")
    base = Path(local) / "UnifiedUpper" if local else Path(__file__).resolve().parent
    try:
        base.mkdir(parents=True, exist_ok=True)
        return base
    except Exception:
        return Path(__file__).resolve().parent


def build_term_args(host, user, *, key_file, known_hosts, port=DEFAULT_PORT,
                    auth="key"):
    """拼 ``ssh -tt`` 参数。单独抽出来便于离线自检。"""
    args = [
        "-tt",
        "-o", "StrictHostKeyChecking=accept-new",
        "-o", "UserKnownHostsFile=%s" % known_hosts,
        "-o", "ConnectTimeout=8",
    ]
    if auth == "password":
        args += [
            "-o", "BatchMode=no",
            "-o", "PubkeyAuthentication=no",
            "-o", "PreferredAuthentications=password,keyboard-interactive",
            "-o", "NumberOfPasswordPrompts=1",
        ]
    else:
        args += ["-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes"]
        if key_file:
            args += ["-i", key_file]
    if port and port != DEFAULT_PORT:
        args += ["-p", str(port)]
    args.append("%s@%s" % (user, host))
    return args


def askpass_helper(state: Path | None = None) -> str:
    """密码经环境变量传递的 askpass 助手（密码不落盘）。"""
    base = state or state_dir()
    helper = base / "askpass.cmd"
    body = "@echo off\r\necho %UNIFIED_UPPER_SSH_PW%\r\n"
    try:
        if not helper.is_file() or helper.read_text(encoding="ascii", errors="replace") != body:
            helper.write_text(body, encoding="ascii")
    except Exception:
        import tempfile
        helper = Path(tempfile.gettempdir()) / "unified_upper_askpass.cmd"
        helper.write_text(body, encoding="ascii")
    return str(helper)


# ── ANSI 解析 ────────────────────────────────────────────────────────────────

CSI_RE = re.compile(rb'\x1b\[([0-9;?]*)([A-Za-z])')
OSC_RE = re.compile(rb'\x1b\][^\x07\x1b]*(?:\x07|\x1b\\)')


def parse_ansi(data: bytes):
    """把字节流切成 ``[(text, style_dict), ...]``。"""
    out = []
    buf = bytearray()
    style = {}
    i = 0
    n = len(data)

    def flush():
        if buf:
            text = buf.decode("utf-8", "replace")
            text = text.replace("\r\n", "\n").replace("\r", "")
            if text:
                out.append((text, dict(style)))
            buf.clear()

    while i < n:
        byte = data[i]
        if byte == 0x1B and i + 1 < n:
            nxt = data[i + 1]
            if nxt == 0x5B:
                m = CSI_RE.match(data, i)
                if m:
                    flush()
                    params, final = m.group(1).decode("ascii", "ignore"), m.group(2)
                    if final == b'm':
                        _apply_sgr(params, style)
                    i = m.end()
                    continue
                i += 2
                continue
            if nxt == 0x5D:
                m = OSC_RE.match(data, i)
                if m:
                    flush()
                    i = m.end()
                    continue
                i += 2
                continue
            flush()
            i += 2
            continue
        buf.append(byte)
        i += 1
    flush()
    return out


def _apply_sgr(params: str, style: dict) -> None:
    if params in ("", "0"):
        style.clear()
        return
    codes = [int(p) if p.isdigit() else 0 for p in params.split(";")]
    idx = 0
    while idx < len(codes):
        c = codes[idx]
        if c == 0:
            style.clear()
        elif c == 1:
            style["bold"] = True
        elif c == 2:
            style["dim"] = True
        elif c == 4:
            style["underline"] = True
        elif c == 7:
            style["reverse"] = True
        elif c == 22:
            style.pop("bold", None)
            style.pop("dim", None)
        elif c == 24:
            style.pop("underline", None)
        elif c == 27:
            style.pop("reverse", None)
        elif 30 <= c <= 37:
            style["fg_idx"] = c - 30
        elif c == 39:
            style.pop("fg_idx", None)
        elif 90 <= c <= 97:
            style["fg_idx"] = c - 90 + 8
        elif c == 38 and idx + 2 < len(codes) and codes[idx + 1] == 5:
            style["fg_idx"] = codes[idx + 2]
            idx += 2
        elif c == 38 and idx + 4 < len(codes) and codes[idx + 1] == 2:
            style["fg_rgb"] = (codes[idx + 2], codes[idx + 3], codes[idx + 4])
            idx += 4
        idx += 1


def style_to_tag(style: dict) -> str:
    parts = []
    if "fg_rgb" in style:
        parts.append("rgb%02x%02x%02x" % style["fg_rgb"])
    elif "fg_idx" in style:
        parts.append("i%d" % style["fg_idx"])
    if style.get("bold"):
        parts.append("b")
    if style.get("underline"):
        parts.append("u")
    if style.get("dim"):
        parts.append("d")
    if style.get("reverse"):
        parts.append("r")
    return "ansi_" + ("_".join(parts) if parts else "plain")


# ── 终端面板 ─────────────────────────────────────────────────────────────────

class TerminalPanel(tk.Frame):
    """可嵌入的终端面板：显示区 + 键盘转发 + 连接管理。

    连接参数由 ``set_params(dict)`` 提供，键：
    host / user / auth / password / key_file / known_hosts / port
    """

    def __init__(self, parent, *, on_state=None, height=10):
        super().__init__(parent, bg=T.TERM_BG, bd=0)
        self._on_state = on_state          # 状态变化回调（给宿主页更新状态行）
        self.proc = None
        self.q: queue.Queue = queue.Queue()
        self.connected = False
        self.closed = False
        self.params = {}
        self._tag_cache = {}
        self.after_id = None
        self.known_hosts = str(state_dir() / "known_hosts")
        self._build(height)
        self.after_id = self.after(60, self._poll)

    def _build(self, height):
        body = tk.Frame(self, bg=T.TERM_BG)
        body.pack(fill="both", expand=True)
        scroll = ttk.Scrollbar(body, orient="vertical")
        self.text = tk.Text(body, bg=T.TERM_BG, fg=T.TERM_FG,
                            insertbackground=T.TERM_CURSOR,
                            selectbackground=T.TERM_SEL,
                            selectforeground=T.TERM_FG,
                            font=T.FONT_MONO_S, relief="flat",
                            highlightthickness=0, bd=0,
                            padx=8, pady=6, wrap="char",
                            height=height, undo=False)
        scroll.configure(command=self.text.yview)
        self.text.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.text.pack(fill="both", expand=True)
        self._install_tags()

        self.text.bind("<KeyPress>", self.on_key)
        self.text.bind("<<Paste>>", self.on_paste)
        self.text.bind("<Control-v>", self.on_paste)
        self.text.bind("<Button-3>", self._popup)
        self.text.bind("<Control-plus>", lambda _e: self._bump_font(1))
        self.text.bind("<Control-minus>", lambda _e: self._bump_font(-1))
        self.text.bind("<Control-MouseWheel>",
                       lambda e: self._bump_font(1 if e.delta > 0 else -1))

    def _install_tags(self):
        self._tag_cache.clear()
        ansi = T.TERM_ANSI
        for i in range(16):
            name = "ansi_i%d" % i
            self.text.tag_configure(name, foreground=ansi[i])
            self._tag_cache[name] = 1
        self.text.tag_configure("ansi_b", font=(T.MONO_FAMILY, 9, "bold"))
        self.text.tag_configure("ansi_u", underline=True)
        self.text.tag_configure("ansi_d", foreground=T.TEXT_DIM)
        self.text.tag_configure("ansi_plain", foreground=T.TERM_FG)
        self._tag_cache.update({"ansi_b": 1, "ansi_u": 1, "ansi_d": 1,
                                "ansi_plain": 1})

    def _tag_for(self, style: dict) -> list:
        tags = []
        if "fg_rgb" in style:
            r, g, b = style["fg_rgb"]
            name = "rgb%02x%02x%02x" % (r, g, b)
            if name not in self._tag_cache:
                self.text.tag_configure(name, foreground="#%02x%02x%02x" % (r, g, b))
                self._tag_cache[name] = 1
            tags.append(name)
        elif "fg_idx" in style:
            tags.append("ansi_i%d" % (style["fg_idx"] % 16))
        else:
            tags.append("ansi_plain")
        if style.get("bold"):
            tags.append("ansi_b")
        if style.get("underline"):
            tags.append("ansi_u")
        if style.get("dim"):
            tags.append("ansi_d")
        return tags

    # ── 参数与状态 ───────────────────────────────────────────────────────────

    def set_params(self, params: dict):
        """设置连接参数（由宿主页提供）。"""
        self.params = dict(params or {})

    def _state(self, text, color=None):
        if self._on_state:
            try:
                self._on_state(text, color)
            except Exception:
                pass

    def set_enabled(self, enabled: bool):
        """宿主页在参数不合法时可以禁用输入。"""
        try:
            self.text.configure(state="normal" if enabled else "disabled")
        except Exception:
            pass

    # ── 连接 ─────────────────────────────────────────────────────────────────

    def connect(self, host, user=None, *, auth=None, password=None,
                key_file=None, port=None):
        """建立会话。返回 (ok, 错误信息)。"""
        if self.connected:
            return True, ""
        p = dict(self.params)
        host = (host or p.get("host") or "").strip()
        user = (user or p.get("user") or DEFAULT_USER).strip()
        auth = auth or p.get("auth") or "key"
        password = password if password is not None else p.get("password")
        key_file = key_file or p.get("key_file") or default_key_file()
        known_hosts = p.get("known_hosts") or self.known_hosts
        port = port or p.get("port") or DEFAULT_PORT

        if not host:
            return False, "请先发现板子或填写 IP"
        if auth == "password" and not password:
            return False, "密码模式下需要填写密码"
        exe = find_ssh()
        if not exe:
            return False, "未找到 ssh.exe（请启用 Windows OpenSSH 客户端）"

        args = build_term_args(host, user, key_file=key_file,
                               known_hosts=known_hosts, port=port, auth=auth)
        env = dict(os.environ)
        if auth == "password":
            env["SSH_ASKPASS"] = askpass_helper()
            env["SSH_ASKPASS_REQUIRE"] = "force"
            env["DISPLAY"] = ":0"
            env["UNIFIED_UPPER_SSH_PW"] = password

        self._append("正在连接 %s@%s ...\n" % (user, host), plain=True)
        try:
            self.proc = subprocess.Popen(
                [exe] + args,
                stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, bufsize=0, env=env,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        except Exception as exc:
            return False, "启动 ssh 失败：%s" % exc

        self.connected = True
        self._state("连接中…", T.WARNING)
        threading.Thread(target=self._read_loop, args=(self.proc,),
                         daemon=True).start()
        self.text.focus_set()
        return True, ""

    def _read_loop(self, proc):
        try:
            while True:
                data = proc.stdout.read(4096)
                if not data:
                    break
                self.q.put(("data", data))
        except Exception as exc:
            self.q.put(("note", "读取异常：%s" % exc))
        finally:
            try:
                code = proc.wait(timeout=2)
            except Exception:
                code = None
            self.q.put(("closed", code))

    def disconnect(self, note="已断开"):
        proc, self.proc = self.proc, None
        if proc is not None:
            try:
                if proc.stdin:
                    proc.stdin.write(b"exit\n")
                    proc.stdin.flush()
            except Exception:
                pass
            time.sleep(0.15)
            try:
                proc.terminate()
            except Exception:
                pass
        self._mark_closed(note)

    def _mark_closed(self, note):
        if self.connected:
            self._append("\n[%s]\n" % note, plain=True)
        self.connected = False
        self._state(note, None)

    # ── 输出 ─────────────────────────────────────────────────────────────────

    def _append(self, text: str, plain: bool = False, tags=None):
        try:
            self.text.configure(state="normal")
            self.text.insert("end", text, tags or (("ansi_plain",) if plain else ()))
            self._trim()
            self.text.see("end")
            self.text.configure(state="disabled")
        except Exception:
            pass

    def _trim(self):
        try:
            lines = int(self.text.index("end-1c").split(".")[0])
            if lines > SCROLLBACK_LINES:
                self.text.delete("1.0", "%d.0" % (lines - SCROLLBACK_LINES))
        except Exception:
            pass

    def _poll(self):
        if self.closed:
            return
        wrote = False
        while True:
            try:
                msg = self.q.get_nowait()
            except queue.Empty:
                break
            kind = msg[0]
            if kind == "data":
                self._feed(msg[1])
                wrote = True
            elif kind == "note":
                self._append("[%s]\n" % msg[1], plain=True)
                wrote = True
            elif kind == "closed":
                code = msg[1]
                self._mark_closed("会话已结束" + ("" if code in (0, None)
                                              else "（退出码 %s）" % code))
                wrote = True
        if wrote:
            try:
                self.text.see("end")
            except Exception:
                pass
        try:
            self.after_id = self.after(60, self._poll)
        except Exception:
            pass

    def _feed(self, data: bytes):
        try:
            self.text.configure(state="normal")
            for text, style in parse_ansi(data):
                if not text:
                    continue
                self.text.insert("end", text, tuple(self._tag_for(style)))
            self._trim()
            self.text.see("end")
            self.text.configure(state="disabled")
        except Exception:
            pass

    # ── 输入 ─────────────────────────────────────────────────────────────────

    def _send(self, data: bytes):
        proc = self.proc
        if proc is None or proc.stdin is None:
            return False
        try:
            proc.stdin.write(data)
            proc.stdin.flush()
            return True
        except Exception as exc:
            self._append("\n[写入失败：%s]\n" % exc, plain=True)
            self._mark_closed("连接中断")
            return False

    def on_key(self, event):
        if not self.connected:
            if event.state & 0x0004 and event.keysym.lower() in ("c", "a"):
                return None
            return "break"

        keysym = event.keysym
        state = event.state
        ctrl = bool(state & 0x0004)

        if ctrl and keysym.lower() == "c":
            if self.text.tag_ranges("sel"):
                return None
            self._send(b"\x03")
            return "break"
        if ctrl and keysym.lower() == "v":
            return self.on_paste(event)
        if ctrl and keysym.lower() == "a":
            return None
        if ctrl and keysym.lower() in ("plus", "equal"):
            self._bump_font(1)
            return "break"
        if ctrl and keysym.lower() == "minus":
            self._bump_font(-1)
            return "break"

        simple = {
            "Return": b"\r", "KP_Enter": b"\r", "BackSpace": b"\x7f",
            "Tab": b"\t", "ISO_Left_Tab": b"\x1b[Z", "Escape": b"\x1b",
            "Up": b"\x1b[A", "Down": b"\x1b[B", "Right": b"\x1b[C", "Left": b"\x1b[D",
            "Home": b"\x1b[H", "End": b"\x1b[F",
            "Prior": b"\x1b[5~", "Next": b"\x1b[6~",
            "Insert": b"\x1b[2~", "Delete": b"\x1b[3~",
            "F1": b"\x1bOP", "F2": b"\x1bOQ", "F3": b"\x1bOR", "F4": b"\x1bOS",
            "F5": b"\x1b[15~", "F6": b"\x1b[17~", "F7": b"\x1b[18~", "F8": b"\x1b[19~",
            "F9": b"\x1b[20~", "F10": b"\x1b[21~", "F11": b"\x1b[23~", "F12": b"\x1b[24~",
        }
        if keysym in simple:
            self._send(simple[keysym])
            return "break"

        if ctrl and len(keysym) == 1 and keysym.isalpha():
            self._send(bytes([ord(keysym.lower()) - 96]))
            return "break"

        char = event.char
        if char:
            self._send(char.encode("utf-8", "replace"))
        return "break"

    def on_paste(self, _event=None):
        try:
            data = self.text.winfo_toplevel().clipboard_get()
        except Exception:
            return "break"
        if data:
            data = data.replace("\r\n", "\r").replace("\n", "\r")
            self._send(data.encode("utf-8", "replace"))
        return "break"

    def _bump_font(self, delta):
        try:
            fam, size = T.FONT_MONO_S[0], T.FONT_MONO_S[1]
            new = max(6, min(28, size + delta))
            self.text.configure(font=(fam, new))
            self.text.tag_configure("ansi_b", font=(fam, new, "bold"))
        except Exception:
            pass

    def _popup(self, event):
        menu = tk.Menu(self.winfo_toplevel(), tearoff=0)
        menu.add_command(label="复制", command=self.copy_selection)
        menu.add_command(label="粘贴", command=self.on_paste)
        menu.add_separator()
        menu.add_command(label="清屏", command=self.clear)
        menu.add_command(label="复制全部", command=self.copy_all)
        try:
            menu.tk_popup(event.x_root, event.y_root)
        finally:
            menu.grab_release()
        return "break"

    def copy_selection(self):
        try:
            if self.text.tag_ranges("sel"):
                top = self.text.winfo_toplevel()
                top.clipboard_clear()
                top.clipboard_append(self.text.get("sel.first", "sel.last"))
        except Exception:
            pass

    def clear(self):
        try:
            self.text.configure(state="normal")
            self.text.delete("1.0", "end")
            self.text.configure(state="disabled")
        except Exception:
            pass

    def copy_all(self):
        try:
            data = self.text.get("1.0", "end-1c")
            top = self.text.winfo_toplevel()
            top.clipboard_clear()
            top.clipboard_append(data)
            return len(data)
        except Exception:
            return 0

    # ── 主题 ─────────────────────────────────────────────────────────────────

    def restyle(self):
        try:
            self.configure(bg=T.TERM_BG)
            self.text.configure(bg=T.TERM_BG, fg=T.TERM_FG,
                                insertbackground=T.TERM_CURSOR,
                                selectbackground=T.TERM_SEL,
                                selectforeground=T.TERM_FG)
            self._install_tags()
        except Exception:
            pass

    def shutdown(self):
        if self.closed:
            return
        self.closed = True
        if self.after_id is not None:
            try:
                self.after_cancel(self.after_id)
            except Exception:
                pass
            self.after_id = None
        proc, self.proc = self.proc, None
        if proc is not None:
            try:
                proc.terminate()
            except Exception:
                pass


# ── 独立运行时的窗口 ─────────────────────────────────────────────────────────

class App:
    """独立运行：连接条 + 终端面板。嵌进别的页面时用 TerminalPanel 即可。"""

    def __init__(self, root, *, embedded=False):
        self.root = root
        self.window = root.winfo_toplevel()
        self.closed = False
        self._embedded = embedded

        if not embedded:
            self.window.title("SSH 终端")
            self.window.geometry("1180x760")
            self.window.minsize(760, 480)
            T.dpi_aware()
            T.apply_theme(self.window)

        self.known_hosts = str(state_dir() / "known_hosts")
        self._build_ui()

    def _build_ui(self):
        root = self.root

        shell = tk.Frame(root, bg=T.BORDER_SOFT, bd=0)
        shell.pack(fill="x", padx=10, pady=(8, 5))
        bar = tk.Frame(shell, bg=T.SURFACE)
        bar.pack(fill="x", padx=1, pady=1)

        inner = tk.Frame(bar, bg=T.SURFACE)
        inner.pack(fill="x", padx=14, pady=(9, 3))

        def label(text):
            tk.Label(inner, text=text, bg=T.SURFACE, fg=T.TEXT_DIM,
                     font=T.FONT_LBL).pack(side="left", padx=(0, 6))

        label("主机")
        self.host_var = tk.StringVar(value="")
        ttk.Entry(inner, textvariable=self.host_var, width=16,
                  style="TEntry").pack(side="left", padx=(0, 14))
        label("用户")
        self.user_var = tk.StringVar(value=DEFAULT_USER)
        ttk.Entry(inner, textvariable=self.user_var, width=12,
                  style="TEntry").pack(side="left", padx=(0, 14))

        self.auth_var = tk.StringVar(value="key")
        tk.Label(inner, text="认证", bg=T.SURFACE, fg=T.TEXT_DIM,
                 font=T.FONT_LBL).pack(side="left", padx=(0, 5))
        for text, val in (("公钥", "key"), ("密码", "password")):
            ttk.Radiobutton(inner, text=text, value=val, variable=self.auth_var,
                            command=self._on_auth_change).pack(side="left", padx=(0, 8))

        self.pw_var = tk.StringVar(value=DEFAULT_PASSWORD)
        self.pw_entry = ttk.Entry(inner, textvariable=self.pw_var, width=12,
                                  style="TEntry", show="*")
        self.pw_entry.pack(side="left", padx=(0, 14))

        self.btn_connect = ttk.Button(inner, text="连接", style="Accent.TButton",
                                      command=self.on_connect)
        self.btn_connect.pack(side="left", padx=(0, 6))
        self.btn_disconnect = ttk.Button(inner, text="断开", style="Danger.TButton",
                                         command=self.on_disconnect, state="disabled")
        self.btn_disconnect.pack(side="left", padx=(0, 14))

        status_line = tk.Frame(bar, bg=T.SURFACE)
        status_line.pack(fill="x", padx=14, pady=(2, 8))
        self.status_dot = tk.Canvas(status_line, width=16, height=16,
                                    bg=T.SURFACE, highlightthickness=0, bd=0)
        self.status_dot.pack(side="left", padx=(0, 7))
        self.status_dot.create_oval(1, 1, 15, 15, fill="", outline=T.BORDER_HI,
                                    width=1)
        self._dot_id = self.status_dot.create_oval(4, 4, 12, 12,
                                                   fill=T.TEXT_GHOST, outline="")
        self.state = tk.StringVar(value="未连接")
        tk.Label(status_line, textvariable=self.state, bg=T.SURFACE, fg=T.TEXT,
                 font=T.FONT_STATUS, anchor="w").pack(side="left", fill="x", expand=True)

        ttk.Button(status_line, text="复制全部", style="Ghost.TButton",
                   command=self.on_copy_all).pack(side="right")
        ttk.Button(status_line, text="清屏", style="Ghost.TButton",
                   command=lambda: self.panel.clear()).pack(side="right", padx=(0, 6))

        term_shell = tk.Frame(root, bg=T.BORDER_SOFT, bd=0)
        term_shell.pack(fill="both", expand=True, padx=10, pady=(0, 8))
        term_frame = tk.Frame(term_shell, bg=T.SURFACE)
        term_frame.pack(fill="both", expand=True, padx=1, pady=1)

        head = tk.Frame(term_frame, bg=T.SURFACE)
        head.pack(fill="x", padx=12, pady=(6, 0))
        tk.Label(head, text="终端", bg=T.SURFACE, fg=T.ACCENT,
                 font=T.FONT_SECTION).pack(side="left")
        tk.Label(head, text="点终端区后直接键入；Ctrl+C 中断，exit 关闭会话",
                 bg=T.SURFACE, fg=T.TEXT_FAINT, font=T.FONT_LBL).pack(side="right")

        body = tk.Frame(term_frame, bg=T.TERM_BG)
        body.pack(fill="both", expand=True, padx=8, pady=(4, 8))
        self.panel = TerminalPanel(body, on_state=self._on_panel_state, height=10)
        self.panel.pack(fill="both", expand=True)
        self.panel.known_hosts = self.known_hosts

        self._on_auth_change()

    def _on_panel_state(self, text, color):
        self.state.set(text)
        if color:
            try:
                self.status_dot.itemconfig(self._dot_id, fill=color)
            except Exception:
                pass
        if "结束" in text or "断开" in text:
            self.btn_connect.configure(state="normal")
            self.btn_disconnect.configure(state="disabled")

    def _on_auth_change(self):
        try:
            self.pw_entry.configure(state="normal" if self.auth_var.get() == "password"
                                    else "disabled")
        except Exception:
            pass

    @property
    def connected(self):
        return self.panel.connected

    @property
    def text(self):
        return self.panel.text

    def set_host(self, host, user=None):
        self.host_var.set(host or "")
        if user:
            self.user_var.set(user)

    def on_connect(self):
        ok, err = self.panel.connect(
            self.host_var.get(), self.user_var.get(),
            auth=self.auth_var.get(),
            password=self.pw_var.get() if self.auth_var.get() == "password" else None,
            key_file=default_key_file(),
            port=DEFAULT_PORT)
        if not ok:
            messagebox.showwarning("无法连接", err, parent=self.window)
            return
        self.btn_connect.configure(state="disabled")
        self.btn_disconnect.configure(state="normal")

    def on_disconnect(self):
        self.panel.disconnect()
        self.btn_connect.configure(state="normal")
        self.btn_disconnect.configure(state="disabled")

    def on_copy_all(self):
        n = self.panel.copy_all()
        self.state.set("已复制 %d 字符" % n)

    # 兼容统一外壳的调用
    def on_key(self, event):
        return self.panel.on_key(event)

    def on_paste(self, event=None):
        return self.panel.on_paste(event)

    def on_clear(self):
        self.panel.clear()

    def _feed(self, data):
        self.panel._feed(data)

    def _set_dot(self, color):
        try:
            self.status_dot.itemconfig(self._dot_id, fill=color)
        except Exception:
            pass

    def restyle(self):
        self.panel.restyle()
        try:
            self.status_dot.configure(bg=T.SURFACE)
        except Exception:
            pass

    def shutdown(self):
        if self.closed:
            return
        self.closed = True
        self.panel.shutdown()

    def close(self):
        self.shutdown()
        self.window.destroy()


# ── 自检（离线，不连网络） ───────────────────────────────────────────────────

def run_selftest() -> None:
    chunks = parse_ansi(b"\x1b[01;32mR1\x1b[00m ok")
    texts = "".join(t for t, _ in chunks)
    assert texts == "R1 ok", repr(texts)
    assert any(s.get("fg_idx") == 2 for _t, s in chunks), chunks
    assert any(s.get("bold") for _t, s in chunks), chunks

    chunks = parse_ansi(b"line1\r\nline2\rX")
    assert "".join(t for t, _ in chunks) == "line1\nline2X", chunks

    chunks = parse_ansi(b"\x1b]0;title\x07hello\x1b[2Jworld")
    assert "".join(t for t, _ in chunks) == "helloworld", chunks

    chunks = parse_ansi(b"\x1b[38;5;196mX\x1b[0m")
    assert chunks[0][1].get("fg_idx") == 196, chunks
    chunks = parse_ansi(b"\x1b[38;2;10;20;30mY")
    assert chunks[0][1].get("fg_rgb") == (10, 20, 30), chunks

    st = {}
    _apply_sgr("1;31", st)
    assert st.get("bold") and st.get("fg_idx") == 1, st
    _apply_sgr("22", st)
    assert "bold" not in st, st
    _apply_sgr("39", st)
    assert "fg_idx" not in st, st

    args = build_term_args("1.2.3.4", "u", key_file="K", known_hosts="KH")
    assert args[0] == "-tt", args
    assert args[-1] == "u@1.2.3.4", args
    assert "BatchMode=yes" in args and "-i" in args

    args2 = build_term_args("1.2.3.4", "u", key_file="K", known_hosts="KH",
                            auth="password")
    assert "BatchMode=no" in args2 and "PubkeyAuthentication=no" in args2, args2
    assert "-i" not in args2, args2

    args3 = build_term_args("1.2.3.4", "u", key_file="K", known_hosts="KH", port=2222)
    assert "-p" in args3 and "2222" in args3, args3

    assert set(T.PALETTES['dark']) == set(T.PALETTES['light']), "两套调色板键不一致"
    assert len(T.PALETTES['dark']['TERM_ANSI']) == 16
    assert len(T.PALETTES['light']['TERM_ANSI']) == 16

    assert find_ssh() is not None, "未找到 ssh.exe"
    print("selftest ok: ANSI parse / SGR / ssh -tt args / palettes / ssh.exe")


def main():
    if "--selftest" in sys.argv:
        run_selftest()
        return
    root = tk.Tk()
    app = App(root)
    root.protocol("WM_DELETE_WINDOW", app.close)
    T.set_icon(root)
    root.update_idletasks()
    T.dark_titlebar(root)
    root.mainloop()


if __name__ == "__main__":
    main()
