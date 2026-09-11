#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
海尔 S01 机器人 · 3D 动力学检视系统 一键双击自启动脚本
- 自动检测端口占用，冲突时自动顺延至下一可用端口
- 自动调起系统默认浏览器弹出检视页面
- 跨平台兼容 macOS / Windows / Linux
"""

import os
import sys
import time
import socket
import webbrowser
from functools import partial
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler

START_PORT = 8088
MAX_PORT_ATTEMPTS = 50

def get_viewer_dir():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    candidate = os.path.join(current_dir, "urdf_viewer")
    if os.path.isdir(candidate):
        return candidate
    return current_dir

def find_available_port(start_port=START_PORT, max_attempts=MAX_PORT_ATTEMPTS):
    for port in range(start_port, start_port + max_attempts):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind(("0.0.0.0", port))
                return port
            except OSError:
                print(f"  [!] 端口 {port} 已被占用，自动顺延探测下一个端口...")
                continue
    raise RuntimeError(f"在 {start_port} 到 {start_port + max_attempts} 范围内未找到可用端口！")

class QuietHTTPRequestHandler(SimpleHTTPRequestHandler):
    def log_message(self, format, *args):
        # 保持控制台清爽，仅记录错误，避免静态资源刷屏
        if args and str(args[1]) not in ["200", "304"]:
            sys.stderr.write(f"[HTTP {args[1]}] {args[0]}\n")

def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except Exception:
        pass
    viewer_dir = get_viewer_dir()
    print("=" * 66, flush=True)
    print("  🚀 海尔 S01 机器人 · 3D 动力学检视系统 一键启动器", flush=True)
    print("=" * 66, flush=True)
    print(f"  📂 网页资源目录: {viewer_dir}", flush=True)

    try:
        port = find_available_port(START_PORT)
    except Exception as e:
        print(f"  ❌ 端口查找失败: {e}")
        input("\n按回车键退出...")
        return

    url = f"http://localhost:{port}/"
    print(f"  ✅ 锁定可用端口: {port}")
    print(f"  🌐 服务访问地址: {url}")
    print("  🖥️ 正在自动打开系统默认浏览器...")
    print("-" * 66)
    print("  提示: 如需停止服务，请直接关闭本终端窗口或按下 Ctrl + C")
    print("=" * 66)

    # 延迟 0.5 秒自动弹出浏览器
    def open_browser():
        time.sleep(0.5)
        webbrowser.open(url)

    import threading
    threading.Thread(target=open_browser, daemon=True).start()

    # 启动多线程轻量 HTTP 服务器
    handler_factory = partial(QuietHTTPRequestHandler, directory=viewer_dir)
    try:
        server = ThreadingHTTPServer(("0.0.0.0", port), handler_factory)
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n\n  🛑 已接收退出指令，检视系统服务已安全停止。")
    except Exception as e:
        print(f"\n  ❌ 服务器运行异常: {e}")
    finally:
        try:
            server.server_close()
        except Exception:
            pass

if __name__ == "__main__":
    main()
