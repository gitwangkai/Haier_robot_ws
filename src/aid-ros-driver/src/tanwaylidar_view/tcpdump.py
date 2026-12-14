#!/usr/bin/env python3
import subprocess
import time
import signal
import sys
import os
import re

filename = 'tcpdumpswitch.txt'
password = os.environ.get("SUDO_PASS", "")  # sudo 密码：运行期由环境变量 SUDO_PASS 注入
tcpdump_status = False
pcapname = None
stop_flag = False

# ----------------------- 信号处理 -----------------------
def handle_sigint(signum, frame):
    """支持 Ctrl+C 或 SIGTERM 优雅退出"""
    global stop_flag
    stop_flag = True
    print("\nCtrl+C detected, exiting tcpdump monitor...")

signal.signal(signal.SIGINT, handle_sigint)
signal.signal(signal.SIGTERM, handle_sigint)

# ----------------------- 网卡检测 -----------------------
def find_eth0():
    """
    查找有效的有线网卡
    优先选择 enx* USB 网卡，失败则匹配指定 IP 段
    """
    try:
        result = subprocess.run(
            ["ip", "-o", "-4", "addr", "show"],
            capture_output=True, text=True, check=True
        )
        candidates = []
        for line in result.stdout.splitlines():
            parts = line.split()
            if len(parts) >= 4:
                name = parts[1]
                ip_addr = parts[3].split('/')[0]
                # 过滤回环和无线接口
                if name != "lo" and not name.startswith("wl") and not name.startswith("docker"):
                    candidates.append((name, ip_addr))

        print("Available network interfaces:", candidates)

        # 优先选择 enx* 网卡
        for name, ip in candidates:
            if name.startswith("enx"):
                return name

        # 如果有特定 IP 段，可改成匹配，比如 192.168.111.*
        for name, ip in candidates:
            if ip.startswith("192.168.111."):
                return name

        # 否则返回第一个有效网卡
        return candidates[0][0] if candidates else None

    except subprocess.CalledProcessError:
        return None

def run_tcpdump(ota_id, netname):
    """启动 tcpdump"""
    global pcapname
    pcapname = f"OTAtest_{ota_id}.pcap"
    print(f"Started tcpdump, saving to {pcapname}")
    subprocess.Popen(
        ['sudo', 'tcpdump', '-i', netname, 'udp', '-w', pcapname],
    )


def stop_tcpdump():
    """停止 tcpdump"""
    print("Stopping tcpdump...")
    subprocess.Popen(['sudo', 'pkill', 'tcpdump'])
    time.sleep(0.3)


# ----------------------- 主循环 -----------------------
if __name__ == "__main__":
    netname = find_eth0()
    if not netname:
        print("\033[31mError: 未找到有效的以太网网卡！\033[0m")
        sys.exit(1)
    print(f"Detected network interface: {netname}")
    while not stop_flag:
        try:
            with open(filename, 'r', encoding='utf-8') as f:
                content = f.read().strip()
        except FileNotFoundError:
            time.sleep(0.2)
            continue

        items = content.split(',')
        if len(items) != 2:
            time.sleep(0.2)
            continue

        cmd, ota_id = items[0], items[1]
        if cmd == '0':
            pass
        elif cmd == '1' and not tcpdump_status:
            run_tcpdump(ota_id, netname)
            tcpdump_status = True
        elif cmd in ('2', '3') and tcpdump_status:
            stop_tcpdump()
            tcpdump_status = False
            # 重置控制文件
            for _ in range(3):
                try:
                    with open(filename, 'w', encoding='utf-8') as fw:
                        fw.write('0,0')
                    break
                except OSError:
                    time.sleep(0.1)
            if cmd == '2':
                print(f"OTA {ota_id} succeeded, delete pcap.")
                if pcapname:
                    subprocess.Popen(['rm', '-f', pcapname])
            else:
                print(f"\033[31mOTA {ota_id} failed, keep pcap for analysis.\033[0m")
        elif cmd == '-1':
            print("Exit signal received.")
            if tcpdump_status:
                stop_tcpdump()
            break

        time.sleep(0.2)

    if tcpdump_status:
        stop_tcpdump()
    print("tcpdumpswitch.py exited cleanly.")
