#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_arm_type.py — 开机前探测机械臂类型（decoupled / differential）

用法::

    # 正常模式：stdout 只输出一个词，供 bash 捕获
    ARM_TYPE=$(python3 detect_arm_type.py)

    # 诊断模式：打印探测到的全部字段，用于固化映射表（stdout 为多行文本）
    python3 detect_arm_type.py --dump

退出码恒为 0（探测失败不是错误，交由调用方回退）。

探测策略（快速失败，避免拖慢开机）：

    1. ping -c 1 -W 1 <ip> 不通        → 立即输出 --default（约 1s）
    2. import PallasSDK 失败           → 输出 --default
    3. connect → get_product_identity  → disconnect（finally 保证）
    4. 任何异常 / 未命中映射表          → 输出 --default

注意（重要）：
  * PallasSDK 约束「同一时刻只允许一个上位机 login」。本脚本会短暂 connect，
    因此 **必须** disconnect 后再退出，否则随后启动的 fish_driver_node 会报
    ERR_BUSY_CONTROLLER。finally + Controller.destroy() 双重兜底。
  * 本脚本按 **系统 python3** 运行（现场 PallasSDK 装在系统环境）。不要用 conda
    解释器调用，否则可能加载到不同版本的 libPallasSDK.so。
  * stdout 只放结果；所有日志/诊断走 stderr，避免污染 bash 变量。
"""

import argparse
import os
import re
import shutil
import subprocess
import sys

# ============================================================================
# 产品标识 → 臂型映射
#
# 依据（现场确认）：
#   新机型（3 指）→ 差速并联腕 + 电缸 → differential
#   旧机型（5 指）→ 解耦连杆腕 + 灵巧手 → decoupled
#
#   新机型：AF1-0550-3207-RCB0（右臂）/ AF1-0550-3207-DCB0（双臂）
#   旧机型：AF1-0550-3207-R000 / -RBB0 / -DBB0
#
# 型号格式：AF1-0550-3207-{R=右臂 | D=双臂}{修订号}
# 修订号第三位为 C 的属于新机型；出现新修订时优先补 IDENTITY_MAP。
# ============================================================================
IDENTITY_MAP = {
    # 新机型（3 指）→ differential（差速腕 + 电缸）
    "AF1-0550-3207-RCB0": "differential",   # 右臂 / 双臂 均为 RCB0（已确认）
    # 旧机型（5 指）→ decoupled（解耦腕 + 灵巧手）
    "AF1-0550-3207-R000": "decoupled",
    "AF1-0550-3207-RBB0": "decoupled",
    "AF1-0550-3207-DBB0": "decoupled",
}

# 未在表中精确命中时的模式兜底（顺序敏感，先匹配先生效）
PATTERN_RULES = (
    (re.compile(r"^AF1-0550-3207-[RD]CB\d$", re.I), "differential"),  # 新机型
    (re.compile(r"^AF1-0550-3207-[RD](000|BB0)$", re.I), "decoupled"),  # 旧机型
)

VALID_TYPES = ("decoupled", "differential")

# 控制器默认 IP（解析顺序：--controller-ip > 环境变量 > 驱动 yaml > 该常量）
DEFAULT_CONTROLLER_IP = "192.168.3.100"
DEFAULT_PORT = 2094
DEFAULT_COMMAND_TIMEOUT_MS = 2000

# 未预期异常时的最后一道出口（main 解析参数后会同步为 --default）
_LAST_RESORT = "differential"


def log(msg: str) -> None:
    """诊断信息统一走 stderr。"""
    print(msg, file=sys.stderr, flush=True)


def resolve_controller_ip(explicit: str) -> str:
    """按优先级解析控制器 IP。"""
    if explicit:
        return explicit.strip()

    env_ip = os.environ.get("ARM_CONTROLLER_IP", "").strip()
    if env_ip:
        return env_ip

    # 从 haier_opt_driver 的 yaml 读取（不依赖 ament / PyYAML）
    try:
        from ament_index_python.packages import get_package_share_directory
        yaml_path = os.path.join(
            get_package_share_directory("haier_opt_driver"),
            "config", "fish_driver_node.yaml")
        with open(yaml_path, "r", encoding="utf-8") as fp:
            m = re.search(r"^\s*controller_ip\s*:\s*['\"]?([^'\"#\s]+)",
                          fp.read(), re.M)
        if m:
            return m.group(1)
    except Exception as exc:  # ament 未 source / 文件不存在 / 解析失败
        log(f"[detect] 读取驱动 yaml 失败，使用默认 IP：{exc}")

    return DEFAULT_CONTROLLER_IP


def ping_ok(ip: str, timeout_s: int = 1) -> bool:
    """ICMP 快速探活。ping 可执行文件缺失时跳过该关卡（返回 True 继续走 connect）。"""
    if shutil.which("ping") is None:
        log("[detect] 未找到 ping，跳过探活，直接尝试连接")
        return True
    try:
        r = subprocess.run(
            ["ping", "-c", "1", "-W", str(timeout_s), ip],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            timeout=timeout_s + 2)
        return r.returncode == 0
    except Exception as exc:
        log(f"[detect] ping 异常（按不通处理）：{exc}")
        return False


def match_identity(identity: str) -> str:
    """产品标识 → 臂型；未命中返回空串。"""
    if not identity:
        return ""
    key = identity.strip()
    # 1) 精确匹配
    if key in IDENTITY_MAP:
        return IDENTITY_MAP[key]
    # 2) 大小写无关的子串匹配
    low = key.lower()
    for k, v in IDENTITY_MAP.items():
        if k.lower() in low:
            return v
    # 3) 型号模式兜底（覆盖未登记的新修订号）
    for pattern, arm_type in PATTERN_RULES:
        if pattern.match(key):
            return arm_type
    return ""


def query_once(ip: str, port: int, timeout_ms: int) -> dict:
    """连接一次控制器读取标识信息；无论成败都会断开。"""
    info = {"identity": "", "controller_version": "", "sdk_version": "",
            "login_count": None, "error": ""}

    try:
        import PallasSDK  # noqa: F401  （缺失时进 except）
    except Exception as exc:
        info["error"] = f"import PallasSDK 失败：{exc}"
        log(f"[detect] {info['error']}")
        return info

    ctrl = None
    try:
        ctrl = PallasSDK.Controller()
        ctrl.connect(ip, port)

        try:
            info["sdk_version"] = str(ctrl.get_sdk_version())
        except Exception as exc:
            log(f"[detect] get_sdk_version 失败：{exc}")
        try:
            info["login_count"] = ctrl.get_login_count()
        except Exception as exc:
            log(f"[detect] get_login_count 失败：{exc}")

        info["identity"] = str(ctrl.get_product_identity(timeout_ms))
        try:
            info["controller_version"] = str(ctrl.get_controller_version(timeout_ms))
        except Exception as exc:
            log(f"[detect] get_controller_version 失败：{exc}")

    except Exception as exc:  # 连接失败 / 指令异常 / 被占用
        info["error"] = f"{type(exc).__name__}: {exc}"
        log(f"[detect] 查询失败：{info['error']}")
    finally:
        # 独占登录必须释放：先显式 disconnect，再 destroy
        if ctrl is not None:
            try:
                ctrl.disconnect()
                log("[detect] 已断开控制器连接")
            except Exception as exc:
                log(f"[detect] disconnect 失败（将靠 destroy 兜底）：{exc}")
            try:
                ctrl.destroy()
            except Exception:
                pass
    return info


def main() -> int:
    ap = argparse.ArgumentParser(
        description="启动前探测机械臂类型（decoupled / differential）")
    ap.add_argument("--controller-ip", default="",
                    help="控制器 IP（默认：环境变量 ARM_CONTROLLER_IP → 驱动 yaml → "
                         f"{DEFAULT_CONTROLLER_IP}）")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="控制器端口")
    ap.add_argument("--timeout", type=int, default=DEFAULT_COMMAND_TIMEOUT_MS,
                    help="单条宏指令超时（毫秒）")
    ap.add_argument("--ping-timeout", type=int, default=1,
                    help="ping 单次超时（秒）")
    ap.add_argument("--default", default="differential", choices=VALID_TYPES,
                    help="探测失败时输出的臂型（默认 differential）")
    ap.add_argument("--dump", action="store_true",
                    help="诊断模式：打印全部探测字段（不输出单行结果）")
    args = ap.parse_args()

    global _LAST_RESORT
    _LAST_RESORT = args.default

    ip = resolve_controller_ip(args.controller_ip)
    log(f"[detect] controller = {ip}:{args.port}")

    def finish(result: str) -> int:
        """统一出口：dump 模式打印详情，否则 stdout 只输出一个词。"""
        if not args.dump:
            print(result, flush=True)
        return 0

    # ① 快速探活：不通就直接回退，不尝试连接
    if not ping_ok(ip, args.ping_timeout):
        log(f"[detect] {ip} ping 不通，回退 {args.default}")
        if args.dump:
            print(f"controller_ip   : {ip}")
            print("reachable       : False")
            print(f"result          : {args.default} (fallback: ping failed)")
        return finish(args.default)

    # ②③ 连接并读取产品标识
    info = query_once(ip, args.port, args.timeout)

    arm_type = match_identity(info["identity"])
    source = "identity_map"
    if not arm_type:
        arm_type = args.default
        source = "fallback" if info["error"] else "unmapped_identity"

    if args.dump:
        print(f"controller_ip     : {ip}")
        print("reachable         : True")
        print(f"product_identity  : {info['identity']!r}")
        print(f"controller_version: {info['controller_version']!r}")
        print(f"sdk_version       : {info['sdk_version']!r}")
        print(f"login_count       : {info['login_count']}")
        print(f"error             : {info['error'] or '-'}")
        print(f"identity_map_size : {len(IDENTITY_MAP)}")
        print(f"result            : {arm_type} ({source})")

    log(f"[detect] identity={info['identity']!r} → {arm_type} ({source})")
    return finish(arm_type)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
    except Exception as exc:  # 任何未预期异常都不阻塞开机
        log(f"[detect] 未预期异常，按失败处理：{type(exc).__name__}: {exc}")
        print(_LAST_RESORT, flush=True)
        sys.exit(0)
