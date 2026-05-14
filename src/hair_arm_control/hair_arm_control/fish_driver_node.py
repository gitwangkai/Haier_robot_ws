#!/usr/bin/env python3
"""
FishDriverNode — 融合 FishEyeGamepadNode + OptArmDriver 的硬件驱动节点。

职责：
  1. 管理左/右臂 OptArmDriver 实例（上电、下电、夹爪、关节复位等）
  2. 订阅 /{side}_arm_joint_target 话题，转发给驱动下发
  3. 发布 /{side}_arm_joint_state 话题（关节反馈 + 夹爪状态）
  4. 提供 /arm_control_act 服务（原 FishEyeGamepadNode 的功能）
  5. 通过 /arm_driver_notify 客户端通知 servo_control_node 同步状态
"""

import json
import threading
import time
from enum import Enum
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from aid_robot_msgs.srv import ArmControl

# 实时传感器数据 QoS：不可靠传输＋只保最新一帧，减少队列内存并降低延迟
_RT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


# 机械臂运行状态枚举
class ArmStatus(Enum):
    IDLE         = "idle"          # 未上电 / 已完全停止
    INITIALIZING = "initializing"  # 上电初始化中
    READY        = "ready"         # 已上电，可正常运行
    RESETTING    = "resetting"     # 关节复位中
    STOPPING     = "stopping"      # 关机中


class FishDriverNode(Node):
    """硬件驱动 + 遥控桥接节点

    参数（与 VRSystem 共用同名 parameter,可在 launch 文件中统一设置）：
      enable_left_arm  / enable_right_arm
      left_arm_ip      / right_arm_ip
    """

    # 左、右臂默认参数共享定义（与 VRSystem 保持一致）
    _COMMON_PARAMS = [
        ('enable_left_arm',  False),
        ('enable_right_arm', True),
        ('left_arm_ip',      '192.168.3.101'),
        ('right_arm_ip',     '192.168.3.100'),
        ('arm_status_hz',    20.0),   # 机械臂状态发布频率
    ]

    def __init__(self):
        super().__init__('fish_driver_node')
        from hair_arm_control.version.version import __version__, __build_time__
        self.get_logger().info(f"Version: {__version__} Build Time: {__build_time__}")
        # ── 参数声明 ──
        for name, default in self._COMMON_PARAMS:
            self.declare_parameter(name, default)

        self.enable_left_arm  = bool(self.get_parameter('enable_left_arm').value)
        self.enable_right_arm = bool(self.get_parameter('enable_right_arm').value)
        self.left_arm_ip      = str(self.get_parameter('left_arm_ip').value)
        self.right_arm_ip     = str(self.get_parameter('right_arm_ip').value)
        _status_hz  = max(1, int(self.get_parameter('arm_status_hz').value))

        self.get_logger().info(
            f"FishDriverNode config: LEFT={int(self.enable_left_arm)}({self.left_arm_ip}) "
            f"RIGHT={int(self.enable_right_arm)}({self.right_arm_ip})"
        )

        # ── 指令映射 ──
        self._mode_map = {
            "left_start": '左臂开机', "left_stop": '左臂复位并关机', "left_init": '左臂复位',
            "left_open": '左臂打开夹爪', "left_close": '左臂关闭夹爪', "left_move": '左臂运动中',
            "left_reset_joint": '左臂归位',
            "right_start": '右臂开机', "right_stop": '右臂复位并关机', "right_init": '右臂复位',
            "right_open": '右臂打开夹爪', "right_close": '右臂关闭夹爪', "right_move": '右臂运动中',
            "right_reset_joint": '右臂归位',
        }

        # ── 创建驱动实例 ──
        self._drivers: Dict[str, object] = {}
        # 线程安全的机械臂状态
        self._arm_status: Dict[str, ArmStatus] = {}
        self._arm_status_lock = threading.Lock()
        # 阻塞操作互斥标志（per-arm），防止同臂并发阻塞指令
        self._arm_busy_op: Dict[str, bool] = {}
        self._arm_busy_op_lock = threading.Lock()

        self._init_drivers()

        # ── ROS 回调组 ──
        # 服务单独一组（阻塞操作可占用整个线程，不影响其他回调）
        # 其他全部共用一组（timer + 订阅，轻量快速，互不阻塞）
        self._service_cb_group = MutuallyExclusiveCallbackGroup()
        self._general_cb_group = MutuallyExclusiveCallbackGroup()

        # ── 鱼眼手柄在线状态 ──
        self._fisheye_status = {"left_online": False, "right_online": False}
        self._fisheye_status_lock = threading.Lock()

        # 单一 timer，发布机械臂状态
        self.create_timer(1.0 / _status_hz, self._timer_cb, callback_group=self._general_cb_group)

        # 机械臂状态发布器
        self._status_pub = self.create_publisher(String, '/arm_status', _RT_QOS)

        # ── 预分配可复用的消息对象 ──
        self._arm_status_msg  = String()

        # ── 服务：接收外部控制指令（原 FishEyeGamepadNode）──
        self.create_service(
            ArmControl, '/arm_control_act', self._handle_arm_control,
            callback_group=self._service_cb_group,
        )

        # ── 客户端：通知 servo_control_node 状态变更 ──
        self._notify_client = self.create_client(ArmControl, '/arm_driver_notify')

        # ── 监听鱼眼手柄定位状态 ──
        self.create_subscription(
            String, '/fisheye_hand_status',
            self._on_fisheye_hand_status,
            _RT_QOS, callback_group=self._general_cb_group,
        )

        self.get_logger().info("FishDriverNode 启动完成，等待服务调用…")

    # ================================================================
    #  驱动初始化
    # ================================================================
    def _init_drivers(self):
        for side, enabled, ip in [
            ('left',  self.enable_left_arm,  self.left_arm_ip),
            ('right', self.enable_right_arm, self.right_arm_ip),
        ]:
            if not enabled:
                continue
            try:
                from hair_arm_control.opt.opt_emi_fisheye_driver import OptArmDriver
                self._drivers[side] = OptArmDriver(self, ip, side=side)
                with self._arm_status_lock:
                    self._arm_status[side] = ArmStatus.IDLE
                self.get_logger().info(f"{side.capitalize()} arm driver created (ip={ip})")
            except Exception as ex:
                self.get_logger().info(f"Failed to create {side} arm driver: {ex}")

    # ================================================================
    #  线程安全的状态管理
    # ================================================================
    def _get_arm_status(self, side: str) -> ArmStatus:
        with self._arm_status_lock:
            return self._arm_status.get(side, ArmStatus.IDLE)

    def _set_arm_status(self, side: str, status: ArmStatus) -> None:
        with self._arm_status_lock:
            old = self._arm_status.get(side, ArmStatus.IDLE)
            self._arm_status[side] = status
        if old != status:
            self.get_logger().info(f"{side} arm status: {old.value} → {status.value}")

    def _try_transition(self, side: str, expected: ArmStatus, new_status: ArmStatus) -> bool:
        """原子性检查并设置状态(CAS),返回是否成功"""
        with self._arm_status_lock:
            if self._arm_status.get(side, ArmStatus.IDLE) == expected:
                self._arm_status[side] = new_status
                changed = True
            else:
                changed = False
        if changed:
            self.get_logger().info(f"{side} arm status: {expected.value} → {new_status.value}")
        return changed

    def _is_arm_ready(self, side: str) -> bool:
        return self._get_arm_status(side) == ArmStatus.READY

    # ================================================================
    #  timer 回调：发布机械臂状态
    # ================================================================
    def _timer_cb(self):
        self._publish_arm_status()

    def _on_fisheye_hand_status(self, msg: String):
        """接收鱼眼手柄在线状态"""
        try:
            data = json.loads(msg.data)
            with self._fisheye_status_lock:
                self._fisheye_status["left_online"] = bool(data.get("left_online", False))
                self._fisheye_status["right_online"] = bool(data.get("right_online", False))
        except Exception:
            pass

    def _publish_arm_status(self):
        """20Hz 发布机械臂状态 JSON 到 /arm_status
        以 OptArmDriver 实际 mode 为准：若驱动内部异常自动 stop,
        此处会将节点状态修正为 IDLE,避免状态不一致。
        """
        from hair_arm_control.opt.opt_emi_fisheye_driver import DriveMode
        status = {}
        for side in ('left', 'right'):
            if side not in self._arm_status:
                continue
            arm_st = self._get_arm_status(side)
            driver = self._drivers.get(side)
            # 驱动存在且已掉线(kIdle)，但节点还以为在工作 → 修正
            if driver is not None and arm_st in (ArmStatus.READY, ArmStatus.RESETTING):
                drv_mode = driver.get_mode()
                if drv_mode in (DriveMode.kIdle, DriveMode.kStopping):
                    self._set_arm_status(side, ArmStatus.IDLE)
                    arm_st = ArmStatus.IDLE
            status[side] = arm_st.value
            if driver is not None:
                status[f"{side}_robot_info"] = driver.get_robot_info()
        with self._fisheye_status_lock:
            status["fisheye"] = dict(self._fisheye_status)
        self._arm_status_msg.data = json.dumps(status, ensure_ascii=False)
        self._status_pub.publish(self._arm_status_msg)

    # ================================================================
    #  通知 servo_control_node（同步调用，须在工作线程中使用）
    # ================================================================
    def _notify_servo_control(self, act: str, side: str, data: Optional[dict] = None) -> Tuple[bool, str]:
        """阻塞式调用 /arm_driver_notify 服务"""
        if not self._notify_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().info("/arm_driver_notify 服务不可用")
            return False, "notify service unavailable"

        req = ArmControl.Request()
        payload = {"act": act, "side": side}
        if data is not None:
            payload["data"] = data
        req.request = json.dumps(payload, ensure_ascii=False)

        future = self._notify_client.call_async(req)
        done_event = threading.Event()
        future.add_done_callback(lambda _: done_event.set())
        self.get_logger().info(f"Notifying servo_control_node {act} wait signal")
        done_event.wait(timeout=60.0)
        if future.done() and future.result() is not None:
            try:
                res = json.loads(future.result().response)
                return res.get("code") == 200, res.get("msg", "")
            except Exception as exc:
                self.get_logger().info(f"arm_driver_notify exception:{exc}")
                pass
        return False, "notify timeout"

    # ================================================================
    #  /arm_control_act 服务处理（原 FishEyeGamepadNode 逻辑）
    # ================================================================
    def _handle_arm_control(self, request, response):
        """服务回调：在 service_cb_group 专用线程中运行。
        阻塞操作(start/stop/reset_joint)直接在此线程执行;
        另一个线程(general_cb_group)持续处理 timer/订阅及 /arm_driver_notify 响应，
        保证 _notify_servo_control 的 done_event 能被正常触发，不会死锁。"""
        res_data = {"code": 400, "reqid": 0, "msg": "服务异常"}
        try:
            data     = json.loads(request.request)
            reqid    = data.get('reqid', 0)
            act      = data.get('act', '').strip()
            act_data = data.get('data', '')
            res_data["reqid"] = reqid
            self.get_logger().info(f"Received arm_control_act: act={act}, data={act_data}")
            if act not in self._mode_map:
                res_data["msg"] = f"未知指令: {act}"
                return self._finalize(response, res_data)

            side   = 'left' if act.startswith('left_') else 'right'
            action = act.split('_', 1)[1]
            status = self._get_arm_status(side)

            # ── 实时指令：move / open / close ──
            if action in ("move", "open", "close"):
                if not self._is_arm_ready(side):
                    res_data["msg"] = f"{side}臂未就绪(状态:{status.value})"
                    return self._finalize(response, res_data)
                moving = False
                try:
                    moving = json.loads(act_data).get('moving', False)
                except Exception:
                    pass
                ok, msg = self._execute_action(action, side, moving)
                res_data.update({"code": 200 if ok else 400, "msg": msg})

            # ── 阻塞指令：start / stop / init / reset_joint ──
            else:
                # 检查同臂是否有阻塞操作正在执行
                with self._arm_busy_op_lock:
                    if self._arm_busy_op.get(side, False):
                        res_data["msg"] = f"{side}臂正在执行其他操作，请稍后重试"
                        return self._finalize(response, res_data)
                    self._arm_busy_op[side] = True
                try:
                    if action == "start":
                        if status == ArmStatus.READY:
                            res_data.update({"code": 200, "msg": "已上电,无法重复上电"})
                            return self._finalize(response, res_data)
                        if not self._try_transition(side, ArmStatus.IDLE, ArmStatus.INITIALIZING):
                            res_data["msg"] = f"{side}臂当前状态({status.value})，无法重复上电"
                            return self._finalize(response, res_data)
                    elif action == "stop":
                        if status == ArmStatus.IDLE:
                            res_data.update({"code": 200, "msg": "已下电,无法重复下电"})
                            return self._finalize(response, res_data)
                        if not self._try_transition(side, ArmStatus.READY, ArmStatus.STOPPING):
                            res_data["msg"] = f"{side}臂当前状态({status.value})，无法执行下电"
                            return self._finalize(response, res_data)
                    else:  # init / reset_joint
                        if not self._is_arm_ready(side):
                            res_data["msg"] = f"{side}臂未就绪(状态:{status.value})"
                            return self._finalize(response, res_data)

                    ok, msg = self._execute_action(action, side, False)
                    res_data.update({"code": 200 if ok else 400, "msg": msg})
                except Exception as e:
                    res_data["msg"] = f"执行异常: {e}"
                    if action in ("start", "stop"):
                        self._set_arm_status(side, ArmStatus.IDLE)
                finally:
                    with self._arm_busy_op_lock:
                        self._arm_busy_op[side] = False

        except Exception as e:
            res_data["msg"] = f"解析异常: {str(e)}"
        return self._finalize(response, res_data)

    # ================================================================
    #  具体动作执行（在工作线程中运行）
    # ================================================================
    def _execute_action(self, action: str, side: str, moving: bool = False) -> Tuple[bool, str]:
        """在工作线程中执行具体动作。调用前应已通过 _try_transition 确保状态合法。"""
        driver = self._drivers.get(side)

        if action == "start":
            # 状态已在 _handle_arm_control 中转换为 INITIALIZING
            if driver is None:
                self._set_arm_status(side, ArmStatus.IDLE)
                return False, f"{side}臂驱动未创建"
            self._notify_servo_control("set_busy", side, {"busy": True})
            ok, msg = driver.initialize_power_and_wait()
            self.get_logger().info(f"{side} arm init: ok={ok}, msg={msg}")
            if ok:
                joints = driver.get_current_joint()
                self._set_arm_status(side, ArmStatus.READY)

                self._notify_servo_control("power_on", side, {
                    "angles": [float(v) for v in joints] if joints else []
                })
                driver.set_init_success(True, joints)
            else:
                self._set_arm_status(side, ArmStatus.IDLE)
                self._notify_servo_control("set_busy", side, {"busy": False})
                return False, "上电异常"
            self._notify_servo_control("set_busy", side, {"busy": False})
            return True, ""

        # 以下指令要求状态为 READY（或 start 已处理过的 STOPPING）
        if action == "stop":
            # 状态已在 _handle_arm_control 中转换为 STOPPING
            self._notify_servo_control("request_reset", side)
            if driver:
                driver.stop()
            self._set_arm_status(side, ArmStatus.IDLE)
            self._notify_servo_control("power_off", side)
            return True, ""

        # 其余指令要求 READY
        if not self._is_arm_ready(side):
            return False, f"{side}臂未就绪"

        if action == "init":
            self._notify_servo_control("request_reset", side)
            return True, ""

        elif action == "open":
            if driver:
                driver.set_gripper_status(True)
            return True, ""

        elif action == "close":
            if driver:
                driver.set_gripper_status(False)
            return True, ""

        elif action == "move":
            self._notify_servo_control("set_moving", side, {"moving": moving})
            return True, ""

        elif action == "reset_joint":
            if driver is None:
                return False, f"{side}臂驱动未创建"
            self._set_arm_status(side, ArmStatus.RESETTING)
            self._notify_servo_control("set_busy", side, {"busy": True})
            try:
                success, current_joint = driver.start_joint_move()
                if not success or current_joint is None:
                    self._set_arm_status(side, ArmStatus.IDLE)
                    self._notify_servo_control("power_off", side)
                    return False, f"{side}臂关节复位失败"
                # 先写入共享内存，再使能发送，避免跳变
                self._notify_servo_control("joint_reset_done", side, {
                    "angles": [float(v) for v in current_joint]
                })
                driver.set_init_success(True, list(current_joint))
                self._set_arm_status(side, ArmStatus.READY)
                return True, ""
            except Exception as e:
                self.get_logger().info(f"reset_joint error: {e}")
                self._set_arm_status(side, ArmStatus.READY)
                return False, str(e)
            finally:
                self._notify_servo_control("set_busy", side, {"busy": False})

        return False, "未知指令"

    def _finalize(self, response, res_data):
        self.get_logger().info(f"Response: {res_data}")
        response.response = json.dumps(res_data, ensure_ascii=False)
        return response

    # ================================================================
    #  节点生命周期
    # ================================================================
    def destroy_node(self):
        for side, driver in self._drivers.items():
            try:
                driver.stop()
            except Exception:
                pass


def main():
    rclpy.init()
    node = FishDriverNode()
    # 2 线程：Thread-1 = service_cb_group（处理阻塞服务调用）
    #         Thread-2 = general_cb_group（处理 timer/订阅 及 /arm_driver_notify 响应）
    # Thread-2 保证 _notify_servo_control 的 done_event 能被触发，不会死锁
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
