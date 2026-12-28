#!/usr/bin/env python3
"""Robot SLAM MCP Server.

通过 rosbridge WebSocket（默认 ws://127.0.0.1:9090）与机器人 ROS2 交互，
以 MCP streamable-http 协议对外提供位置点管理与导航工具（默认端口 7003），并在同端口提供人体跟随 Web 控制台。

工具：
  - add_waypoint(name)      在机器人当前位置添加命名位置点
  - get_map_list()          获取地图列表和当前加载的地图
  - get_waypoint_list()     获取当前地图上的位置点列表
  - navigate_to_waypoint(name)  导航到指定名称的位置点
  - stop_navigation()       停止当前导航/巡逻任务
  - start_person_following()  开启人体跟随
  - stop_person_following()   关闭人体跟随

环境变量：
  ROSBRIDGE_URI         rosbridge 地址，默认 ws://127.0.0.1:9090
  MCP_HOST              监听地址，默认 0.0.0.0
  MCP_PORT              监听端口，默认 7003
  NAV_RESULT_TIMEOUT_S  导航任务终态等待超时（秒），默认 120
"""

import asyncio
import base64
import itertools
import json
import logging
import os
from pathlib import Path
from typing import Any, Optional

import websockets
from mcp.server.fastmcp import FastMCP
from starlette.responses import HTMLResponse, JSONResponse, Response

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)
logger = logging.getLogger("robot_slam_mcp")

ROSBRIDGE_URI = os.environ.get("ROSBRIDGE_URI", "ws://127.0.0.1:9090")
MCP_HOST = os.environ.get("MCP_HOST", "0.0.0.0")
MCP_PORT = int(os.environ.get("MCP_PORT", "7003"))

RECONNECT_DELAY_S = 3.0
SERVICE_TIMEOUT_S = 10.0
FOLLOW_SERVICE_TIMEOUT_S = float(os.environ.get("FOLLOW_SERVICE_TIMEOUT_S", "60"))
POSE_WAIT_TIMEOUT_S = 5.0
NAV_RESULT_TIMEOUT_S = float(os.environ.get("NAV_RESULT_TIMEOUT_S", "120"))

DATA_TYPE_WAYPOINT_NODE = "waypoint_node"
FRAME_ID = "map"
PERSON_FOLLOW_DISTANCE_M = 1.5
PERSON_FOLLOW_ALIGNMENT_TOLERANCE_RAD = 0.08
PERSON_FOLLOW_HEADING_TOLERANCE_RAD = 0.04
PERSON_FOLLOW_REPLAN_PERIOD_S = 0.8
_person_following_active = False

# /task_status 任务状态码（aid_robot_msgs/msg/AidTaskStatus）
TASK_STATUS_IDLE = 0
TASK_STATUS_EXECUTING = 1
TASK_STATUS_SUCCEEDED = 2
TASK_STATUS_FAILED = 3
TASK_STATUS_PAUSED = 4
TASK_STATUS_CANCELLED = 5
TASK_STATUS_LABELS = {
    TASK_STATUS_IDLE: "空闲",
    TASK_STATUS_EXECUTING: "执行中",
    TASK_STATUS_SUCCEEDED: "成功",
    TASK_STATUS_FAILED: "失败",
    TASK_STATUS_PAUSED: "暂停",
    TASK_STATUS_CANCELLED: "取消",
}
TASK_TYPE_NAVIGATION = 0  # task_type：0 单点导航 / 1 巡逻


class RosBridgeClient:
    """rosbridge WebSocket 客户端：连接/自动重连、Service 调用、Topic 发布与订阅。"""

    def __init__(self, uri: str):
        self._uri = uri
        self._ws: Optional[websockets.WebSocketClientProtocol] = None
        self._connected = asyncio.Event()
        self._send_lock = asyncio.Lock()
        self._pending: dict[str, asyncio.Future] = {}
        self._srv_counter = itertools.count()
        self._subscriptions: dict[str, dict] = {}
        self._latest_pose: Optional[dict] = None
        self._pose_updated = asyncio.Event()
        self._latest_task_status: Optional[dict] = None
        self._task_status_updated = asyncio.Event()
        self._follow_image: Optional[bytes] = None
        self._follow_tracker_status: Optional[dict] = None
        self._follow_planner_status: Optional[dict] = None
        self._register_subscriptions()

    @property
    def is_connected(self) -> bool:
        return self._connected.is_set()

    def _register_subscriptions(self) -> None:
        """注册常驻 Topic 订阅；每次（重）连接成功后统一恢复。"""
        self._subscriptions["/base_link_pose"] = {
            "op": "subscribe",
            "id": "subscribe:/base_link_pose:0",
            "topic": "/base_link_pose",
            "type": "geometry_msgs/msg/PoseStamped",
            "throttle_rate": 0,
            "queue_length": 0,
        }
        self._subscriptions["/task_status"] = {
            "op": "subscribe",
            "id": "subscribe:/task_status:0",
            "topic": "/task_status",
            "type": "aid_robot_msgs/msg/AidTaskStatus",
            "throttle_rate": 0,
            "queue_length": 0,
        }

    async def _resubscribe_all(self) -> None:
        """恢复全部已注册订阅（断线重连后还原订阅状态）。"""
        for frame in self._subscriptions.values():
            await self._send(frame)
        if self._subscriptions:
            logger.info("resubscribed %d topic(s)", len(self._subscriptions))

    async def observe_person_following(self, enabled: bool) -> None:
        frames = {
            "/person_tracker/debug/compressed": {
                "op": "subscribe",
                "id": "subscribe:/person_tracker/debug/compressed:0",
                "topic": "/person_tracker/debug/compressed",
                "type": "sensor_msgs/msg/CompressedImage",
                "throttle_rate": 200,
                "queue_length": 1,
            },
            "/person_tracker/status": {
                "op": "subscribe",
                "id": "subscribe:/person_tracker/status:0",
                "topic": "/person_tracker/status",
                "type": "std_msgs/msg/String",
                "throttle_rate": 100,
                "queue_length": 1,
            },
            "/person_path_planner/status": {
                "op": "subscribe",
                "id": "subscribe:/person_path_planner/status:0",
                "topic": "/person_path_planner/status",
                "type": "std_msgs/msg/String",
                "throttle_rate": 100,
                "queue_length": 1,
            },
        }
        for topic, frame in frames.items():
            exists = topic in self._subscriptions
            if enabled and not exists:
                self._subscriptions[topic] = frame
                if self.is_connected:
                    await self._send(frame)
            elif not enabled:
                self._subscriptions.pop(topic, None)
                if exists and self.is_connected:
                    await self._send({
                        "op": "unsubscribe",
                        "id": frame["id"],
                        "topic": topic,
                    })
        if not enabled:
            self._follow_image = None
            self._follow_tracker_status = None
            self._follow_planner_status = None

    def follow_snapshot(self) -> dict:
        return {
            "connected": self.is_connected,
            "tracker": self._follow_tracker_status or {},
            "planner": self._follow_planner_status or {},
            "has_frame": self._follow_image is not None,
        }

    async def run_forever(self) -> None:
        """连接主循环：任何原因断开（异常或远端关闭）都延迟重连并恢复订阅。"""
        while True:
            try:
                async with websockets.connect(
                    self._uri, ping_interval=10, ping_timeout=10
                ) as ws:
                    self._ws = ws
                    self._connected.set()
                    logger.info("rosbridge connected: %s", self._uri)
                    await self._resubscribe_all()
                    await self._reader(ws)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                logger.warning("rosbridge connection error: %s", exc)
            finally:
                self._ws = None
                self._connected.clear()
                self._fail_all_pending("rosbridge connection lost")
            logger.info("reconnecting in %.0fs...", RECONNECT_DELAY_S)
            await asyncio.sleep(RECONNECT_DELAY_S)

    async def _reader(self, ws) -> None:
        async for raw in ws:
            try:
                frame = json.loads(raw)
            except (TypeError, ValueError):
                continue
            op = frame.get("op")
            if op == "service_response":
                fut = self._pending.pop(frame.get("id", ""), None)
                if fut is not None and not fut.done():
                    fut.set_result(frame)
            elif op == "publish":
                topic = frame.get("topic")
                msg = frame.get("msg") or {}
                if topic == "/base_link_pose":
                    pose = msg.get("pose")
                    if isinstance(pose, dict):
                        self._latest_pose = pose
                        self._pose_updated.set()
                        self._pose_updated = asyncio.Event()
                elif topic == "/task_status":
                    if isinstance(msg, dict) and "status" in msg:
                        self._latest_task_status = msg
                        self._task_status_updated.set()
                        self._task_status_updated = asyncio.Event()
                elif topic == "/person_tracker/debug/compressed":
                    try:
                        self._follow_image = base64.b64decode(msg.get("data", ""))
                    except (TypeError, ValueError):
                        continue
                elif topic == "/person_tracker/status":
                    try:
                        self._follow_tracker_status = json.loads(msg.get("data", "{}"))
                    except (TypeError, ValueError):
                        continue
                elif topic == "/person_path_planner/status":
                    try:
                        self._follow_planner_status = json.loads(msg.get("data", "{}"))
                    except (TypeError, ValueError):
                        continue

    def _fail_all_pending(self, reason: str) -> None:
        for fut in self._pending.values():
            if not fut.done():
                fut.set_exception(RuntimeError(reason))
        self._pending.clear()

    async def _send(self, frame: dict) -> None:
        ws = self._ws
        if ws is None:
            raise RuntimeError("rosbridge 未连接")
        async with self._send_lock:
            await ws.send(json.dumps(frame))

    async def call_service(
        self, service: str, args: Optional[dict] = None, timeout: float = SERVICE_TIMEOUT_S
    ) -> dict:
        """调用 ROS Service，返回完整 service_response 帧。"""
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout
        if not self.is_connected:
            logger.info("waiting for rosbridge before calling %s", service)
            try:
                await asyncio.wait_for(self._connected.wait(), timeout)
            except asyncio.TimeoutError:
                raise RuntimeError(f"等待 rosbridge 连接超时（{timeout:.0f}s）")
        remaining = deadline - loop.time()
        if remaining <= 0.0:
            raise RuntimeError(f"等待 rosbridge 连接超时（{timeout:.0f}s）")
        srv_id = f"srv_{next(self._srv_counter)}"
        fut = loop.create_future()
        self._pending[srv_id] = fut
        frame: dict[str, Any] = {"op": "call_service", "id": srv_id, "service": service}
        if args is not None:
            frame["args"] = args
        try:
            await self._send(frame)
            return await asyncio.wait_for(fut, remaining)
        except asyncio.TimeoutError:
            self._pending.pop(srv_id, None)
            raise RuntimeError(f"服务 {service} 调用超时（{timeout:.0f}s）")

    async def publish(self, topic: str, msg: dict) -> None:
        """发布 Topic 消息（不带 type 字段，由 rosbridge 自动推断）。"""
        if not self.is_connected:
            raise RuntimeError("rosbridge 未连接，请确认机器人 rosbridge 已启动")
        await self._send({"op": "publish", "topic": topic, "msg": msg})

    def begin_nav_tracking(self) -> None:
        """清空任务状态缓存，之后收到的 /task_status 才参与导航结果判定。"""
        self._latest_task_status = None
        self._task_status_updated = asyncio.Event()

    async def wait_navigation_result(self, timeout: float = NAV_RESULT_TIMEOUT_S) -> int:
        """等待单点导航任务终态，返回状态码（2 成功 / 3 失败 / 5 取消）。

        暂停（4）视为中间状态继续等待；超时抛出 RuntimeError。
        """
        deadline = asyncio.get_running_loop().time() + timeout
        started = False
        while True:
            remaining = deadline - asyncio.get_running_loop().time()
            if remaining <= 0:
                raise RuntimeError(f"等待导航结果超时（{timeout:.0f}s）")
            try:
                await asyncio.wait_for(self._task_status_updated.wait(), remaining)
            except asyncio.TimeoutError:
                raise RuntimeError(f"等待导航结果超时（{timeout:.0f}s）")
            status_msg = self._latest_task_status
            if status_msg is None:
                continue
            task_type = status_msg.get("task_type")
            if task_type is not None and task_type != TASK_TYPE_NAVIGATION:
                continue
            status = status_msg.get("status")
            if status == TASK_STATUS_EXECUTING:
                started = True
            elif status in (TASK_STATUS_SUCCEEDED, TASK_STATUS_FAILED, TASK_STATUS_CANCELLED):
                return status
            elif status == TASK_STATUS_IDLE and not started:
                # 目标已下发但尚未进入执行，继续等待
                continue

    async def wait_for_pose(self, timeout: float = POSE_WAIT_TIMEOUT_S) -> dict:
        """获取最近一次 /base_link_pose 位姿，等待首帧最多 timeout 秒。"""
        if self._latest_pose is not None:
            return self._latest_pose
        if not self.is_connected:
            raise RuntimeError("rosbridge 未连接，无法获取机器人位姿")
        try:
            await asyncio.wait_for(self._pose_updated.wait(), timeout)
        except asyncio.TimeoutError:
            raise RuntimeError("等待机器人位姿超时（/base_link_pose 无数据）")
        if self._latest_pose is None:
            raise RuntimeError("未获取到机器人位姿")
        return self._latest_pose


ros = RosBridgeClient(ROSBRIDGE_URI)


# ---------- 业务逻辑 ----------

def _values(resp: dict) -> dict:
    values = resp.get("values")
    return values if isinstance(values, dict) else {}


async def get_current_map_id() -> int:
    resp = await ros.call_service("/get_current_map_id")
    values = _values(resp)
    if not values.get("success"):
        raise RuntimeError("获取当前地图失败（/get_current_map_id）")
    map_id = values.get("map_id") or 0
    if not map_id:
        raise RuntimeError("机器人当前未加载任何地图")
    return int(map_id)


def _parse_waypoint_payload(obj: dict) -> Optional[dict]:
    """解析单个位置点 JSON，兼容 pose / position / 扁平坐标三种形态。"""
    if not isinstance(obj, dict):
        return None
    if "pose" in obj and isinstance(obj["pose"], dict):
        pose = obj["pose"]
        return {
            "name": obj.get("name", ""),
            "position": pose.get("position") or {},
            "orientation": pose.get("orientation") or {},
        }
    if "position" in obj:
        return {
            "name": obj.get("name", ""),
            "position": obj.get("position") or {},
            "orientation": obj.get("orientation") or {},
        }
    if "x" in obj or "y" in obj:
        return {
            "name": obj.get("name", ""),
            "position": {
                "x": obj.get("x", 0.0),
                "y": obj.get("y", 0.0),
                "z": obj.get("z", 0.0),
            },
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        }
    return None


def parse_waypoint_list(message: Any) -> list[dict]:
    """解析 /get_map_point_list 的 message（字符串化 JSON 记录数组）。"""
    if not isinstance(message, str) or not message.strip():
        return []
    try:
        records = json.loads(message)
    except ValueError:
        return []
    if not isinstance(records, list):
        return []

    waypoints: list[dict] = []
    for record in records:
        if not isinstance(record, dict):
            continue
        node: Optional[dict] = None
        point_list = record.get("point_list")
        if isinstance(point_list, str) and point_list.strip():
            try:
                payload = json.loads(point_list)
            except ValueError:
                payload = None
            if isinstance(payload, list) and payload:
                node = _parse_waypoint_payload(payload[0])
            elif isinstance(payload, dict):
                node = _parse_waypoint_payload(payload)
        elif isinstance(record.get("position"), dict) or "pose" in record:
            node = _parse_waypoint_payload(record)
        if node is None:
            continue
        node["id"] = record.get("id", 0)
        node["frame_id"] = record.get("frame_id") or FRAME_ID
        waypoints.append(node)
    return waypoints


async def get_maps() -> tuple[int, list[dict]]:
    """获取当前地图 ID 和地图记录列表。"""
    current_resp = await ros.call_service("/get_current_map_id")
    current_values = _values(current_resp)
    if not current_values.get("success"):
        raise RuntimeError("获取当前地图失败（/get_current_map_id）")
    current_map_id = int(current_values.get("map_id") or 0)

    resp = await ros.call_service("/get_map_list")
    values = _values(resp)
    if not values.get("success"):
        raise RuntimeError("获取地图列表失败（/get_map_list）")
    try:
        maps = json.loads(values.get("map_list") or "[]")
    except (TypeError, ValueError):
        raise RuntimeError("地图列表数据格式错误")
    if not isinstance(maps, list):
        raise RuntimeError("地图列表数据格式错误")
    return current_map_id, maps


async def get_waypoints() -> list[dict]:
    map_id = await get_current_map_id()
    resp = await ros.call_service("/get_map_point_list", {
        "map_id": map_id,
        "data_type": DATA_TYPE_WAYPOINT_NODE,
    })
    values = _values(resp)
    if not values.get("success"):
        raise RuntimeError(f"获取位置点列表失败: {values.get('message', '')}")
    message = values.get("message")
    if not isinstance(message, str):
        message = json.dumps(message) if message is not None else ""
    return parse_waypoint_list(message)


# ---------- MCP Server ----------

mcp = FastMCP(
    "robot-slam-mcp",
    host=MCP_HOST,
    port=MCP_PORT,
    stateless_http=True,
)


@mcp.tool()
async def add_waypoint(name: str) -> str:
    """在机器人当前位置添加一个命名位置点（保存到当前地图，可用于后续导航）。

    Args:
        name: 位置点名称，例如 "前台"、"充电桩旁"
    """
    name = name.strip()
    if not name:
        raise ValueError("位置点名称不能为空")
    map_id = await get_current_map_id()
    pose = await ros.wait_for_pose()
    data = json.dumps({
        "position": pose.get("position") or {"x": 0.0, "y": 0.0, "z": 0.0},
        "orientation": pose.get("orientation") or {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        "name": name,
    })
    resp = await ros.call_service("/add_point", {
        "map_id": map_id,
        "frame_id": FRAME_ID,
        "data": data,
        "data_type": DATA_TYPE_WAYPOINT_NODE,
    })
    values = _values(resp)
    if values.get("success"):
        return f"位置点「{name}」添加成功（地图 ID: {map_id}）"
    raise RuntimeError(f"添加位置点失败: {values.get('message', '')}")


@mcp.tool()
async def get_map_list() -> str:
    """获取机器人地图列表，以及当前加载的地图。"""
    current_map_id, maps = await get_maps()
    current_map = next(
        (
            item for item in maps
            if isinstance(item, dict) and item.get("id") == current_map_id
        ),
        None,
    )
    return json.dumps({
        "current_map_id": current_map_id,
        "current_map": current_map,
        "maps": maps,
    }, ensure_ascii=False, indent=2)


@mcp.tool()
async def get_waypoint_list() -> str:
    """获取机器人当前地图上的全部位置点列表（名称、坐标、朝向）。"""
    waypoints = await get_waypoints()
    if not waypoints:
        return "当前地图上没有位置点"
    return json.dumps(waypoints, ensure_ascii=False, indent=2)


@mcp.tool()
async def navigate_to_waypoint(name: str) -> str:
    """导航到指定名称的位置点。阻塞等待任务终态：到达返回成功，失败/取消/超时返回错误。

    Args:
        name: 目标位置点名称（需与已保存的位置点名称完全一致）
    """
    name = name.strip()
    waypoints = await get_waypoints()
    target = next((w for w in waypoints if w.get("name") == name), None)
    if target is None:
        available = "、".join(w.get("name", "") for w in waypoints) or "（无）"
        raise RuntimeError(f"未找到位置点「{name}」，当前可用位置点: {available}")
    pose_stamped = {
        "header": {"stamp": {"sec": 0, "nanosec": 0}, "frame_id": FRAME_ID},
        "pose": {
            "position": target["position"],
            "orientation": target.get("orientation") or {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
    }
    ros.begin_nav_tracking()
    await ros.publish("/nav_to_pose", pose_stamped)
    pos = target["position"]
    logger.info("导航目标已下发「%s」(x=%s, y=%s)，等待任务终态...", name, pos.get("x"), pos.get("y"))
    status = await ros.wait_navigation_result()
    label = TASK_STATUS_LABELS.get(status, str(status))
    if status == TASK_STATUS_SUCCEEDED:
        return f"导航完成：已到达「{name}」（任务状态: {label}）"
    raise RuntimeError(f"导航未到达「{name}」（任务状态: {label}）")


@mcp.tool()
async def stop_navigation() -> str:
    """停止（取消）当前正在执行的导航或巡逻任务。"""
    resp = await ros.call_service("/patrol_control", {"cmd": "cancel"})
    values = _values(resp)
    if values.get("success"):
        return "导航已停止"
    raise RuntimeError(f"停止导航失败: {values.get('message', '')}")


async def call_follow_service(service: str, args: Optional[dict] = None) -> dict:
    loop = asyncio.get_running_loop()
    deadline = loop.time() + FOLLOW_SERVICE_TIMEOUT_S
    last_error = None
    attempt = 0
    while True:
        remaining = deadline - loop.time()
        if remaining <= 0.0:
            raise RuntimeError(
                f"跟随服务 {service} 在 {FOLLOW_SERVICE_TIMEOUT_S:.0f}s 内未就绪：{last_error}")
        attempt += 1
        try:
            response = await ros.call_service(
                service, args, timeout=min(SERVICE_TIMEOUT_S, remaining))
            response_text = json.dumps(response, ensure_ascii=False)
            if response.get("result") is False and (
                "does not exist" in response_text or "not available" in response_text
            ):
                raise RuntimeError(response_text)
            return response
        except RuntimeError as exc:
            last_error = str(exc)
            if attempt == 1:
                logger.info("waiting for follow service %s: %s", service, exc)
            await asyncio.sleep(min(1.0, max(0.0, deadline - loop.time())))


@mcp.tool()
async def start_person_following() -> str:
    """开启人体跟随：保持约 1.5 米距离，持续调整机器人朝向人体，丢失人体即停车。"""
    global _person_following_active

    logger.info("person following start requested")
    resp = await call_follow_service("/person_path_planner/get_parameters", {
        "names": [
            "standoff_distance",
            "keep_last_goal_on_lost",
            "align_threshold",
            "replan_period",
            "rot_tolerance",
            "close_rotate_enable",
        ],
    })
    parameters = _values(resp).get("values")
    if not isinstance(parameters, list) or len(parameters) != 6:
        raise RuntimeError("无法读取人体跟随参数")
    standoff = float(parameters[0].get("double_value", 0.0))
    keep_last_goal = bool(parameters[1].get("bool_value", True))
    align_threshold = float(parameters[2].get("double_value", 1.0))
    replan_period = float(parameters[3].get("double_value", 0.0))
    rot_tolerance = float(parameters[4].get("double_value", 1.0))
    close_rotate = bool(parameters[5].get("bool_value", False))
    heading_config_ok = (
        align_threshold <= PERSON_FOLLOW_ALIGNMENT_TOLERANCE_RAD + 0.001
        and 0.0 < replan_period <= PERSON_FOLLOW_REPLAN_PERIOD_S + 0.001
        and rot_tolerance <= PERSON_FOLLOW_HEADING_TOLERANCE_RAD + 0.001
        and close_rotate
    )
    if (
        abs(standoff - PERSON_FOLLOW_DISTANCE_M) > 0.01
        or keep_last_goal
        or not heading_config_ok
    ):
        raise RuntimeError(
            "人体跟随参数未就绪：需要 1.5 米跟随距离、丢失即停和持续朝向校正，"
            "请检查 person_tracker.launch.py / person_path_follower.launch.py 配置后重启 ros_launch.service"
        )

    resp = await call_follow_service("/person_tracker/start")
    values = _values(resp)
    if values.get("success"):
        _person_following_active = True
        await ros.observe_person_following(True)
        logger.info("person following started")
        return "人体跟随已开启：保持约 1.5 米距离，持续调整朝向，丢失人体后立即停止"
    raise RuntimeError(f"开启人体跟随失败: {values.get('message', '')}")


@mcp.tool()
async def stop_person_following() -> str:
    """关闭人体跟随，停止机器人移动并释放顶部摄像头。"""
    global _person_following_active

    logger.info("person following stop requested")
    resp = await call_follow_service("/person_tracker/stop")
    values = _values(resp)
    if values.get("success"):
        _person_following_active = False
        await ros.observe_person_following(False)
        logger.info("person following stopped")
        return "人体跟随已关闭"
    raise RuntimeError(f"关闭人体跟随失败: {values.get('message', '')}")


async def follow_web_index(request) -> HTMLResponse:
    return HTMLResponse(Path(__file__).with_name("follow_web.html").read_text(encoding="utf-8"))


async def follow_web_status(request) -> JSONResponse:
    snapshot = ros.follow_snapshot()
    snapshot["following"] = bool(
        snapshot["tracker"].get("enabled", _person_following_active))
    return JSONResponse(snapshot, headers={"Cache-Control": "no-store"})


async def follow_web_start(request) -> JSONResponse:
    try:
        message = await start_person_following()
        return JSONResponse({"success": True, "message": message})
    except Exception as exc:
        logger.warning("web start person following failed: %s", exc)
        return JSONResponse({"success": False, "message": str(exc)}, status_code=503)


async def follow_web_stop(request) -> JSONResponse:
    try:
        message = await stop_person_following()
        return JSONResponse({"success": True, "message": message})
    except Exception as exc:
        logger.warning("web stop person following failed: %s", exc)
        return JSONResponse({"success": False, "message": str(exc)}, status_code=503)


async def follow_web_image(request) -> Response:
    image = ros._follow_image
    if image is None:
        return Response(status_code=404)
    return Response(
        content=image,
        media_type="image/jpeg",
        headers={"Cache-Control": "no-store"},
    )


async def main() -> None:
    """rosbridge 常驻连接与 MCP HTTP 服务在同一事件循环中运行。"""
    import uvicorn

    app = mcp.streamable_http_app()
    app.add_route("/", follow_web_index)
    app.add_route("/api/follow/status", follow_web_status)
    app.add_route("/api/follow/start", follow_web_start, methods=["POST"])
    app.add_route("/api/follow/stop", follow_web_stop, methods=["POST"])
    app.add_route("/api/follow/image", follow_web_image)
    ros_task = asyncio.create_task(ros.run_forever())
    try:
        config = uvicorn.Config(
            app,
            host=MCP_HOST,
            port=MCP_PORT,
            log_level="info",
            access_log=False,
        )
        await uvicorn.Server(config).serve()
    finally:
        if _person_following_active:
            try:
                await ros.call_service("/person_tracker/stop", timeout=3.0)
            except Exception as exc:
                logger.warning("failed to stop person following during shutdown: %s", exc)
        ros_task.cancel()
        try:
            await ros_task
        except asyncio.CancelledError:
            pass


if __name__ == "__main__":
    logger.info("starting MCP server on %s:%d (rosbridge: %s)", MCP_HOST, MCP_PORT, ROSBRIDGE_URI)
    asyncio.run(main())
