"""Lightweight ROS 2 / OpenCV stubs for offline unit testing of aid_person_follow.

Allows importing and instantiating ``PersonPathPlannerNode`` and
``PersonTrackerNode`` on hosts without ROS 2 Humble, OpenCV, or QNN ``aidlite``.
"""
import math
import sys
import types
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))


def _ensure_module(name, **attrs):
    mod = sys.modules.get(name)
    if mod is None or not getattr(mod, "_is_aid_test_stub", False):
        mod = types.ModuleType(name)
        mod._is_aid_test_stub = True
        sys.modules[name] = mod
    for key, value in attrs.items():
        setattr(mod, key, value)
    return mod


class Stamp:
    def __init__(self, seconds=0.0):
        self.sec = int(seconds)
        self.nanosec = int(round((seconds - int(seconds)) * 1e9))


class Header:
    def __init__(self, seconds=0.0, frame_id=""):
        self.stamp = Stamp(seconds)
        self.frame_id = frame_id


class Time:
    def __init__(self, nanoseconds=0, seconds=0.0, clock_type=None):
        if nanoseconds:
            self.nanoseconds = int(nanoseconds)
        else:
            self.nanoseconds = int(round(float(seconds) * 1e9))

    @classmethod
    def from_msg(cls, msg):
        return cls(nanoseconds=int(msg.sec) * 1_000_000_000 + int(msg.nanosec))

    def to_msg(self):
        return Stamp(self.nanoseconds / 1e9)


class Duration:
    def __init__(self, seconds=0.0, nanoseconds=0):
        self.nanoseconds = int(nanoseconds) + int(round(float(seconds) * 1e9))


class Parameter:
    def __init__(self, name, value=None):
        self.name = name
        self.value = value


class Vector3:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)


class Quaternion:
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)
        self.w = float(w)


class Pose:
    def __init__(self):
        self.position = Vector3()
        self.orientation = Quaternion()


class PoseStamped:
    def __init__(self, x=0.0, y=0.0, z=0.0, frame_id="odom", seconds=0.0):
        self.header = Header(seconds=seconds, frame_id=frame_id)
        self.pose = Pose()
        self.pose.position.x = float(x)
        self.pose.position.y = float(y)
        self.pose.position.z = float(z)


class Twist:
    def __init__(self):
        self.linear = Vector3()
        self.angular = Vector3()


class Transform:
    def __init__(self, x=0.0, y=0.0, z=0.0, yaw=0.0):
        self.translation = Vector3(x, y, z)
        self.rotation = Quaternion(0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class TransformStamped:
    def __init__(self, x=0.0, y=0.0, z=0.0, yaw=0.0, frame_id="odom", child="base_link"):
        self.header = Header(0.0, frame_id)
        self.child_frame_id = child
        self.transform = Transform(x, y, z, yaw)


class Path:
    def __init__(self):
        self.header = Header()
        self.poses = []


class FollowPath:
    class Goal:
        def __init__(self):
            self.path = None
            self.controller_id = ""
            self.goal_checker_id = ""


class String:
    def __init__(self, data=""):
        self.data = data


class Int32:
    def __init__(self, data=0):
        self.data = int(data)


class Float32:
    def __init__(self, data=0.0):
        self.data = float(data)


class Float32MultiArray:
    def __init__(self, data=()):
        self.data = list(data)


class CompressedImage:
    def __init__(self, data=b"", fmt="jpeg", seconds=0.0, frame_id="head_camera_link"):
        self.header = Header(seconds=seconds, frame_id=frame_id)
        self.format = fmt
        self.data = data


class Image:
    def __init__(self, data=b"", encoding="bgr8", width=0, height=0, step=0,
                 seconds=0.0, frame_id="head_camera_link"):
        self.header = Header(seconds=seconds, frame_id=frame_id)
        self.encoding = encoding
        self.width = width
        self.height = height
        self.step = step
        self.data = data


class CameraInfo:
    def __init__(self):
        self.header = Header()
        self.width = 640
        self.height = 480
        self.k = [0.0] * 9


class JointState:
    def __init__(self):
        self.header = Header()
        self.name = []
        self.position = []


class LaserScan:
    def __init__(self, ranges=(), angle_min=-math.pi, angle_increment=0.01,
                 range_min=0.05, range_max=10.0, seconds=0.0, frame_id="base_scan"):
        self.header = Header(seconds=seconds, frame_id=frame_id)
        self.ranges = list(ranges)
        self.angle_min = angle_min
        self.angle_increment = angle_increment
        self.range_min = range_min
        self.range_max = range_max


class PointField:
    INT8 = 1
    UINT8 = 2
    INT16 = 3
    UINT16 = 4
    INT32 = 5
    UINT32 = 6
    FLOAT32 = 7
    FLOAT64 = 8

    def __init__(self, name="", offset=0, datatype=FLOAT32, count=1):
        self.name = name
        self.offset = offset
        self.datatype = datatype
        self.count = count


class PointCloud2:
    def __init__(self):
        self.header = Header()
        self.height = 1
        self.width = 0
        self.fields = []
        self.is_bigendian = False
        self.point_step = 0
        self.row_step = 0
        self.is_dense = True
        self.data = b""


class SetBool:
    class Request:
        def __init__(self, data=False):
            self.data = data

    class Response:
        def __init__(self):
            self.success = False
            self.message = ""


class Trigger:
    class Request:
        pass

    class Response:
        def __init__(self):
            self.success = False
            self.message = ""


class ControlLaunch:
    class Request:
        def __init__(self):
            self.launch_file = ""

    class Response:
        def __init__(self):
            self.success = True
            self.message = ""


class SelectPerson:
    class Request:
        def __init__(self, box=(0, 0, 100, 200), box_in_raw_image=False,
                     enable_tracking=True, enable_follow=False):
            self.box = list(box)
            self.box_in_raw_image = box_in_raw_image
            self.enable_tracking = enable_tracking
            self.enable_follow = enable_follow

    class Response:
        def __init__(self):
            self.success = False
            self.message = ""
            self.track_id = -1


class FakePublisher:
    def __init__(self, topic):
        self.topic = topic
        self.messages = []
        self.sub_count = 0

    def publish(self, msg):
        self.messages.append(msg)

    def get_subscription_count(self):
        return self.sub_count


class FakeFuture:
    def __init__(self, result_value=None):
        self._result = result_value
        self._callbacks = []

    def add_done_callback(self, cb):
        self._callbacks.append(cb)

    def result(self):
        return self._result

    def resolve(self, value):
        self._result = value
        for cb in list(self._callbacks):
            cb(self)


class FakeActionClient:
    def __init__(self, node, action_type, action_name):
        self.node = node
        self.action_type = action_type
        self.action_name = action_name
        self.sent_goals = []
        self.destroyed = False

    def send_goal_async(self, goal):
        fut = FakeFuture()
        self.sent_goals.append((goal, fut))
        return fut

    def destroy(self):
        self.destroyed = True


class FakeLogger:
    def __init__(self):
        self.records = []

    def info(self, msg):
        self.records.append(("info", msg))

    def warning(self, msg):
        self.records.append(("warning", msg))

    def error(self, msg):
        self.records.append(("error", msg))

    def debug(self, msg):
        self.records.append(("debug", msg))


class FakeClock:
    def __init__(self):
        self.nanoseconds = 1_000_000_000

    def now(self):
        return Time(nanoseconds=self.nanoseconds)


class FakeNode:
    _param_overrides = {}

    def __init__(self, name):
        self._name = name
        self._logger = FakeLogger()
        self._clock = FakeClock()
        self._params = {}
        self._publishers = {}
        self._subscriptions = []
        self._services = {}
        self._clients = {}
        self._timers = []

    def declare_parameter(self, name, default_value):
        val = self._param_overrides.get(name, default_value)
        param = Parameter(name, val)
        self._params[name] = param
        return param

    def set_parameters(self, params):
        for p in params:
            self._params[p.name] = p

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return self._clock

    def create_publisher(self, msg_type, topic, qos):
        pub = FakePublisher(topic)
        self._publishers[topic] = pub
        return pub

    def create_subscription(self, msg_type, topic, callback, qos):
        sub = types.SimpleNamespace(msg_type=msg_type, topic=topic, callback=callback, qos=qos)
        self._subscriptions.append(sub)
        return sub

    def create_service(self, srv_type, name, callback):
        srv = types.SimpleNamespace(srv_type=srv_type, name=name, callback=callback)
        self._services[name] = srv
        return srv

    def create_client(self, srv_type, name):
        client = types.SimpleNamespace(
            srv_type=srv_type,
            name=name,
            service_is_ready=lambda: False,
            call_async=lambda req: FakeFuture(),
        )
        self._clients[name] = client
        return client

    def create_timer(self, period, callback):
        timer = types.SimpleNamespace(period=period, callback=callback, cancelled=False)
        self._timers.append(timer)
        return timer

    def destroy_timer(self, timer):
        timer.cancelled = True

    def get_topic_names_and_types(self):
        return []


class FakeBuffer:
    def __init__(self):
        self.transforms = {}
        self.lookup_calls = 0
        self.can_transform_calls = 0

    def can_transform(self, parent, child, stamp, timeout=None):
        self.can_transform_calls += 1
        return (parent, child) in self.transforms

    def lookup_transform(self, parent, child, stamp, timeout=None):
        self.lookup_calls += 1
        if (parent, child) not in self.transforms:
            raise RuntimeError(f"missing TF {parent} <- {child}")
        return self.transforms[(parent, child)]


class FakeTransformListener:
    init_count = 0
    instances = []

    def __init__(self, buffer, node):
        type(self).init_count += 1
        type(self).instances.append((buffer, node))
        self.buffer = buffer
        self.node = node


def install_ros_stubs():
    """Install idempotent ROS 2 / cv2 / aid_robot_msgs stubs into sys.modules."""
    _ensure_module(
        "cv2",
        IMREAD_COLOR=1,
        IMWRITE_JPEG_QUALITY=1,
        COLOR_RGB2BGR=4,
        COLOR_BGRA2BGR=1,
        COLOR_RGBA2BGR=3,
        COLOR_GRAY2BGR=8,
        COLOR_HSV2BGR=54,
        COLORMAP_JET=2,
        FONT_HERSHEY_SIMPLEX=0,
        INTER_LINEAR=1,
        BORDER_CONSTANT=0,
        setNumThreads=lambda n: None,
        imdecode=lambda buf, flags: None,
        imencode=lambda ext, img, params=None: (True, __import__("numpy").frombuffer(b"jpg", dtype=__import__("numpy").uint8)),
        flip=lambda img, code: img,
        cvtColor=lambda img, code: img,
        resize=lambda img, size, interpolation=1: img,
        copyMakeBorder=lambda img, t, b, l, r, borderType=0, value=None: img,
        rectangle=lambda *a, **kw: None,
        circle=lambda *a, **kw: None,
        putText=lambda *a, **kw: None,
        applyColorMap=lambda img, cmap: img,
    )

    _ensure_module("rclpy", init=lambda args=None: None, spin=lambda node: None,
                   ok=lambda: False, shutdown=lambda: None)
    _ensure_module("rclpy.node", Node=FakeNode)
    _ensure_module("rclpy.parameter", Parameter=Parameter)
    _ensure_module("rclpy.time", Time=Time)
    _ensure_module("rclpy.duration", Duration=Duration)
    _ensure_module("rclpy.action", ActionClient=FakeActionClient)
    _ensure_module(
        "rclpy.qos",
        DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1, VOLATILE=2),
        HistoryPolicy=types.SimpleNamespace(KEEP_LAST=1),
        ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2),
        QoSProfile=lambda **kwargs: types.SimpleNamespace(**kwargs),
        qos_profile_sensor_data=object(),
    )
    _ensure_module("tf2_ros", Buffer=FakeBuffer, TransformListener=FakeTransformListener)
    _ensure_module("geometry_msgs")
    _ensure_module("geometry_msgs.msg", PoseStamped=PoseStamped, Twist=Twist, Vector3=Vector3)
    _ensure_module("nav2_msgs")
    _ensure_module("nav2_msgs.action", FollowPath=FollowPath)
    _ensure_module("nav_msgs")
    _ensure_module("nav_msgs.msg", Path=Path)
    _ensure_module("sensor_msgs")
    _ensure_module(
        "sensor_msgs.msg",
        CameraInfo=CameraInfo,
        CompressedImage=CompressedImage,
        Image=Image,
        JointState=JointState,
        LaserScan=LaserScan,
        PointCloud2=PointCloud2,
        PointField=PointField,
    )
    _ensure_module("std_msgs")
    _ensure_module("std_msgs.msg", Float32=Float32, Float32MultiArray=Float32MultiArray,
                   Int32=Int32, String=String)
    _ensure_module("std_srvs")
    _ensure_module("std_srvs.srv", SetBool=SetBool, Trigger=Trigger)
    _ensure_module("aidlite")
    _ensure_module("aid_robot_msgs")
    _ensure_module("aid_robot_msgs.srv", ControlLaunch=ControlLaunch, SelectPerson=SelectPerson)
