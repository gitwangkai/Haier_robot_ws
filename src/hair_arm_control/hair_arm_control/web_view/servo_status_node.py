#!/usr/bin/env python3
"""ROS 2 节点 + Flask 界面：显示 servo_control_node 状态并支持模式切换。

用法：
    ros2 run hair_arm_control servo_status_node
"""

import json
import logging
import threading

import rclpy
from rclpy.node import Node, QoSProfile
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String, Bool
from flask import Flask, jsonify, request, render_template_string
from flask_cors import CORS

from aid_robot_msgs.srv import ArmControl

# ---------------------------------------------------------------------------
# Flask 应用
# ---------------------------------------------------------------------------
app = Flask(__name__)
CORS(app)

_ros_node: 'ServoStatusNode | None' = None

# ---------------------------------------------------------------------------
# HTML 单页面模板
# ---------------------------------------------------------------------------
HTML = r'''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Servo Control Status</title>
<style>
  body { font-family: Arial, sans-serif; margin: 24px; background:#f5f5f5; }
  h1   { color:#333; }
  .card {
    background:#fff; border-radius:8px; padding:16px 20px;
    margin-bottom:16px; box-shadow:0 2px 6px rgba(0,0,0,.12);
  }
  .badge {
    display:inline-block; padding:4px 10px; border-radius:12px;
    font-size:.85em; font-weight:bold; color:#fff;
  }
  .badge-pico    { background:#2196f3; }
  .badge-fisheye { background:#4caf50; }
  .badge-busy    { background:#f44336; }
  .badge-ok      { background:#4caf50; }
  .badge-warn    { background:#ff9800; }
  .badge-conn    { background:#00bcd4; }
  .badge-disc    { background:#9e9e9e; }
  table { border-collapse:collapse; width:100%; }
  th,td { text-align:left; padding:8px 12px; border-bottom:1px solid #eee; }
  th    { color:#666; font-size:.85em; }
  .row-label { font-weight:bold; min-width:80px; }
  button {
    padding:8px 18px; border:none; border-radius:6px; cursor:pointer;
    font-size:.95em; margin-right:8px; transition:opacity .15s;
  }
  button:hover    { opacity:.85; }
  button:active   { opacity:.7; }
  button:disabled { opacity:.35; cursor:not-allowed; }
  .btn-pico    { background:#2196f3; color:#fff; }
  .btn-fisheye { background:#4caf50; color:#fff; }
  .btn-power   { background:#e91e63; color:#fff; }
  .btn-off     { background:#607d8b; color:#fff; }
  .btn-refresh { background:#9e9e9e; color:#fff; }
  input[type="text"] {
    padding:7px 10px; border:1px solid #ccc; border-radius:6px;
    font-size:.95em; width:160px;
  }
  input[type="text"]:disabled {
    background:#f0f0f0; color:#777; cursor:not-allowed;
  }
  .msg { margin-top:10px; font-size:.9em; color:#555; min-height:1.2em; }
  .pico-only { display:none; }
  .spinner { display:none; width:14px; height:14px;
    border:2px solid #ccc; border-top-color:#2196f3;
    border-radius:50%; animation:spin .6s linear infinite;
    vertical-align:middle; margin-left:8px; }
  @keyframes spin { to { transform:rotate(360deg); } }
</style>
</head>
<body>
<h1>&#x1F916; Servo Control Status</h1>

<!-- 当前状态 -->
<div class="card">
  <h3 style="margin-top:0">当前状态 <span class="spinner" id="spin"></span></h3>
  <table>
    <tr><th>项目</th><th>值</th></tr>
    <tr><td class="row-label">模式</td><td id="td-mode">—</td></tr>
    <tr><td class="row-label">版本</td><td id="td-version">—</td></tr>
    <tr><td class="row-label">构建时间</td><td id="td-build-time">—</td></tr>
    <tr id="row-pico-ip"><td class="row-label">Pico IP</td><td id="td-ip">—</td></tr>
    <tr class="pico-only" id="row-pico-conn"><td class="row-label">连接状态</td><td id="td-conn">—</td></tr>
  </table>
</div>

<!-- 手臂状态 -->
<div class="card">
  <h3 style="margin-top:0">手臂状态</h3>
  <table>
    <tr><th>手臂</th><th>启用</th><th>需初始化</th><th>忙碌</th><th>复位中</th><th>运动中</th></tr>
    <tr><td>左臂</td>
      <td id="l-enabled">—</td><td id="l-init">—</td>
      <td id="l-busy">—</td><td id="l-reset">—</td><td id="l-move">—</td>
    </tr>
    <tr><td>右臂</td>
      <td id="r-enabled">—</td><td id="r-init">—</td>
      <td id="r-busy">—</td><td id="r-reset">—</td><td id="r-move">—</td>
    </tr>
  </table>
</div>

<!-- 模式切换 -->
<div class="card">
  <h3 style="margin-top:0">模式切换</h3>
  <div style="display:flex;align-items:center;flex-wrap:wrap;gap:10px;">
    <label id="lbl-ip">Pico IP：
      <input type="text" id="pico-ip" placeholder="192.168.112.79">
    </label>
    <button id="btn-pico"    class="btn-pico"    onclick="switchMode('pico')">切换 Pico 模式</button>
    <button id="btn-fisheye" class="btn-fisheye" onclick="switchMode('fisheye')">切换 鱼眼 模式</button>
    <button class="btn-refresh" onclick="fetchStatus();fetchArmStatus()">刷新</button>
    <button id="btn-vis" class="btn-pico" onclick="toggleVis()">开启可视化</button>
  </div>
  <div class="msg" id="msg-switch"></div>
</div>

<!-- /arm_status 话题状态 -->
<div class="card">
  <h3 style="margin-top:0">驱动状态 <small style="font-size:.7em;color:#999">/arm_status</small>
    <span class="spinner" id="spin-drv"></span></h3>
  <table>
    <tr><th>手臂</th><th>驱动状态</th><th>错误码</th><th>机器人状态</th><th>鱼眼在线</th></tr>
    <tr><td>左臂</td><td id="drv-l-status">—</td><td id="drv-l-err">—</td><td id="drv-l-state">—</td><td id="drv-l-fish">—</td></tr>
    <tr><td>右臂</td><td id="drv-r-status">—</td><td id="drv-r-err">—</td><td id="drv-r-state">—</td><td id="drv-r-fish">—</td></tr>
  </table>
  <div style="margin-top:10px">
    <div><strong>左臂关节(°):</strong> <span id="drv-l-joints" style="font-family:monospace;font-size:.85em">—</span></div>
    <div><strong>右臂关节(°):</strong> <span id="drv-r-joints" style="font-family:monospace;font-size:.85em">—</span></div>
  </div>
  <div class="msg" id="msg-drv"></div>
</div>

<!-- Pico 上下电（仅 pico 模式显示） -->
<div class="card pico-only" id="card-power">
  <h3 style="margin-top:0">手臂上下电</h3>
  <div style="display:flex;flex-wrap:wrap;gap:10px;">
    <button class="btn-power" onclick="armPower('left',true)">左臂上电</button>
    <button class="btn-off"   onclick="armPower('left',false)">左臂下电</button>
    <button class="btn-power" onclick="armPower('right',true)">右臂上电</button>
    <button class="btn-off"   onclick="armPower('right',false)">右臂下电</button>
  </div>
  <div class="msg" id="msg-power"></div>
</div>

<script>
let currentMode = null;

function badge(text, cls) { return '<span class="badge '+cls+'">'+text+'</span>'; }
function boolBadge(val, tt, tc, ft, fc) { return val ? badge(tt, tc) : badge(ft, fc); }

function setPicoOnlyVisible(show) {
  document.querySelectorAll('.pico-only').forEach(el => {
    el.style.display = show ? (el.tagName==='TR' ? 'table-row' : 'block') : 'none';
  });
}

function fillArm(p, arm) {
  if (!arm) return;
  document.getElementById(p+'-enabled').innerHTML = boolBadge(arm.enabled,'是','badge-ok','否','badge-warn');
  document.getElementById(p+'-init').innerHTML    = boolBadge(arm.needs_init,'是','badge-warn','否','badge-ok');
  document.getElementById(p+'-busy').innerHTML    = boolBadge(arm.is_busy,'忙','badge-busy','空闲','badge-ok');
  document.getElementById(p+'-reset').innerHTML   = boolBadge(arm.resetting,'是','badge-warn','否','badge-ok');
  document.getElementById(p+'-move').innerHTML    = boolBadge(arm.moving,'是','badge-pico','否','badge-ok');
}

function fetchStatus() {
  document.getElementById('spin').style.display = 'inline-block';
  fetch('/api/status')
    .then(r => r.json())
    .then(data => {
      document.getElementById('spin').style.display = 'none';
      if (data.code !== 200) { document.getElementById('td-mode').textContent='获取失败'; return; }

      currentMode = data.mode;
      const isPico = currentMode === 'pico';

      document.getElementById('td-mode').innerHTML = isPico
        ? badge('Pico VR','badge-pico') : badge('鱼眼','badge-fisheye');

      document.getElementById('td-version').textContent = data.version || '—';
      document.getElementById('td-build-time').textContent = data.build_time || '—';

      // IP 行始终显示,pico 模式时只读；连接状态和上下电卡片仅 pico 模式可见
      setPicoOnlyVisible(isPico);
      const ipEl = document.getElementById('pico-ip');
      document.getElementById('td-ip').textContent = data.pico_ip || '—';
      if (isPico) {
        // pico 模式：输入框显示当前 IP 且只读
        ipEl.value = data.pico_ip || '';
        ipEl.disabled = true;
        document.getElementById('td-conn').innerHTML = data.pico_connected
          ? badge('已连接','badge-conn') : badge('未连接','badge-disc');
      } else {
        // 鱼眼模式：输入框可编辑（预填上次 pico IP）
        ipEl.disabled = false;
        if (data.pico_ip && !ipEl.value) ipEl.value = data.pico_ip;
      }

      // 互斥按钮
      document.getElementById('btn-pico').disabled    = isPico;
      document.getElementById('btn-fisheye').disabled = !isPico;

      fillArm('l', (data.arms||{}).left);
      fillArm('r', (data.arms||{}).right);
    })
    .catch(() => {
      document.getElementById('spin').style.display = 'none';
      document.getElementById('td-mode').textContent = '服务不可用';
    });
}

function switchMode(target) {
  const msgEl = document.getElementById('msg-switch');
  msgEl.textContent = '正在切换…'; msgEl.style.color='#555';
  const body = { act: target==='pico' ? 'switch_pico_mode' : 'switch_fish_mode', data:{} };
  if (target === 'pico') {
    const ip = document.getElementById('pico-ip').value.trim();
    if (ip) body.data.ip = ip;
  }
  document.getElementById('btn-pico').disabled = true;
  document.getElementById('btn-fisheye').disabled = true;
  fetch('/api/switch', {
    method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)
  }).then(r=>r.json()).then(data=>{
    if (data.code===200) { msgEl.style.color='#4caf50'; msgEl.textContent='✅ 切换成功'; }
    else { msgEl.style.color='#f44336'; msgEl.textContent='❌ '+(data.msg||'切换失败'); }
    fetchStatus();
  }).catch(()=>{ msgEl.textContent='❌ 请求失败'; fetchStatus(); });
}

function armPower(side, on) {
  const msgEl = document.getElementById('msg-power');
  msgEl.textContent = '正在操作…'; msgEl.style.color='#555';
  fetch('/api/arm_power', {
    method:'POST', headers:{'Content-Type':'application/json'},
    body: JSON.stringify({side:side, on:on})
  }).then(r=>r.json()).then(data=>{
    if (data.code===200) { msgEl.style.color='#4caf50'; msgEl.textContent='✅ '+(on?'上电':'下电')+'成功'; }
    else { msgEl.style.color='#f44336'; msgEl.textContent='❌ '+(data.msg||'操作失败'); }
    setTimeout(fetchStatus, 1000);
  }).catch(()=>{ msgEl.textContent='❌ 请求失败'; });
}

fetchStatus();
fetchArmStatus();
setInterval(fetchArmStatus, 2000);

let visEnabled = false;
function toggleVis() {
  const newState = !visEnabled;
  fetch('/api/toggle_vis', {
    method:'POST', headers:{'Content-Type':'application/json'},
    body: JSON.stringify({enabled: newState})
  }).then(r=>r.json()).then(data=>{
    if (data.code===200) { visEnabled = newState; updateVisBtn(); }
  }).catch(()=>{});
}
function updateVisBtn() {
  const btn = document.getElementById('btn-vis');
  btn.textContent = visEnabled ? '关闭可视化' : '开启可视化';
  btn.className = visEnabled ? 'btn-off' : 'btn-pico';
}

function drvBadge(val) {
  const map = {idle:'空闲', ready:'就绪', resetting:'复位中', stopping:'关机中'};
  const cls = {idle:'badge-ok', ready:'badge-conn', resetting:'badge-warn', stopping:'badge-busy'};
  const t = map[val] || val || '—';
  const c = cls[val] || 'badge-warn';
  return badge(t, c);
}

function fetchArmStatus() {
  document.getElementById('spin-drv').style.display = 'inline-block';
  fetch('/api/arm_status')
    .then(r => r.json())
    .then(data => {
      document.getElementById('spin-drv').style.display = 'none';
      document.getElementById('msg-drv').textContent = '';
      document.getElementById('drv-l-status').innerHTML = drvBadge(data.left);
      document.getElementById('drv-r-status').innerHTML = drvBadge(data.right);
      const fish = data.fisheye || {};
      document.getElementById('drv-l-fish').innerHTML = boolBadge(fish.left_online,'在线','badge-conn','离线','badge-disc');
      document.getElementById('drv-r-fish').innerHTML = boolBadge(fish.right_online,'在线','badge-conn','离线','badge-disc');
      // 错误码 / 状态码 / 关节角度
      function fillRobotInfo(prefix, info) {
        if (!info) {
          document.getElementById(prefix+'-err').textContent = '—';
          document.getElementById(prefix+'-state').textContent = '—';
          document.getElementById(prefix+'-joints').textContent = '—';
          return;
        }
        const ec = info.error_code;
        document.getElementById(prefix+'-err').innerHTML = ec === 0 ? badge('0','badge-ok') : badge(ec,'badge-busy');
        document.getElementById(prefix+'-state').textContent = info.robot_state;
        const angles = info.joint_angles_deg || [];
        document.getElementById(prefix+'-joints').textContent = angles.map(a => a.toFixed(2)).join(', ') || '—';
      }
      fillRobotInfo('drv-l', data.left_robot_info);
      fillRobotInfo('drv-r', data.right_robot_info);
    })
    .catch(() => {
      document.getElementById('spin-drv').style.display = 'none';
      document.getElementById('msg-drv').textContent = '话题不可用（fish_driver_node 未运行？）';
    });
}
</script>
</body>
</html>
'''

# ---------------------------------------------------------------------------
# REST API
# ---------------------------------------------------------------------------

@app.route('/')
def index():
    return render_template_string(HTML)


@app.route('/api/status')
def api_status():
    if _ros_node is None:
        return jsonify({'code': 503, 'msg': 'ROS node not ready'})
    result = _ros_node.call_arm_notify({'act': 'get_status'})
    if result is None:
        return jsonify({'code': 503, 'msg': 'Service unavailable'})
    return jsonify(result)


@app.route('/api/switch', methods=['POST'])
def api_switch():
    if _ros_node is None:
        return jsonify({'code': 503, 'msg': 'ROS node not ready'})
    body = request.get_json(silent=True) or {}
    act = body.get('act', '')
    data = body.get('data', {})
    if act not in ('switch_pico_mode', 'switch_fish_mode'):
        return jsonify({'code': 400, 'msg': 'unknown act'})
    result = _ros_node.call_arm_notify({'act': act, 'data': data})
    if result is None:
        return jsonify({'code': 503, 'msg': 'Service unavailable'})
    return jsonify(result)


@app.route('/api/toggle_vis', methods=['POST'])
def api_toggle_vis():
    if _ros_node is None:
        return jsonify({'code': 503, 'msg': 'ROS node not ready'})
    body = request.get_json(silent=True) or {}
    enabled = bool(body.get('enabled', False))
    _ros_node.publish_vis_toggle(enabled)
    return jsonify({'code': 200, 'msg': 'ok', 'enabled': enabled})


@app.route('/api/arm_status')
def api_arm_status():
    if _ros_node is None:
        return jsonify({'code': 503, 'msg': 'ROS node not ready'})
    data = _ros_node.get_arm_status()
    if data is None:
        return jsonify({'code': 503, 'msg': '/arm_status topic not available'})
    return jsonify(data)


@app.route('/api/arm_power', methods=['POST'])
def api_arm_power():
    if _ros_node is None:
        return jsonify({'code': 503, 'msg': 'ROS node not ready'})
    body = request.get_json(silent=True) or {}
    side = body.get('side', '')
    on = bool(body.get('on', True))
    if side not in ('left', 'right'):
        return jsonify({'code': 400, 'msg': 'side must be left or right'})
    act = f'{side}_start' if on else f'{side}_stop'
    result = _ros_node.call_arm_control({'act': act, 'reqid': 0, 'data': ''})
    if result is None:
        return jsonify({'code': 503, 'msg': '/arm_control_act service unavailable'})
    return jsonify(result)


# ---------------------------------------------------------------------------
# ROS 节点
# ---------------------------------------------------------------------------

class ServoStatusNode(Node):
    def __init__(self):
        super().__init__('servo_status_node')
        self._notify_client = self.create_client(ArmControl, '/arm_driver_notify')
        self._control_client = self.create_client(ArmControl, '/arm_control_act')
        self._arm_status_cache = None
        self._arm_status_lock = threading.Lock()
        _RT_QOS = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(String, '/arm_status', self._on_arm_status, _RT_QOS)
        self._vis_pub = self.create_publisher(Bool, '/enable_meshcat_display', 1)
        self.get_logger().info('ServoStatusNode started')

    def _on_arm_status(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self._arm_status_lock:
            self._arm_status_cache = data

    def get_arm_status(self):
        with self._arm_status_lock:
            return self._arm_status_cache

    def _call_service(self, client, payload: dict, timeout: float = 5.0):
        """通用异步服务调用（阻塞调用线程，executor 在另一线程运行）"""
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().info(f'{client.srv_name} service not available')
            return None
        req = ArmControl.Request()
        req.request = json.dumps(payload, ensure_ascii=False)

        done_event = threading.Event()
        result = [None]

        def _on_done(future):
            try:
                result[0] = json.loads(future.result().response)
            except Exception as e:
                self.get_logger().info(f'service callback error: {e}')
            finally:
                done_event.set()

        future = client.call_async(req)
        future.add_done_callback(_on_done)
        done_event.wait(timeout=timeout)
        return result[0]

    def call_arm_notify(self, payload: dict):
        return self._call_service(self._notify_client, payload)

    def call_arm_control(self, payload: dict):
        act = payload.get('act', '')
        # 上电/下电超时 60 秒，其它操作 10 秒
        if act.endswith('_start') or act.endswith('_stop'):
            timeout = 60.0
        else:
            timeout = 10.0
        return self._call_service(self._control_client, payload, timeout=timeout)

    def publish_vis_toggle(self, enabled: bool):
        msg = Bool()
        msg.data = enabled
        self._vis_pub.publish(msg)
        self.get_logger().info(f'Published /enable_meshcat_display: {enabled}')


# ---------------------------------------------------------------------------
# 入口
# ---------------------------------------------------------------------------

def main(args=None):
    global _ros_node
    rclpy.init(args=args)
    node = ServoStatusNode()
    _ros_node = node

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    def _spin():
        try:
            executor.spin()
        except (rclpy.executors.ExternalShutdownException, Exception):
            pass

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    logging.getLogger('werkzeug').setLevel(logging.WARNING)

    port = 8083
    node.get_logger().info(f'Web status server: http://0.0.0.0:{port}')
    try:
        app.run(host='0.0.0.0', port=port, debug=False, use_reloader=False, threaded=True)
    except KeyboardInterrupt:
        pass
    finally:
        # 先让 spin 线程感知到 shutdown 并自然退出
        try:
            rclpy.shutdown()
        except Exception:
            pass
        spin_thread.join(timeout=3.0)
        try:
            node.destroy_node()
        except Exception:
            pass


if __name__ == '__main__':
    main()
