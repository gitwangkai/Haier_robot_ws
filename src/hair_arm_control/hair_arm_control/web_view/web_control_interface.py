#!/usr/bin/env python3
"""Web Control Interface for Handle Fixing Operation
通过 Flask + SocketIO 提供 Web 控制界面，用于：
- 设置和显示 Pico VR 手柄 IP
- 启动/停止控制系统（互斥操作，异步非阻塞）
- 显示当前系统状态
- 设置和查询机械臂速度
- 防重复点击 + 前台提示 + 后台异步执行
"""

import logging
import threading
from datetime import datetime
from typing import Optional

from flask import Flask, render_template_string, jsonify, request
from flask_socketio import SocketIO, emit
from flask_cors import CORS

# ---------------------------------------------------------------------------
# Flask 应用初始化
# ---------------------------------------------------------------------------
app = Flask(__name__)
app.config['SECRET_KEY'] = 'haier_robot_control_secret'
CORS(app)
# 兼容低版本 SocketIO 配置
socketio = SocketIO(app, cors_allowed_origins="*", async_mode='threading', ping_timeout=60, ping_interval=25)

# ---------------------------------------------------------------------------
# 全局状态变量（线程安全访问需要锁）
# ---------------------------------------------------------------------------
state_lock = threading.Lock()

# 系统状态
system_status = {
    'is_started': False,
    'is_starting': False,
    'is_stopping': False,
    'pico_connected': False,
    'robot_connected': False,
    'last_update': datetime.now().isoformat(),
    'action_status': {
        'is_executing': False,
        'action_name': None,
        'total_poses': 0,
        'current_pose': 0,
        'current_loop': 0,
        'total_loops': 1
    }
}

# 控制节点引用（由外部设置）
control_node: Optional[object] = None

# 日志缓冲区（最多保留100条）
log_buffer = []
MAX_LOG_ENTRIES = 100

# 全局防重复提交锁
web_request_lock = threading.Lock()

# ---------------------------------------------------------------------------
# 工具函数
# ---------------------------------------------------------------------------
def log_action(message: str, level: str = 'info') -> None:
    """记录日志并通过 SocketIO 推送到前端"""
    timestamp = datetime.now().strftime('%H:%M:%S')
    log_entry = {
        'time': timestamp,
        'level': level,
        'message': message
    }
    with state_lock:
        log_buffer.append(log_entry)
        if len(log_buffer) > MAX_LOG_ENTRIES:
            log_buffer.pop(0)

    # 使用全局 socketio.emit 避免上下文问题
    try:
        socketio.emit('log_update', log_entry)
    except:
        pass

    prefix = {
        'info': 'ℹ️ ',
        'warning': '⚠️ ',
        'error': '❌',
        'success': '✅'
    }.get(level, '')
    print(f"[{timestamp}] {prefix} {message}")

def push_action_status():
    """主动推送动作状态（供控制节点调用）"""
    if control_node:
        with state_lock:
            action_status = control_node.get_action_execution_status()
            try:
                socketio.emit('action_status_update', action_status)
            except:
                pass

def update_system_status() -> None:
    """更新系统状态并推送到前端"""
    with state_lock:
        system_status['last_update'] = datetime.now().isoformat()
        try:
            socketio.emit('status_update', system_status)
            if control_node:
                action_status = control_node.get_action_execution_status()
                socketio.emit('action_status_update', action_status)
        except:
            pass

# ---------------------------------------------------------------------------
# HTML 模板（嵌入式单页面应用）
# ---------------------------------------------------------------------------
HTML_TEMPLATE = '''
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>海尔机器人控制面板</title>
    <script src="https://cdn.socket.io/4.5.4/socket.io.min.js"></script>
    <style>
        * { margin: 0; padding: 0; box-sizing: border-box; }
        body {
            font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif;
            background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);
            min-height: 100vh;
            padding: 20px;
        }
        .container {
            max-width: 1200px;
            margin: 0 auto;
        }
        .header {
            background: white;
            border-radius: 12px;
            padding: 30px;
            box-shadow: 0 4px 6px rgba(0,0,0,0.1);
            margin-bottom: 20px;
        }
        .header h1 {
            color: #333;
            font-size: 28px;
            margin-bottom: 10px;
        }
        .status-bar {
            display: flex;
            gap: 15px;
            margin-top: 15px;
        }
        .status-badge {
            padding: 6px 12px;
            border-radius: 20px;
            font-size: 14px;
            font-weight: 500;
        }
        .status-active { background: #10b981; color: white; }
        .status-inactive { background: #6b7280; color: white; }
        .status-connected { background: #3b82f6; color: white; }

        .grid {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(350px, 1fr));
            gap: 20px;
            margin-bottom: 20px;
        }
        .card {
            background: white;
            border-radius: 12px;
            padding: 25px;
            box-shadow: 0 4px 6px rgba(0,0,0,0.1);
        }
        .card h2 {
            color: #333;
            font-size: 20px;
            margin-bottom: 20px;
            border-bottom: 2px solid #667eea;
            padding-bottom: 10px;
        }

        .control-group {
            margin-bottom: 20px;
        }
        .control-group label {
            display: block;
            color: #555;
            font-weight: 500;
            margin-bottom: 8px;
        }
        .control-group input[type="text"],
        .control-group input[type="number"] {
            width: 100%;
            padding: 10px;
            border: 2px solid #e5e7eb;
            border-radius: 6px;
            font-size: 14px;
            transition: border-color 0.3s;
        }
        .control-group input:focus {
            outline: none;
            border-color: #667eea;
        }

        .btn {
            padding: 12px 24px;
            border: none;
            border-radius: 8px;
            font-size: 16px;
            font-weight: 600;
            cursor: pointer;
            transition: all 0.3s;
            width: 100%;
            margin-bottom: 10px;
        }
        .btn:hover {
            transform: translateY(-2px);
            box-shadow: 0 4px 12px rgba(0,0,0,0.15);
        }
        .btn-primary { background: #667eea; color: white; }
        .btn-success { background: #10b981; color: white; }
        .btn-danger { background: #ef4444; color: white; }
        .btn-secondary { background: #6b7280; color: white; }
        .btn:disabled {
            opacity: 0.5;
            cursor: not-allowed;
            transform: none;
            pointer-events: none;
        }

        .slider-group {
            margin-bottom: 20px;
        }
        .slider-group label {
            display: block;
            color: #555;
            font-weight: 500;
            margin-bottom: 8px;
        }
        .slider-container {
            display: flex;
            align-items: center;
            gap: 15px;
        }
        .slider {
            flex: 1;
            height: 6px;
            border-radius: 3px;
            background: #e5e7eb;
            outline: none;
            -webkit-appearance: none;
        }
        .slider::-webkit-slider-thumb {
            -webkit-appearance: none;
            width: 20px;
            height: 20px;
            border-radius: 50%;
            background: #667eea;
            cursor: pointer;
        }
        .slider-value {
            min-width: 50px;
            text-align: right;
            font-weight: 600;
            color: #667eea;
        }

        .log-container {
            background: #1f2937;
            border-radius: 8px;
            padding: 15px;
            height: 300px;
            overflow-y: auto;
            font-family: 'Courier New', monospace;
            font-size: 13px;
        }
        .log-entry {
            padding: 4px 0;
            color: #d1d5db;
        }
        .log-time { color: #9ca3af; }
        .log-info { color: #60a5fa; }
        .log-warning { color: #fbbf24; }
        .log-error { color: #f87171; }
        .log-success { color: #34d399; }

        .alert-box {
            padding: 15px;
            border-radius: 8px;
            margin-bottom: 15px;
            display: none;
            font-weight: 500;
            animation: slideIn 0.3s ease-out;
        }
        .alert-info {
            background: #e0f2fe;
            border-left: 4px solid #0284c7;
            color: #0c4a6e;
        }
        .alert-error {
            background: #fee2e2;
            border-left: 4px solid #ef4444;
            color: #991b1b;
        }
        .alert-warning {
            background: #fef3c7;
            border-left: 4px solid #f59e0b;
            color: #92400e;
        }
        @keyframes slideIn {
            from { opacity: 0; transform: translateY(-10px); }
            to { opacity: 1; transform: translateY(0); }
        }

        .info-row {
            display: flex;
            justify-content: space-between;
            padding: 8px 0;
            border-bottom: 1px solid #f3f4f6;
        }
        .info-row:last-child { border-bottom: none; }
        .info-label { color: #6b7280; font-weight: 500; }
        .info-value { color: #111827; font-weight: 600; }

        .action-badge {
            display: inline-flex;
            align-items: center;
            gap: 8px;
            padding: 10px 16px;
            margin: 5px;
            border-radius: 8px;
            background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);
            color: white;
            font-weight: 600;
            font-size: 14px;
            cursor: pointer;
            transition: all 0.2s;
            border: none;
        }
        .action-badge:hover {
            transform: scale(1.05);
            box-shadow: 0 4px 12px rgba(102, 126, 234, 0.4);
        }
        .action-badge:disabled {
            opacity: 0.5;
            cursor: not-allowed;
            transform: none;
            pointer-events: none;
        }

        .action-status {
            background: #f9fafb;
            border-radius: 8px;
            padding: 15px;
            margin-bottom: 15px;
        }
        .action-status.executing {
            background: linear-gradient(135deg, #fef3c7 0%, #fde68a 100%);
            border: 2px solid #f59e0b;
        }
        .action-status.pending {
            background: linear-gradient(135deg, #e0e7ff 0%, #c7d2fe 100%);
            border: 2px solid #6366f1;
        }
        .progress-bar {
            width: 100%;
            height: 8px;
            background: #e5e7eb;
            border-radius: 4px;
            overflow: hidden;
            margin: 10px 0;
        }
        .progress-fill {
            height: 100%;
            background: linear-gradient(90deg, #667eea 0%, #764ba2 100%);
            transition: width 0.3s;
        }

        .radio-group {
            display: flex;
            gap: 15px;
            margin: 10px 0;
        }
        .radio-group label {
            display: flex;
            align-items: center;
            gap: 5px;
            cursor: pointer;
            color: #555;
        }
        .radio-group input[type="radio"] {
            cursor: pointer;
        }
    </style>
</head>
<body>
    <div class="container">
        <div class="header">
            <h1>🤖 海尔机器人控制面板</h1>
            <p style="color: #6b7280; margin-top: 5px;">Handle Fixing Operation Control Interface</p>
            <div class="status-bar">
                <span id="statusSystem" class="status-badge status-inactive">系统已停止</span>
                <span id="statusPico" class="status-badge status-inactive">Pico 未连接</span>
                <span id="statusRobot" class="status-badge status-inactive">机械臂未连接</span>
            </div>
        </div>

        <div class="grid">
            <div class="card">
                <h2>⚙️ 系统控制</h2>
                <button id="btnStart" class="btn btn-success">🚀 启动系统</button>
                <button id="btnStop" class="btn btn-danger" disabled>⏹️ 停止系统</button>
                <div style="margin-top: 20px; padding: 15px; background: #f9fafb; border-radius: 6px;">
                    <div class="info-row">
                        <span class="info-label">最后更新</span>
                        <span id="lastUpdate" class="info-value">--</span>
                    </div>
                </div>
            </div>

            <div class="card">
                <h2>🎮 Pico VR 配置</h2>
                <div class="control-group">
                    <label>IP 地址</label>
                    <input type="text" id="picoIp" value="192.168.112.49" placeholder="192.168.x.x">
                </div>
                <button id="btnSavePico" class="btn btn-primary">💾 保存配置</button>
                <button class="btn btn-secondary" onclick="getPicoConfig()">🔄 刷新配置</button>
            </div>

            <div class="card">
                <h2>🦾 机械臂配置</h2>
                <div class="control-group">
                    <label>IP 地址</label>
                    <input type="text" id="robotIp" value="192.168.1.100" placeholder="192.168.x.x">
                </div>
                <div class="slider-group">
                    <label>运动速度</label>
                    <div class="slider-container">
                        <input type="range" id="robotSpeed" class="slider" min="0" max="100" value="50" oninput="updateSpeedDisplay(this.value)">
                        <span id="speedValue" class="slider-value">50</span>
                    </div>
                </div>
                <button id="btnSaveRobot" class="btn btn-primary">💾 保存配置</button>
                <button class="btn btn-secondary" onclick="getRobotConfig()">🔄 刷新配置</button>
            </div>

            <div class="card">
                <h2>🎭 动作控制</h2>
                <div id="alertBox" class="alert-box">
                    <span id="alertMessage"></span>
                </div>

                <div id="actionStatus" class="action-status" style="display: none;">
                    <div style="display: flex; justify-content: space-between; align-items: center; margin-bottom: 10px;">
                        <div>
                            <strong style="font-size: 16px; color: #111827;">正在执行: <span id="currentActionName">--</span></strong>
                            <div style="color: #6b7280; font-size: 13px; margin-top: 5px;">
                                点位: <span id="currentPose">0</span> / <span id="totalPoses">0</span>
                                <span id="loopInfo" style="margin-left: 15px;">轮次: <span id="currentLoop">0</span> / <span id="totalLoops">1</span></span>
                            </div>
                            <div id="queueInfo" style="display: none; color: #f59e0b; font-size: 13px; margin-top: 5px;">
                                ⏳ 队列中还有 <span id="queueLength">0</span> 个任务等待
                            </div>
                        </div>
                        <button class="btn btn-danger" onclick="stopAction()" style="margin: 0;">⏹️ 停止</button>
                    </div>
                    <div class="progress-bar">
                        <div id="progressFill" class="progress-fill" style="width: 0%"></div>
                    </div>
                </div>

                <div style="margin-bottom: 15px;">
                    <label style="display: block; color: #555; font-weight: 500; margin-bottom: 8px;">执行模式</label>
                    <div class="radio-group">
                        <label>
                            <input type="radio" name="loopMode" value="once" checked>
                            单次执行
                        </label>
                        <label>
                            <input type="radio" name="loopMode" value="loop">
                            循环执行
                        </label>
                    </div>
                    <p style="color: #9ca3af; font-size: 12px; margin-top: 5px;">* HOME动作始终单次执行</p>
                </div>

                <div id="actionsList" style="margin-bottom: 15px;">
                    <p style="color: #6b7280; text-align: center;">加载中...</p>
                </div>
            </div>
        </div>

        <div class="card">
            <h2>📋 系统日志</h2>
            <div class="log-container" id="logContainer"></div>
        </div>
    </div>

    <script>
        // 兼容低版本 socket.io
        const socket = io({
            transports: ['polling'],
            upgrade: false,
            reconnection: true,
            reconnectionAttempts: 10,
            reconnectionDelay: 1000
        });
        
        let systemProcessing = false;
        let actionProcessing = false;
        const LOCK_DELAY = 1500;

        function lockSystemAction() {
            if (systemProcessing) return false;
            systemProcessing = true;
            setTimeout(() => { systemProcessing = false; }, LOCK_DELAY);
            return true;
        }

        function lockAction() {
            if (actionProcessing) return false;
            actionProcessing = true;
            setTimeout(() => { actionProcessing = false; }, LOCK_DELAY);
            return true;
        }

        document.addEventListener('DOMContentLoaded', function() {
            document.getElementById('btnStart').addEventListener('click', startSystem);
            document.getElementById('btnStop').addEventListener('click', stopSystem);
            document.getElementById('btnSavePico').addEventListener('click', updatePicoConfig);
            document.getElementById('btnSaveRobot').addEventListener('click', updateRobotConfig);
        });

        function showAlert(message, type = 'info') {
            const box = document.getElementById('alertBox');
            const msg = document.getElementById('alertMessage');
            msg.textContent = message;
            box.className = 'alert-box alert-' + type;
            box.style.display = 'block';
            setTimeout(() => { box.style.display = 'none'; }, type === 'info' ? 2500 : 4500);
        }

        socket.on('connect', () => {
            addLog('已连接到服务器', 'success');
            getStatus();
            getPicoConfig();
            getRobotConfig();
            getAvailableActions();
        });

        socket.on('disconnect', (reason) => {
            addLog('断开连接: ' + reason, 'error');
        });

        socket.on('log_update', (entry) => {
            addLogEntry(entry);
        });

        socket.on('status_update', (data) => {
            updateStatusDisplay(data);
        });

        socket.on('error_message', (data) => {
            addLog(data.message, data.type || 'error');
            showAlert(data.message, data.type || 'error');
        });

        socket.on('available_actions', (data) => {
            displayActions(data.actions);
        });

        socket.on('action_status_update', (status) => {
            updateActionStatus(status);
        });

        socket.on('system_started', () => {
            document.getElementById('btnStart').disabled = true;
            document.getElementById('btnStop').disabled = false;
        });

        socket.on('system_stopped', () => {
            document.getElementById('btnStart').disabled = false;
            document.getElementById('btnStop').disabled = true;
        });

        socket.on('config_updated', (data) => {
            addLog('配置已更新: ' + data.config_type, 'success');
        });

        socket.on('pico_config', (data) => {
            document.getElementById('picoIp').value = data.ip;
        });

        socket.on('robot_config', (data) => {
            document.getElementById('robotIp').value = data.ip;
            document.getElementById('robotSpeed').value = data.speed;
            updateSpeedDisplay(data.speed);
        });

        function startSystem() {
            const btn = document.getElementById('btnStart');
            if (!lockSystemAction() || btn.disabled) {
                showAlert("系统操作中，请稍候", "warning");
                return;
            }
            btn.disabled = true;
            btn.textContent = "🚀 启动中...";

            socket.emit('start_system');

            socket.once('system_started', () => {
                btn.textContent = "🚀 启动系统";
            });

            socket.once('error_message', (data) => {
                if (data.message.includes('启动') || data.message.includes('已启动')) {
                    btn.disabled = false;
                    btn.textContent = "🚀 启动系统";
                }
            });
        }

        function stopSystem() {
            const btn = document.getElementById('btnStop');
            if (!lockSystemAction() || btn.disabled) {
                showAlert("系统操作中，请稍候", "warning");
                return;
            }
            btn.disabled = true;
            btn.textContent = "⏹️ 停止中...";

            socket.emit('stop_system');

            socket.once('system_stopped', () => {
                btn.textContent = "⏹️ 停止系统";
            });

            socket.once('error_message', (data) => {
                if (data.message.includes('停止') || data.message.includes('未运行')) {
                    btn.disabled = false;
                    btn.textContent = "⏹️ 停止系统";
                }
            });
        }

        function executeAction(actionName) {
            if (!lockAction()) return showAlert("动作提交中，请稍候", "warning");
            const loopMode = document.querySelector('input[name="loopMode"]:checked').value;
            setTimeout(() => {
                socket.emit('execute_action', { action_name: actionName, loop_mode: loopMode });
            }, 100);
        }

        function stopAction() {
            socket.emit('stop_action');
        }

        function updatePicoConfig() {
            const ip = document.getElementById('picoIp').value;
            socket.emit('update_pico_config', { ip });
        }

        function getPicoConfig() {
            socket.emit('get_pico_config');
        }

        function updateRobotConfig() {
            const ip = document.getElementById('robotIp').value;
            const speed = parseInt(document.getElementById('robotSpeed').value);
            socket.emit('update_robot_config', { ip, speed });
        }

        function getRobotConfig() {
            socket.emit('get_robot_config');
        }

        function updateSpeedDisplay(value) {
            document.getElementById('speedValue').textContent = value;
        }

        function getStatus() {
            socket.emit('get_status');
        }

        function getAvailableActions() {
            socket.emit('get_available_actions');
        }

        let lastActionStatus = null;
        function updateActionStatus(actionStatus) {
            // 避免重复渲染导致闪屏
            if (lastActionStatus && JSON.stringify(lastActionStatus) === JSON.stringify(actionStatus)) {
                return;
            }
            lastActionStatus = {...actionStatus};

            const statusDiv = document.getElementById('actionStatus');
            const isExecuting = actionStatus.is_executing;
            const queueLength = actionStatus.queue_length || 0;

            statusDiv.style.display = 'none';
            setTimeout(() => {
                if (isExecuting && actionStatus.action_name) {
                    statusDiv.style.display = 'block';
                    statusDiv.className = 'action-status executing';
                    document.getElementById('currentActionName').innerText = actionStatus.action_name || '--';
                    document.getElementById('currentPose').innerText = actionStatus.current_pose || 0;
                    document.getElementById('totalPoses').innerText = actionStatus.total_poses || 0;
                    document.getElementById('currentLoop').innerText = actionStatus.current_loop || 0;
                    document.getElementById('totalLoops').innerText = actionStatus.total_loops === 0 ? '∞' : (actionStatus.total_loops || 1);

                    const total = actionStatus.total_poses || 1;
                    const current = actionStatus.current_pose || 0;
                    const progress = Math.min((current / total) * 100, 100);
                    document.getElementById('progressFill').style.width = progress + '%';

                    const queueInfo = document.getElementById('queueInfo');
                    if (queueLength > 0) {
                        document.getElementById('queueLength').innerText = queueLength;
                        queueInfo.style.display = 'block';
                    } else {
                        queueInfo.style.display = 'none';
                    }
                    document.querySelectorAll('.action-badge').forEach(btn => btn.disabled = true);
                } else if (queueLength > 0) {
                    statusDiv.style.display = 'block';
                    statusDiv.className = 'action-status pending';
                    document.getElementById('currentActionName').innerText = (actionStatus.queued_actions?.[0] || '未知') + ' (等待执行)';
                    document.getElementById('currentPose').innerText = '0';
                    document.getElementById('totalPoses').innerText = '?';
                    document.getElementById('progressFill').style.width = '0%';
                    document.querySelectorAll('.action-badge').forEach(btn => btn.disabled = true);
                } else {
                    statusDiv.style.display = 'none';
                    statusDiv.className = 'action-status';
                    document.querySelectorAll('.action-badge').forEach(btn => btn.disabled = false);
                }
            }, 10);
        }

        function displayActions(actions) {
            const container = document.getElementById('actionsList');
            if (!actions || actions.length === 0) {
                container.innerHTML = '<p style="color:#6b7280">暂无可用动作</p>';
                return;
            }
            let html = '';
            actions.forEach(a => {
                html += `<button class="action-badge" onclick="executeAction('${a.name}')">${a.name} (${a.pose_count})</button>`;
            });
            container.innerHTML = html;
        }

        let lastStatus = null;
        function updateStatusDisplay(status) {
            // 避免重复渲染导致闪屏
            if (lastStatus && JSON.stringify(lastStatus) === JSON.stringify(status)) {
                return;
            }
            lastStatus = {...status};

            const sys = document.getElementById('statusSystem');
            const pico = document.getElementById('statusPico');
            const robot = document.getElementById('statusRobot');
            const last = document.getElementById('lastUpdate');

            if (status.is_started) {
                sys.textContent = '系统运行中';
                sys.className = 'status-badge status-active';
                document.getElementById('btnStart').disabled = true;
                document.getElementById('btnStop').disabled = false;
            } else {
                sys.textContent = '系统已停止';
                sys.className = 'status-badge status-inactive';
                document.getElementById('btnStart').disabled = false;
                document.getElementById('btnStop').disabled = true;
            }

            pico.textContent = status.pico_connected ? 'Pico 已连接' : 'Pico 未连接';
            pico.className = status.pico_connected ? 'status-badge status-connected' : 'status-badge status-inactive';

            robot.textContent = status.robot_connected ? '机械臂已连接' : '机械臂未连接';
            robot.className = status.robot_connected ? 'status-badge status-connected' : 'status-badge status-inactive';

            if (status.last_update) {
                last.textContent = new Date(status.last_update).toLocaleTimeString();
            }

            if (status.action_status) {
                updateActionStatus(status.action_status);
            }
        }

        function addLog(message, level = 'info') {
            const time = new Date().toLocaleTimeString('zh-CN');
            addLogEntry({ time, level, message });
        }

        function addLogEntry(entry) {
            const c = document.getElementById('logContainer');
            const div = document.createElement('div');
            div.className = 'log-entry';
            div.innerHTML = `<span class="log-time">[${entry.time}]</span> <span class="log-${entry.level}">${entry.message}</span>`;
            c.appendChild(div);
            c.scrollTop = c.scrollHeight;
            while (c.children.length > 100) c.removeChild(c.firstChild);
        }

        // 降低刷新频率，避免闪屏
        setInterval(getStatus, 3000);
    </script>
</body>
</html>
'''

# ---------------------------------------------------------------------------
# Flask 路由
# ---------------------------------------------------------------------------
@app.route('/')
def index():
    return render_template_string(HTML_TEMPLATE)

@app.route('/api/status')
def api_status():
    with state_lock:
        return jsonify(system_status)

# ---------------------------------------------------------------------------
# SocketIO 事件
# ---------------------------------------------------------------------------
@socketio.on('connect')
def handle_connect():
    log_action('🌐 Web 客户端已连接', 'info')
    # 直接使用 emit（在请求上下文中）
    emit('status_update', system_status)
    if control_node:
        emit('pico_config', {'ip': control_node.get_pico_ip()})
        emit('robot_config', {'ip': control_node.get_robot_ip(), 'speed': control_node.get_robot_speed()})
        acts = control_node.get_available_actions()
        details = [control_node.get_action_info(a) for a in acts if control_node.get_action_info(a)]
        emit('available_actions', {'actions': details})

@socketio.on('get_status')
def handle_get_status():
    if control_node:
        with state_lock:
            system_status['is_started'] = control_node._is_started
            system_status['pico_connected'] = control_node.get_pico_running_status()
            system_status['robot_connected'] = control_node.is_robot_connected()
            system_status['last_update'] = datetime.now().isoformat()
            action_status = control_node.get_action_execution_status()
            system_status['action_status'] = action_status
            emit('action_status_update', action_status)
    emit('status_update', system_status)

@socketio.on('start_system')
def handle_start_system():
    with web_request_lock:
        if not control_node:
            emit('error_message', {'message': '控制节点未初始化', 'type': 'error'})
            return
        with state_lock:
            if system_status['is_started'] or system_status['is_starting']:
                emit('error_message', {'message': '系统已启动/正在启动', 'type': 'warning'})
                return
            system_status['is_starting'] = True

    emit('error_message', {'message': '正在后台启动系统，请稍候…', 'type': 'info'})

    # 异步任务 - 完全避免上下文依赖
    def task():
        try:
            control_node.start()
            with state_lock:
                system_status['is_started'] = True
                system_status['is_starting'] = False
            
            # 使用全局 socketio.emit 广播，不依赖请求上下文
            try:
                socketio.emit('system_started', broadcast=True)
            except:
                pass
            
            log_action('✅ 系统启动成功', 'success')
            update_system_status()
        except Exception as e:
            with state_lock:
                system_status['is_starting'] = False
            
            error_msg = f'启动失败：{e}'
            log_action(f'启动失败: {e}', 'error')
            
            # 使用全局 socketio.emit 广播错误
            try:
                socketio.emit('error_message', {'message': error_msg, 'type': 'error'}, broadcast=True)
            except:
                pass

    # 启动异步线程
    threading.Thread(target=task, daemon=True).start()

@socketio.on('stop_system')
def handle_stop_system():
    with web_request_lock:
        if not control_node:
            emit('error_message', {'message': '控制节点未初始化', 'type': 'error'})
            return
        with state_lock:
            if not system_status['is_started'] or system_status['is_stopping']:
                emit('error_message', {'message': '系统未运行/正在停止', 'type': 'warning'})
                return
            system_status['is_stopping'] = True

    emit('error_message', {'message': '正在后台停止系统，请稍候…', 'type': 'info'})

    # 异步任务 - 完全避免上下文依赖
    def task():
        try:
            control_node.stop()
            with state_lock:
                system_status['is_started'] = False
                system_status['is_stopping'] = False
            
            # 使用全局 socketio.emit 广播
            try:
                socketio.emit('system_stopped', broadcast=True)
            except:
                pass
            
            log_action('✅ 系统已停止', 'success')
            update_system_status()
        except Exception as e:
            with state_lock:
                system_status['is_stopping'] = False
            
            error_msg = f'停止失败：{e}'
            log_action(f'停止失败: {e}', 'error')
            
            # 使用全局 socketio.emit 广播错误
            try:
                socketio.emit('error_message', {'message': error_msg, 'type': 'error'}, broadcast=True)
            except:
                pass

    # 启动异步线程
    threading.Thread(target=task, daemon=True).start()

@socketio.on('get_pico_config')
def handle_get_pico_config():
    if control_node:
        emit('pico_config', {'ip': control_node.get_pico_ip()})

@socketio.on('update_pico_config')
def handle_update_pico_config(data):
    if not control_node:
        emit('error_message', {'message': '节点未初始化', 'type': 'error'})
        return
    ip = data.get('ip')
    if not ip:
        emit('error_message', {'message': 'IP不能为空', 'type': 'error'})
        return
    with state_lock:
        if system_status['is_started']:
            emit('error_message', {'message': '请先停止系统再修改IP', 'type': 'warning'})
            return
    control_node.set_pico_ip(ip)
    log_action(f'Pico IP已更新: {ip}', 'success')
    emit('config_updated', {'config_type': 'pico'})
    emit('pico_config', {'ip': ip})

@socketio.on('get_robot_config')
def handle_get_robot_config():
    if control_node:
        emit('robot_config', {'ip': control_node.get_robot_ip(), 'speed': control_node.get_robot_speed()})

@socketio.on('update_robot_config')
def handle_update_robot_config(data):
    if not control_node:
        emit('error_message', {'message': '节点未初始化', 'type': 'error'})
        return
    ip = data.get('ip')
    sp = data.get('speed')
    if ip is None or sp is None:
        emit('error_message', {'message': '参数不完整', 'type': 'error'})
        return
    with state_lock:
        is_started = system_status['is_started']
    res = control_node.update_robot_config(ip, int(sp), is_started)
    if not res['success']:
        emit('error_message', {'message': res['message'], 'type': 'warning'})
        return
    emit('config_updated', {'config_type': 'robot'})
    emit('robot_config', {'ip': ip, 'speed': sp})

@socketio.on('get_available_actions')
def handle_get_available_actions():
    if control_node:
        acts = control_node.get_available_actions()
        details = [control_node.get_action_info(a) for a in acts if control_node.get_action_info(a)]
        emit('available_actions', {'actions': details})

@socketio.on('stop_action')
def handle_stop_action():
    if control_node:
        control_node.request_stop_action()
        log_action('⏹️ 中断动作请求已发送', 'warning')

@socketio.on('execute_action')
def handle_execute_action(data):
    if not control_node:
        emit('error_message', {'message': '节点未初始化', 'type': 'error'})
        return
    name = data.get('action_name')
    mode = data.get('loop_mode', 'once')
    if not name:
        emit('error_message', {'message': '动作名不能为空', 'type': 'error'})
        return
    repeat = 0 if mode == 'loop' else 1
    if name == 'HOME':
        repeat = 1
    ok = control_node.execute_action(name, repeat, source='web')
    if ok:
        log_action(f'✅ 动作已加入队列: {name}', 'success')
        st = control_node.get_action_execution_status()
        try:
            socketio.emit('action_status_update', st, broadcast=True)
        except:
            pass
    else:
        emit('error_message', {'message': '已有动作在执行，请等待', 'type': 'warning'})

# ---------------------------------------------------------------------------
# 外部接口
# ---------------------------------------------------------------------------
def set_control_node(node):
    global control_node
    control_node = node
    log_action('控制节点已连接到 Web 接口', 'info')

def start_web_server(host='0.0.0.0', port=8082):
    logging.getLogger('werkzeug').setLevel(logging.WARNING)
    log_action(f'🌐 Web 控制服务器启动在 http://{host}:{port}', 'info')
    # 兼容低版本的启动方式
    socketio.run(app, host=host, port=port, debug=False, allow_unsafe_werkzeug=True, use_reloader=False)



if __name__ == '__main__':
    print("🤖 启动 Web 控制服务器...")
    print("访问 http://127.0.0.1:8082")
    start_web_server()