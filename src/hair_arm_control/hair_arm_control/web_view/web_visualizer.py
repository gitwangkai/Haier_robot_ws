#!/usr/bin/env python3
"""Lightweight web visualizer: serves Three.js + URDF-Loader page and pushes
joint angles over WebSocket — all on a single port.

The ``websockets`` server handles both HTTP (static files) and WebSocket
(joint-angle push) on the same port so that browser proxies / firewalls
do not block the upgrade."""

import asyncio
import json
import mimetypes
import os
import threading
from http import HTTPStatus
from typing import Dict, List, Optional

import websockets
import websockets.asyncio.server
from websockets.datastructures import Headers
from websockets.http11 import Response

import logging

LOG = logging.getLogger('web_visualizer')


class WebVisualizer:
    """Single-port HTTP + WebSocket server for robot joint visualization."""

    def __init__(
        self,
        urdf_package_name: str = 'haier_robot_urdf',
        urdf_package_dir: str = '',
        port: int = 7000,
        left_joint_names: Optional[List[str]] = None,
        right_joint_names: Optional[List[str]] = None,
    ):
        self._port = port
        self._urdf_pkg = urdf_package_name
        self._urdf_dir = urdf_package_dir
        self._left_names = left_joint_names or []
        self._right_names = right_joint_names or []

        self._html_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'web_static')

        self._lock = threading.Lock()
        self._joint_state: Dict[str, float] = {}
        self._joint_dirty = False

        self._ws_clients: list = []
        self._max_ws_clients = 2
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._loop: Optional[asyncio.AbstractEventLoop] = None

    # ------------------------------------------------------------------
    #  Public API (thread-safe)
    # ------------------------------------------------------------------
    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        LOG.info(f"WebVisualizer started on port {self._port}")

    def stop(self):
        self._running = False

    def update_joints(
        self,
        left_angles: Optional[List[float]] = None,
        right_angles: Optional[List[float]] = None,
    ):
        state: Dict[str, float] = {}
        if left_angles is not None:
            for name, val in zip(self._left_names, left_angles):
                state[name] = float(val)
        if right_angles is not None:
            for name, val in zip(self._right_names, right_angles):
                state[name] = float(val)
        if not state:
            return
        with self._lock:
            self._joint_state.update(state)
            self._joint_dirty = True

    # ------------------------------------------------------------------
    #  Internal: asyncio event-loop running in a background thread
    # ------------------------------------------------------------------
    def _run(self):
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._serve())
        except Exception as exc:
            LOG.error(f"WebVisualizer crashed: {exc}")
        finally:
            self._loop.close()

    async def _serve(self):
        async with websockets.asyncio.server.serve(
            self._ws_handler,
            '0.0.0.0',
            self._port,
            process_request=self._process_http,
        ):
            while self._running:
                
                if self._ws_clients and self._joint_dirty:
                    await self._broadcast()
                    await asyncio.sleep(0.01)  
                else:
                    await asyncio.sleep(0.05)

    # ------------------------------------------------------------------
    #  HTTP: serve static files for non-WebSocket requests
    # ------------------------------------------------------------------
    def _resolve_file(self, path: str) -> Optional[str]:
        """Map URL path → filesystem path (or None)."""
        if path == '/':
            path = '/index.html'

        # /package/<pkg>/...  →  urdf / mesh files
        if path.startswith('/package/'):
            rest = path[len('/package/'):]
            parts = rest.split('/', 1)
            if len(parts) == 2 and parts[0] == self._urdf_pkg:
                candidate = os.path.join(self._urdf_dir, parts[1])
                if os.path.isfile(candidate):
                    return candidate
            return None

        # Static assets from web_static/
        candidate = os.path.join(self._html_dir, path.lstrip('/'))
        candidate = os.path.realpath(candidate)
        # Prevent directory traversal
        if not candidate.startswith(os.path.realpath(self._html_dir)):
            return None
        if os.path.isfile(candidate):
            return candidate
        return None

    async def _process_http(self, connection, request):
        """Called for every incoming request.  Return an HTTP Response for
        static file requests; return *None* to let websockets handle the
        WebSocket upgrade."""
        # If the client sends an Upgrade: websocket header, let it through
        if request.headers.get('Upgrade', '').lower() == 'websocket':
            return None

        file_path = self._resolve_file(request.path)
        if file_path is None:
            return Response(HTTPStatus.NOT_FOUND, 'Not Found\n', Headers())

        content_type, _ = mimetypes.guess_type(file_path)
        if content_type is None:
            content_type = 'application/octet-stream'

        try:
            with open(file_path, 'rb') as f:
                body = f.read()
        except OSError:
            return Response(HTTPStatus.INTERNAL_SERVER_ERROR, 'Read Error\n', Headers())

        headers = Headers([
            ('Content-Type', content_type),
            ('Content-Length', str(len(body))),
            ('Access-Control-Allow-Origin', '*'),
            ('Cache-Control', 'no-cache'),
        ])
        return Response(HTTPStatus.OK, '', headers, body)

    # ------------------------------------------------------------------
    #  WebSocket handler & broadcast
    # ------------------------------------------------------------------
    async def _ws_handler(self, ws):
        # 限制最多2个客户端，超过时断开最早的连接
        while len(self._ws_clients) >= self._max_ws_clients:
            oldest = self._ws_clients.pop(0)
            try:
                await oldest.close(1000, 'replaced by new client')
            except Exception:
                pass
        self._ws_clients.append(ws)
        init_msg = json.dumps({
            'type': 'init',
            'urdf_url': f'/package/{self._urdf_pkg}/urdf/haier_robot_urdf.urdf',
            'urdf_package': self._urdf_pkg,
        })
        try:
            await ws.send(init_msg)
            async for _ in ws:
                pass
        finally:
            if ws in self._ws_clients:
                self._ws_clients.remove(ws)

    async def _broadcast(self):
        if not self._ws_clients:
            return
        with self._lock:
            if not self._joint_dirty:
                return
            state = dict(self._joint_state)
            self._joint_dirty = False
        msg = json.dumps({'type': 'joint_state', 'joints': state})
        closed = []
        for ws in self._ws_clients:
            try:
                await ws.send(msg)
            except Exception:
                closed.append(ws)
        for ws in closed:
            if ws in self._ws_clients:
                self._ws_clients.remove(ws)
