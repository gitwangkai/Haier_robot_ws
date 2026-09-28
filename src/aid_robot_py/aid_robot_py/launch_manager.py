import os
import shlex
import signal
import subprocess
import threading
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from aid_robot_msgs.srv import ControlLaunch, QueryLaunchStatus


class LaunchManagerNode(Node):
    def __init__(self):
        super().__init__('aid_robot_launch_manager')

        self.declare_parameter('launch_files', [])
        self.launch_files = self.get_parameter(
            'launch_files').get_parameter_value().string_array_value
        self.use_sim_time = self.get_parameter(
            'use_sim_time').get_parameter_value().bool_value
        self._processes = []
        self._lock = threading.Lock()

        self.create_service(ControlLaunch, 'start_launch',
                            self.start_launch_callback)
        self.create_service(ControlLaunch, 'stop_launch',
                            self.stop_launch_callback)
        self.create_service(
            QueryLaunchStatus, 'query_launch_status', self.query_launch_status_callback)

        for launch_file in self.launch_files:
            if not os.path.isfile(launch_file):
                self.get_logger().error(
                    f"Launch file '{launch_file}' does not exist.")
                continue
            self._start_process(launch_file)

        self._reap_timer = self.create_timer(0.5, self._reap_processes)

    def _reap_processes(self):
        exited = []
        with self._lock:
            alive = []
            for launch_file, process in self._processes:
                code = process.poll()
                if code is None:
                    alive.append((launch_file, process))
                else:
                    exited.append((launch_file, process, code))
            self._processes = alive

        for launch_file, process, code in exited:
            self._cleanup_process_pipes(process)
            self.get_logger().warning(
                f"Launch exited: {launch_file}, pid={process.pid}, code={code}")

    def _read_stream_output_thread(self, launch_file, process, stream):
        """Real-time output reads for the thread version"""
        while True:
            line = stream.readline()
            if not line:
                break
            line = line.strip()
            if line:
                # self.get_logger().info(f"{launch_file}: {line}")
                self.get_logger().info(f"{line}")

    def _start_process(self, launch_file, params=None):
        """Start a new ROS2 launch process and start the output read thread"""
        cmd = ['ros2', 'launch', launch_file]

        launch_args = []
        if params:
            try:
                launch_args = shlex.split(params)
            except ValueError as e:
                self.get_logger().error(
                    f"Invalid launch params '{params}': {e}")
                launch_args = []

        has_use_sim_time = any(
            arg.startswith('use_sim_time:=') for arg in launch_args)

        if not has_use_sim_time:
            if self.use_sim_time:
                cmd.append('use_sim_time:=true')
            else:
                cmd.append('use_sim_time:=false')

        cmd.extend(launch_args)
        try:
            process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                start_new_session=True,
                bufsize=1,
                universal_newlines=True
            )
            with self._lock:
                self._processes.append((launch_file, process))

            # Start a thread to read standard output and error output
            threading.Thread(target=self._read_stream_output_thread, args=(
                launch_file, process, process.stdout), daemon=True).start()
            threading.Thread(target=self._read_stream_output_thread, args=(
                launch_file, process, process.stderr), daemon=True).start()

            self.get_logger().info(
                f"Started process for {launch_file} {params}, pid={process.pid}")
            return process
        except Exception as e:
            self.get_logger().error(
                f"Failed to start {launch_file} {params}: {e}")
            return None

    def _cleanup_process_pipes(self, process):
        for stream in (process.stdout, process.stderr):
            if stream and not stream.closed:
                try:
                    stream.close()
                except Exception:
                    pass

    def _iter_proc_stats(self):
        for entry in os.listdir('/proc'):
            if not entry.isdigit():
                continue

            stat_path = os.path.join('/proc', entry, 'stat')
            try:
                with open(stat_path, 'r', encoding='utf-8') as stat_file:
                    stat_line = stat_file.read().strip()
            except OSError:
                continue

            comm_end = stat_line.rfind(')')
            if comm_end == -1:
                continue

            fields = stat_line[comm_end + 2:].split()
            if len(fields) < 3:
                continue

            try:
                pid = int(entry)
                ppid = int(fields[1])
                pgid = int(fields[2])
            except ValueError:
                continue

            yield pid, ppid, pgid

    def _get_process_state(self, pid):
        stat_path = os.path.join('/proc', str(pid), 'stat')
        try:
            with open(stat_path, 'r', encoding='utf-8') as stat_file:
                stat_line = stat_file.read().strip()
        except OSError:
            return None

        comm_end = stat_line.rfind(')')
        if comm_end == -1:
            return None

        fields = stat_line[comm_end + 2:].split()
        if not fields:
            return None

        return fields[0]

    def _get_cmdline(self, pid):
        cmdline_path = os.path.join('/proc', str(pid), 'cmdline')
        try:
            with open(cmdline_path, 'rb') as cmdline_file:
                raw = cmdline_file.read()
        except OSError:
            return []

        return [part.decode('utf-8', errors='ignore') for part in raw.split(b'\0') if part]

    def _get_descendant_pids(self, root_pid):
        children_by_parent = {}
        for pid, ppid, _ in self._iter_proc_stats():
            children_by_parent.setdefault(ppid, []).append(pid)

        descendants = set()
        pending = list(children_by_parent.get(root_pid, []))
        while pending:
            pid = pending.pop()
            if pid in descendants:
                continue
            descendants.add(pid)
            pending.extend(children_by_parent.get(pid, []))

        return descendants

    def _get_process_group_pids(self, pgid):
        if pgid is None:
            return set()

        members = set()
        for pid, _, process_group in self._iter_proc_stats():
            if process_group == pgid:
                members.add(pid)
        return members

    def _find_launch_processes(self, launch_file):
        matches = set()
        for entry in os.listdir('/proc'):
            if not entry.isdigit():
                continue

            pid = int(entry)
            cmdline = self._get_cmdline(pid)
            if not cmdline:
                continue

            if 'launch' not in cmdline or launch_file not in cmdline:
                continue

            if not any(os.path.basename(arg) == 'ros2' or arg == 'ros2' for arg in cmdline):
                continue

            if self._pid_exists(pid):
                matches.add(pid)

        return matches

    def _get_related_pids(self, process, launch_file=None):
        related = {process.pid}
        try:
            pgid = os.getpgid(process.pid)
        except ProcessLookupError:
            pgid = None

        related.update(self._get_descendant_pids(process.pid))
        related.update(self._get_process_group_pids(pgid))

        if launch_file:
            for launch_pid in self._find_launch_processes(launch_file):
                related.add(launch_pid)
                related.update(self._get_descendant_pids(launch_pid))
                try:
                    launch_pgid = os.getpgid(launch_pid)
                except ProcessLookupError:
                    continue
                related.update(self._get_process_group_pids(launch_pgid))

        return {pid for pid in related if self._pid_exists(pid)}

    def _pid_exists(self, pid):
        state = self._get_process_state(pid)
        return state is not None and state not in {'Z', 'X'}

    def _signal_pids(self, pids, sig):
        for pid in pids:
            if pid == os.getpid():
                continue
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                continue
            except PermissionError as exc:
                self.get_logger().warning(
                    f"Failed to signal pid={pid} with {sig.name}: {exc}")

    def _wait_for_pids_exit(self, pids, timeout):
        deadline = time.monotonic() + timeout
        remaining = {pid for pid in pids if self._pid_exists(pid)}

        while remaining and time.monotonic() < deadline:
            time.sleep(0.1)
            remaining = {pid for pid in remaining if self._pid_exists(pid)}

        return remaining

    def _wait_for_process_and_pids_exit(self, process, pids, timeout):
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            process.poll()
            remaining = {pid for pid in pids if self._pid_exists(pid)}
            if process.poll() is None and self._pid_exists(process.pid):
                remaining.add(process.pid)
            else:
                remaining.discard(process.pid)

            if not remaining:
                return set()

            time.sleep(0.1)

        process.poll()
        remaining = {pid for pid in pids if self._pid_exists(pid)}
        if process.poll() is None and self._pid_exists(process.pid):
            remaining.add(process.pid)
        else:
            remaining.discard(process.pid)
        return remaining

    def _terminate_process_group(self, process, launch_file):
        """Gracefully stop process group, then escalate if needed."""
        stages = [
            (signal.SIGINT, 5.0),
            (signal.SIGTERM, 3.0),
            (signal.SIGKILL, 1.0),
        ]

        for sig, timeout in stages:
            related_pids = self._get_related_pids(process, launch_file)
            if not related_pids:
                self._cleanup_process_pipes(process)
                return True

            try:
                pgid = os.getpgid(process.pid)
                os.killpg(pgid, sig)
            except ProcessLookupError:
                pass

            self._signal_pids(related_pids, sig)
            try:
                if process.poll() is None:
                    process.send_signal(sig)
            except ProcessLookupError:
                pass

            remaining = self._wait_for_process_and_pids_exit(process, related_pids, timeout)
            if not remaining:
                try:
                    process.wait(timeout=0)
                except (subprocess.TimeoutExpired, ChildProcessError):
                    pass

                self._cleanup_process_pipes(process)
                self.get_logger().info(
                    f"Stopped launch: {launch_file}, pid={process.pid}, signal={sig.name}")
                return True

        remaining = sorted(self._get_related_pids(process, launch_file))

        self._cleanup_process_pipes(process)
        self.get_logger().error(
            f"Failed to terminate launch cleanly: {launch_file}, pid={process.pid}, remaining_pids={remaining}")
        return not remaining

    def start_launch_callback(self, request, response):
        """Launch the specified ROS2 launch file"""
        launch_file = request.launch_file
        params = request.parameter

        with self._lock:
            self._processes = [
                (lf, process) for lf, process in self._processes if process.poll() is None
            ]
            if any(launch_file == lf for lf, _ in self._processes):
                response.success = False
                response.message = f"{launch_file} is already running."
                return response

        process = self._start_process(launch_file, params)
        if process is not None:
            time.sleep(1.0)
        response.success = process is not None and process.poll() is None
        response.message = (f"Started {launch_file}." if response.success
                            else f"Launch failed or exited early: {launch_file}.")
        return response

    def stop_launch_callback(self, request, response):
        """Stop the specified ROS2 launch file"""
        launch_file = request.launch_file
        target_process = None

        with self._lock:
            for lf, process in self._processes:
                if launch_file == lf:
                    target_process = process
                    break

        if target_process is None:
            response.success = False
            response.message = f"{launch_file} is not running."
            return response

        terminated = self._terminate_process_group(target_process, launch_file)

        with self._lock:
            self._processes = [
                (lf, process)
                for lf, process in self._processes
                if not (lf == launch_file and process == target_process)
            ]

        response.success = terminated
        response.message = (
            f"Stopped {launch_file}." if terminated
            else f"Failed to stop {launch_file} cleanly."
        )
        return response

    def query_launch_status_callback(self, request, response):
        """Query the running status of a specified ROS2 launch file"""
        launch_file = request.launch_file
        with self._lock:
            for lf, process in self._processes:
                if launch_file == lf:
                    response.success = True
                    response.message = 'running' if process.poll() is None else 'exited'
                    return response

        response.success = True
        response.message = 'not found'
        return response

    def shutdown_callback(self):
        """Clean up all child processes when the node is shut down"""
        self.get_logger().info("Shutting down. Terminating all processes.")
        with self._lock:
            processes = list(self._processes)
            self._processes.clear()

        for launch_file, process in processes:
            self._terminate_process_group(process, launch_file)

    def run(self):
        try:
            rclpy.spin(self)
        except KeyboardInterrupt:
            pass
        except ExternalShutdownException:
            # 外部(进程组/launch)已触发 shutdown，属正常退出
            pass
        finally:
            self.shutdown_callback()
            if rclpy.ok():
                rclpy.shutdown()


def main():
    rclpy.init()
    node = LaunchManagerNode()
    node.run()


if __name__ == '__main__':
    main()
