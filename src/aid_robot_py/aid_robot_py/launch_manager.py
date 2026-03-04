import os
import shlex
import signal
import subprocess
import threading
import rclpy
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
        except Exception as e:
            self.get_logger().error(
                f"Failed to start {launch_file} {params}: {e}")

    def _cleanup_process_pipes(self, process):
        for stream in (process.stdout, process.stderr):
            if stream and not stream.closed:
                try:
                    stream.close()
                except Exception:
                    pass

    def _terminate_process_group(self, process, launch_file):
        """Gracefully stop process group, then escalate if needed."""
        if process.poll() is not None:
            self._cleanup_process_pipes(process)
            return True

        try:
            pgid = os.getpgid(process.pid)
        except ProcessLookupError:
            self._cleanup_process_pipes(process)
            return True

        stages = [
            (signal.SIGINT, 5.0),
            (signal.SIGTERM, 3.0),
            (signal.SIGKILL, 1.0),
        ]

        for sig, timeout in stages:
            if process.poll() is not None:
                self._cleanup_process_pipes(process)
                return True
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                self._cleanup_process_pipes(process)
                return True

            try:
                process.wait(timeout=timeout)
                self._cleanup_process_pipes(process)
                self.get_logger().info(
                    f"Stopped launch: {launch_file}, pid={process.pid}, signal={sig.name}")
                return True
            except subprocess.TimeoutExpired:
                continue

        self._cleanup_process_pipes(process)
        self.get_logger().error(
            f"Failed to terminate launch cleanly: {launch_file}, pid={process.pid}")
        return process.poll() is not None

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

        self._start_process(launch_file, params)
        response.success = True
        response.message = f"Started {launch_file}."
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
        finally:
            self.shutdown_callback()
            rclpy.shutdown()


def main():
    rclpy.init()
    node = LaunchManagerNode()
    node.run()


if __name__ == '__main__':
    main()
