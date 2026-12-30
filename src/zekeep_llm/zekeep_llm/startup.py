"""Start and stop the ROS backends belonging to one Zekeep workspace."""

import fcntl
import os
from pathlib import Path
import shlex
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
import psutil


class RobotStartup:
    def __init__(self, node, namespace):
        self.node, self.namespace = node, namespace
        self.processes = {}
        self.lock = threading.Lock()

    def ensure(self, backend, ready):
        if backend not in ('driver', 'moveit', 'web_tasks'):
            raise ValueError('unsupported robot backend')
        with self.lock:
            if not self.node.context.ok():
                raise RuntimeError('ROS 已关闭；不启动后台进程')
            discovery = time.monotonic() + 1
            self.node._spin_until(lambda: ready() or time.monotonic() >= discovery, 2, 'ROS 服务发现超时')
            if not self.node.context.ok():
                raise RuntimeError('ROS 已关闭；不启动后台进程')
            if ready():
                return
            directory = Path.home()/'.local/share/zekeep'
            directory.mkdir(parents=True, exist_ok=True)
            log_path = directory/f'llm_{backend}.log'
            process = self.processes.get(backend)
            if process is None or process.poll() is not None:
                with (directory/f'llm_{backend}.lock').open('a+b') as lock:
                    try:
                        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        pass  # Another assistant owns this backend's startup.
                    else:
                        executable = {
                            'driver': 'ZekeepController',
                            'moveit': 'move_group',
                            'web_tasks': 'web_tasks',
                        }[backend]
                        launches = {
                            'driver': ('zekeep_bringup', ('driver.launch.py', 'bringup.launch.py')),
                            'moveit': ('zekeep_moveit_config', ('hardware.launch.py',)),
                            'web_tasks': ('zekeep_bringup', ('web_tasks.launch.py',)),
                        }[backend]
                        for entry in Path('/proc').glob('[0-9]*/cmdline'):
                            try:
                                arguments = entry.read_bytes().decode(errors='replace').split('\0')
                            except OSError:
                                continue
                            if (any(Path(value).name == executable for value in arguments if value)
                                    or (launches[0] in arguments and any(name in arguments for name in launches[1]))):
                                raise RuntimeError(f'已有 {executable} 进程但服务不可用；检查 ROS_DOMAIN_ID/命名空间，不重复启动')
                        argv, workspace = self.command(backend)
                        env = os.environ.copy()
                        for name in ('ZKEEP_LLM_API_KEY', 'ZKEEP_VLM_API_KEY'):
                            env.pop(name, None)
                        with log_path.open('ab', buffering=0) as log:
                            process = subprocess.Popen(argv, cwd=workspace, env=env, stdin=subprocess.DEVNULL,
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                pass_fds=(lock.fileno(),))
                        self.processes[backend] = process
                        self.node.get_logger().info(f'自动启动 {backend}；日志 {log_path}')

            def available():
                if process is not None and process.poll() is not None:
                    with log_path.open('rb') as log:
                        log.seek(0, os.SEEK_END)
                        log.seek(max(0, log.tell()-4096))
                        detail = log.read().decode(errors='replace').strip()
                    raise RuntimeError(f'{backend} 启动失败: {detail}')
                return ready()

            # Never kill a driver on failure: its exit may move an enabled arm.
            self.node._spin_until(available, 30, f'{backend} 服务未就绪；保留进程，检查 {log_path}')
            if not ready():
                raise RuntimeError(f'{backend} 初始化被中断；未执行后续动作')

    @staticmethod
    def _resolve_web_tasks_python(workspace: Path) -> Path:
        candidates = []
        if os.environ.get('ZKEEP_VISION_PYTHON'):
            candidates.append(Path(os.environ['ZKEEP_VISION_PYTHON']).expanduser())
        if os.environ.get('ZKEEP_ROS_VENV'):
            candidates.append(Path(os.environ['ZKEEP_ROS_VENV']).expanduser() / 'bin/python')
        if (workspace / '.venv-ros/conda-meta/history').is_file():
            candidates.append(workspace / '.venv-ros/bin/python')
        for root in (
            os.environ.get('ZKEEP_MINIFORGE_DIR'),
            str(Path.home() / 'miniforge3'),
            str(Path.home() / 'miniconda3'),
        ):
            if root:
                candidates.append(Path(root).expanduser() / 'envs/zekeeparm/bin/python')
        for path in candidates:
            if path.is_file() and os.access(path, os.X_OK):
                return path
        raise RuntimeError('web_tasks Python 不可用；请设置 ZKEEP_VISION_PYTHON 或 ZKEEP_ROS_VENV')

    def workspace(self):
        try:
            prefix = Path(get_package_prefix('zekeep_llm'))
        except PackageNotFoundError as exc:
            raise RuntimeError('请构建并 source zekeep_llm 工作区') from exc
        workspace = os.environ.get('ZKEEP_WS')
        if not workspace:
            workspace = next((p for p in prefix.parents if (p/'tools/activate_ros.sh').is_file()), None)
        if workspace is None:
            raise RuntimeError('无法定位机械臂工作区；请设置 ZKEEP_WS')
        return Path(workspace).expanduser().resolve()

    def running_backends(self):
        """Find only this workspace's recognized launchers in the same ROS namespace/domain."""
        workspace = self.workspace()
        backends = {'web_tasks': [], 'driver': [], 'moveit': []}
        launches = {
            ('zekeep_bringup', 'web_tasks.launch.py'): 'web_tasks',
            ('zekeep_bringup', 'driver.launch.py'): 'driver',
            ('zekeep_bringup', 'bringup.launch.py'): 'driver',
            ('zekeep_moveit_config', 'hardware.launch.py'): 'moveit',
        }
        for process in psutil.process_iter(['cmdline']):
            try:
                args = process.info['cmdline'] or []
                if 'launch' not in args:
                    continue
                index = args.index('launch')
                if index == 0 or Path(args[index-1]).name != 'ros2':
                    continue
                package, launch = args[index+1:index+3]
                backend = launches.get((package, launch))
                if backend is None:
                    continue
                namespace = next((arg.split(':=', 1)[1].strip('/') for arg in args[index+3:]
                                  if arg.startswith('arm_namespace:=')), 'zekeep')
                if namespace != self.namespace:
                    continue
                env = process.environ()
                if (env.get('ROS_DOMAIN_ID', '0') or '0') != (os.environ.get('ROS_DOMAIN_ID', '0') or '0'):
                    continue
                if (env.get('ROS_LOCALHOST_ONLY', '0') or '0') != (os.environ.get('ROS_LOCALHOST_ONLY', '0') or '0'):
                    continue
                prefix = next((Path(value).resolve() for value in env.get('AMENT_PREFIX_PATH', '').split(':')
                               if value and (Path(value) / 'share/ament_index/resource_index/packages' / package).is_file()), None)
                if prefix is not None and prefix.is_relative_to(workspace / 'install'):
                    backends[backend].append(process)
            except (psutil.NoSuchProcess, psutil.AccessDenied, ValueError, OSError):
                continue
        for backend, owned in self.processes.items():
            if owned.poll() is None and all(process.pid != owned.pid for process in backends[backend]):
                try:
                    backends[backend].append(psutil.Process(owned.pid))
                except psutil.NoSuchProcess:
                    pass
        return backends

    @staticmethod
    def stop_backend(backend, processes):
        for process in processes:
            try:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=15)
            except psutil.NoSuchProcess:
                continue
            except (psutil.TimeoutExpired, psutil.AccessDenied) as exc:
                raise RuntimeError(f'{backend} 未正常退出（PID {process.pid}）') from exc

    def command(self, backend):
        if backend not in ('driver', 'moveit', 'web_tasks'):
            raise ValueError('unsupported robot backend')
        workspace = self.workspace()
        reset = 'set -e; unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH PYTHONNOUSERSITE; '
        ros2 = ['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch']
        if backend == 'driver':
            python = Path(os.environ.get('ZKEEP_ROS_VENV', str(workspace/'.venv-ros'))).expanduser()/'bin/python'
            if python.is_file() and os.access(python, os.X_OK):
                setup = 'source "$1/tools/activate_ros.sh"; '
            else:
                python = self._resolve_web_tasks_python(workspace)
                setup = 'source /opt/ros/humble/setup.bash; source "$1/install/setup.bash"; '
            # ensure() is only reached when the caller explicitly authorized
            # motion (web --motion-authorized / terminal --authorize-motion),
            # so the auto-started driver gets the same explicit grant.
            launch = ros2 + ['zekeep_bringup', 'driver.launch.py', 'auto_enable:=false',
                'motion_authorized:=true',
                'gravity_compensation_supervised_trial_authorized:=true',
                f'arm_namespace:={self.namespace}', f'python_executable:={python}']
        elif backend == 'moveit':
            setup = 'source /opt/ros/humble/setup.bash; source "$1/install/setup.bash"; '
            launch = ros2 + ['zekeep_moveit_config', 'hardware.launch.py',
                f'arm_namespace:={self.namespace}', 'use_rviz:=false', 'publish_worktable:=true']
        else:
            python = self._resolve_web_tasks_python(workspace)
            grasp_backend = os.environ.get('ZKEEP_GRASP_BACKEND', 'yolo-graspnet').strip() or 'yolo-graspnet'
            # start_vision:=false avoids competing with RobotTools._ensure_vision for the camera.
            setup = (
                'source /opt/ros/humble/setup.bash; source "$1/install/setup.bash"; '
                f'PY={shlex.quote(str(python))}; '
                'SITE="$("$PY" -c \'import sysconfig; print(sysconfig.get_path("purelib"))\')"; '
                'export PYTHONPATH="$SITE:${PYTHONPATH:-}"; '
                'export LD_LIBRARY_PATH="$(dirname "$(dirname "$PY")")/lib:${LD_LIBRARY_PATH:-}"; '
                'export ZKEEP_WS="$1"; '
            )
            launch = ros2 + [
                'zekeep_bringup', 'web_tasks.launch.py',
                f'grasp_backend:={grasp_backend}',
                'start_vision:=false',
                'motion_authorized:=true',
                f'python_executable:={python}',
                f'perception_root:={workspace / "src/zekeep_grasp"}',
            ]
        return ['/bin/bash', '-c', reset+setup+'shift; exec "$@"', 'zekeep-startup', str(workspace), *launch], workspace
