"""Serial SDK state management, independent of ROS and hardware imports."""
from dataclasses import dataclass
import logging
import math
from pathlib import Path
import threading
import time


@dataclass(frozen=True)
class Settings:
    sdk_root: str = str(Path.home() / 'shijue_nav')
    direction: str = 'both'
    poll_interval: float = 1.0
    start_timeout: float = 45.0
    stop_timeout: float = 30.0
    status_timeout: float = 5.0

    def __post_init__(self):
        if not isinstance(self.sdk_root, str) or not Path(self.sdk_root).is_absolute():
            raise ValueError('sdk_root 必须为绝对路径')
        if self.direction not in ('both', 'fork', 'front'):
            raise ValueError('direction 只能为 both、fork 或 front')
        for name in ('poll_interval', 'start_timeout', 'stop_timeout', 'status_timeout'):
            value = getattr(self, name)
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' 必须为有限正数')


class DetectionController:
    """Latest pending command wins; failed operations require a new command.

    Only the worker calls the SDK. A new command received during an SDK call
    is processed after that call (and after status reconciliation on failure).
    Observed running state is None whenever it cannot be confirmed.
    """

    def __init__(self, camera, settings=None, logger=None):
        self._camera = camera
        self._cameras = dict(camera) if isinstance(camera, dict) else {'single': camera}
        if not self._cameras:
            raise ValueError('至少需要一个检测方向')
        self._states = {name: None for name in self._cameras}
        self._infos = {name: {} for name in self._cameras}
        self._settings = settings or Settings()
        self._logger = logger or logging.getLogger(__name__)
        self._condition = threading.Condition()
        self._exit = threading.Event()
        self._generation = 0
        self._handled_generation = 0
        self._desired = None
        self._running = None
        self._info = {}
        self._started = False
        self._thread = threading.Thread(
            target=self._run, name='person-detect-sdk', daemon=False
        )

    @property
    def actual_running(self):
        with self._condition:
            return self._running

    @property
    def alive(self):
        return self._thread.is_alive()

    def start(self):
        with self._condition:
            if self._started or self._exit.is_set():
                raise RuntimeError('控制线程已启动或已关闭')
            self._thread.start()
            self._started = True

    def request(self, running):
        if type(running) is not bool:
            raise ValueError('检测指令必须为 bool')
        with self._condition:
            if self._exit.is_set():
                return False
            self._desired = running
            self._generation += 1
            self._condition.notify_all()
        return True

    def request_shutdown(self):
        """Nonblocking signal, also safe in a ROS context shutdown callback."""
        with self._condition:
            self._exit.set()
            self._condition.notify_all()

    def close(self):
        """Discard pending work; finish any in-flight call without SDK stop."""
        self.request_shutdown()
        with self._condition:
            started = self._started
        if started and threading.current_thread() is not self._thread:
            self._thread.join()

    @property
    def direction_states(self):
        with self._condition:
            return dict(self._states)

    def _satisfied(self, desired, name=None):
        if name is None:
            return all(self._satisfied(desired, key) for key in self._cameras)
        state, info = self._states[name], self._infos[name]
        if desired:
            return state is True and info.get('ready') is True
        return state is False and info.get('stop_complete') is True

    def _publish_state(self):
        states = list(self._states.values())
        self._running = (True if all(v is True for v in states) else
                         False if all(v is False for v in states) else None)
        self._info = (dict(next(iter(self._infos.values()))) if len(states) == 1 else
                      {'directions': {k: dict(v) for k, v in self._infos.items()},
                       'ready': all(v.get('ready') is True for v in self._infos.values())})

    def _run(self):
        refresh = True
        next_poll = 0.0
        while True:
            with self._condition:
                if self._exit.is_set():
                    return
                if refresh:
                    operation = 'status'
                    refresh = False
                elif self._generation > self._handled_generation:
                    self._handled_generation = self._generation
                    if self._satisfied(self._desired):
                        continue
                    operation = 'start' if self._desired else 'stop'
                else:
                    remaining = next_poll - time.monotonic()
                    if remaining > 0:
                        self._condition.wait(timeout=remaining)
                        continue
                    operation = 'status'
            if self._exit.is_set():
                return
            success = self._perform(operation)
            next_poll = time.monotonic() + self._settings.poll_interval
            if operation != 'status' and not success:
                refresh = True

    def _perform(self, operation):
        success = True
        for name in self._cameras:
            with self._condition:
                if self._exit.is_set():
                    return success
                if operation != 'status':
                    desired = operation == 'start'
                    if self._desired is not desired:
                        return success
                    if self._satisfied(desired, name):
                        continue
            success = self._perform_one(name, operation) and success
        if (operation != 'status' and len(self._cameras) > 1 and
                not self._exit.is_set() and self._desired is (operation == 'start')):
            for name in self._cameras:
                if self._exit.is_set():
                    break
                success = self._perform_one(name, 'status') and success
            with self._condition:
                complete = self._satisfied(operation == 'start')
            if success and complete:
                self._logger.info('所选方向已全部' + ('启动并就绪。' if operation == 'start' else '关闭保护。'))
            elif not complete:
                self._logger.warning('未全部达到目标，分方向状态: ' + repr(self.direction_states) + '；重新发送指令才重试。')
        return success

    def _perform_one(self, name, operation):
        prefix = '[' + name + '] '
        try:
            if operation != 'status':
                self._logger.info(prefix + '正在' + ('启动' if operation == 'start' else '停止') + '人员检测...')
            timeout = getattr(self._settings, operation + '_timeout')
            options = {'timeout': timeout}
            if operation == 'start' and self._settings.direction == 'both' and name != 'single':
                options['coexist'] = True
            info = getattr(self._cameras[name], operation)(**options)
            if not isinstance(info, dict) or type(info.get('running')) is not bool:
                raise RuntimeError('SDK 返回状态缺少有效的 running 布尔值')
            if operation == 'start' and not (
                info['running'] is True and info.get('ready') is True
            ):
                raise RuntimeError('SDK 尚未确认检测运行且就绪')
            if operation == 'stop' and not (
                info['running'] is False and info.get('stop_complete') is True
            ):
                raise RuntimeError('SDK 尚未确认 running=false 且 stop_complete=true')
            with self._condition:
                self._states[name] = info['running']
                self._infos[name] = dict(info)
                self._publish_state()
            if self._exit.is_set():
                return True
            if operation == 'start':
                self._logger.info(prefix + '检测已成功启动；ready 不是车辆行驶许可。')
            elif operation == 'stop':
                self._logger.info(
                    prefix + '检测已停止，stop_complete=true；停车释放/交接反馈: ' +
                    repr({k: v for k, v in info.items()
                          if 'release' in k or 'handover' in k})
                )
            else:
                self._logger.info(
                    prefix + '[状态] 运行:{} | 就绪:{} | 报警区:{} | 人数:{}'.format(
                        info['running'], info.get('ready'),
                        info.get('alarm_status'), info.get('person_count')
                    )
                )
            return True
        except Exception as exc:
            with self._condition:
                self._states[name] = None
                self._infos[name] = {}
                self._publish_state()
            if self._exit.is_set():
                return False
            self._logger.error(
                prefix + '{} 失败: {}；实际状态未知，继续只读查询。{}'.format(
                    operation, exc,
                    '需重新发送指令才重试启停。' if operation != 'status' else ''
                )
            )
            return False
