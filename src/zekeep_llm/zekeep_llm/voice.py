"""Explicit microphone recording and persistent local speech recognition for the Qt UI."""

import json
import os
from pathlib import Path
import struct
import subprocess
import sys

from PyQt5.QtCore import QObject, QProcess, QProcessEnvironment, QTimer, pyqtSignal

from .speech_worker import PCM_RATE, MAX_RECORDING_SECONDS


def asr_paths():
    workspace = os.environ.get('ZKEEP_WS')
    if not workspace:
        workspace = next((p for p in Path(__file__).resolve().parents if (p / 'src/zekeep_llm').is_dir()), None)
    if workspace is None:
        raise RuntimeError('无法定位语音工作区，请设置 ZKEEP_WS')
    assets = Path(workspace) / '.models/asr'
    model = Path(os.environ.get('ZKEEP_ASR_MODEL_DIR', str(assets / 'SenseVoiceSmall-onnx')))
    runtime = Path(os.environ.get('ZKEEP_ASR_RUNTIME_DIR', str(assets / 'runtime')))
    python = os.environ.get('ZKEEP_ASR_PYTHON') or os.environ.get('ZKEEP_VISION_PYTHON')
    if not python:
        roots = [
            os.environ.get('ZKEEP_MINIFORGE_DIR'),
            str(Path.home() / 'miniconda3'),
            str(Path.home() / 'miniforge3'),
        ]
        for root in roots:
            if not root:
                continue
            candidate = Path(root).expanduser() / 'envs/zekeeparm/bin/python'
            if candidate.is_file():
                python = str(candidate)
                break
        else:
            python = sys.executable
    if not (model / 'model_quant.onnx').is_file() or not (runtime / 'funasr_onnx').is_dir():
        raise RuntimeError('本地语音识别模型或依赖尚未安装')
    return python, model, runtime


def default_microphone():
    try:
        source = subprocess.run(['pactl', 'get-default-source'], capture_output=True, text=True,
                                check=True, timeout=2).stdout.strip()
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError('无法读取默认麦克风，请检查音频设备') from exc
    if not source or source.endswith('.monitor'):
        raise RuntimeError('未选择麦克风，请在系统声音设置中选择输入设备')
    return source


class VoiceInput(QObject):
    state_changed = pyqtSignal(str)
    transcribed = pyqtSignal(str)
    failed = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.state = 'idle'
        self._pcm = None
        self._worker_ready = False
        self._stdout_buffer = b''
        self.capture = QProcess(self)
        self.recognizer = QProcess(self)
        self.capture.finished.connect(self._capture_finished)
        self.recognizer.readyReadStandardOutput.connect(self._on_recognizer_output)
        self.recognizer.finished.connect(self._recognition_finished)
        self.capture.errorOccurred.connect(lambda error: self._start_error(self.capture, error, '麦克风'))
        self.recognizer.errorOccurred.connect(lambda error: self._start_error(self.recognizer, error, '语音识别'))
        self.timer = QTimer(self, singleShot=True)
        self.timer.timeout.connect(self._timed_out)
        self._stop_timer = QTimer(self, singleShot=True)
        self._stop_timer.timeout.connect(self._finish_capture)

    def _set_state(self, state):
        self.state = state
        self.state_changed.emit(state)

    def _ensure_recognizer(self):
        if self.recognizer.state() != QProcess.NotRunning:
            return
        self._worker_ready = False
        self._stdout_buffer = b''
        python, model, runtime = self._paths
        environment = QProcessEnvironment.systemEnvironment()
        environment.insert('CUDA_VISIBLE_DEVICES', '')
        environment.remove('ZKEEP_LLM_API_KEY')
        environment.remove('ZKEEP_VLM_API_KEY')
        self.recognizer.setProcessEnvironment(environment)
        script = Path(__file__).with_name('speech_worker.py')
        self.recognizer.start(python, [str(script), '--serve', str(model), str(runtime)])

    def start(self):
        if self.capture.state() != QProcess.NotRunning or self.state != 'idle':
            return
        try:
            self._paths = asr_paths()
            source = default_microphone()
        except (OSError, RuntimeError) as exc:
            self._fail(str(exc))
            return
        # Pre-warm persistent ASR worker in parallel while the user speaks.
        self._ensure_recognizer()
        self._set_state('recording')
        self.timer.start(MAX_RECORDING_SECONDS * 1000)
        self.capture.start('parec', ['--raw', '--format=s16le', f'--rate={PCM_RATE}', '--channels=1', f'--device={source}'])

    def stop(self):
        if self.state != 'recording':
            return
        self.timer.stop()
        self._set_state('recognizing')
        self.capture.terminate()
        self._stop_timer.start(750)

    def _finish_capture(self):
        if self.state == 'recognizing' and self.capture.state() != QProcess.NotRunning:
            self.capture.kill()

    def _capture_finished(self, code, exit_status):
        del code, exit_status
        self.timer.stop()
        self._stop_timer.stop()
        pcm = bytes(self.capture.readAllStandardOutput())
        if self.state == 'idle':
            return
        if self.state != 'recognizing':
            self._fail('麦克风录音中断，请检查音频输入设备')
            return
        self._pcm = pcm
        self.timer.start(30000)
        self._ensure_recognizer()
        if self._worker_ready:
            self._send_audio()

    def _send_audio(self):
        if self._pcm is None or self.recognizer.state() != QProcess.Running:
            return
        pcm = self._pcm
        self._pcm = None
        self.recognizer.write(struct.pack('>I', len(pcm)))
        if pcm:
            self.recognizer.write(pcm)

    def _on_recognizer_output(self):
        self._stdout_buffer += bytes(self.recognizer.readAllStandardOutput())
        while b'\n' in self._stdout_buffer:
            line, self._stdout_buffer = self._stdout_buffer.split(b'\n', 1)
            text = line.decode('utf-8', errors='replace').strip()
            if not text:
                continue
            try:
                result = json.loads(text)
            except ValueError:
                if self.state == 'recognizing':
                    self._fail('语音识别未返回有效结果')
                continue
            if result.get('ready'):
                self._worker_ready = True
                if self.state == 'recognizing' and self._pcm is not None:
                    self._send_audio()
                continue
            if self.state != 'recognizing':
                continue
            self.timer.stop()
            if not result.get('text'):
                self._fail(result.get('error', '没有识别到清晰语音'))
                return
            self._set_state('idle')
            self.transcribed.emit(result['text'])

    def _recognition_finished(self, code, exit_status):
        del code, exit_status
        self._worker_ready = False
        stderr = bytes(self.recognizer.readAllStandardError()).decode('utf-8', errors='replace')
        if self.state != 'recognizing':
            return
        self.timer.stop()
        self._fail(stderr.strip().splitlines()[-1] if stderr.strip() else '语音识别进程意外退出')

    def _start_error(self, process, error, label):
        if self.state != 'idle' and error == QProcess.FailedToStart:
            self._fail(f'{label}启动失败: {process.errorString()}')

    def _timed_out(self):
        was_recording = self.state == 'recording'
        if not was_recording and self.recognizer.state() != QProcess.NotRunning:
            self.recognizer.kill()
        self._fail('录音超过 20 秒，请重新录制' if was_recording else '语音识别超时，请重试')

    def cancel(self):
        self.timer.stop()
        self._stop_timer.stop()
        self._pcm = None
        self._set_state('idle')
        if self.capture.state() != QProcess.NotRunning:
            self.capture.kill()

    def shutdown(self):
        self.cancel()
        if self.recognizer.state() != QProcess.NotRunning:
            self.recognizer.closeWriteChannel()
            if not self.recognizer.waitForFinished(1000):
                self.recognizer.kill()
                self.recognizer.waitForFinished(1000)

    def _fail(self, message):
        self.cancel()
        self.failed.emit(message)
