"""Exercise the Qt chat workflow without starting an LLM or a robot."""

import os
from queue import Queue
from threading import Event
from types import SimpleNamespace
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtCore import QObject, pyqtSignal
from PyQt5.QtWidgets import QApplication

from zekeep_llm.desktop import ChatWindow


class FakeWorker(QObject):
    ready = pyqtSignal(str)
    message = pyqtSignal(str, str)
    turn_finished = pyqtSignal()
    startup_failed = pyqtSignal(str)
    shutdown_progress = pyqtSignal(str)
    shutdown_failed = pyqtSignal(str)
    finished = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.cancelled = Event()
        self.commands = Queue()
        self.running = False

    def submit(self, text):
        self.cancelled.clear()
        self.commands.put(text)

    def isRunning(self):
        return self.running


class FakeVoice(QObject):
    state_changed = pyqtSignal(str)
    transcribed = pyqtSignal(str)
    failed = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.state = 'idle'

    def _set_state(self, state):
        self.state = state
        self.state_changed.emit(state)

    def start(self):
        self._set_state('recording')

    def stop(self):
        self._set_state('recognizing')

    def cancel(self):
        self._set_state('idle')


class DesktopTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_prompt_submission_cancel_and_reset(self):
        worker = FakeWorker()
        window = ChatWindow(worker, SimpleNamespace(namespace='zekeep', dry_run=False, authorize_motion=True))
        try:
            self.assertFalse(window.send_button.isEnabled())
            worker.ready.emit('test-model')
            window.suggestions[1].click()
            self.assertEqual(window.input.text(), '看看桌上有什么')
            self.assertTrue(worker.commands.empty())
            window.send_button.click()
            self.assertEqual(worker.commands.get_nowait(), '看看桌上有什么')
            self.assertFalse(window.send_button.isEnabled())
            chat_count = window.message_layout.count()
            worker.message.emit('tool', 'detect_blocks')
            worker.message.emit('success', '物体检测完成')
            worker.message.emit('tool_error', '示例工具失败')
            self.assertEqual(window.message_layout.count(), chat_count)
            self.assertFalse(window.log_dialog.isVisible())
            self.assertIn('示例工具失败', window.log_text.toPlainText())
            window.log_button.click()
            self.assertTrue(window.log_dialog.isVisible())
            window.log_dialog.close()
            window.cancel_button.click()
            self.assertTrue(worker.cancelled.is_set())
            worker.message.emit('assistant', '已处理。')
            worker.turn_finished.emit()
            self.assertTrue(window.input.isEnabled())
            window.reset_button.click()
            self.assertEqual(worker.commands.get_nowait(), '/reset')
            self.assertEqual(window.message_layout.count(), 1)
        finally:
            window.close()

    def test_voice_transcription_submits_through_existing_agent(self):
        worker = FakeWorker()
        voice = FakeVoice()
        window = ChatWindow(worker, SimpleNamespace(namespace='zekeep', dry_run=False, authorize_motion=True), voice=voice)
        try:
            worker.ready.emit('test-model')
            window.voice_button.click()
            self.assertEqual(voice.state, 'recording')
            self.assertEqual(window.voice_button.text(), '结束并发送')
            self.assertFalse(window.input.isEnabled())
            window.voice_button.click()
            self.assertEqual(voice.state, 'recognizing')
            self.assertFalse(window.voice_button.isEnabled())
            voice._set_state('idle')
            voice.transcribed.emit('查询机械臂状态')
            self.assertEqual(worker.commands.get_nowait(), '查询机械臂状态')
            self.assertTrue(window.busy)
            worker.turn_finished.emit()
            window.voice_button.click()
            window.cancel_button.click()
            self.assertEqual(voice.state, 'idle')
            self.assertTrue(worker.commands.empty())
        finally:
            window.close()

    def test_close_waits_for_worker_and_failed_shutdown_keeps_window(self):
        worker = FakeWorker()
        window = ChatWindow(worker, SimpleNamespace(namespace='zekeep', dry_run=False, authorize_motion=True))
        try:
            worker.ready.emit('test-model')
            worker.running = True
            window.close()
            self.assertTrue(window.closing)
            self.assertIsNone(worker.commands.get_nowait())
            worker.shutdown_progress.emit('正在安全回零')
            self.assertIn('正在安全回零', window.status.text())
            worker.shutdown_failed.emit('回零失败')
            self.assertFalse(window.closing)
            self.assertTrue(window.input.isEnabled())
        finally:
            worker.running = False
            window.close()


if __name__ == '__main__':
    unittest.main()
