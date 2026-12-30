"""Desktop chat interface for the existing Zekeep conversational agent."""

import argparse
from queue import Queue
from threading import Event
from time import strftime

from PyQt5.QtCore import Qt, QThread, pyqtSignal, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication, QDialog, QFrame, QHBoxLayout, QLabel, QLineEdit, QMainWindow,
    QPlainTextEdit, QPushButton, QScrollArea, QSizePolicy, QVBoxLayout, QWidget,
)

from .agent import ConversationalAgent, format_tool_call
from .deepseek import DeepSeekPlanner
from .robot import RobotTools
from .terminal import _format_tool_result
from .voice import VoiceInput
from .web_network import llm_network


class AssistantWorker(QThread):
    ready = pyqtSignal(str)
    message = pyqtSignal(str, str)
    turn_finished = pyqtSignal()
    startup_failed = pyqtSignal(str)
    shutdown_progress = pyqtSignal(str)
    shutdown_failed = pyqtSignal(str)

    def __init__(self, args):
        super().__init__()
        self.args = args
        self.commands = Queue()
        self.cancelled = Event()

    def submit(self, text):
        self.cancelled.clear()
        self.commands.put(text)

    def run(self):
        try:
            with llm_network():
                self._run_agent()
        except Exception as exc:
            self.startup_failed.emit(str(exc))

    def _run_agent(self):
        import rclpy
        from rclpy.signals import SignalHandlerOptions

        planner = DeepSeekPlanner(timeout_s=self.args.timeout)
        robot = None
        try:
            if not self.args.dry_run:
                rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
                robot = RobotTools(self.args.namespace, autostart=self.args.authorize_motion,
                                   cancel_event=self.cancelled)
                if self.args.authorize_motion:
                    robot.prewarm_vision()
            agent = ConversationalAgent(
                planner, robot, authorize_motion=self.args.authorize_motion,
                dry_run=self.args.dry_run, result_formatter=_format_tool_result,
                cancel_event=self.cancelled,
                confirm_callback=lambda _name, _arguments: not self.cancelled.is_set(),
                on_tool_start=lambda name, arguments: self.message.emit('tool', format_tool_call(name, arguments)),
                on_tool_end=self._tool_finished,
            )
            self.ready.emit(planner.model)
            while True:
                text = self.commands.get()
                if text is None:
                    if robot is not None and self.args.authorize_motion:
                        try:
                            robot.shutdown_related_backends(self.shutdown_progress.emit)
                        except Exception as exc:
                            self.shutdown_failed.emit(str(exc))
                            continue
                    return
                try:
                    if text == '/reset':
                        agent.reset()
                        self.message.emit('assistant', '对话记忆已清空。')
                    else:
                        result = agent.ask(text)
                        if result.reply:
                            self.message.emit('assistant', result.reply)
                except Exception as exc:
                    self.message.emit('error', str(exc))
                finally:
                    self.turn_finished.emit()
        finally:
            if robot is not None:
                robot.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

    def _tool_finished(self, name, arguments, result, is_error):
        del arguments
        self.message.emit('tool_error' if is_error else 'success', f'{name}\n{result}')


STYLE = """
QMainWindow, QWidget#workspace, QWidget#messages { background: #f5f4f0; color: #26332f; }
QFrame#sidebar { background: #26332f; border: none; }
QLabel#brand { color: #ffffff; font-size: 25px; font-weight: 700; }
QLabel#sidebarText { color: #cbd5cd; font-size: 12px; }
QLabel#sidebarHeading { color: #e7e9e4; font-size: 13px; font-weight: 600; }
QPushButton#suggestion { color: #e7e9e4; background: #35443e; border: 1px solid #45564d;
    padding: 10px 12px; border-radius: 6px; text-align: left; }
QPushButton#suggestion:hover { background: #45564d; }
QLabel#title { font-size: 24px; font-weight: 700; }
QLabel#subtitle { color: #616c66; font-size: 13px; }
QLabel#status { color: #3c7052; font-size: 13px; font-weight: 600; }
QFrame#composer { background: #ffffff; border: 1px solid #d9d8d1; border-radius: 10px; }
QLineEdit { background: transparent; border: none; color: #26332f; padding: 10px; font-size: 15px; }
QPushButton { border-radius: 6px; padding: 9px 16px; font-weight: 600; }
QPushButton#send { background: #a94e21; color: white; border: 1px solid #a94e21; }
QPushButton#send:hover { background: #8e401c; }
QPushButton#cancel { color: #b33b35; background: #ffffff; border: 1px solid #d2aaa6; }
QPushButton#cancel:hover { background: #fff0ee; }
QPushButton#voice { background: #ffffff; color: #3c7052; border: 1px solid #99b7a0; }
QPushButton#voice:hover { background: #e6efe7; }
QPushButton#logToggle { background: #ffffff; color: #52625a; border: 1px solid #d9d8d1; }
QPushButton#logToggle:hover { background: #e9ece7; }
QPlainTextEdit#executionLog { background: #ffffff; color: #26332f; border: 1px solid #d9d8d1; padding: 8px; }
QPushButton#send:disabled, QPushButton#cancel:disabled, QPushButton#voice:disabled { color: #a4aaa4; background: #e8e8e2; border-color: #e8e8e2; }
QPushButton#suggestion:disabled { background: #35443e; border-color: #45564d; color: #819088; }
QScrollArea { border: none; background: transparent; }
QScrollBar:vertical { background: #f5f4f0; width: 9px; margin: 2px; }
QScrollBar::handle:vertical { background: #c6cbc4; min-height: 24px; border-radius: 3px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0px; }
"""


class ChatWindow(QMainWindow):
    def __init__(self, worker, args, voice=None):
        super().__init__()
        self.worker = worker
        self.voice = voice if voice is not None else VoiceInput(self)
        self.available = False
        self.busy = False
        self.closing = False
        self.setWindowTitle('Zekeep · LLM 机械臂控制')
        self.resize(1040, 740)
        self.setMinimumSize(740, 530)
        self.setStyleSheet(STYLE)
        shell = QWidget(objectName='workspace')
        self.setCentralWidget(shell)
        layout = QHBoxLayout(shell)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        layout.addWidget(self._sidebar(args))
        layout.addWidget(self._chat_panel(), 1)
        self._create_log_dialog()
        worker.ready.connect(self._ready)
        worker.message.connect(self.add_message)
        worker.turn_finished.connect(self._turn_finished)
        worker.startup_failed.connect(self._startup_failed)
        worker.shutdown_progress.connect(self._shutdown_progress)
        worker.shutdown_failed.connect(self._shutdown_failed)
        worker.finished.connect(self._worker_stopped)
        self.voice.state_changed.connect(self._voice_state_changed)
        self.voice.transcribed.connect(self._voice_command)
        self.voice.failed.connect(lambda error: self.add_message('error', error))
        self.add_message('assistant', '你好，我可以查询机械臂状态、执行关节与末端运动、记录轨迹，以及完成视觉抓取和放置任务。')
        self._update_controls()

    def _sidebar(self, args):
        sidebar = QFrame(objectName='sidebar')
        sidebar.setFixedWidth(234)
        left = QVBoxLayout(sidebar)
        left.setContentsMargins(20, 28, 20, 24)
        left.setSpacing(10)
        left.addWidget(QLabel('Zekeep', objectName='brand'))
        left.addWidget(QLabel('机械臂交互控制', objectName='sidebarText'))
        left.addSpacing(24)
        left.addWidget(QLabel('常用任务', objectName='sidebarHeading'))
        self.suggestions = []
        for title, prompt in (
            ('查询状态', '查询机械臂状态'), ('识别桌面物体', '看看桌上有什么'),
            ('使能机械臂', '使能机械臂'), ('回到准备位', '回到准备位'),
            ('抓取红色物块', '把红色物块放到 red_place'), ('失能机械臂', '失能机械臂'),
        ):
            button = QPushButton(title, objectName='suggestion')
            button.clicked.connect(lambda checked=False, text=prompt: self._fill_prompt(text))
            self.suggestions.append(button)
            left.addWidget(button)
        left.addStretch()
        mode = '模拟对话' if args.dry_run else ('实机控制已授权' if args.authorize_motion else '仅只读查询')
        left.addWidget(QLabel(mode, objectName='sidebarHeading'))
        left.addWidget(QLabel(f'ROS · {args.namespace}', objectName='sidebarText'))
        self.reset_button = QPushButton('新建对话', objectName='suggestion')
        self.reset_button.clicked.connect(self._reset)
        left.addWidget(self.reset_button)
        return sidebar

    def _chat_panel(self):
        panel = QWidget()
        right = QVBoxLayout(panel)
        right.setContentsMargins(28, 26, 28, 24)
        right.setSpacing(14)
        header = QHBoxLayout()
        heading = QVBoxLayout()
        heading.setSpacing(3)
        heading.addWidget(QLabel('LLM 机械臂控制', objectName='title'))
        self.model_label = QLabel('多轮对话 · ROS 工具执行', objectName='subtitle')
        heading.addWidget(self.model_label)
        header.addLayout(heading, 1)
        self.status = QLabel('正在连接…', objectName='status')
        header.addWidget(self.status, alignment=Qt.AlignTop)
        self.log_button = QPushButton('执行日志', objectName='logToggle')
        self.log_button.clicked.connect(self._show_log)
        header.addWidget(self.log_button, alignment=Qt.AlignTop)
        right.addLayout(header)
        self.scroll = QScrollArea(widgetResizable=True)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.messages = QWidget(objectName='messages')
        self.message_layout = QVBoxLayout(self.messages)
        self.message_layout.setContentsMargins(0, 8, 8, 8)
        self.message_layout.setSpacing(10)
        self.message_layout.addStretch()
        self.scroll.setWidget(self.messages)
        right.addWidget(self.scroll, 1)
        composer = QFrame(objectName='composer')
        row = QHBoxLayout(composer)
        row.setContentsMargins(8, 6, 8, 6)
        self.input = QLineEdit(placeholderText='输入任务，例如：把红色物块放到 red_place')
        self.input.setAccessibleName('输入机械臂任务')
        self.input.setMaxLength(1000)
        self.input.returnPressed.connect(self._send)
        self.input.textChanged.connect(self._update_controls)
        row.addWidget(self.input, 1)
        self.voice_button = QPushButton('语音', objectName='voice')
        self.voice_button.setToolTip('点击开始录音，再点击结束录音并自动发送语音指令')
        self.voice_button.clicked.connect(self._toggle_voice)
        row.addWidget(self.voice_button)
        self.cancel_button = QPushButton('取消本轮', objectName='cancel')
        self.cancel_button.clicked.connect(self._cancel)
        row.addWidget(self.cancel_button)
        self.send_button = QPushButton('发送  ↑', objectName='send')
        self.send_button.clicked.connect(self._send)
        row.addWidget(self.send_button)
        right.addWidget(composer)
        return panel

    def _create_log_dialog(self):
        self.log_dialog = QDialog(self)
        self.log_dialog.setWindowTitle('Zekeep · 执行日志')
        self.log_dialog.resize(760, 480)
        self.log_dialog.setMinimumSize(420, 280)
        layout = QVBoxLayout(self.log_dialog)
        layout.setContentsMargins(18, 18, 18, 18)
        self.log_text = QPlainTextEdit(objectName='executionLog', readOnly=True)
        self.log_text.setPlaceholderText('工具调用、运动执行结果和错误详情将在这里显示。')
        self.log_text.setFont(QFont('Noto Sans Mono CJK SC', 10))
        self.log_text.document().setMaximumBlockCount(2000)
        layout.addWidget(self.log_text, 1)

    def _show_log(self):
        self.log_dialog.show()
        self.log_dialog.raise_()
        self.log_dialog.activateWindow()

    def add_message(self, kind, text):
        if not text:
            return
        if kind in ('tool', 'success', 'tool_error'):
            label = {'tool': '工具调用', 'success': '执行成功', 'tool_error': '执行失败'}[kind]
            self.log_text.appendPlainText(f'[{strftime("%H:%M:%S")}] {label}\n{text}\n')
            return
        title, foreground, background = {
            'user': ('你', '#ffffff', '#a94e21'),
            'assistant': ('Zekeep 助手', '#26332f', '#ffffff'),
            'error': ('执行失败', '#9b3833', '#f6e4e1'),
        }[kind]
        card = QFrame()
        card.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        card.setStyleSheet(f'QFrame {{ background: {background}; border-radius: 8px; }} QLabel {{ color: {foreground}; }}')
        content = QVBoxLayout(card)
        content.setContentsMargins(14, 10, 14, 11)
        content.setSpacing(5)
        heading = QLabel(title)
        heading.setStyleSheet('font-weight: 600; font-size: 12px;')
        content.addWidget(heading)
        body = QLabel(text)
        body.setTextFormat(Qt.PlainText)
        body.setWordWrap(True)
        body.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        body.setTextInteractionFlags(Qt.TextSelectableByMouse | Qt.TextSelectableByKeyboard)
        body.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Preferred)
        content.addWidget(body)
        container = QWidget()
        container.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Maximum)
        row = QHBoxLayout(container)
        row.setContentsMargins(0, 0, 0, 0)
        if kind == 'user':
            row.addStretch(1)
            row.addWidget(card, 4)
        else:
            row.addWidget(card, 5)
            row.addStretch(1)
        self.message_layout.insertWidget(self.message_layout.count() - 1, container)
        QTimer.singleShot(0, lambda: self.scroll.verticalScrollBar().setValue(self.scroll.verticalScrollBar().maximum()))

    def _fill_prompt(self, text):
        self.input.setText(text)
        self.input.setFocus()

    def _ready(self, model):
        self.available = True
        self.model_label.setText(f'多轮对话 · {model}')
        if not self.closing:
            self.status.setText('●  助手就绪')
        self._update_controls()
        if not self.closing:
            self.input.setFocus()

    def _send(self):
        text = self.input.text().strip()
        if not text or not self.available or self.busy:
            return
        self.input.clear()
        self.add_message('user', text)
        self._submit(text)

    def _toggle_voice(self):
        if self.voice.state == 'recording':
            self.voice.stop()
        elif self.available and not self.busy and self.voice.state == 'idle':
            self.voice.start()

    def _voice_state_changed(self, state):
        self.voice_button.setText('结束并发送' if state == 'recording' else '语音')
        if state == 'recording':
            self.status.setText('●  正在录音')
        elif state == 'recognizing':
            self.status.setText('●  正在识别语音')
        elif self.available and not self.busy:
            self.status.setText('●  助手就绪')
        self._update_controls()

    def _voice_command(self, text):
        text = text.strip()
        if text and self.available and not self.busy and not self.closing:
            self.add_message('user', text)
            self._submit(text)

    def _reset(self):
        while self.message_layout.count() > 1:
            self.message_layout.takeAt(0).widget().deleteLater()
        self._submit('/reset')

    def _submit(self, text):
        self.busy = True
        self.status.setText('●  正在处理任务')
        self._update_controls()
        self.worker.submit(text)

    def _cancel(self):
        if self.voice.state != 'idle':
            self.voice.cancel()
            return
        self.worker.cancelled.set()
        self.status.setText('●  正在等待取消结果')
        self.cancel_button.setEnabled(False)

    def _turn_finished(self):
        self.busy = False
        if self.closing:
            self._queue_shutdown()
            return
        self.status.setText('●  助手就绪')
        self._update_controls()
        self.input.setFocus()

    def _queue_shutdown(self):
        self.worker.cancelled.clear()
        self.status.setText('●  正在安全关闭')
        self._update_controls()
        self.worker.commands.put(None)

    def _shutdown_progress(self, text):
        self.status.setText(f'●  {text}')
        self.add_message('tool', text)
        self._update_controls()

    def _shutdown_failed(self, error):
        self.closing = False
        self.status.setText('●  关闭未完成')
        self.add_message('error', f'安全关闭未完成: {error}')
        self._update_controls()

    def _startup_failed(self, error):
        self.available = False
        self.status.setText('连接失败')
        self.add_message('error', error)
        self._update_controls()

    def _update_controls(self):
        idle = self.available and not self.busy and not self.closing and self.voice.state == 'idle'
        self.send_button.setEnabled(idle and bool(self.input.text().strip()))
        self.input.setEnabled(idle)
        self.reset_button.setEnabled(idle)
        for button in self.suggestions:
            button.setEnabled(idle)
        self.voice_button.setEnabled(idle or (self.available and not self.busy and self.voice.state == 'recording' and not self.closing))
        self.cancel_button.setEnabled(self.voice.state != 'idle' or ((self.busy or self.closing) and not self.worker.cancelled.is_set()))

    def _worker_stopped(self):
        self.available = False
        self._update_controls()
        if self.closing:
            self.close()

    def closeEvent(self, event):
        if self.voice.state != 'idle':
            self.voice.cancel()
        if self.worker.isRunning():
            event.ignore()
            if self.closing:
                return
            self.closing = True
            self._update_controls()
            if self.busy:
                self._cancel()
            else:
                self._queue_shutdown()
        else:
            if hasattr(self.voice, 'shutdown'):
                self.voice.shutdown()
            event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='zekeep')
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--authorize-motion', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    app = QApplication([])
    app.setFont(QFont('Noto Sans CJK SC', 11))
    worker = AssistantWorker(args)
    window = ChatWindow(worker, args)
    window.show()
    worker.start()
    app.exec_()


if __name__ == '__main__':
    main()
