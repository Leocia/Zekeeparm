"""Offline unit tests for zekeep_llm conversational agent & OpenAI-compatible client."""

from __future__ import annotations

import json
import os
import sys
import unittest
from pathlib import Path
from unittest import mock

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from zekeep_llm.agent import ConversationalAgent, build_openai_tools, format_tool_call
from zekeep_llm.deepseek import DEFAULT_API_URL, DEFAULT_MODEL, DeepSeekPlanner
from zekeep_llm.planner import TOOL_SCHEMAS


class FakeClient:
    def __init__(self, responses):
        self.responses = list(responses)
        self.seen_messages = []

    def chat(self, messages, *, tools=None, tool_choice=None, max_tokens=2000):
        self.seen_messages.append(json.loads(json.dumps(messages)))
        if not self.responses:
            raise AssertionError("No more fake LLM responses")
        return self.responses.pop(0)


class FakeRobot:
    def __init__(self, handler=None):
        self.calls = []
        self.stopped = 0
        self.handler = handler or (lambda name, args: f"ok:{name}")

    def execute(self, name, arguments):
        self.calls.append((name, arguments))
        return self.handler(name, arguments)

    def stop_best_effort(self):
        self.stopped += 1


class ConversationalAgentTests(unittest.TestCase):
    def test_tools_schema_matches_shared_registry(self):
        tools = build_openai_tools()
        names = {t["function"]["name"] for t in tools}
        self.assertEqual(names, set(TOOL_SCHEMAS))

    def test_format_tool_call_shows_degrees(self):
        text = format_tool_call("move_joints", {"positions_rad": [0.1745329252, 0, 0, 0, 0, 0], "relative": True})
        self.assertIn("+10.0°", text)
        self.assertIn("relative=True", text)

    def test_react_read_only_loop_feeds_result_back(self):
        client = FakeClient([
            {
                "content": "",
                "tool_calls": [
                    {"id": "c1", "type": "function", "function": {"name": "get_status", "arguments": "{}"}}
                ],
            },
            {"content": "机械臂当前已使能并处于空闲状态。"},
        ])
        robot = FakeRobot(lambda name, args: "enabled=True, state=IDLE")
        agent = ConversationalAgent(client, robot, authorize_motion=False)

        result = agent.ask("现在状态怎么样？")
        self.assertEqual(result.reply, "机械臂当前已使能并处于空闲状态。")
        self.assertEqual(robot.calls, [("get_status", {})])
        self.assertEqual(robot.stopped, 0)
        # Second LLM call receives tool output
        second_msgs = client.seen_messages[1]
        self.assertEqual(second_msgs[-1]["role"], "tool")
        self.assertEqual(second_msgs[-1]["tool_call_id"], "c1")
        self.assertIn("enabled=True", second_msgs[-1]["content"])

    def test_direct_execution_without_confirmation_when_authorized(self):
        client = FakeClient([
            {
                "content": "",
                "tool_calls": [
                    {
                        "id": "c1",
                        "type": "function",
                        "function": {
                            "name": "pick_and_place",
                            "arguments": json.dumps({"object_name": "red block", "target_name": "blue_place"}),
                        },
                    }
                ],
            },
            {"content": "已经把红色物块放到 blue_place 了。"},
        ])
        robot = FakeRobot(lambda name, args: "放置完成")
        agent = ConversationalAgent(client, robot, authorize_motion=True)

        result = agent.ask("把红块放到蓝点")
        self.assertTrue(result.mutating_executed)
        self.assertEqual(robot.calls, [("pick_and_place", {"object_name": "red block", "target_name": "blue_place"})])
        self.assertIn("blue_place", result.reply)

    def test_unauthorized_blocks_mutating_but_allows_read_only(self):
        client = FakeClient([
            {
                "content": "",
                "tool_calls": [
                    {"id": "c1", "type": "function", "function": {"name": "open_gripper", "arguments": "{}"}}
                ],
            },
            {"content": "当前未授权实机运动，没有打开夹爪。"},
        ])
        robot = FakeRobot()
        agent = ConversationalAgent(client, robot, authorize_motion=False)

        result = agent.ask("打开夹爪")
        self.assertFalse(result.mutating_executed)
        self.assertEqual(robot.calls, [])
        self.assertEqual(robot.stopped, 0)
        self.assertTrue(result.tool_calls[0]["is_error"])
        self.assertIn("未授权", result.tool_calls[0]["result"])

    def test_optional_confirm_callback_can_cancel(self):
        client = FakeClient([
            {
                "content": "",
                "tool_calls": [
                    {"id": "c1", "type": "function", "function": {"name": "safe_home", "arguments": "{}"}}
                ],
            },
            {"content": "好的，已取消回零。"},
        ])
        robot = FakeRobot()
        agent = ConversationalAgent(
            client, robot, authorize_motion=True, confirm_callback=lambda name, args: False
        )
        result = agent.ask("回零")
        self.assertEqual(robot.calls, [])
        self.assertFalse(result.mutating_executed)
        self.assertIn("取消", result.tool_calls[0]["result"])

    def test_read_only_error_does_not_trigger_stop(self):
        def boom(name, args):
            raise RuntimeError("相机未启动")

        client = FakeClient([
            {
                "content": "",
                "tool_calls": [
                    {"id": "c1", "type": "function", "function": {"name": "detect_blocks", "arguments": "{}"}}
                ],
            },
            {"content": "相机目前未启动。"},
        ])
        robot = FakeRobot(boom)
        agent = ConversationalAgent(client, robot, authorize_motion=True)

        result = agent.ask("桌上有什么")
        self.assertEqual(robot.stopped, 0)
        self.assertFalse(result.mutating_executed)
        self.assertTrue(result.tool_calls[0]["is_error"])

    def test_mutating_error_triggers_stop(self):
        def boom(name, args):
            raise RuntimeError("反馈超时")

        client = FakeClient([
            {
                "content": "",
                "tool_calls": [
                    {"id": "c1", "type": "function", "function": {"name": "safe_home", "arguments": "{}"}}
                ],
            },
            {"content": "执行失败并已尝试停止。"},
        ])
        robot = FakeRobot(boom)
        agent = ConversationalAgent(client, robot, authorize_motion=True)

        result = agent.ask("回零")
        self.assertEqual(robot.stopped, 1)
        self.assertTrue(result.mutating_executed)
        self.assertTrue(result.tool_calls[0]["is_error"])

    def test_motion_failure_blocks_further_motions_this_turn_but_allows_stop_and_readonly(self):
        def boom(name, args):
            if name == "pick_color":
                raise RuntimeError("pick_color rejected")
            return f"ok:{name}"

        client = FakeClient([
            {
                "content": "",
                "tool_calls": [
                    {"id": "c1", "type": "function", "function": {"name": "pick_color", "arguments": '{"color": "red"}'}},
                    {"id": "c2", "type": "function", "function": {"name": "safe_home", "arguments": "{}"}},
                    {"id": "c3", "type": "function", "function": {"name": "get_status", "arguments": "{}"}},
                    {"id": "c4", "type": "function", "function": {"name": "stop", "arguments": "{}"}},
                ],
            },
            {"content": "抓取失败，已停止尝试其他运动。"},
            {
                "content": "",
                "tool_calls": [
                    {"id": "c5", "type": "function", "function": {"name": "safe_home", "arguments": "{}"}},
                ],
            },
            {"content": "新的一轮已执行回零。"},
        ])
        robot = FakeRobot(boom)
        agent = ConversationalAgent(client, robot, authorize_motion=True)

        result = agent.ask("抓红色物块")
        self.assertEqual([c[0] for c in robot.calls], ["pick_color", "get_status", "stop"])
        self.assertTrue(result.tool_calls[0]["is_error"])
        self.assertTrue(result.tool_calls[1]["is_error"])
        self.assertIn("本轮已有运动", result.tool_calls[1]["result"])
        self.assertFalse(result.tool_calls[2]["is_error"])
        self.assertFalse(result.tool_calls[3]["is_error"])

        # Next user turn resets the guardrail
        result2 = agent.ask("回零")
        self.assertEqual(robot.calls[-1], ("safe_home", {}))
        self.assertFalse(result2.tool_calls[0]["is_error"])

    def test_invalid_arguments_rejected_before_robot_call(self):
        client = FakeClient([
            {
                "content": "",
                "tool_calls": [
                    {
                        "id": "c1",
                        "type": "function",
                        "function": {"name": "set_gripper_opening_mm", "arguments": '{"opening_mm": 999}'},
                    }
                ],
            },
            {"content": "夹爪开口不能超过 62mm。"},
        ])
        robot = FakeRobot()
        agent = ConversationalAgent(client, robot, authorize_motion=True)

        result = agent.ask("张开到 999mm")
        self.assertEqual(robot.calls, [])
        self.assertTrue(result.tool_calls[0]["is_error"])
        self.assertIn("参数校验失败", result.tool_calls[0]["result"])

    def test_multi_turn_history_and_reset(self):
        client = FakeClient([
            {"content": "桌上有红块和蓝块。"},
            {"content": "好的，我记住了刚刚看到的红块。"},
        ])
        robot = FakeRobot()
        agent = ConversationalAgent(client, robot, authorize_motion=False)
        agent.ask("桌上有什么")
        agent.ask("把刚才看到的红块记住")
        second_msgs = client.seen_messages[1]
        self.assertTrue(any("桌上有红块和蓝块" in m.get("content", "") for m in second_msgs))

        agent.reset()
        self.assertEqual(agent.messages, [])

    def test_dry_run_skips_robot(self):
        client = FakeClient([
            {
                "content": "",
                "tool_calls": [
                    {"id": "c1", "type": "function", "function": {"name": "open_gripper", "arguments": "{}"}}
                ],
            },
            {"content": "模拟模式：未实际打开夹爪。"},
        ])
        robot = FakeRobot()
        agent = ConversationalAgent(client, robot, authorize_motion=False, dry_run=True)
        result = agent.ask("打开夹爪")
        self.assertEqual(robot.calls, [])
        self.assertIn("dry-run", result.tool_calls[0]["result"])


class DeepSeekClientTests(unittest.TestCase):
    def test_defaults_and_custom_base_url_and_model(self):
        with mock.patch.dict(os.environ, {"ZKEEP_LLM_API_KEY": "test-key"}, clear=True):
            client = DeepSeekPlanner()
            self.assertEqual(client.api_url, DEFAULT_API_URL)
            self.assertEqual(client.model, DEFAULT_MODEL)

        with mock.patch.dict(
            os.environ,
            {
                "ZKEEP_LLM_API_KEY": "test-key",
                "ZKEEP_LLM_BASE_URL": "http://localhost:11434/v1/",
                "ZKEEP_LLM_MODEL": "qwen2.5:14b",
            },
            clear=True,
        ):
            client = DeepSeekPlanner()
            self.assertEqual(client.api_url, "http://localhost:11434/v1/chat/completions")
            self.assertEqual(client.model, "qwen2.5:14b")

    def test_chat_sends_tools_and_returns_message(self):
        with mock.patch.dict(os.environ, {"ZKEEP_LLM_API_KEY": "test-key"}, clear=True):
            client = DeepSeekPlanner()
        fake_resp = {
            "choices": [
                {
                    "message": {
                        "role": "assistant",
                        "content": "",
                        "tool_calls": [{"id": "1", "type": "function", "function": {"name": "get_status", "arguments": "{}"}}],
                    }
                }
            ]
        }
        with mock.patch.object(client, "_post", return_value=fake_resp) as post:
            msg = client.chat([{"role": "user", "content": "hi"}], tools=build_openai_tools())
            self.assertEqual(msg["tool_calls"][0]["function"]["name"], "get_status")
            sent_payload = post.call_args.args[0]
            self.assertEqual(sent_payload["tool_choice"], "auto")
            self.assertTrue(len(sent_payload["tools"]) > 0)


class StartupCommandTests(unittest.TestCase):
    def test_web_tasks_command_disables_vision_and_authorizes_motion(self):
        from zekeep_llm.startup import RobotStartup

        ws = Path(__file__).resolve().parents[3]
        startup = RobotStartup(node=None, namespace="zekeep")
        with mock.patch("zekeep_llm.startup.get_package_prefix", return_value=str(ws / "install/zekeep_llm")), \
             mock.patch.dict(
                 os.environ,
                 {"ZKEEP_WS": str(ws), "ZKEEP_VISION_PYTHON": sys.executable},
                 clear=False,
             ):
            argv, resolved_ws = startup.command("web_tasks")

        self.assertEqual(resolved_ws, ws.resolve())
        self.assertIn("web_tasks.launch.py", argv)
        self.assertIn("start_vision:=false", argv)
        self.assertIn("motion_authorized:=true", argv)
        self.assertIn("grasp_backend:=yolo-graspnet", argv)
        self.assertTrue(any(arg.startswith("perception_root:=") and arg.endswith("src/zekeep_grasp") for arg in argv))

    def test_unknown_backend_rejected(self):
        from zekeep_llm.startup import RobotStartup

        startup = RobotStartup(node=None, namespace="zekeep")
        with self.assertRaises(ValueError):
            startup.command("unknown")


if __name__ == "__main__":
    unittest.main()
