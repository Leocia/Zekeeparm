"""Conversational Tool-Calling / ReAct agent for Zekeeparm.

Replaces the rigid "generate JSON plan -> dump raw JSON -> type yes" flow
with a natural multi-turn assistant loop:
  - Remembers recent turns and tool outputs.
  - Calls read-only tools automatically and reads their real results.
  - Executes authorized robot actions directly (no per-step confirmation
    prompt unless the caller explicitly supplies ``confirm_callback``).
  - Keeps all hardware/parameter guards (``validate_arguments``, joint/pose
    bounds, startup ``authorize_motion`` gate, safe stop only when motion ran).
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Any, Callable

from .planner import MUTATING_TOOLS, READ_ONLY_TOOLS, TOOL_SCHEMAS, validate_arguments


TOOL_DESCRIPTIONS: dict[str, str] = {
    "get_status": "查询机械臂当前使能状态、控制循环、状态机与错误码。",
    "get_robot_status": "同 get_status，查询机械臂当前状态。",
    "get_end_pose": "根据当前真实关节反馈查询 base_link 下 link6 末端位置（m）与姿态 RPY（rad），不移动机械臂。",
    "diagnose_ros": "诊断当前 ROS 节点、服务、话题及关节反馈延迟。",
    "gravity_compensation_status": "查询重力补偿当前状态。",
    "detect_blocks": "调用相机/YOLO 检测当前桌面物体（自动启动视觉后端，不移动机械臂）。",
    "list_placement_targets": "查询现场配置的命名放置点（如 red_place、blue_place、green_place）与视觉类别。",
    "ik_check": "只求解逆运动学，不移动机械臂。需要 base_link 下的 position_m(m) 和 rpy_rad(rad)。",
    "enable_robot": "使能机械臂电机。",
    "disable_robot": "失能机械臂电机。",
    "stop": "立即停止机械臂当前运动并保持。",
    "safe_home": "回到安全零位/Home。",
    "return_ready": "回到预备位（保持夹持状态）。",
    "open_gripper": "打开夹爪。",
    "grasp": "执行力控闭爪（不是完整视觉抓取）。",
    "set_gripper_opening_mm": "设置夹爪开口宽度（0–62 mm）。",
    "move_joints": "控制六关节运动（rad）。relative=true 为相对偏移；oscillate=true 为正负往复摆动。",
    "move_to_pose": "移动到指定末端位姿（base_link 下 position_m 与 rpy_rad）。",
    "move_cartesian_relative": "从当前末端位姿沿 base_link 的 X/Y/Z 作笛卡尔直线相对移动，保持姿态不变。delta_m=[dx,dy,dz]，单位米；例如下降3 cm使用[0,0,-0.03]。",
    "rotate_cartesian_relative": "保持 link6 末端位置不变，相对旋转 Rx/Ry/Rz，delta_rad=[rx,ry,rz]（弧度），frame 默认 base_link；绕末端自身坐标轴使用 tool。正角遵循右手定则。",
    "pick_color": "视觉抓取指定颜色物块（red/blue/green/yellow/purple）。place_after=false 仅夹取并抬升不放置。",
    "place_object": "放置当前已夹持的物体；可选指定命名放置点 target_name。",
    "pick_and_place": "抓取指定视觉类别物体（如 red block、pen）并放到配置好的命名放置点（如 blue_place）。",
    "stack_blocks": "把 source_color 物块堆叠到 target_color 物块上（支持 red/blue/green/yellow/purple/gray，颜色须不同）。",
    "gravity_compensation_start": "启动重力补偿模式（需现场监督）。",
    "gravity_compensation_stop": "停止重力补偿模式。",
    "record_start": "开始记录实时关节反馈（不改变重力补偿模式）。",
    "record_stop": "停止记录关节反馈。",
    "record_clear": "清除内存中已记录的轨迹。",
    "record_replay": "低速回放已记录的关节轨迹。",
}

AGENT_SYSTEM_PROMPT = """你是 Zekeep 六自由度机械臂的智能助手。请用自然、简洁的中文和用户交流。

工作方式：
- 直接通过 tool calls 调用工具完成用户需求，不需要输出 JSON 计划或让用户输入 yes 确认。
- 需要了解场景或状态时，主动先调用 detect_blocks、get_status、get_end_pose、list_placement_targets 或 ik_check。
- 收到工具结果后，结合上下文继续下一步或直接用自然语言回答。
- 如果工具返回错误（例如目标缺失/不唯一、未授权运动、未使能、超限），用清晰中文解释原因，必要时给出下一步建议，不要编造结果。
- 结合对话历史理解指代（例如“把它放到蓝点”、“再往左一点”）。

单位与约束：
- 关节角与 RPY 使用弧度（rad），位置使用 base_link 下米（m），夹爪开口使用毫米（mm）。
- 用户要求从当前位置沿 X、Y 或 Z 轴平移时，使用 move_cartesian_relative(delta_m=[dx,dy,dz])，后端以实时位姿为起点；上移为 +Z、下移为 -Z，3 cm = 0.03 m。保留姿态。不要改用相对关节角或猜测绝对坐标。
- 用户要求 Rx、Ry、Rz 相对旋转或绕某轴转动末端姿态时，使用 rotate_cartesian_relative(delta_rad=[rx,ry,rz])，保持末端位置；角度转换成弧度（10°=0.1745329252 rad），默认基座轴，明确绕末端自身轴才设置 frame=tool。
- “左右摆动 N 次”且未指定幅度时，使用 move_joints(positions_rad=[0.1745329252,0,0,0,0,0], relative=true, oscillate=true, repeat=N, duration_s=3)。
- “仅夹取/抓住不放置”调用 pick_color(..., place_after=false)；“放到指定点”使用 pick_and_place 或 place_object(target_name=...)；堆叠使用 stack_blocks。
- 缺少必须的位姿坐标/姿态或目标不明确时，直接用简短中文向用户追问，不要猜测坐标。
- 只执行用户明确要求的运动；运动或任务失败后，不要自行改用其他运动工具，也不要做诊断性运动（例如 safe_home、move_joints 试探），只能用只读工具排查，然后向用户说明原因并等待指示。
- 绝对不要编造关节位置、检测结果或未配置的工具。
"""

MAX_TOOL_OUTPUT_CHARS = 4000
_NON_MOTION_MUTATING_TOOLS = {"stop", "disable_robot", "gravity_compensation_stop", "record_start", "record_stop", "record_clear"}
_FAILURE_EXEMPT_TOOLS = ("stop", "disable_robot", "gravity_compensation_stop", "record_stop")


def build_openai_tools() -> list[dict[str, Any]]:
    """Convert shared ``TOOL_SCHEMAS`` into OpenAI-compatible function tool defs."""
    tools: list[dict[str, Any]] = []
    for name, params in TOOL_SCHEMAS.items():
        tools.append(
            {
                "type": "function",
                "function": {
                    "name": name,
                    "description": TOOL_DESCRIPTIONS.get(name, name),
                    "parameters": params,
                },
            }
        )
    return tools


def format_tool_call(name: str, arguments: dict[str, Any]) -> str:
    """Format a tool call compactly for human-readable progress display."""
    if not arguments:
        return name
    parts: list[str] = []
    for key, value in arguments.items():
        if key == "positions_rad" and isinstance(value, list) and len(value) == 6:
            deg = ", ".join(f"{math.degrees(v):+.1f}°" for v in value)
            parts.append(f"关节=[{deg}]")
        elif key == "rpy_rad" and isinstance(value, list) and len(value) == 3:
            deg = ", ".join(f"{math.degrees(v):+.1f}°" for v in value)
            parts.append(f"姿态=[{deg}]")
        elif key == "position_m" and isinstance(value, list) and len(value) == 3:
            pos = ", ".join(f"{v:.3f}m" for v in value)
            parts.append(f"位置=[{pos}]")
        elif key == "delta_m" and isinstance(value, list) and len(value) == 3:
            delta = ", ".join(f"{v:+.3f}m" for v in value)
            parts.append(f"相对位移=[{delta}]")
        elif key == "delta_rad" and isinstance(value, list) and len(value) == 3:
            delta = ", ".join(f"{math.degrees(v):+.1f}°" for v in value)
            parts.append(f"相对旋转=[{delta}]")
        else:
            parts.append(f"{key}={value!r}")
    return f"{name}({', '.join(parts)})"


def _truncate(text: str, limit: int = MAX_TOOL_OUTPUT_CHARS) -> str:
    if len(text) <= limit:
        return text
    return text[:limit] + f"\n...(已截断，原长度 {len(text)} 字符)"


def _parse_tool_arguments(raw: Any) -> dict[str, Any]:
    if isinstance(raw, dict):
        return raw
    if raw is None or (isinstance(raw, str) and not raw.strip()):
        return {}
    if not isinstance(raw, str):
        raise ValueError("工具参数格式无效")
    parsed = json.loads(raw)
    if not isinstance(parsed, dict):
        raise ValueError("工具参数必须是 JSON 对象")
    return parsed


@dataclass
class TurnResult:
    reply: str
    tool_calls: list[dict[str, Any]]
    mutating_executed: bool


class ConversationalAgent:
    """Multi-turn tool-calling agent for direct natural-language robot control."""

    def __init__(
        self,
        client: Any,
        robot: Any | None,
        *,
        authorize_motion: bool = False,
        dry_run: bool = False,
        max_steps: int = 12,
        max_history_messages: int = 24,
        system_prompt: str = AGENT_SYSTEM_PROMPT,
        confirm_callback: Callable[[str, dict[str, Any]], bool] | None = None,
        cancel_event: Any | None = None,
        on_tool_start: Callable[[str, dict[str, Any]], None] | None = None,
        on_tool_end: Callable[[str, dict[str, Any], str, bool], None] | None = None,
        result_formatter: Callable[[str, str], str] | None = None,
    ) -> None:
        self.client = client
        self.robot = robot
        self.authorize_motion = authorize_motion
        self.dry_run = dry_run
        self.max_steps = max(1, int(max_steps))
        self.max_history_messages = max(4, int(max_history_messages))
        self.system_prompt = system_prompt
        self.confirm_callback = confirm_callback
        self.cancel_event = cancel_event
        self.on_tool_start = on_tool_start
        self.on_tool_end = on_tool_end
        self.result_formatter = result_formatter
        self._tools = build_openai_tools()
        self.messages: list[dict[str, Any]] = []
        self._motion_failed_this_turn = False

    def reset(self) -> None:
        """Clear conversation history."""
        self.messages.clear()

    def _is_cancelled(self) -> bool:
        return self.cancel_event is not None and self.cancel_event.is_set()

    def _trim_history(self) -> None:
        if len(self.messages) <= self.max_history_messages:
            return
        # Always cut on a user-turn boundary so assistant(tool_calls)/tool pairs stay intact.
        cut = len(self.messages) - self.max_history_messages
        while cut < len(self.messages) and self.messages[cut].get("role") != "user":
            cut += 1
        if cut < len(self.messages):
            self.messages = self.messages[cut:]
            return
        # Single long turn exceeds max_history_messages: keep from its starting user message.
        last_user = next(
            (idx for idx in range(len(self.messages) - 1, -1, -1) if self.messages[idx].get("role") == "user"),
            None,
        )
        if last_user is not None:
            self.messages = self.messages[last_user:]

    def _execute_tool(self, name: str, raw_args: Any) -> tuple[str, bool, bool]:
        """Run one tool call and return ``(text, is_error, ran_mutating)``."""
        try:
            arguments = _parse_tool_arguments(raw_args)
            arguments = validate_arguments(name, arguments)
        except Exception as exc:
            return f"参数校验失败: {exc}", True, False

        is_mutating = name in MUTATING_TOOLS
        is_physical = is_mutating and name not in _NON_MOTION_MUTATING_TOOLS

        if self.dry_run:
            return f"[dry-run] 已跳过执行 {format_tool_call(name, arguments)}", False, False

        if self.robot is None:
            return "ROS 客户端未连接", True, False

        if self._is_cancelled() and name not in ("stop", "disable_robot", "gravity_compensation_stop"):
            return f"本轮任务已取消，未执行 {name}。", True, False

        if is_mutating and not self.authorize_motion:
            return (
                f"当前会话未授权实机运动（启动时未加 --authorize-motion），未执行 {name}。"
                "只读查询仍可正常使用。",
                True,
                False,
            )

        if is_mutating and self._motion_failed_this_turn and name not in _FAILURE_EXEMPT_TOOLS:
            return (
                "本轮已有运动/任务失败，为安全起见不再自动尝试其他运动；请向用户说明原因并等待指示。",
                True,
                False,
            )

        if is_mutating and self.confirm_callback is not None:
            if not self.confirm_callback(name, arguments):
                return f"用户取消了 {name}。", True, False

        if self.on_tool_start is not None:
            self.on_tool_start(name, arguments)

        try:
            raw_result = self.robot.execute(name, arguments)
            display = (
                self.result_formatter(name, raw_result)
                if self.result_formatter is not None
                else raw_result
            )
            if self.on_tool_end is not None:
                self.on_tool_end(name, arguments, display, False)
            return _truncate(display), False, is_mutating
        except Exception as exc:
            err = f"执行失败: {exc}"
            if is_physical:
                self._motion_failed_this_turn = True
            if self.on_tool_end is not None:
                self.on_tool_end(name, arguments, err, True)
            if is_physical and hasattr(self.robot, "stop_best_effort"):
                self.robot.stop_best_effort()
            return err, True, is_mutating

    def ask(self, user_text: str) -> TurnResult:
        """Process one user turn through the tool-calling ReAct loop."""
        text = user_text.strip()
        if not text:
            return TurnResult(reply="", tool_calls=[], mutating_executed=False)
        if len(text) > 1000:
            raise ValueError("任务长度必须在 1 到 1000 字符之间")

        turn_start = len(self.messages)
        draft = [*self.messages, {"role": "user", "content": text}]
        executed_calls: list[dict[str, Any]] = []
        mutating_executed = False
        self._motion_failed_this_turn = False

        try:
            for _ in range(self.max_steps):
                if self._is_cancelled():
                    reply = "已取消本轮任务。"
                    draft.append({"role": "assistant", "content": reply})
                    self.messages = draft
                    self._trim_history()
                    return TurnResult(reply=reply, tool_calls=executed_calls, mutating_executed=mutating_executed)

                request_messages = [
                    {"role": "system", "content": self.system_prompt},
                    *draft,
                ]
                assistant = self.client.chat(request_messages, tools=self._tools)
                content = assistant.get("content") or ""
                tool_calls = assistant.get("tool_calls") or []

                stored: dict[str, Any] = {"role": "assistant", "content": content}
                if tool_calls:
                    stored["tool_calls"] = tool_calls
                draft.append(stored)

                if not tool_calls:
                    self.messages = draft
                    self._trim_history()
                    return TurnResult(
                        reply=str(content).strip(),
                        tool_calls=executed_calls,
                        mutating_executed=mutating_executed,
                    )

                for call in tool_calls:
                    call_id = call.get("id", "")
                    fn = call.get("function") or {}
                    name = fn.get("name", "")
                    raw_args = fn.get("arguments", "{}")
                    result_text, is_error, ran_mutating = self._execute_tool(name, raw_args)
                    if ran_mutating:
                        mutating_executed = True
                    executed_calls.append(
                        {"name": name, "arguments": raw_args, "result": result_text, "is_error": is_error}
                    )
                    draft.append(
                        {
                            "role": "tool",
                            "tool_call_id": call_id,
                            "name": name,
                            "content": result_text,
                        }
                    )

                if self._is_cancelled():
                    reply = "已取消本轮任务。"
                    draft.append({"role": "assistant", "content": reply})
                    self.messages = draft
                    self._trim_history()
                    return TurnResult(reply=reply, tool_calls=executed_calls, mutating_executed=mutating_executed)

            reply = "本轮工具调用次数已达上限，请简化指令或继续告诉我下一步。"
            draft.append({"role": "assistant", "content": reply})
            self.messages = draft
            self._trim_history()
            return TurnResult(
                reply=reply,
                tool_calls=executed_calls,
                mutating_executed=mutating_executed,
            )
        except KeyboardInterrupt:
            if mutating_executed and self.robot is not None and hasattr(self.robot, "stop_best_effort"):
                self.robot.stop_best_effort()
            self.messages = self.messages[:turn_start]
            raise
        except Exception:
            # Never leave dangling user or unmatched assistant(tool_calls) in history.
            self.messages = self.messages[:turn_start]
            raise
