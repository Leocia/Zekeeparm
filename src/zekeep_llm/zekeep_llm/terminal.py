"""Interactive conversational terminal assistant for Zekeeparm."""

from __future__ import annotations

import argparse
import json
import math
import readline  # Enable editable Unicode input in the terminal.

import rclpy

from .agent import ConversationalAgent, format_tool_call
from .deepseek import DeepSeekPlanner
from .robot import RobotTools
from .web_network import llm_network


COLORS = {'red': '红', 'blue': '蓝', 'green': '绿', 'purple': '紫', 'gray': '灰', 'yellow': '黄'}
OBJECT_NAMES = {
    **{color: f'{name}色物块' for color, name in COLORS.items()},
    **{f'{color} block': f'{name}色物块' for color, name in COLORS.items()},
    'block': '物块', 'pen': '笔', 'cardboard box': '纸箱', 'paper cup': '纸杯',
    'transparent tape roll': '透明胶带卷', 'tissue box': '纸巾盒', 'tissue paper': '纸巾',
}


def _same_box(left, right):
    if left is None or right is None:
        return False
    intersection = max(0, min(left[2], right[2]) - max(left[0], right[0])) * max(0, min(left[3], right[3]) - max(left[1], right[1]))
    union = (left[2] - left[0]) * (left[3] - left[1]) + (right[2] - right[0]) * (right[3] - right[1]) - intersection
    return union > 0 and intersection / union > .8


def _describe_detections(raw):
    try:
        data = json.loads(raw)
    except (ValueError, TypeError):
        return '检测结果格式异常，无法整理物体列表。'
    if not isinstance(data, dict):
        return '检测结果格式异常，无法整理物体列表。'
    items = data.get('observations', data.get('detections'))
    if not isinstance(items, list):
        return '检测结果格式异常，无法整理物体列表。'
    if not items:
        return '当前未确认到已配置类别的物体；这不代表桌面上没有东西。'
    rows = []
    for item in items:
        if not isinstance(item, dict):
            continue
        name = item.get('class_name') or item.get('color')
        confidence = item.get('confidence')
        if (not isinstance(name, str) or not name.strip() or type(confidence) not in (int, float)
                or not math.isfinite(confidence) or not 0 <= confidence <= 1):
            continue
        box = item.get('bbox')
        if (not isinstance(box, list) or len(box) != 4
                or not all(type(v) in (int, float) and math.isfinite(v) for v in box)
                or box[2] <= box[0] or box[3] <= box[1]):
            box = None
        hits = item.get('hits', 0)
        raw_name = name.strip()
        zh_name = OBJECT_NAMES.get(raw_name.lower())
        display_name = f'{zh_name} ({raw_name})' if zh_name else raw_name
        rows.append(dict(name=display_name, bbox=box,
                         confidence=confidence, hits=hits if type(hits) is int and hits >= 0 else 0,
                         uncertain=confidence < .5))
    objects = []
    for row in sorted(rows, key=lambda item: (item['hits'], item['confidence']), reverse=True):
        # Near-identical boxes share one display count even when class labels flicker.
        match = next((other for other in objects if _same_box(row['bbox'], other['bbox'])), None)
        if match is None:
            objects.append(row)
        elif match['name'] != row['name']:
            match['uncertain'] = True
    if not objects:
        return '没有有效识别记录，暂时无法判断画面中有什么。'
    counts = {}
    uncertain = {}
    for item in objects:
        counts[item['name']] = counts.get(item['name'], 0) + 1
        if item['uncertain']:
            uncertain[item['name']] = uncertain.get(item['name'], 0) + 1
    window = data.get('observation_window_s')
    scope = f'最近 {window:g} 秒内' if type(window) in (int, float) and math.isfinite(window) and window > 0 else '当前画面'
    lines = [f'{scope}识别到 {len(objects)} 个物体：']
    for name, count in counts.items():
        note = ''
        u_count = uncertain.get(name, 0)
        if u_count:
            note = '（识别待确认）' if u_count == count else f'（其中 {u_count} 个识别待确认）'
        lines.append(f'- {name}：{count} 个{note}')
    lines.append('以上是相机识别结果，可能漏检或误识别。')
    return '\n'.join(lines)


def _format_tool_result(tool: str, raw: str) -> str:
    if tool == 'detect_blocks':
        return _describe_detections(raw)
    return raw


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", default="zekeep")
    parser.add_argument("--timeout", type=float, default=30.0, help="LLM API 超时秒数")
    parser.add_argument("--dry-run", action="store_true", help="模拟对话与工具调用，不连接 ROS")
    parser.add_argument(
        "--authorize-motion",
        action="store_true",
        help="显式授权实机运动并允许自动启动驱动/MoveIt；默认不授权",
    )
    parser.add_argument(
        "--confirm",
        action="store_true",
        help="对写操作逐条要求人工输入 yes 确认（默认授权后直接对话执行）",
    )
    parser.add_argument("task", nargs="*", help="可选的一次性指令；省略则进入多轮对话")
    return parser.parse_args()


def _prompt_confirm(name: str, arguments: dict) -> bool:
    answer = input(f"即将执行 {format_tool_call(name, arguments)}，输入 yes 确认：").strip()
    return answer == "yes"


def _build_agent(planner, robot, *, authorize_motion: bool, dry_run: bool, confirm: bool) -> ConversationalAgent:
    def on_tool_start(name, arguments):
        print(f"  → {format_tool_call(name, arguments)}", flush=True)

    def on_tool_end(name, arguments, result, is_error):
        mark = "✗" if is_error else "✓"
        summary = result.splitlines()[0] if result else ""
        print(f"  {mark} {name}: {summary}", flush=True)

    return ConversationalAgent(
        planner,
        robot,
        authorize_motion=authorize_motion,
        dry_run=dry_run,
        confirm_callback=_prompt_confirm if confirm else None,
        on_tool_start=on_tool_start,
        on_tool_end=on_tool_end,
        result_formatter=_format_tool_result,
    )


def _run_turn(agent: ConversationalAgent, text: str) -> bool:
    result = agent.ask(text)
    if result.reply:
        print(f"\n助手> {result.reply}\n")
    return bool(result.reply or result.tool_calls)


@llm_network()
def main() -> None:
    args = _arguments()
    try:
        planner = DeepSeekPlanner(timeout_s=args.timeout)
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc

    robot = None
    if not args.dry_run:
        rclpy.init()
        robot = RobotTools(args.namespace, autostart=args.authorize_motion)
        if args.authorize_motion and not args.task:
            robot.prewarm_vision()

    agent = _build_agent(
        planner,
        robot,
        authorize_motion=args.authorize_motion,
        dry_run=args.dry_run,
        confirm=args.confirm,
    )
    exit_code = 0
    try:
        if args.task:
            if not _run_turn(agent, " ".join(args.task)):
                exit_code = 1
        else:
            mode = "dry-run" if args.dry_run else ("直接执行（已授权运动）" if args.authorize_motion else "仅只读查询（未授权运动）")
            if args.confirm and not args.dry_run:
                mode += " + 逐条确认"
            print(f"Zekeep 助手已就绪 [{mode}] | 模型: {planner.model}")
            print("直接用自然语言对话；输入 /reset 清空记忆，exit 退出。")
            while args.dry_run or rclpy.ok():
                try:
                    task = input("你> ").strip()
                except EOFError:
                    break
                if task in {"exit", "quit"}:
                    break
                if task == "/reset":
                    agent.reset()
                    print("已清空对话记忆。")
                    continue
                if not task:
                    continue
                try:
                    _run_turn(agent, task)
                except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
                    print(f"失败: {exc}")
                    exit_code = 1
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
        print(f"失败: {exc}")
        exit_code = 1
    finally:
        if robot is not None:
            robot.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
