#!/usr/bin/env python3
"""Generate ZK-EM600 擎栈 示例使用说明 (.docx) and companion CAPTURE_CHECKLIST.md.

Usage:
    python3 docs/manual_assets/build_manual.py

Two-stage asset workflow:
  1. When fig_X_Y.png (or .jpg/.jpeg/.webp) is not yet in docs/manual_assets/,
     the script inserts a styled placeholder box with exact capture guidance.
  2. After the user places captured images into docs/manual_assets/ using the
     filenames in CAPTURE_CHECKLIST.md, re-running this script automatically
     embeds all available images into the Word manual with consistent sizing.
"""

from __future__ import annotations

from dataclasses import dataclass
import io
from pathlib import Path
from typing import Iterable

try:
    from PIL import Image
except ImportError:  # pragma: no cover - optional fallback
    Image = None

from docx import Document
from docx.enum.table import WD_ALIGN_VERTICAL, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_TAB_ALIGNMENT
from docx.oxml import OxmlElement, parse_xml
from docx.oxml.ns import nsdecls, qn
from docx.shared import Cm, Inches, Pt, RGBColor


ASSETS_DIR = Path(__file__).resolve().parent
DOCS_DIR = ASSETS_DIR.parent
OUTPUT_DOCX = DOCS_DIR / "ZK-EM600擎栈示例使用说明.docx"
CHECKLIST_MD = ASSETS_DIR / "CAPTURE_CHECKLIST.md"

# Palette inspired by technical course manuals (clean blue + neutral slate)
HEX_PRIMARY = "1E3A5F"      # Deep navy for headings & table headers
HEX_ACCENT = "2563EB"       # Royal blue accent
HEX_TEXT = "1F2937"         # Charcoal body text
HEX_MUTED = "64748B"        # Muted gray for captions/headers/footers
HEX_NOTE_BG = "EBF5FF"      # Pale blue Note background
HEX_NOTE_BORDER = "3B82F6"  # Vivid blue left bar for Note
HEX_NOTE_TITLE = "1D4ED8"   # Blue Note title
HEX_WARN_BG = "FFFBEB"      # Pale amber Caution background
HEX_WARN_BORDER = "D97706"  # Amber left bar
HEX_WARN_TITLE = "B45309"   # Amber Caution title
HEX_CODE_BG = "F4F6F8"      # Soft gray code block background
HEX_CODE_BORDER = "CBD5E1"  # Subtle code block border
HEX_TABLE_ALT = "F8FAFC"    # Zebra stripe row background
HEX_TABLE_GRID = "CBD5E1"   # Subtle table border
HEX_PH_BG = "F8FAFC"        # Placeholder box fill
HEX_PH_BORDER = "94A3B8"    # Placeholder box border

RGB_PRIMARY = RGBColor(0x1E, 0x3A, 0x5F)
RGB_ACCENT = RGBColor(0x25, 0x63, 0xEB)
RGB_TEXT = RGBColor(0x1F, 0x29, 0x37)
RGB_MUTED = RGBColor(0x64, 0x74, 0x8B)
RGB_NOTE_TITLE = RGBColor(0x1D, 0x4E, 0xD8)
RGB_WARN_TITLE = RGBColor(0xB4, 0x53, 0x09)
RGB_CODE = RGBColor(0x0F, 0x17, 0x2A)
RGB_INLINE_CODE = RGBColor(0xB9, 0x1C, 0x1C)
RGB_WHITE = RGBColor(0xFF, 0xFF, 0xFF)

FONT_CN = "Microsoft YaHei"
FONT_LATIN = "Calibri"
FONT_MONO = "Consolas"


@dataclass(frozen=True)
class FigureSpec:
    fig_id: str
    label: str
    title: str
    section: str
    width_in: float
    capture_type: str  # "实物拍照" | "终端截图" | "界面截图"
    command: str
    guide: str


FIGURES: dict[str, FigureSpec] = {
    "fig_1_1": FigureSpec(
        fig_id="fig_1_1",
        label="图 1-1",
        title="ZK-EM600 擎栈 六自由度机械臂整机外观与各关节（J1–J6、夹爪）示意图",
        section="1.1 硬件与软件环境简介",
        width_in=5.8,
        capture_type="矢量/示意图",
        command="（已按实物配色与 URDF 关节结构生成）",
        guide="展示阳极氧化灰紫机身、J1–J6 达妙电机编号、独立平行夹爪、腕部奥比中光 RGB-D 相机及基坐标系。",
    ),
    "fig_1_asm_1_2": FigureSpec(
        fig_id="fig_1_asm_1_2",
        label="图 1-2",
        title="一轴底座组合与二轴支座组合装配爆炸图",
        section="1.2 散件组装指南（整机版可跳过）",
        width_in=6.2,
        capture_type="矢量/示意图",
        command="（按一轴底座 → 二轴支座顺序对照爆炸图与零件清单组装）",
        guide="全宽展示一轴底座与二轴支座爆炸图及 BOM 零件清单。",
    ),
    "fig_1_asm_3_4": FigureSpec(
        fig_id="fig_1_asm_3_4",
        label="图 1-3",
        title="三轴大臂组合与四轴小臂组合装配爆炸图",
        section="1.2 散件组装指南（整机版可跳过）",
        width_in=6.2,
        capture_type="矢量/示意图",
        command="（按三轴大臂 → 四轴小臂顺序对照爆炸图与零件清单组装）",
        guide="全宽展示三轴大臂与四轴小臂爆炸图、走线/预装红字提示及 BOM 清单。",
    ),
    "fig_1_asm_5_6": FigureSpec(
        fig_id="fig_1_asm_5_6",
        label="图 1-4",
        title="五轴腕部组合与六轴工具端组合装配爆炸图",
        section="1.2 散件组装指南（整机版可跳过）",
        width_in=6.2,
        capture_type="矢量/示意图",
        command="（按五轴腕部 → 六轴工具端顺序对照爆炸图与零件清单组装）",
        guide="全宽展示五轴与六轴装配爆炸图及 BOM 零件清单。",
    ),
    "fig_1_asm_7": FigureSpec(
        fig_id="fig_1_asm_7",
        label="图 1-5",
        title="七轴夹爪与腕部相机安装架组合装配爆炸图",
        section="1.2 散件组装指南（整机版可跳过）",
        width_in=6.4,
        capture_type="矢量/示意图",
        command="（对照七轴夹爪爆炸图与 27 项零件清单组装滑轨、连杆、夹指与相机架）",
        guide="全宽展示七轴夹爪组合爆炸图及完整 27 项 BOM 清单。",
    ),
    "fig_1_2": FigureSpec(
        fig_id="fig_1_2",
        label="图 1-6",
        title="硬件接线示意图（信号/电源分离板、XT30 转 XT60、达妙 USB-CAN 驱动板及 RGB-D 相机）",
        section="1.3 硬件连接与串口确认",
        width_in=6.2,
        capture_type="矢量/示意图",
        command="（已按实物结构与接线拓扑生成）",
        guide="展示底座小孔 XT30 2+2 线缆 → 信号/电源分离板 → 达妙 USB-CAN 驱动板 / XT30 转 XT60 接 24V 电源 XT60 母头，以及腕部奥比中光 RGB-D 相机 USB 3.0 连线。",
    ),
    "fig_1_3": FigureSpec(
        fig_id="fig_1_3",
        label="图 1-7",
        title="DMTool 主界面操作顺序、3Pin 单机调试线接法与“参数设置”ID 核对区",
        section="1.5 机械臂初始化：电机 ID 核对与改号（DMTool）",
        width_in=6.2,
        capture_type="界面截图",
        command="（双击桌面 DMTool 或运行 ~/.local/opt/DMTool-2.2.4.0/AppRun）",
        guide="展示 DMTool 本机主界面（串口/921600/UART/参数设置/禁点校准）、3Pin 单机调试线接法与 CAN ID / Master ID 读写区。",
    ),
    "fig_1_4": FigureSpec(
        fig_id="fig_1_4",
        label="图 1-8",
        title="MotorBridge Studio 主界面、2Pin 整臂通信线与 7 轴在线卡片示例",
        section="1.6 机械臂初始化：机械零位校准与复核（MotorBridge Studio）",
        width_in=6.2,
        capture_type="界面截图",
        command=(
            "ls -l /dev/serial/by-id/\n"
            "motorbridge-gateway -- --bind 127.0.0.1:9002 \\\n"
            "  --vendor damiao --transport dm-serial \\\n"
            "  --serial-port /dev/ttyACM0 --serial-baud 921600"
        ),
        guide="展示 MotorBridge Studio 中文机械臂模式、网关连接、型号选择、扫描全部关节、2Pin 整臂线及 7 轴在线卡片。",
    ),
    "fig_1_5": FigureSpec(
        fig_id="fig_1_5",
        label="图 1-9",
        title="校零原理、机械零位参考姿态与 MotorBridge Studio 单轴复核要点",
        section="1.6 机械臂初始化：机械零位校准与复核（MotorBridge Studio）",
        width_in=6.2,
        capture_type="界面截图",
        command="（对齐机械零位后在 MotorBridge Studio 执行“全部校零”并逐轴点击“刷新状态”复核）",
        guide="展示校零起算点原理、斜视/侧视机械零位基准姿态及单轴卡片“刷新状态”复核通过条件。",
    ),
    "fig_2_1": FigureSpec(
        fig_id="fig_2_1",
        label="图 2-1",
        title="MoveIt 2 无真机仿真环境（demo.launch.py）启动后的 RViz 界面",
        section="2.1 启动 MoveIt 2 仿真环境",
        width_in=5.8,
        capture_type="界面截图",
        command=(
            "cd ~/Desktop/Zekeeparm\n"
            "source tools/activate_ros.sh\n"
            "ros2 launch zekeep_moveit_config demo.launch.py"
        ),
        guide="等待 RViz 加载出六轴机械臂 3D 模型与左侧 MotionPlanning 面板后，截取 RViz 主窗口。",
    ),
    "fig_2_2": FigureSpec(
        fig_id="fig_2_2",
        label="图 2-2",
        title="在 RViz 中拖拽末端交互球或选择命名姿态并执行 Plan & Execute",
        section="2.2 在 RViz 中拖拽规划与执行运动",
        width_in=5.8,
        capture_type="界面截图",
        command="（沿用图 2-1 已启动的 RViz 窗口）",
        guide="在 MotionPlanning → Planning 标签页拖拽蓝色末端球（或将 Goal State 选为 ready_pose），截出橙色目标虚影和 Plan & Execute 按钮。",
    ),
    "fig_3_1": FigureSpec(
        fig_id="fig_3_1",
        label="图 3-1",
        title="真机驱动（driver.launch.py）与 MoveIt（hardware.launch.py）启动成功画面",
        section="3.1 启动真机驱动与 MoveIt 2",
        width_in=5.8,
        capture_type="界面截图",
        command=(
            "# 终端 1：\n"
            "cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh\n"
            "ros2 launch zekeep_bringup driver.launch.py channel:=/dev/ttyACM0\n\n"
            "# 终端 2：\n"
            "cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh\n"
            "ros2 launch zekeep_moveit_config hardware.launch.py arm_namespace:=zekeep"
        ),
        guide="建议左右分屏截取驱动终端正常日志与 MoveIt RViz 同步显示真机当前姿态的画面。",
    ),
    "fig_3_2": FigureSpec(
        fig_id="fig_3_2",
        label="图 3-2",
        title="终端查看 /zekeep/arm_status 与 /zekeep/joint_states 反馈数据",
        section="3.2 查看话题与机械臂状态",
        width_in=5.6,
        capture_type="终端截图",
        command=(
            "cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh\n"
            "ros2 topic list | grep /zekeep\n"
            "ros2 topic echo /zekeep/arm_status --once\n"
            "ros2 topic echo /zekeep/joint_states --once"
        ),
        guide="截取包含话题列表、`arm_status`（`enabled`、`state_machine`、`error_codes`）以及 `joint_states` 6 轴角度的输出。",
    ),
    "fig_3_2b": FigureSpec(
        fig_id="fig_3_2b",
        label="图 3-3",
        title="使能成功后各关节达妙电机指示灯由红转绿示意",
        section="3.3 使能、停止与正常安全退出流程",
        width_in=4.6,
        capture_type="实物拍照",
        command="ros2 service call /zekeep/enable std_srvs/srv/Trigger '{}'",
        guide="展示使能成功后达妙关节电机指示灯常亮绿灯状态。",
    ),
    "fig_3_3": FigureSpec(
        fig_id="fig_3_3",
        label="图 3-4",
        title="执行单关节运动 MoveTo 并返回 error_code=0 的终端输出",
        section="3.4 单关节运动控制示例",
        width_in=5.6,
        capture_type="终端截图",
        command=(
            "# 请先读取 joint1 当前角度 q0，再将下述 --position 替换为 q0 + 0.05\n"
            "cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh\n"
            "ros2 run zekeepcontroller MoveTo --joint joint1 --position <q0+0.05> --duration 3"
        ),
        guide="截取命令执行过程中打印的 `actual=...` 反馈行及末尾 `error_code=0` 成功提示。",
    ),
    "fig_3_4": FigureSpec(
        fig_id="fig_3_4",
        label="图 3-5",
        title="末端位姿控制（MoveToPose）终端输出与 RViz 到位效果",
        section="3.5 末端位姿控制示例",
        width_in=5.8,
        capture_type="界面截图",
        command=(
            "cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh\n"
            "ros2 run zekeepcontroller MoveToPose --ik-only \\\n"
            "  --x 0.30 --y 0.00 --z 0.30 --qx 0.5 --qy 0.5 --qz 0.5 --qw 0.5\n"
            "ros2 run zekeepcontroller MoveToPose \\\n"
            "  --x 0.30 --y 0.00 --z 0.30 --qx 0.5 --qy 0.5 --qz 0.5 --qw 0.5 --duration 3.0"
        ),
        guide="截取 IK 预检查与 MoveToPose 执行成功输出，以及 RViz 中机械臂运动到目标位姿的对比画面。",
    ),
    "fig_3_5": FigureSpec(
        fig_id="fig_3_5",
        label="图 3-6",
        title="重力补偿服务启动与停止终端返回示例",
        section="3.7 重力补偿体验",
        width_in=5.6,
        capture_type="终端截图",
        command=(
            "ros2 service call /zekeep/gravity_compensation/start std_srvs/srv/Trigger '{}'\n"
            "ros2 service call /zekeep/gravity_compensation/stop std_srvs/srv/Trigger '{}'"
        ),
        guide="截取重力补偿启动（gravity compensation started）与停止（gravity compensation stopped）的终端响应。",
    ),
    "fig_3_6": FigureSpec(
        fig_id="fig_3_6",
        label="图 3-7",
        title="在 VS Code 中修改 zekeep_hardware.yaml 速度、夹爪力度与重力补偿手感参数",
        section="3.8 运动速度、夹爪力度与重力补偿手感调节",
        width_in=5.6,
        capture_type="界面截图",
        command="code ~/Desktop/Zekeeparm/src/zekeep_bringup/config/zekeep_hardware.yaml",
        guide="截取 VS Code 编辑区，清晰展示 `gripper.grasp`、`control`（`pos_vel` / `mit_kp/kd`）及 `gravity_compensation`（`kp/kd/tau_scale`）参数段（可分两张截给我拼合并加高亮标注）。",
    ),
    "fig_4_1": FigureSpec(
        fig_id="fig_4_1",
        label="图 4-1",
        title="终端拖动示教（teach_replay）交互界面与轨迹复现日志",
        section="4.2 离散点示教、连续录制与平滑复现",
        width_in=5.6,
        capture_type="终端截图",
        command=(
            "# 确保终端 1 驱动与终端 2 MoveIt 已运行\n"
            "cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh\n"
            "ros2 run zekeep_teach teach_replay"
        ),
        guide="按 T 进入拖动示教、记录离散点或连续轨迹后按 1/2 复现，截取清晰显示状态提示与录制/回放时长的终端界面。",
    ),
    "fig_4_2": FigureSpec(
        fig_id="fig_4_2",
        label="图 4-2",
        title="在 VS Code 中修改 src/zekeep_teach/config/default.yaml 示教回放参数",
        section="4.3 示教回放速度与平滑参数调整",
        width_in=3.9,
        capture_type="界面截图",
        command="code ~/Desktop/Zekeeparm/src/zekeep_teach/config/default.yaml",
        guide="截取完整 VS Code 窗口，左侧资源管理器显示 `src/zekeep_teach/config/default.yaml` 路径，编辑区清晰展示 `teaching:` 下的速度与平滑参数。",
    ),
    "fig_5_1": FigureSpec(
        fig_id="fig_5_1",
        label="图 5-1",
        title="Web 上位机控制台主界面（http://127.0.0.1:3001）与 3D 模型联动",
        section="5.1 一键启动网页控制台",
        width_in=4.2,
        capture_type="界面截图",
        command=(
            "cd ~/Desktop/Zekeeparm\n"
            "./tools/start_web.sh\n"
            "# 浏览器打开 http://127.0.0.1:3001"
        ),
        guide="浏览器最大化打开 `http://127.0.0.1:3001`，确认连接 `ws://127.0.0.1:9090` 正常且 3D 机械臂模型加载完成后整窗截图。",
    ),
    "fig_5_2": FigureSpec(
        fig_id="fig_5_2",
        label="图 5-2",
        title="Web 控制台控制锁、Pose 目标预览与 3D TCP 拖拽面板",
        section="5.2 网页控制、Pose 预览、示教与 AI 视觉抓取",
        width_in=5.8,
        capture_type="界面截图",
        command="（沿用图 5-1 网页界面，点击“获取当前 Pose”并微调 X/Y/Z 后点击“预览目标”）",
        guide="截出 3D 视图中的目标小球/半透明目标虚影，以及右侧关节滑块、Pose 输入框和控制锁开关区域。",
    ),
    "fig_6_wire": FigureSpec(
        fig_id="fig_6_wire",
        label="图 6-1",
        title="主从遥操作臂硬件接线示意图（七轴舵机主臂、ZLink V1.0.3、达妙 USB-CAN 及双路供电）",
        section="6.1 硬件连接、串口识别与主臂通信检查",
        width_in=6.2,
        capture_type="矢量/示意图",
        command="（已内置高清硬件接线示意图：docs/manual_assets/fig_6_wire.png）",
        guide="展示七轴舵机主臂经总线舵机线→ZLink V1.0.3 转接板→USB-C (/dev/ttyUSB0) 与 12V 2A 电源，以及 ZK-EM600 擎栈从臂经分离板→达妙 USB-CAN (/dev/ttyACM0) 与 24V 电源接入 Ubuntu 主机。",
    ),
    "fig_6_1": FigureSpec(
        fig_id="fig_6_1",
        label="图 6-2",
        title="七轴舵机主臂各关节位置（含 J1 底座内置）与启动机械零位姿态示意图",
        section="6.1 硬件连接、串口识别与主臂通信检查",
        width_in=6.2,
        capture_type="矢量/示意图",
        command="（已内置高清主臂零位与 J1–J7 位置示意图：docs/manual_assets/fig_6_1.png）",
        guide="展示主臂折叠机械零位姿态、J1（001）底座内置剖视与俯视朝向基准、J2/J3（2400±60）启动强校验零位、展开态 7 轴位置对照及 PWM 速查表。",
    ),
    "fig_6_2": FigureSpec(
        fig_id="fig_6_2",
        label="图 6-3",
        title="主臂舵机自检（servo_probe.py）与 50 Hz 实时遥操作运行终端输出",
        section="6.2 启动实时主从遥操作",
        width_in=4.5,
        capture_type="终端截图",
        command=(
            "cd ~/Desktop/Zekeeparm\n"
            "# 1. 主臂 001~007 舵机只读自检：\n"
            "bash tools/env.sh teleop python src/zekeep_teleop/tools/servo_probe.py --port /dev/ttyUSB0 --start 1 --end 7\n\n"
            "# 2. 启动实时主从遥操作（先关闭 ROS 驱动）：\n"
            "bash tools/env.sh teleop zhongling-teleoperate --config_path=src/zekeep_teleop/configs/zhongling_b601_teleop.yaml"
        ),
        guide="截取舵机 001~007 通信正常输出以及 `zhongling-teleoperate` 打印 `Teleop: 49.x Hz ... target 50 Hz` 的实时运行日志。",
    ),
    "fig_6_3": FigureSpec(
        fig_id="fig_6_3",
        label="图 6-4",
        title="在 VS Code 中修改 zhongling_b601_teleop.yaml 遥操作速度与跟手度参数",
        section="6.3 遥操作跟随速度与跟手度调节",
        width_in=4.4,
        capture_type="界面截图",
        command="code ~/Desktop/Zekeeparm/src/zekeep_teleop/configs/zhongling_b601_teleop.yaml",
        guide="截取 VS Code 编辑区，清晰展示 `pos_vel_velocity`、`smoothing_time_constant_s`、`max_step_deg`、`max_velocity_deg_s` 与 `fps` 行（发给我可帮你加高亮标注）。",
    ),
    "fig_7_1": FigureSpec(
        fig_id="fig_7_1",
        label="图 7-1",
        title="RGB-D 相机实时预览窗口（彩色画面与深度伪彩视图）",
        section="7.1 相机画面预览",
        width_in=5.4,
        capture_type="界面截图",
        command=(
            "cd ~/Desktop/Zekeeparm\n"
            "bash tools/env.sh vision python src/zekeep_grasp/scripts/camera_preview.py"
        ),
        guide="相机对准桌面色块，按键盘 `D` 开启深度图对比视图后截取预览窗口画面。",
    ),
    "fig_7_2": FigureSpec(
        fig_id="fig_7_2",
        label="图 7-2",
        title="直接 SDK 鼠标点选抓取（click_grasp.py）识别画面与全流程终端日志解析",
        section="7.2 直接 SDK 鼠标点选与连续抓取",
        width_in=6.0,
        capture_type="界面截图",
        command=(
            "cd ~/Desktop/Zekeeparm\n"
            "bash tools/env.sh vision python src/zekeep_grasp/scripts/click_grasp.py"
        ),
        guide="包含实时识别画面、点击目标后的 OBB 抓取点定位画面以及带阶段标注的抓取全流程终端日志。",
    ),
    "fig_7_3": FigureSpec(
        fig_id="fig_7_3",
        label="图 7-3",
        title="在 VS Code 中修改 src/zekeep_grasp/config/default.yaml 视觉抓取速度与放置参数",
        section="7.3 视觉抓取速度、高度与分类放置调节",
        width_in=5.6,
        capture_type="界面截图",
        command="code ~/Desktop/Zekeeparm/src/zekeep_grasp/config/default.yaml",
        guide="截取 VS Code 编辑区，清晰展示 `yolo.custom_classes`、`place`（等待/时长/分类放置点）及 `grasp_pipeline.grasp`（预抓/抬升高度）参数（可分两张发我拼合标注）。",
    ),
    "fig_7_4": FigureSpec(
        fig_id="fig_7_4",
        label="图 7-4",
        title="眼在手上标定（ArUco 多角度检测预览与终端手动采集记录示例）",
        section="7.4 视觉标定（出厂已标定，偏差大时参考）",
        width_in=5.5,
        capture_type="界面截图",
        command=(
            "cd ~/Desktop/Zekeeparm\n"
            "bash tools/env.sh ros python src/zekeep_grasp/scripts/collect_handeye_eih.py --manual"
        ),
        guide="拍摄桌面固定 ArUco 标定板与机械臂末端相机的相对位置，或截取标定程序检测到角点后的预览窗口。",
    ),
    "fig_8_1": FigureSpec(
        fig_id="fig_8_1",
        label="图 8-1",
        title="在 VS Code 中配置 tools/environment.sh 的 DeepSeek API 密钥与模型参数",
        section="8.1 配置 DeepSeek API 密钥与模型参数（tools/environment.sh）",
        width_in=4.6,
        capture_type="界面截图",
        command="code ~/Desktop/Zekeeparm/tools/environment.sh",
        guide="展示 `tools/environment.sh` 末尾 `DeepSeek / LLM 配置` 段的密钥、接口地址、模型名与代理配置。",
    ),
    "fig_8_2": FigureSpec(
        fig_id="fig_8_2",
        label="图 8-2",
        title="桌面语音与文本助手（ros2 run zekeep_llm desktop --authorize-motion）主界面",
        section="8.2 桌面语音与文本助手（推荐主入口）",
        width_in=4.5,
        capture_type="界面截图",
        command=(
            "cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh\n"
            "ros2 run zekeep_llm desktop --authorize-motion"
        ),
        guide="展示桌面助手左侧常用任务快捷栏、多轮对话窗口、底部语音录音/取消/发送栏与顶部执行日志按钮。",
    ),
}


# ---------------------------------------------------------------------------
# Low-level OpenXML helpers
# ---------------------------------------------------------------------------

def set_run_font(
    run,
    *,
    size_pt: float | None = None,
    bold: bool | None = None,
    italic: bool | None = None,
    color: RGBColor | None = None,
    latin_font: str = FONT_LATIN,
    cn_font: str = FONT_CN,
) -> None:
    if size_pt is not None:
        run.font.size = Pt(size_pt)
    if bold is not None:
        run.bold = bold
    if italic is not None:
        run.italic = italic
    if color is not None:
        run.font.color.rgb = color
    run.font.name = latin_font
    rPr = run._r.get_or_add_rPr()
    rFonts = rPr.find(qn("w:rFonts"))
    if rFonts is None:
        rFonts = OxmlElement("w:rFonts")
        rPr.insert(0, rFonts)
    rFonts.set(qn("w:ascii"), latin_font)
    rFonts.set(qn("w:hAnsi"), latin_font)
    rFonts.set(qn("w:eastAsia"), cn_font)
    rFonts.set(qn("w:cs"), latin_font)


def set_cell_shading(cell, fill_hex: str) -> None:
    tcPr = cell._tc.get_or_add_tcPr()
    for existing in tcPr.findall(qn("w:shd")):
        tcPr.remove(existing)
    shd = parse_xml(f'<w:shd {nsdecls("w")} w:fill="{fill_hex}"/>')
    tcPr.append(shd)


def set_cell_margins(cell, top=80, bottom=80, left=140, right=140) -> None:
    tcPr = cell._tc.get_or_add_tcPr()
    for existing in tcPr.findall(qn("w:tcMar")):
        tcPr.remove(existing)
    tcMar = OxmlElement("w:tcMar")
    for side, val in (("top", top), ("bottom", bottom), ("left", left), ("right", right)):
        node = OxmlElement(f"w:{side}")
        node.set(qn("w:w"), str(val))
        node.set(qn("w:type"), "dxa")
        tcMar.append(node)
    tcPr.append(tcMar)


def set_cell_borders(cell, **sides) -> None:
    """sides: top/bottom/left/right -> (val, sz, color)"""
    tcPr = cell._tc.get_or_add_tcPr()
    for existing in tcPr.findall(qn("w:tcBorders")):
        tcPr.remove(existing)
    tcBorders = OxmlElement("w:tcBorders")
    for side, spec in sides.items():
        val, sz, color = spec
        el = OxmlElement(f"w:{side}")
        el.set(qn("w:val"), val)
        el.set(qn("w:sz"), str(sz))
        el.set(qn("w:space"), "0")
        el.set(qn("w:color"), color)
        tcBorders.append(el)
    tcPr.append(tcBorders)


def set_table_width(table, width_cm: float) -> None:
    tblPr = table._tbl.tblPr
    for existing in tblPr.findall(qn("w:tblW")):
        tblPr.remove(existing)
    tblW = OxmlElement("w:tblW")
    tblW.set(qn("w:w"), str(int(width_cm * 567)))
    tblW.set(qn("w:type"), "dxa")
    tblPr.append(tblW)


def set_paragraph_bottom_border(paragraph, color_hex: str = "CBD5E1", sz: int = 8) -> None:
    pPr = paragraph._p.get_or_add_pPr()
    pBdr = OxmlElement("w:pBdr")
    bottom = OxmlElement("w:bottom")
    bottom.set(qn("w:val"), "single")
    bottom.set(qn("w:sz"), str(sz))
    bottom.set(qn("w:space"), "4")
    bottom.set(qn("w:color"), color_hex)
    pBdr.append(bottom)
    pPr.append(pBdr)


def set_row_cant_split(row) -> None:
    trPr = row._tr.get_or_add_trPr()
    trPr.append(OxmlElement("w:cantSplit"))


def set_row_header(row) -> None:
    trPr = row._tr.get_or_add_trPr()
    trPr.append(OxmlElement("w:tblHeader"))


def add_field(paragraph, field_instr: str, *, font_size: float = 9.0, color: RGBColor = RGB_MUTED) -> None:
    run_begin = paragraph.add_run()
    set_run_font(run_begin, size_pt=font_size, color=color)
    fld_begin = OxmlElement("w:fldChar")
    fld_begin.set(qn("w:fldCharType"), "begin")
    run_begin._r.append(fld_begin)

    run_instr = paragraph.add_run()
    set_run_font(run_instr, size_pt=font_size, color=color)
    instr = OxmlElement("w:instrText")
    instr.set(qn("xml:space"), "preserve")
    instr.text = f" {field_instr} "
    run_instr._r.append(instr)

    run_sep = paragraph.add_run()
    set_run_font(run_sep, size_pt=font_size, color=color)
    fld_sep = OxmlElement("w:fldChar")
    fld_sep.set(qn("w:fldCharType"), "separate")
    run_sep._r.append(fld_sep)

    run_placeholder = paragraph.add_run("1")
    set_run_font(run_placeholder, size_pt=font_size, color=color)

    run_end = paragraph.add_run()
    set_run_font(run_end, size_pt=font_size, color=color)
    fld_end = OxmlElement("w:fldChar")
    fld_end.set(qn("w:fldCharType"), "end")
    run_end._r.append(fld_end)


def enable_update_fields_on_open(doc: Document) -> None:
    settings = doc.settings.element
    if settings.find(qn("w:updateFields")) is None:
        update_fields = OxmlElement("w:updateFields")
        update_fields.set(qn("w:val"), "true")
        settings.append(update_fields)


# ---------------------------------------------------------------------------
# High-level document builder
# ---------------------------------------------------------------------------

class ManualBuilder:
    def __init__(self) -> None:
        self.doc = Document()
        self._configure_page_and_styles()
        self.embedded_count = 0
        self.placeholder_count = 0

    def _configure_page_and_styles(self) -> None:
        enable_update_fields_on_open(self.doc)
        section = self.doc.sections[0]
        section.page_width = Cm(21.0)
        section.page_height = Cm(29.7)
        section.top_margin = Cm(1.8)
        section.bottom_margin = Cm(1.8)
        section.left_margin = Cm(2.2)
        section.right_margin = Cm(2.2)
        section.different_first_page_header_footer = True

        # Normal style
        normal = self.doc.styles["Normal"]
        normal.font.name = FONT_LATIN
        normal.font.size = Pt(10.5)
        normal.font.color.rgb = RGB_TEXT
        rPr = normal.element.get_or_add_rPr()
        rFonts = rPr.find(qn("w:rFonts"))
        if rFonts is None:
            rFonts = OxmlElement("w:rFonts")
            rPr.insert(0, rFonts)
        rFonts.set(qn("w:ascii"), FONT_LATIN)
        rFonts.set(qn("w:hAnsi"), FONT_LATIN)
        rFonts.set(qn("w:eastAsia"), FONT_CN)

        # Configure Heading 1/2/3 styles for native Word TOC recognition
        for level, size, color in (
            ("Heading 1", 17, RGB_PRIMARY),
            ("Heading 2", 13.5, RGB_PRIMARY),
            ("Heading 3", 11.5, RGB_TEXT),
        ):
            st = self.doc.styles[level]
            st.font.name = FONT_LATIN
            st.font.size = Pt(size)
            st.font.bold = True
            st.font.color.rgb = color
            hrPr = st.element.get_or_add_rPr()
            hrFonts = hrPr.find(qn("w:rFonts"))
            if hrFonts is None:
                hrFonts = OxmlElement("w:rFonts")
                hrPr.insert(0, hrFonts)
            hrFonts.set(qn("w:ascii"), FONT_LATIN)
            hrFonts.set(qn("w:hAnsi"), FONT_LATIN)
            hrFonts.set(qn("w:eastAsia"), FONT_CN)

        # Running Header (non-first pages)
        self.doc.styles["Header"].paragraph_format.tab_stops.clear_all()
        header = section.header
        hp = header.paragraphs[0]
        hp.alignment = WD_ALIGN_PARAGRAPH.LEFT
        hp.paragraph_format.space_after = Pt(4)
        hp.paragraph_format.tab_stops.add_tab_stop(Cm(16.6), WD_TAB_ALIGNMENT.RIGHT)
        hrun_left = hp.add_run("佛山市指擎科技有限公司\t")
        set_run_font(hrun_left, size_pt=8.5, color=RGB_MUTED)
        hrun_right = hp.add_run("ZK-EM600 擎栈 六自由度机械臂示例使用说明")
        set_run_font(hrun_right, size_pt=8.5, color=RGB_MUTED)
        set_paragraph_bottom_border(hp, color_hex="E2E8F0", sz=4)

        # Running Footer (non-first pages)
        footer = section.footer
        fp = footer.paragraphs[0]
        fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
        fp.paragraph_format.space_before = Pt(4)
        r1 = fp.add_run("第 ")
        set_run_font(r1, size_pt=8.5, color=RGB_MUTED)
        add_field(fp, "PAGE", font_size=8.5, color=RGB_MUTED)
        r2 = fp.add_run(" 页 / 共 ")
        set_run_font(r2, size_pt=8.5, color=RGB_MUTED)
        add_field(fp, "NUMPAGES", font_size=8.5, color=RGB_MUTED)
        r3 = fp.add_run(" 页")
        set_run_font(r3, size_pt=8.5, color=RGB_MUTED)

    def _append_rich_runs(
        self,
        paragraph,
        text: str,
        *,
        base_size: float = 10.5,
        base_color: RGBColor = RGB_TEXT,
        base_bold: bool = False,
    ) -> None:
        """Render inline `code` and **bold** spans cleanly (including `code` inside **bold**)."""
        i = 0
        n = len(text)
        while i < n:
            if text.startswith("**", i):
                end = text.find("**", i + 2)
                if end != -1:
                    self._append_rich_runs(
                        paragraph,
                        text[i + 2 : end],
                        base_size=base_size,
                        base_color=base_color,
                        base_bold=True,
                    )
                    i = end + 2
                    continue
            if text[i] == "`":
                end = text.find("`", i + 1)
                if end != -1:
                    run = paragraph.add_run(text[i + 1 : end])
                    set_run_font(
                        run,
                        size_pt=max(base_size - 1.0, 8.5),
                        bold=base_bold,
                        color=RGB_INLINE_CODE,
                        latin_font=FONT_MONO,
                        cn_font=FONT_CN,
                    )
                    shd = parse_xml(f'<w:shd {nsdecls("w")} w:val="clear" w:color="auto" w:fill="F1F5F9"/>')
                    run._r.get_or_add_rPr().append(shd)
                    i = end + 1
                    continue
            next_bold = text.find("**", i)
            next_code = text.find("`", i)
            candidates = [pos for pos in (next_bold, next_code) if pos != -1]
            nxt = min(candidates) if candidates else n
            if nxt == i:
                nxt = i + 1
            run = paragraph.add_run(text[i:nxt])
            set_run_font(run, size_pt=base_size, bold=base_bold, color=base_color)
            i = nxt

    def add_cover_page(self) -> None:
        # Top accent banner bar
        bar = self.doc.add_table(rows=1, cols=1)
        bar.alignment = WD_TABLE_ALIGNMENT.CENTER
        set_table_width(bar, 16.6)
        c = bar.cell(0, 0)
        set_cell_shading(c, HEX_ACCENT)
        set_cell_margins(c, top=30, bottom=30, left=0, right=0)
        set_cell_borders(
            c,
            top=("none", 0, "FFFFFF"),
            bottom=("none", 0, "FFFFFF"),
            left=("none", 0, "FFFFFF"),
            right=("none", 0, "FFFFFF"),
        )
        p_bar = c.paragraphs[0]
        p_bar.paragraph_format.space_before = Pt(0)
        p_bar.paragraph_format.space_after = Pt(0)

        # Spacer
        sp = self.doc.add_paragraph()
        sp.paragraph_format.space_before = Pt(28)

        # Product tag
        p_tag = self.doc.add_paragraph()
        p_tag.paragraph_format.space_after = Pt(10)
        r_tag = p_tag.add_run("ZK-EM600 擎栈  ·  SIX-AXIS ROBOTIC ARM")
        set_run_font(r_tag, size_pt=11, bold=True, color=RGB_ACCENT)

        # Main title
        p_title = self.doc.add_paragraph()
        p_title.paragraph_format.space_after = Pt(10)
        r_title = p_title.add_run("ZK-EM600 擎栈 六自由度机械臂")
        set_run_font(r_title, size_pt=28, bold=True, color=RGB_PRIMARY)

        # Subtitle
        p_sub = self.doc.add_paragraph()
        p_sub.paragraph_format.space_after = Pt(18)
        r_sub = p_sub.add_run("示例使用说明（ROS 2 版）")
        set_run_font(r_sub, size_pt=18, bold=True, color=RGB_TEXT)
        set_paragraph_bottom_border(p_sub, color_hex=HEX_ACCENT, sz=18)

        # Summary description
        p_desc = self.doc.add_paragraph()
        p_desc.paragraph_format.space_before = Pt(14)
        p_desc.paragraph_format.space_after = Pt(28)
        p_desc.paragraph_format.line_spacing = 1.45
        r_desc = p_desc.add_run(
            "本手册面向 ZK-EM600 擎栈 六自由度机械臂用户与 ROS 2 初学者，按“开箱准备 → 仿真体验 → "
            "真机基础控制 → 拖动示教 → Web 控制台 → 主从遥操作臂 → 视觉应用与标定 → 语音与自然语言控制”的顺序，"
            "提供完整可执行的命令行步骤、参数说明与常见问题排查指南。"
        )
        set_run_font(r_desc, size_pt=11, color=RGB_MUTED)

        # Metadata card
        meta_rows = [
            ("适用型号", "ZK-EM600 擎栈 六自由度机械臂（J1–J3 达妙 DM-J4340P，J4–J6 DM-J4310 + 独立夹爪）"),
            ("软件环境", "Ubuntu 22.04 LTS  /  ROS 2 Humble  /  Python 3.10  /  MoveIt 2"),
            ("默认工作区", "~/Desktop/Zekeeparm"),
            ("默认串口 / 命名空间", "/dev/ttyACM0（USB-CAN）  /  /zekeep"),
            ("配套视觉相机", "奥比中光 Orbbec Gemini 2 RGB-D 相机（眼在手上安装）"),
            ("文档版本", "v1.0（操作示例版）"),
        ]
        tbl = self.doc.add_table(rows=len(meta_rows), cols=2)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        set_table_width(tbl, 16.6)
        col_widths = (Cm(4.2), Cm(12.4))
        for idx, (k, v) in enumerate(meta_rows):
            row = tbl.rows[idx]
            set_row_cant_split(row)
            bg = "F8FAFC" if idx % 2 == 0 else "FFFFFF"
            for ci, txt in enumerate((k, v)):
                cell = row.cells[ci]
                cell.width = col_widths[ci]
                cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
                set_cell_shading(cell, bg)
                set_cell_margins(cell, top=110, bottom=110, left=160, right=140)
                set_cell_borders(
                    cell,
                    top=("single", 4, "E2E8F0"),
                    bottom=("single", 4, "E2E8F0"),
                    left=("single", 18, HEX_ACCENT) if ci == 0 else ("none", 0, "FFFFFF"),
                    right=("single", 4, "E2E8F0") if ci == 1 else ("none", 0, "FFFFFF"),
                )
                p = cell.paragraphs[0]
                p.paragraph_format.space_before = Pt(0)
                p.paragraph_format.space_after = Pt(0)
                r = p.add_run(txt)
                set_run_font(
                    r,
                    size_pt=10,
                    bold=(ci == 0),
                    color=RGB_PRIMARY if ci == 0 else RGB_TEXT,
                )

        # Footer note at bottom of cover
        p_foot = self.doc.add_paragraph()
        p_foot.paragraph_format.space_before = Pt(28)
        p_foot.paragraph_format.space_after = Pt(0)
        p_foot.alignment = WD_ALIGN_PARAGRAPH.LEFT
        r_foot = p_foot.add_run(
            "提示：真机运行前请确保机械臂底座已稳固固定、供电插排总开关处于易触及位置且周围无障碍物。"
        )
        set_run_font(r_foot, size_pt=9.5, color=RGB_MUTED)

    def add_toc_page(self) -> None:
        p_h = self.doc.add_paragraph()
        p_h.paragraph_format.page_break_before = True
        p_h.paragraph_format.space_before = Pt(0)
        p_h.paragraph_format.space_after = Pt(14)
        r = p_h.add_run("目  录")
        set_run_font(r, size_pt=18, bold=True, color=RGB_PRIMARY)
        set_paragraph_bottom_border(p_h, color_hex=HEX_ACCENT, sz=12)

        # Clean static chapter overview for immediate readability
        overview = [
            ("第 1 章  机械臂概览与使用前准备", "硬件规格、散件组装要点、接线串口、环境加载与电机 ID / 零位初始化"),
            ("第 2 章  无真机仿真体验（MoveIt 2）", "零硬件启动 RViz 仿真环境、交互拖拽规划与命名姿态演示"),
            ("第 3 章  真机启动、状态查看与基础运动控制", "驱动启动、状态查看、使能退出、单关节/末端/夹爪/重补与底层手感调参"),
            ("第 4 章  拖动示教与轨迹复现", "终端按键拖动示教、离散点与连续轨迹录制、保存与回放调参"),
            ("第 5 章  Web 上位机控制台", "单命令一键启动全部服务，3D 联动、关节/Pose 控制、示教与 AI 视觉抓取"),
            ("第 6 章  主从遥操作臂控制", "七轴舵机主臂连接、自检、50 Hz 实时主从遥操作与速度/跟手度调参"),
            ("第 7 章  视觉应用与标定指南", "相机预览、直接 SDK 点选/连续抓取、抓取调参、相机内参与眼在手上标定"),
            ("第 8 章  语音与自然语言 LLM 控制（zekeep_llm）", "DeepSeek 密钥配置、桌面语音/文本助手、终端控制、视觉分拣与堆叠"),
            ("附录  ROS 2 常用接口速查表与常见报错排查", "核心话题/服务/Action 速查、文件路径与高频故障解决"),
        ]
        self.add_table(
            headers=["章节", "主要内容"],
            rows=overview,
            col_widths_cm=[7.4, 9.2],
        )

    def add_h1(self, text: str, *, page_break: bool = True) -> None:
        if page_break and self.doc.paragraphs:
            last_p = self.doc.paragraphs[-1]
            if not last_p.text.strip() and last_p._element.find(".//" + qn("w:drawing")) is None:
                last_p._element.getparent().remove(last_p._element)
        p = self.doc.add_paragraph(style="Heading 1")
        if page_break:
            p.paragraph_format.page_break_before = True
        p.paragraph_format.space_before = Pt(4)
        p.paragraph_format.space_after = Pt(10)
        p.paragraph_format.keep_with_next = True
        r = p.add_run(text)
        set_run_font(r, size_pt=17, bold=True, color=RGB_PRIMARY)
        set_paragraph_bottom_border(p, color_hex="CBD5E1", sz=10)

    def add_h2(self, text: str) -> None:
        p = self.doc.add_paragraph(style="Heading 2")
        p.paragraph_format.space_before = Pt(14)
        p.paragraph_format.space_after = Pt(6)
        p.paragraph_format.keep_with_next = True
        r = p.add_run(text)
        set_run_font(r, size_pt=13.5, bold=True, color=RGB_PRIMARY)

    def add_h3(self, text: str) -> None:
        p = self.doc.add_paragraph(style="Heading 3")
        p.paragraph_format.space_before = Pt(10)
        p.paragraph_format.space_after = Pt(4)
        p.paragraph_format.keep_with_next = True
        r = p.add_run(text)
        set_run_font(r, size_pt=11.5, bold=True, color=RGB_TEXT)

    def add_p(self, text: str, *, space_after: float = 6) -> None:
        p = self.doc.add_paragraph()
        p.paragraph_format.space_before = Pt(0)
        p.paragraph_format.space_after = Pt(space_after)
        p.paragraph_format.line_spacing = 1.38
        self._append_rich_runs(p, text)

    def add_step(self, num: int, text: str) -> None:
        p = self.doc.add_paragraph()
        p.paragraph_format.left_indent = Cm(0.55)
        p.paragraph_format.first_line_indent = Cm(-0.55)
        p.paragraph_format.space_before = Pt(2)
        p.paragraph_format.space_after = Pt(4)
        p.paragraph_format.line_spacing = 1.38
        r_num = p.add_run(f"{num}. ")
        set_run_font(r_num, size_pt=10.5, bold=True, color=RGB_PRIMARY)
        self._append_rich_runs(p, text)

    def add_bullet(self, text: str) -> None:
        p = self.doc.add_paragraph()
        p.paragraph_format.left_indent = Cm(0.6)
        p.paragraph_format.first_line_indent = Cm(-0.35)
        p.paragraph_format.space_before = Pt(1)
        p.paragraph_format.space_after = Pt(3)
        p.paragraph_format.line_spacing = 1.35
        r_dot = p.add_run("• ")
        set_run_font(r_dot, size_pt=10.5, bold=True, color=RGB_ACCENT)
        self._append_rich_runs(p, text)

    def add_note(self, items: str | list[str], *, kind: str = "note", title: str | None = None) -> None:
        is_warn = kind == "warn"
        bg = HEX_WARN_BG if is_warn else HEX_NOTE_BG
        left_bdr = HEX_WARN_BORDER if is_warn else HEX_NOTE_BORDER
        outer_bdr = "FDE68A" if is_warn else "BFDBFE"
        title_rgb = RGB_WARN_TITLE if is_warn else RGB_NOTE_TITLE
        heading = title or ("⚠ 注意" if is_warn else "ⓘ Note")

        lines = [items] if isinstance(items, str) else list(items)
        tbl = self.doc.add_table(rows=1, cols=1)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        set_table_width(tbl, 16.6)
        set_row_cant_split(tbl.rows[0])
        cell = tbl.cell(0, 0)
        set_cell_shading(cell, bg)
        set_cell_margins(cell, top=80, bottom=80, left=180, right=150)
        set_cell_borders(
            cell,
            top=("single", 4, outer_bdr),
            bottom=("single", 4, outer_bdr),
            right=("single", 4, outer_bdr),
            left=("single", 24, left_bdr),
        )

        p0 = cell.paragraphs[0]
        p0.paragraph_format.space_before = Pt(0)
        p0.paragraph_format.space_after = Pt(4)
        rt = p0.add_run(heading)
        set_run_font(rt, size_pt=10, bold=True, color=title_rgb)

        for idx, line in enumerate(lines):
            p = cell.add_paragraph()
            p.paragraph_format.space_before = Pt(0)
            p.paragraph_format.space_after = Pt(2 if idx < len(lines) - 1 else 0)
            p.paragraph_format.line_spacing = 1.32
            if len(lines) > 1:
                p.paragraph_format.left_indent = Cm(0.4)
                p.paragraph_format.first_line_indent = Cm(-0.3)
                rb = p.add_run("• ")
                set_run_font(rb, size_pt=9.5, bold=True, color=title_rgb)
            self._append_rich_runs(p, line, base_size=9.5, base_color=RGB_TEXT)

        spacer = self.doc.add_paragraph()
        spacer.paragraph_format.space_before = Pt(0)
        spacer.paragraph_format.space_after = Pt(4)

    def add_code(self, code: str) -> None:
        tbl = self.doc.add_table(rows=1, cols=1)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        set_table_width(tbl, 16.6)
        set_row_cant_split(tbl.rows[0])
        cell = tbl.cell(0, 0)
        set_cell_shading(cell, HEX_CODE_BG)
        set_cell_margins(cell, top=90, bottom=90, left=160, right=140)
        set_cell_borders(
            cell,
            top=("single", 4, HEX_CODE_BORDER),
            bottom=("single", 4, HEX_CODE_BORDER),
            left=("single", 12, "94A3B8"),
            right=("single", 4, HEX_CODE_BORDER),
        )
        lines = code.strip("\n").splitlines()
        for idx, line in enumerate(lines):
            p = cell.paragraphs[0] if idx == 0 else cell.add_paragraph()
            p.paragraph_format.space_before = Pt(0)
            p.paragraph_format.space_after = Pt(0)
            p.paragraph_format.line_spacing = 1.22
            run = p.add_run(line if line else " ")
            set_run_font(
                run,
                size_pt=9.0,
                color=RGB_MUTED if line.lstrip().startswith("#") else RGB_CODE,
                latin_font=FONT_MONO,
                cn_font=FONT_CN,
            )

        spacer = self.doc.add_paragraph()
        spacer.paragraph_format.space_before = Pt(0)
        spacer.paragraph_format.space_after = Pt(4)

    def add_table(
        self,
        headers: list[str],
        rows: Iterable[tuple[str, ...] | list[str]],
        col_widths_cm: list[float] | None = None,
    ) -> None:
        rows_list = list(rows)
        ncols = len(headers)
        tbl = self.doc.add_table(rows=1 + len(rows_list), cols=ncols)
        tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
        total_w = sum(col_widths_cm) if col_widths_cm else 16.6
        set_table_width(tbl, total_w)

        # Header row
        hdr_row = tbl.rows[0]
        set_row_header(hdr_row)
        set_row_cant_split(hdr_row)
        for ci, htxt in enumerate(headers):
            cell = hdr_row.cells[ci]
            if col_widths_cm:
                cell.width = Cm(col_widths_cm[ci])
            cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
            set_cell_shading(cell, HEX_PRIMARY)
            set_cell_margins(cell, top=65, bottom=65, left=110, right=110)
            set_cell_borders(
                cell,
                top=("single", 6, HEX_PRIMARY),
                bottom=("single", 6, HEX_PRIMARY),
                left=("single", 4, HEX_PRIMARY),
                right=("single", 4, HEX_PRIMARY),
            )
            p = cell.paragraphs[0]
            p.paragraph_format.space_before = Pt(0)
            p.paragraph_format.space_after = Pt(0)
            r = p.add_run(htxt)
            set_run_font(r, size_pt=9.5, bold=True, color=RGB_WHITE)

        # Data rows
        for ri, row_data in enumerate(rows_list):
            row = tbl.rows[ri + 1]
            set_row_cant_split(row)
            bg = "FFFFFF" if ri % 2 == 0 else HEX_TABLE_ALT
            for ci, val in enumerate(row_data):
                cell = row.cells[ci]
                if col_widths_cm:
                    cell.width = Cm(col_widths_cm[ci])
                cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
                set_cell_shading(cell, bg)
                set_cell_margins(cell, top=55, bottom=55, left=110, right=110)
                set_cell_borders(
                    cell,
                    top=("single", 4, HEX_TABLE_GRID),
                    bottom=("single", 4, HEX_TABLE_GRID),
                    left=("single", 4, HEX_TABLE_GRID),
                    right=("single", 4, HEX_TABLE_GRID),
                )
                p = cell.paragraphs[0]
                p.paragraph_format.space_before = Pt(0)
                p.paragraph_format.space_after = Pt(0)
                p.paragraph_format.line_spacing = 1.28
                self._append_rich_runs(p, str(val), base_size=9.2, base_color=RGB_TEXT)

        spacer = self.doc.add_paragraph()
        spacer.paragraph_format.space_before = Pt(0)
        spacer.paragraph_format.space_after = Pt(4)

    def _find_asset_image(self, fig_id: str) -> Path | None:
        for ext in (".png", ".jpg", ".jpeg", ".bmp"):
            candidate = ASSETS_DIR / f"{fig_id}{ext}"
            if candidate.is_file():
                return candidate
        return None

    @staticmethod
    def _prepare_image_stream(img_path: Path, max_width_px: int = 1600) -> io.BytesIO | str:
        """Compress embedded manual images in-memory while keeping source assets untouched."""
        if Image is None:
            return str(img_path)
        orig_bytes = img_path.read_bytes()
        with Image.open(img_path) as im:
            if im.mode in ("RGBA", "LA", "P"):
                rgba = im.convert("RGBA")
                rgb = Image.new("RGB", rgba.size, (255, 255, 255))
                rgb.paste(rgba, mask=rgba.split()[-1])
            else:
                rgb = im.convert("RGB")
            if rgb.width > max_width_px:
                new_h = round(rgb.height * max_width_px / rgb.width)
                rgb = rgb.resize((max_width_px, new_h), Image.Resampling.LANCZOS)

        buf_png = io.BytesIO()
        rgb.save(buf_png, format="PNG", optimize=True)
        png_bytes = buf_png.getvalue()
        if len(orig_bytes) < len(png_bytes) and rgb.width <= max_width_px:
            png_bytes = orig_bytes

        buf_jpg = io.BytesIO()
        rgb.save(buf_jpg, format="JPEG", quality=84, optimize=True, subsampling=1)
        jpg_bytes = buf_jpg.getvalue()

        # Keep lossless PNG for flat/small UI screenshots; use high-quality JPEG for large photos/hybrids.
        chosen = jpg_bytes if (len(png_bytes) > 180_000 and len(jpg_bytes) < len(png_bytes) * 0.65) else png_bytes
        return io.BytesIO(chosen)

    def add_figure(self, fig_id: str) -> None:
        spec = FIGURES[fig_id]
        img_path = self._find_asset_image(fig_id)

        if img_path is not None:
            self.embedded_count += 1
            p_img = self.doc.add_paragraph()
            p_img.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p_img.paragraph_format.space_before = Pt(6)
            p_img.paragraph_format.space_after = Pt(4)
            p_img.paragraph_format.keep_with_next = True
            run = p_img.add_run()
            run.add_picture(self._prepare_image_stream(img_path), width=Inches(spec.width_in))

            p_cap = self.doc.add_paragraph()
            p_cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p_cap.paragraph_format.space_before = Pt(2)
            p_cap.paragraph_format.space_after = Pt(8)
            r_lbl = p_cap.add_run(f"{spec.label}  ")
            set_run_font(r_lbl, size_pt=9.2, bold=True, color=RGB_PRIMARY)
            r_ttl = p_cap.add_run(spec.title)
            set_run_font(r_ttl, size_pt=9.2, color=RGB_MUTED)
        else:
            self.placeholder_count += 1
            # 2-row table keeps the dashed placeholder box and its caption together on one page
            tbl = self.doc.add_table(rows=2, cols=1)
            tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
            set_table_width(tbl, 15.2)
            set_row_cant_split(tbl.rows[0])
            set_row_cant_split(tbl.rows[1])

            cell = tbl.cell(0, 0)
            cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
            set_cell_shading(cell, HEX_PH_BG)
            set_cell_margins(cell, top=200, bottom=200, left=220, right=220)
            set_cell_borders(
                cell,
                top=("dashed", 8, HEX_PH_BORDER),
                bottom=("dashed", 8, HEX_PH_BORDER),
                left=("dashed", 8, HEX_PH_BORDER),
                right=("dashed", 8, HEX_PH_BORDER),
            )
            p1 = cell.paragraphs[0]
            p1.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p1.paragraph_format.space_before = Pt(0)
            p1.paragraph_format.space_after = Pt(4)
            p1.paragraph_format.keep_with_next = True
            r1 = p1.add_run(f"【待补充配图：{spec.label}  ({spec.capture_type})】")
            set_run_font(r1, size_pt=10.5, bold=True, color=RGB_PRIMARY)

            p2 = cell.add_paragraph()
            p2.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p2.paragraph_format.space_before = Pt(0)
            p2.paragraph_format.space_after = Pt(3)
            p2.paragraph_format.keep_with_next = True
            r2 = p2.add_run(f"素材路径：docs/manual_assets/{spec.fig_id}.png")
            set_run_font(r2, size_pt=9.0, color=RGB_ACCENT, latin_font=FONT_MONO, cn_font=FONT_CN)

            p3 = cell.add_paragraph()
            p3.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p3.paragraph_format.space_before = Pt(0)
            p3.paragraph_format.space_after = Pt(0)
            p3.paragraph_format.keep_with_next = True
            self._append_rich_runs(p3, f"采集要点：{spec.guide}", base_size=8.8, base_color=RGB_MUTED)

            cap_cell = tbl.cell(1, 0)
            set_cell_margins(cap_cell, top=70, bottom=40, left=60, right=60)
            set_cell_borders(
                cap_cell,
                top=("dashed", 8, HEX_PH_BORDER),
                bottom=("none", 0, "FFFFFF"),
                left=("none", 0, "FFFFFF"),
                right=("none", 0, "FFFFFF"),
            )
            p_cap = cap_cell.paragraphs[0]
            p_cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
            p_cap.paragraph_format.space_before = Pt(0)
            p_cap.paragraph_format.space_after = Pt(0)
            r_lbl = p_cap.add_run(f"{spec.label}  ")
            set_run_font(r_lbl, size_pt=9.2, bold=True, color=RGB_PRIMARY)
            r_ttl = p_cap.add_run(spec.title)
            set_run_font(r_ttl, size_pt=9.2, color=RGB_MUTED)

            spacer = self.doc.add_paragraph()
            spacer.paragraph_format.space_before = Pt(0)
            spacer.paragraph_format.space_after = Pt(4)

    def save(self, path: Path) -> None:
        self.doc.save(str(path))


# ---------------------------------------------------------------------------
# Manual Content
# ---------------------------------------------------------------------------

def build_manual() -> None:
    b = ManualBuilder()
    b.add_cover_page()
    b.add_toc_page()

    # =======================================================================
    # Chapter 1
    # =======================================================================
    b.add_h1("1. 机械臂概览与使用前准备", page_break=True)

    b.add_h2("1.1 硬件与软件环境简介")
    b.add_p(
        "ZK-EM600 擎栈是一款基于达妙关节电机自研的六自由度桌面级机械臂，配套独立电动夹爪与腕部 RGB-D 相机，"
        "提供完整的 ROS 2 控制接口、MoveIt 2 运动规划、拖动示教、Web 上位机控制台、主从遥操作臂以及视觉抓取示例。"
    )
    b.add_table(
        headers=["项目", "规格与默认配置"],
        rows=[
            ("产品型号与自由度", "ZK-EM600 擎栈 · 6 自由度（joint1 ~ joint6） + 1 独立平行夹爪"),
            ("机械核心指标", "额定负载 `0.5 kg` · 重复定位精度 `±1 mm` · 最大臂展 `750 mm` · 整机重量 `5.2 kg`"),
            ("J1 ~ J3 关节电机", "达妙 DM-J4340P"),
            ("J4 ~ J6 及夹爪电机", "达妙 DM-J4310"),
            ("夹爪行程", "电机角度范围 `0.00 ~ 1.30 rad`（交付标定总开口 `0–62 mm`，单指模型行程 `0–0.031 m`）"),
            ("供电与通讯接口", "24 V 工业稳压电源 · 达妙 USB-CAN 适配器（默认串口 `/dev/ttyACM0`）"),
            ("操作系统与框架", "Ubuntu 22.04 LTS / ROS 2 Humble / Python 3.10 / MoveIt 2"),
            ("视觉传感器", "奥比中光 Orbbec Gemini 2 RGB-D 相机（眼在手上安装）"),
            ("默认工作区与命名空间", "`~/Desktop/Zekeeparm`，默认 ROS 命名空间 `/zekeep`"),
        ],
        col_widths_cm=[4.6, 12.0],
    )
    b.add_figure("fig_1_1")

    b.add_p("机械臂六个关节的软件允许范围与常用命名姿态如下表所示（ROS 2 接口全部使用**弧度制 rad**）：")
    b.add_table(
        headers=["关节名称", "允许范围（rad）", "约合角度范围", "Ready 准备位（参考）"],
        rows=[
            ("`joint1`（底座旋转）", "`-2.58 ~ +2.58`", "-147.8° ~ +147.8°", "`0.00 rad`（0°）"),
            ("`joint2`（大臂俯仰）", "`0.00 ~ +3.70`", "0° ~ +212.0°", "`0.70 rad`（40°）"),
            ("`joint3`（小臂俯仰）", "`0.00 ~ +3.70`", "0° ~ +212.0°", "`0.70 rad`（40°）"),
            ("`joint4`（腕部俯仰）", "`-1.57 ~ +1.57`", "-90° ~ +90°", "`-0.61 rad`（-35°）"),
            ("`joint5`（腕部偏航）", "`-1.57 ~ +1.57`", "-90° ~ +90°", "`0.00 rad`（0°）"),
            ("`joint6`（腕部翻转）", "`-1.57 ~ +1.57`", "-90° ~ +90°", "`0.00 rad`（0°）"),
        ],
        col_widths_cm=[4.2, 3.8, 4.2, 4.4],
    )
    b.add_note(
        [
            "本手册默认机械臂出厂前已完成基础组装、软件环境部署及基础标定。若在新主机上首次部署，请先按仓库根目录 `docs/INSTALL_PORTABLE.md` 完成依赖安装与编译。",
            "输入终端命令时请严格区分大小写，可随时按 `Tab` 键自动补全路径与 ROS 节点名称。",
        ]
    )

    b.add_h2("1.2 散件组装指南（整机版可跳过）")
    b.add_note(
        [
            "如您采购的是**已装配整机版本**，可直接跳过本节进入 `1.3 硬件连接与串口确认`。",
            "散件版本装机完成后，建议接着按 `1.5 ~ 1.6` 节完成 7 台电机 ID 核对与机械零位校准，再启动真机运动。",
        ]
    )

    b.add_h3("1. 螺钉拧紧要点与参考力矩")
    b.add_step(1, "**先手旋再紧固**：每颗螺钉先用手旋入几圈，确认螺纹啮合顺畅、无错牙后再上工具紧固，严禁强行攻丝。")
    b.add_step(2, "**对角分步锁紧**：多颗螺钉务必**对角、交叉、分次（初拧 + 终拧）**拧紧，切忌一次性单颗拧死；带定位销的零件从靠近定位销一侧开始紧固，防止翘曲或压伤线束。")
    b.add_table(
        headers=["常用螺钉", "参考紧固力矩（N·m）", "大规格参考", "参考紧固力矩（N·m）"],
        rows=[
            ("`M3`", "`2.0 ± 0.18`", "`M8`", "`37.2 ± 1.68`"),
            ("`M4`", "`4.5 ± 0.33`", "`M10`", "`73.5 ± 3.42`"),
            ("`M5`", "`9.01 ± 0.49`", "`M12`", "`128.4 ± 6.37`"),
            ("`M6`", "`15.6 ± 0.78`", "—", "—"),
        ],
        col_widths_cm=[3.2, 5.1, 3.2, 5.1],
    )

    b.add_h3("2. 各轴组装顺序与爆炸图参考")
    b.add_p("按 **一轴底座 → 二轴支座 → 三轴大臂 → 四轴小臂 → 五轴腕部 → 六轴工具端 → 七轴夹爪** 的顺序分段组装（1–3 轴为 `DM-J4340P`，4–7 轴为 `DM-J4310`），关键防呆要点如下表（详细零件号与数量见图 1-2 ~ 图 1-5）：")
    b.add_table(
        headers=["组装顺序", "核心组件", "关键注意事项"],
        rows=[
            ("① 一轴底座", "底板、J1 电机、垫高板、平面推力轴承、传动转接板", "按层序平放推力轴承与垫圈，装好圆柱销后检查回转顺滑无刮擦"),
            ("② 二轴支座", "支座底板、两侧支座板、轴承支撑板、限位板、胶垫", "先对称预紧立板，留出找正余量，确认限位板方向正确"),
            ("③ 三轴大臂", "J2/J3 电机、大臂板、164.5 mm 碳纤管、填充件、线缆", "**轴承转接板与轴承优先预装**；**先穿线并固定电机插头**，核对孔位对齐后再合拢另一侧大臂板"),
            ("④ 四轴小臂", "J4 电机、小臂板、151 mm 碳纤管、小臂转接板、线缆", "轴承转接板与轴承优先预装；肘部走线留出 U 形弯曲余量，防拉扯或夹线"),
            ("⑤ 五轴腕部", "J5 电机、四轴转接板、五轴安装板、小传动转接板", "核对电机出线方向与轴颈同轴度，两侧板自然贴合后再终紧"),
            ("⑥ 六轴工具端", "J6 电机、六轴安装板、限位块、限位胶垫", "确认定位销与限位块朝向，均匀对角锁紧末端法兰连接件"),
            ("⑦ 七轴夹爪", "J7 电机、安装座、传动板、MGN9C 滑轨、连杆、夹指、相机架", "滑块装入前保留防脱件；塞打螺钉轴肩须保持连杆顺滑转动；最后贴防滑垫并装腕部相机架"),
        ],
        col_widths_cm=[2.6, 5.4, 8.6],
    )
    b.add_figure("fig_1_asm_1_2")
    b.add_figure("fig_1_asm_3_4")
    b.add_figure("fig_1_asm_5_6")
    b.add_figure("fig_1_asm_7")

    b.add_h2("1.3 硬件连接与串口确认")
    b.add_p("在 Ubuntu 22.04 主机桌面操作前，请先按以下顺序完成硬件连接并确认通信端口：")
    b.add_step(1, "将机械臂底座牢固固定在平整桌面上，确保工作半径内无人员与杂物。")
    b.add_step(2, "将底座下方小孔穿出的 `XT30 2+2` 线缆接入 `信号/电源分离板`；电源支路经 `XT30 转 XT60` 电源转接线直插 `24V 直流电源` 的 `XT60 母头`，并将电源插排总开关置于手边易触及位置后通电。")
    b.add_step(3, "将分离板的 `2-pin JST`（CAN 信号线）接入 `达妙 USB-CAN 驱动板`，再用 USB-C 数据线连至主机 USB 接口；腕部奥比中光 RGB-D 相机通过 USB 3.0 数据线直连主机 USB 3.0 接口。")
    b.add_figure("fig_1_2")
    b.add_step(4, "在 Ubuntu 桌面按快捷键 `Ctrl + Alt + T` 打开命令行终端，查看 USB-CAN 串口设备号：")
    b.add_code("ls -l /dev/ttyACM*")
    b.add_p("正常连接后会看到类似 `/dev/ttyACM0` 的设备节点。如果系统识别为 `/dev/ttyACM1` 或其他编号，后续启动驱动时将 `channel:=/dev/ttyACM0` 替换为实际串口即可。")
    b.add_note(
        "若提示 `Permission denied` 无法打开串口，说明当前用户尚未加入 `dialout` 组，可执行 "
        "`sudo usermod -aG dialout $USER` 后注销并重新登录生效。"
    )

    b.add_h2("1.4 工作区环境加载")
    b.add_p("本项目统一使用 `tools/activate_ros.sh` 加载 ROS 2 Humble、虚拟环境与已编译的工作区。**每次新开一个 ROS 终端，都需要先执行以下命令**：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh"
    )
    b.add_note(
        [
            "ROS 2 真机驱动（`zekeepcontroller`）与独立 Python SDK / 直接视觉抓取脚本不能同时运行，避免多个进程争抢同一 USB-CAN 串口。",
            "ROS 与视觉共用 `zekeeparm`，主从遥操作选装 `lerobot`。运行 `bash tools/env.sh vision ...` / `bash tools/env.sh teleop ...` 可自动切换环境，无需手动 `conda activate` 或 `source tools/activate_ros.sh`。",
        ]
    )

    b.add_h2("1.5 机械臂初始化：电机 ID 核对与改号（DMTool）")
    b.add_note(
        [
            "ZK-EM600 擎栈 出厂前已完成全部 7 台电机的地址配置与机械零位校准，**整机用户日常开箱可直接跳至第 2 章（仿真）或第 3 章（真机运行）**。",
            "散件装机完成、更换关节电机、怀疑两轴装反、整臂扫不到轴或机械零位明显偏移时，请按 `1.5` 与 `1.6` 节完成初始化校准。",
        ]
    )
    b.add_p(
        "整臂共有 7 台达妙电机共用一条 CAN 总线：`CAN ID`（配置项 `motor_id`）用于指定接收指令的电机，`Master ID`（配置项 `feedback_id`）用于区分反馈来源。本节使用达妙官方软件 **DMTool** 逐台单机核对或修改电机地址；**若整臂 7 轴均正常在线，可直接跳过本节进入 1.6 节**。"
    )
    b.add_table(
        headers=["安装位置", "电机型号", "CAN ID（十进制）", "Master ID（十进制）"],
        rows=[
            ("J1 基座", "`DM-J4340P`", "`0x01` (1)", "`0x11` (17)"),
            ("J2 肩部", "`DM-J4340P`", "`0x02` (2)", "`0x12` (18)"),
            ("J3 肘部", "`DM-J4340P`", "`0x03` (3)", "`0x13` (19)"),
            ("J4 腕部", "`DM-J4310`", "`0x04` (4)", "`0x14` (20)"),
            ("J5 腕部", "`DM-J4310`", "`0x05` (5)", "`0x15` (21)"),
            ("J6 工具轴", "`DM-J4310`", "`0x06` (6)", "`0x16` (22)"),
            ("J7 夹爪", "`DM-J4310`", "`0x07` (7)", "`0x17` (23)"),
        ],
        col_widths_cm=[3.2, 3.8, 4.6, 5.0],
    )
    b.add_step(
        1,
        "**断电换接 3Pin 单机调试线**：先切断 24 V 电源并可靠托扶臂体（禁止带电插拔），拔下整臂 2Pin CAN 线，用 **3Pin 调试线**将 USB-CAN 转换模块的 `UART` 口直连待查单台电机的调试口（见图 1-7 下左），再接通 24 V 电源并保持电机失能。",
    )
    b.add_step(
        2,
        "**打开 DMTool 并连接串口**：双击桌面 **DMTool** 图标（或运行 `~/.local/opt/DMTool-2.2.4.0/AppRun`）。在左侧“通讯设置”点击**刷新设备**，选择对应端口（如 `ttyACM0-USB2CAN`），波特率选 **`921600`**，点击**打开设备**。",
    )
    b.add_step(
        3,
        "**切至 UART 模式并读取 ID**：确认左侧“USB模式”已切为 **`UART`**（绿色），点击顶部 **`参数设置`** 标签页，点击**读参数**，对照上表核对 **`CAN ID`** 与 **`Master ID`** 两项。",
    )
    b.add_step(
        4,
        "**按需改号并断电复读**：若两项均相符，直接保留原值；若不一致，**仅修改 `CAN ID` 与 `Master ID`**，点击**写参数**后再点一次**读参数**确认（**严禁点击左侧“校准”或“参数辨识”，勿改其他参数**）。随后点击**关闭设备** → 断电 → 重新上电再连接复读，确认新地址已持久保存。",
    )
    b.add_step(
        5,
        "**撤线恢复**：单台核对完毕后关闭 DMTool 并断电，拔掉 3Pin 调试线（如需排查其他轴，重复步骤 1~4），全部完成后接回 **2Pin 整臂 CAN 总线**。",
    )
    b.add_figure("fig_1_3")

    b.add_h2("1.6 机械臂初始化：机械零位校准与复核（MotorBridge Studio）")
    b.add_p(
        "本节使用 **MotorBridge 网关 + MotorBridge Studio 网页工作台**，通过 **2Pin 整臂 CAN 总线**一次性扫描全部 7 台电机并完成机械零位校准或复核。"
    )
    b.add_step(
        1,
        "**确认整臂接线与端口空闲**：确认已接回 **2Pin 整臂 CAN 线**（USB-CAN 模块 H/L 对接分离板 H/L，见图 1-8 下左），关闭正在运行的 ROS 驱动、网页控制台或其他占用串口的程序，接通 24 V 电源（保持电机失能）。",
    )
    b.add_step(
        2,
        "**查串口并启动本机网关**：在终端确认 USB-CAN 模块对应的串口（例如指向 `../../ttyACM0` 即为 `/dev/ttyACM0`），再启动 `motorbridge-gateway` 并保持终端运行（若端口不同请替换 `--serial-port`）：",
    )
    b.add_code(
        "# 1. 查看转换模块对应的实际串口\n"
        "ls -l /dev/serial/by-id/\n\n"
        "# 2. 启动本机 MotorBridge 网关\n"
        "motorbridge-gateway -- \\\n"
        "  --bind 127.0.0.1:9002 \\\n"
        "  --vendor damiao --transport dm-serial \\\n"
        "  --serial-port /dev/ttyACM0 --serial-baud 921600"
    )
    b.add_step(
        3,
        "**浏览器连接工作台并扫描 7 轴**：用 Chrome 打开 `https://motorbridge.github.io/motorbridge-studio/`，右上角切为**中文**，顶部点击**机械臂模式**；在“连接”区确认 WS 地址为 `ws://127.0.0.1:9002` 并点击**连接**（“传输方式”由网关 `--transport dm-serial` 自动同步，旧版若可选则选 `dm-serial`）。连上后在“reBot 机械臂工作台”将“机械臂型号”选为 **`rebot-arm-damiao`**，点击**扫描全部关节**，确认下方 7 张卡片（关节 1~6 + 关节 7 夹爪）全部显示**在线**且地址无冲突。",
    )
    b.add_table(
        headers=["界面状态", "代表什么", "还需确认什么"],
        rows=[
            ("WS 已连接", "浏览器已连上本机 `9002` 网关", "尚不能证明电机通电或总线正常，需继续点扫描"),
            ("电机在线", "总线收到该 ID 电机的回复", "核对 7 台齐全且卡片地址与实物位置一致"),
            ("电机使能", "电机开始输出保持/驱动力矩", "确保臂体支撑可靠、人员撤离运动区"),
        ],
        col_widths_cm=[3.2, 6.2, 7.2],
    )
    b.add_figure("fig_1_4")

    b.add_p(
        "**校零原理**：校零时机械臂**姿态保持不动**，只是将当前编码器角度登记为 `0.000 rad` 的起算点（见图 1-9 第 1 栏）。若在歪斜姿态下误校零，屏幕同样会显示 `0.000 rad`，因此必须先对准机械基准，再决定是否写入。"
    )
    b.add_step(
        4,
        "**手动对齐机械零位基准**：保持电机**失能**并稳妥托扶臂体，对照图 1-9 第 2 栏将 J1–J6 逐轴对齐机械零位基准（大臂与小臂水平折平、腕部摆正），同时确保两片夹指完全闭合且中间无异物。",
    )
    b.add_step(
        5,
        "**区分按钮，决定“写入”还是“仅复核”**：若设备已有有效标定且未拆换电机，**跳过第 6 步**直接做第 7 步；仅在新装臂、换电机或偏差明显超限时执行第 6 步。",
    )
    b.add_table(
        headers=["工作台按钮", "系统执行的动作", "使用时机"],
        rows=[
            ("回机械零位", "下发运动指令，驱动各轴转回已有零点", "未确认零位前**禁止点击**，防止向错误零点高速碰撞"),
            ("全部校零", "把当前 6 轴与夹爪姿态写入并保存为新零点", "仅确需重新标定时点击；纯复核务必跳过"),
            ("刷新状态", "重新读取当前电机的实时位置与状态反馈", "写入校零后与日常核查均须逐轴点击"),
        ],
        col_widths_cm=[3.2, 6.4, 7.0],
    )
    b.add_step(
        6,
        "**执行校零写入（按需）**：再次核对机械对位准确、支撑可靠且双手已撤离运动区，点击**全部使能** → 点击顶部**全部校零**，等待读齐 7 项状态并按提示确认保存（若仅校准单轴，可直接点对应卡片的**单关节置零**）。",
    )
    b.add_step(
        7,
        "**逐轴刷新复核**：保持零位姿态不动，依次点选 7 张关节卡片并点击**刷新状态**，对照下表检查每张卡片的**“位置”**实时反馈（**切勿把右侧目标输入框的 `0.000` 当作实际读数**）：",
    )
    b.add_table(
        headers=["机械基准", "刷新后的“位置”读数", "判定与处理"],
        rows=[
            ("已对齐基准", "接近 `0.000 rad`（如 `-0.008 rad ≈ 0.46°`）", "取绝对值与允许误差比对，满足即复核通过"),
            ("未对齐基准", "显示 `0.000 rad`", "**不通过**：属错误姿态下校零，需重对位再校零"),
            ("已对齐基准", "卡片数值未变化 / 离线", "检查地址与总线通信，恢复在线后再重刷读数"),
        ],
        col_widths_cm=[3.0, 6.4, 7.2],
    )
    b.add_step(
        8,
        "**安全退出与断电复验**：先稳妥托扶臂体 → 点击**全部失能** → 点击**断开**关闭网页连接 → 回到网关终端按 `Ctrl+C` 等进程退出 → 最后切断 24 V 电源。需要严格确认时，重新上电重启网关再做一次步骤 7，确认零点已持久保存。",
    )
    b.add_figure("fig_1_5")
    b.add_note(
        [
            "若已运行 ROS 2 驱动且仅需微调单轴或全轴软件置零，也可在加载工作区环境后（`cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh`）直接调用 `/zekeep/set_zero` 服务（必须显式传入 `confirm: true`）：单轴示例 `ros2 service call /zekeep/set_zero zekeep_msgs/srv/SetZero \"{joint_name: 'joint3', confirm: true}\"`，全 6 轴置零时将 `joint_name` 留空即可。",
        ]
    )

    # =======================================================================
    # Chapter 2
    # =======================================================================
    b.add_h1("2. 无真机仿真体验（MoveIt 2）")
    b.add_p(
        "在正式操控真实机械臂之前，推荐先在无硬件模式下运行 MoveIt 2 仿真环境。"
        "本模式使用虚拟关节控制器，无需连接串口、不会驱动真实电机，非常适合熟悉机械臂运动范围、坐标方向与 MoveIt 规划流程。"
    )

    b.add_h2("2.1 启动 MoveIt 2 仿真环境")
    b.add_note("输入指令时需严格区分大小写，可使用 `Tab` 键补全功能包和 launch 文件名。")
    b.add_step(1, "按 `Ctrl + Alt + T` 打开命令行终端，进入工作区、加载 ROS 环境并启动 MoveIt 2 仿真演示：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 launch zekeep_moveit_config demo.launch.py"
    )
    b.add_p("稍等数秒，系统会自动弹出 RViz 可视化窗口，在中央显示 ZK-EM600 擎栈 六轴机械臂 3D 模型，左侧为 `MotionPlanning` 控制面板。")
    b.add_figure("fig_2_1")

    b.add_h2("2.2 在 RViz 中拖拽规划与执行运动")
    b.add_step(1, "在左侧 `MotionPlanning` 面板中切换到 **Planning** 选项卡，确认 `Planning Group` 为 `arm`。")
    b.add_step(2, "用鼠标拖动机械臂末端的蓝色交互球及红/绿/蓝三色坐标箭头，调整橙色半透明目标机械臂的位姿。")
    b.add_step(3, "也可以直接在 `Goal State` 下拉框中选择预设命名姿态，例如 `ready_pose`（准备位）或 `planning_initial`（初始位）。")
    b.add_step(4, "点击 **Plan** 预览轨迹动画；确认轨迹无干涉后点击 **Execute**（或直接点击 **Plan & Execute**），机械臂模型即按规划路径平滑运动到目标位姿。")
    b.add_step(5, "若想演示夹爪开合，可将 `Planning Group` 切换为 `gripper`，在 `Goal State` 中选择 `open` 或 `closed`，然后点击 **Plan & Execute**。")
    b.add_figure("fig_2_2")
    b.add_step(6, "体验结束后，回到启动终端按下 `Ctrl + C` 即可退出仿真环境。")

    # =======================================================================
    # Chapter 3
    # =======================================================================
    b.add_h1("3. 真机启动、状态查看与基础运动控制")
    b.add_p(
        "本章介绍连接真实 ZK-EM600 擎栈机械臂后的标准开机流程、状态话题检查、安全退出方法，"
        "以及单关节控制、末端位姿控制、夹爪控制和重力补偿 4 个核心示例。"
    )

    b.add_h2("3.1 启动真机驱动与 MoveIt 2")
    b.add_p("在 ROS 2 模式下，机械臂真机运行由**终端 1（真机驱动）**和**终端 2（MoveIt 2 规划与碰撞校验）**协同完成：")
    b.add_step(1, "打开**终端 1**，加载工作区并启动真机驱动（如实际串口不是 `/dev/ttyACM0`，请替换为实测串口）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 launch zekeep_bringup driver.launch.py channel:=/dev/ttyACM0"
    )
    b.add_p("驱动启动后保持终端 1 持续运行。出于安全设计，驱动刚启动时**不会自动使能电机**。")
    b.add_step(2, "新开**终端 2**，加载工作区并启动真机对应的 MoveIt 2 栈：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 launch zekeep_moveit_config hardware.launch.py arm_namespace:=zekeep"
    )
    b.add_p("启动成功后，RViz 中的机械臂模型会自动同步真实机械臂当前的各关节姿态。")
    b.add_figure("fig_3_1")
    b.add_note(
        "驱动在正常退出时需要调用 MoveIt 进行回零路径碰撞校验（`/check_state_validity`），"
        "因此真机使用期间请保持终端 2 运行，结束时先关驱动、再关 MoveIt。"
    )

    b.add_h2("3.2 查看话题与机械臂状态")
    b.add_p("在发送任何运动指令前，建议像调试 ROS 机器人一样，先确认驱动话题与状态反馈是否正常：")
    b.add_step(1, "新开**终端 3**，加载环境并查看 `/zekeep` 命名空间下的活跃话题：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 topic list | grep /zekeep"
    )
    b.add_p("驱动正常运行后会列出 24 个 `/zekeep/*` 话题，按功能分为**状态反馈**、**实时伺服**与**底层电机调试指令**三类：")
    b.add_table(
        headers=["类别", "话题名称", "作用说明"],
        rows=[
            ("整机状态", "`/zekeep/arm_status`", "控制器健康状态、使能标志、控制模式、状态机（如 `IDLE`）与错误码"),
            ("整机状态", "`/zekeep/joint_states`", "6 轴关节角度（rad）/速度/力矩与夹爪行程汇总，供 RViz、MoveIt 与上层应用订阅"),
            ("单轴反馈", "`/zekeep/joints/joint1~6/state`", "J1–J6 各单台关节电机的详细底层实时反馈（位置、速度、力矩等）"),
            ("单轴反馈", "`/zekeep/gripper/state`", "独立夹爪电机的底层实时状态反馈"),
            ("实时伺服", "`/zekeep/servo_joint_trajectory`", "实时单点关节目标流（`JointTrajectory`），供遥操作、手柄等外部控制端连续跟踪"),
            ("底层调试", "`/zekeep/joints/joint1~6/cmd/mit`", "单关节 MIT 阻抗原始指令（直接下发 `pos/vel/kp/kd/tau`），仅限底层调试"),
            ("底层调试", "`/zekeep/joints/joint1~6/cmd/pos_vel`", "单关节位置-速度原始指令（直接下发目标角与速度上限），仅限底层调试"),
            ("底层调试", "`/zekeep/gripper/cmd/mit` · `cmd/pos_vel`", "夹爪对应的 MIT / 位置-速度底层原始调试指令"),
        ],
        col_widths_cm=[2.2, 6.4, 8.0],
    )
    b.add_p("注：带 `/cmd/` 的底层话题不做轨迹规划、逆运动学或碰撞校验，日常控制请优先使用后文的 `MoveTo`、`MoveToPose`、MoveIt 或服务/Action 接口。")
    b.add_step(2, "查看机械臂控制器健康状态与当前状态机（`/zekeep/arm_status`）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 topic echo /zekeep/arm_status --once"
    )
    b.add_p("关键字段含义：`mode` 为底层控制模式（当前默认 `posvel`）；`enabled` 表示电机是否已使能；`state_machine` 为当前状态（空闲时为 `IDLE`）；`error_codes` 正常应为空列表 `[]`。")
    b.add_step(3, "查看 6 轴实时关节角度、速度与力矩反馈（`/zekeep/joint_states`）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 topic echo /zekeep/joint_states --once"
    )
    b.add_p("输出中的 `name` 与 `position` 按下标一一对应，包含 `joint1` ~ `joint6`（单位 `rad`），若启用了夹爪还会在末尾显示 `gripper_joint` 与 `right_joint`（单指行程，单位 `m`）。")
    b.add_figure("fig_3_2")
    b.add_note("如需查看单个关节的详细电机状态，可在已加载工作区环境的终端执行 `ros2 topic echo /zekeep/joints/joint1/state --once`；查看夹爪电机状态可执行 `ros2 topic echo /zekeep/gripper/state --once`。")

    b.add_h2("3.3 使能、停止与正常安全退出流程")
    b.add_h3("1. 使能机械臂")
    b.add_p("确认机械臂周围安全后，在终端 3 调用使能服务：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 service call /zekeep/enable std_srvs/srv/Trigger '{}'"
    )
    b.add_p("再次执行 `ros2 topic echo /zekeep/arm_status --once`，确认 `enabled: true` 且 `error_codes: []`，此时机械臂各个电机指示灯由红转绿，进入位置保持状态，准备接收运动命令。")
    b.add_figure("fig_3_2b")

    b.add_h3("2. 回到准备位与安全回零")
    b.add_p("日常演示时，可随时通过以下两条服务指令让机械臂经 MoveIt 碰撞校验后平滑回到准备位或安全零位：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n\n"
        "# 回到配置好的准备位 ready_pose（不改变夹爪状态）\n"
        "ros2 service call /zekeep/return_ready std_srvs/srv/Trigger '{}'\n\n"
        "# 闭合夹爪并沿安全路径回到零位\n"
        "ros2 service call /zekeep/safe_home std_srvs/srv/Trigger '{}'"
    )

    b.add_h3("3. 异常停止（保持位置）")
    b.add_p("运动过程中如需立即中止动作，可在终端 3 执行停止服务：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 service call /zekeep/stop std_srvs/srv/Trigger '{}'"
    )
    b.add_note(
        [
            "`/zekeep/stop` 会立即中断当前轨迹或示教，并**保持电机力矩锁定在当前位置**，不会让机械臂下落。",
            "请勿把 `/zekeep/disable` 当作普通暂停命令——失能会瞬间释放电机保持力矩，调用 `/zekeep/disable` 前务必先用手或支架稳固托住机械臂。",
        ],
        kind="warn",
        title="⚠ 安全提示：stop 与 disable 的区别",
    )

    b.add_h3("4. 正常关机顺序")
    b.add_step(1, "确认机械臂与回零路径周围无障碍物。")
    b.add_step(2, "在**终端 1（驱动）**按下 `Ctrl + C`，等待驱动自动完成 MoveIt 碰撞校验、返回 `safe_home`、失能并安全断开。")
    b.add_step(3, "待终端 1 完全退出后，再到**终端 2（MoveIt）**按下 `Ctrl + C` 关闭 MoveIt。")

    b.add_h2("3.4 单关节运动控制示例（MoveTo）")
    b.add_p("`zekeepcontroller` 内置了 `MoveTo` 命令行示例，支持**单关节绝对角度控制**和**六轴联动目标控制**（单位均为弧度 `rad`）。")
    b.add_step(1, "先读取当前各关节角度，记下要测试关节（例如 `joint1`）的当前值 `q0`：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 topic echo /zekeep/joint_states --once"
    )
    b.add_step(2, "初次测试建议在 `q0` 基础上小幅增减 `0.05 ~ 0.15 rad`（约 3° ~ 8.6°），并设置较充裕的运动时长（如 `3 s`）。例如当前 `joint1` 为 `0.00 rad`，控制其转到 `0.10 rad`：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 run zekeepcontroller MoveTo \\\n"
        "  --joint joint1 \\\n"
        "  --position 0.10 \\\n"
        "  --duration 3"
    )
    b.add_p("运行过程中终端会每隔 0.5 秒打印当前反馈角度 `actual=...`，到位后末尾显示 `error_code=0` 表示执行成功。")
    b.add_figure("fig_3_3")
    b.add_step(3, "将 `joint1` 返回初始角度 `0.00 rad`：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 run zekeepcontroller MoveTo \\\n"
        "  --joint joint1 \\\n"
        "  --position 0.00 \\\n"
        "  --duration 3"
    )
    b.add_step(4, "也可以一次性传入 6 个关节的绝对目标角度（按 `joint1` 到 `joint6` 顺序），例如平滑移动到准备位附近：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 run zekeepcontroller MoveTo 0.0 0.70 0.70 -0.61 0.0 0.0 --duration 4"
    )
    b.add_note(
        [
            "`MoveTo` 发送的是**绝对目标角度**而非相对增量。设置 `--position` 前务必核对第 1.1 节的关节限位（特别是 `joint2` 和 `joint3` 为 `0.00 ~ 3.70 rad`，不可输入负值）。",
            "若提示 `trajectory exceeds configured joint velocity limits`，增大 `--duration`（如改为 `5`）即可。",
        ]
    )

    b.add_h2("3.5 末端位姿控制示例（MoveToPose）")
    b.add_p("除了直接控制关节角度，还可以指定末端在基坐标系 `base_link` 下的三维位置 `(x, y, z)`（单位：米）与四元数姿态 `(qx, qy, qz, qw)`，由控制器自动完成逆运动学（IK）求解并规划轨迹。")
    b.add_step(1, "正式运动前，推荐先加 `--ik-only` 做只读 IK 预检查（底层调用 `/zekeep/move_to_pose_ik`，只返回关节解，不会触发运动）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 run zekeepcontroller MoveToPose --ik-only \\\n"
        "  --x 0.30 --y 0.00 --z 0.30 \\\n"
        "  --qx 0.5 --qy 0.5 --qz 0.5 --qw 0.5"
    )
    b.add_p("若返回 `success=True message=IK solution ready` 及 6 维关节角 `q_solution=[0.00, 1.40, 0.78, 0.62, 0.00, 0.00]`，说明该末端位姿可达。")
    b.add_step(2, "去掉 `--ik-only` 运行 `MoveToPose`，让机械臂平滑运动到指定末端位姿：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 run zekeepcontroller MoveToPose \\\n"
        "  --x 0.30 --y 0.00 --z 0.30 \\\n"
        "  --qx 0.5 --qy 0.5 --qz 0.5 --qw 0.5 \\\n"
        "  --duration 3.0"
    )
    b.add_p("到位后终端打印 `success=True message=move_to_traj accepted` 及最终关节读数，RViz 中模型同步运动至目标位姿。")
    b.add_figure("fig_3_4")
    b.add_note("也可以直接用 `ros2 action send_goal /zekeep/move_to_pose zekeep_msgs/action/MoveToPose ...` 调用该 Action，完整字段详见附录接口速查表。")

    b.add_h2("3.6 夹爪开合与力矩抓取控制")
    b.add_p("ZK-EM600 擎栈夹爪支持**位置开合控制**与**力矩闭合抓取**两种方式，既可通过服务/Action 单次调用，也可通过交互程序 `GripperControl` 测试。")
    b.add_h3("方式一：通过 ROS 服务与 Action 控制（推荐）")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n\n"
        "# 1. 打开夹爪到默认最大位置（position=0.0 表示采用配置默认打开位）\n"
        "ros2 service call /zekeep/gripper/open zekeep_msgs/srv/GripperCommand \"{position: 0.0, timeout: 3.0}\"\n\n"
        "# 2. 闭合夹爪到默认闭合位置\n"
        "ros2 service call /zekeep/gripper/close zekeep_msgs/srv/GripperCommand \"{position: 0.0, timeout: 3.0}\"\n\n"
        "# 3. 设置夹爪到指定电机角度（示例：0.65 rad，范围 0.00 ~ 1.30 rad）\n"
        "ros2 service call /zekeep/gripper/set zekeep_msgs/srv/SetGripper \"{position: 0.65, max_effort: 0.0}\"\n\n"
        "# 4. 力矩闭合抓取（自动检测接触物体并保持夹持力矩，三个 0.0 表示使用默认参数）\n"
        "ros2 action send_goal /zekeep/gripper/grasp zekeep_msgs/action/GripperGrasp \\\n"
        "  \"{closing_torque: 0.0, hold_torque: 0.0, timeout: 0.0}\""
    )
    b.add_p("力矩抓取成功后，Action 结果中的 `object_detected` 会返回 `true`，夹爪会持续以保持力矩（默认 `0.30 N·m`）夹紧物体，直到调用 `open` 打开释放。")

    b.add_h3("方式二：交互式夹爪测试示例（GripperControl）")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 run zekeepcontroller GripperControl"
    )
    b.add_p("进入 `gripper>` 提示符后，输入 `o` 打开夹爪、输入 `c` 闭合夹爪、输入 `q` 退出。")
    b.add_note("输入 `q` 只退出交互程序。驱动继续运行，夹爪开合目标和整臂使能状态保持退出前的设置。")

    b.add_h2("3.7 重力补偿体验")
    b.add_p("重力补偿模式利用动力学模型实时计算并抵消机械臂自重，开启后可用手轻柔拖动机械臂到任意位置，松手后机械臂保持柔顺悬停。")
    b.add_step(1, "在机械臂已使能且手扶机械臂的情况下，调用启动服务：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 service call /zekeep/gravity_compensation/start std_srvs/srv/Trigger '{}'"
    )
    b.add_step(2, "待柔顺过渡完成（约 0.5 秒），即可用手轻推机械臂体验零重力拖动。随时可查询当前是否处于重力补偿状态：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 service call /zekeep/gravity_compensation/status std_srvs/srv/Trigger '{}'"
    )
    b.add_step(3, "体验结束后，停止重力补偿并自动恢复正常位置保持模式：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 service call /zekeep/gravity_compensation/stop std_srvs/srv/Trigger '{}'"
    )
    b.add_figure("fig_3_5")
    b.add_note("仓库也提供了一键示例脚本，可在加载工作区环境后（`cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh`）执行 `ros2 run zekeepcontroller GravityCompensation`，运行后直接进入重力补偿，按 `Ctrl + C` 自动回零并失能（需保持 MoveIt 运行）。")

    b.add_h2("3.8 运动速度、夹爪力度与重力补偿手感调节")
    b.add_p("真机的各轴限速、夹爪开合快慢与夹持力矩、以及重力补偿拖动时的柔顺阻尼手感，均集中配置在 `src/zekeep_bringup/config/zekeep_hardware.yaml` 中。")
    b.add_step(1, "用 VS Code 打开硬件配置文件：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "code src/zekeep_bringup/config/zekeep_hardware.yaml"
    )
    b.add_step(2, "按需要微调对应参数段（每次建议小幅递增或递减，切勿一次性大幅改大增益）：")
    b.add_code(
        "# 1. 夹爪速度、张开行程与力矩抓取力度\n"
        "joint_calibration:\n"
        "  gripper:\n"
        "    max_velocity: 0.575            # 夹爪开合速度上限 (rad/s)，全行程约 2.26 s\n"
        "gripper:\n"
        "  position_limits: { open: 1.30, close: 0.0 }\n"
        "  grasp:\n"
        "    closing_torque: 1.0            # 闭合夹取力矩 (N·m)\n"
        "    hold_torque: 0.30              # 夹住物体后的持续保持力矩 (N·m)\n"
        "    contact_torque: 0.10           # 判定碰到物体的力矩阈值 (N·m)\n\n"
        "# 2. 机械臂控制速度与刚度阻尼\n"
        "control:\n"
        "  arm_control_mode: posvel         # 可选 posvel 或 mit\n"
        "  mit_kp: [160.0, 240.0, 240.0, 54.0, 54.0, 54.0]  # MIT 刚度\n"
        "  mit_kd: [5.0, 5.0, 5.0, 2.0, 2.0, 2.0]           # MIT 阻尼（抑终点回弹）\n"
        "  pos_vel:\n"
        "    joint1: { ..., vlim: 1.0 }     # POS_VEL 模式单轴速度上限 (rad/s)\n\n"
        "# 3. 重力补偿拖动“手感”\n"
        "gravity_compensation:\n"
        "  tau_scale: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]        # 各轴重力补偿倍率\n"
        "  kp: [1.5, 1.5, 1.5, 1.0, 1.0, 1.0]               # 各轴拖动柔顺位置刚度\n"
        "  kd: 1.0                          # 拖动阻尼（越大越稳重，越小越轻飘）\n"
        "  transition_duration: 0.5         # 切入重补的柔和过渡时长 (s)"
    )
    b.add_figure("fig_3_6")
    b.add_table(
        headers=["调节目标", "对应参数", "默认值", "调优方向参考"],
        rows=[
            ("机械臂运动快慢", "`pos_vel.<joint>.vlim` / `max_velocity`", "`1.0` / `1.5`", "调小更慢更稳；调大动作更快（需在安全限速内）"),
            ("到位紧度与防抖", "`mit_kp` / `mit_kd`", "见上 YAML", "`kp` 越大定位越硬；到位若有轻微回弹可适当增大 `kd`"),
            ("夹爪开合快慢", "`joint_calibration.gripper.max_velocity`", "`0.575`", "增大加快开合，减小更柔和"),
            ("夹持力度（软/重物）", "`gripper.grasp.closing_torque` / `hold_torque`", "`1.0` / `0.30`", "抓纸杯等软物调小；抓重物调大（不超过 `max_torque: 1.5`）"),
            ("拖动轻重手感", "`gravity_compensation.kd` / `kp`", "`1.0` / 6 轴数组（见上）", "`kd` 越小拖动越轻飘、越大越稳重；`kp` 可按轴微调（J1–J3 默认 `1.5`，J4–J6 默认 `1.0`）"),
            ("松手防下坠/上飘", "`gravity_compensation.tau_scale`", "全 `1.0`", "松手微微下沉则对应轴加 `0.02~0.05`；微微上飘则减小"),
        ],
        col_widths_cm=[3.2, 5.2, 2.2, 6.0],
    )
    b.add_step(3, "保存配置后，重新编译 `zekeep_bringup` 并重启终端 1 真机驱动使新参数生效：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "colcon build --packages-select zekeep_bringup"
    )
    b.add_note("修改增益或力矩参数后，首次上电请在手扶机械臂或低速小幅测试条件下验证，确认无异常抖动后再正常使用。")

    # =======================================================================
    # Chapter 4
    # =======================================================================
    b.add_h1("4. 拖动示教与轨迹复现")
    b.add_p(
        "`zekeep_teach` 提供了基于重力补偿的终端拖动示教工具 `teach_replay`，"
        "支持人工手动拖动机械臂记录**离散关键点**或**连续运动轨迹**，并按原始录制节奏进行三次 Hermite 平滑复现。"
    )

    b.add_h2("4.1 启动终端示教程序")
    b.add_step(1, "按第 3.1 节先在终端 1 启动真机驱动 `driver.launch.py`，在终端 2 启动 MoveIt `hardware.launch.py`。")
    b.add_step(2, "打开**终端 3**，加载环境并启动 `teach_replay`：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 run zekeep_teach teach_replay"
    )
    b.add_p("示教程序通过 ROS 接口与控制器通信，不会另开串口；默认命名空间为 `zekeep`，可使用 `--help` 查看所有可选参数。")

    b.add_h2("4.2 离散点示教、连续录制与平滑复现")
    b.add_p("在 `teach_replay` 终端窗口内，直接按键盘单键即可完成示教、录制、复现与保存操作：")
    b.add_table(
        headers=["快捷键", "功能说明"],
        rows=[
            ("`T`", "进入重力补偿拖动模式（可开始用手轻柔拖动机械臂）"),
            ("`空格键`", "记录当前位置为一个**离散示教点**"),
            ("`U`", "撤销刚刚记录的最后一个离散点"),
            ("`C`", "开始 / 停止**连续轨迹录制**（若已有轨迹会先提示确认是否覆盖）"),
            ("`1`", "按顺序平滑复现已记录的**离散点**"),
            ("`2`", "按录制时的快慢节奏与停顿，平滑复现**连续轨迹**"),
            ("`S`", "将当前示教会话保存为本地文件"),
            ("`Q`", "请求安全退出、回安全零位并失能（回放过程中也随时可按 `Q` 中止）"),
        ],
        col_widths_cm=[3.0, 13.6],
    )
    b.add_p("**典型示教操作流程：**")
    b.add_step(1, "扶稳机械臂，按下 `T` 进入重力补偿拖动模式。")
    b.add_step(2, "若使用**离散点示教**：依次将机械臂拖动到目标点 A、B、C，每到一处停稳后按一次 `空格键` 记录。")
    b.add_step(3, "若使用**连续轨迹示教**：拖动到起点后按 `C` 开始录制，平滑移动整条路径后再次按 `C` 结束录制。")
    b.add_step(4, "双手离开机械臂运动范围，按 `1` 复现离散点或按 `2` 复现连续轨迹；终端会显示录制时长与回放时长。")
    b.add_step(5, "确认满意后按 `S` 保存轨迹；结束后按 `Q` 安全退出，再按顺序关闭驱动和 MoveIt。")
    b.add_figure("fig_4_1")
    b.add_note(
        [
            "连续回放内置 `0.05 s` 离线平滑与 `1.0 rad/s` 速度上限，若某段拖动过快会自动按比例统一放慢整条轨迹以保证平稳运行。",
            "复现进行期间键盘仅响应 `Q` 键；退出回零期间请勿提前关闭 MoveIt。",
        ]
    )

    b.add_h2("4.3 示教回放速度与平滑参数调整")
    b.add_p("如需调整连续回放的快慢、平滑程度或离散点回放速度，可按以下步骤修改示教配置文件 `src/zekeep_teach/config/default.yaml`：")
    b.add_step(1, "用 VS Code（或 `vim`）打开示教配置文件 `src/zekeep_teach/config/default.yaml`：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "code src/zekeep_teach/config/default.yaml"
    )
    b.add_step(2, "在 `teaching:` 节点下按需修改以下核心回放参数：")
    b.add_code(
        "teaching:\n"
        "  replay_max_velocity_rad_s: 0.15            # 回轨迹起点与离散点回放速度上限，rad/s\n"
        "  replay_use_recorded_timing: true           # true 按录制节奏回放；false 按低速重计时\n"
        "  recorded_replay_max_velocity_rad_s: 1.0    # 连续回放速度上限，rad/s\n"
        "  replay_max_acceleration_rad_s2: 10.0       # 连续回放加速度上限，rad/s²\n"
        "  replay_smoothing_time_s: 0.05              # 离线平滑时间窗，s（0 表示关闭平滑）\n"
        "  replay_max_smoothing_deviation_rad: 0.01   # 平滑允许的最大关节角偏移，rad"
    )
    b.add_figure("fig_4_2")
    b.add_table(
        headers=["参数名", "默认值", "调整用途"],
        rows=[
            ("`recorded_replay_max_velocity_rad_s`", "`1.0`", "调整**连续轨迹回放**的快慢上限（`rad/s`）"),
            ("`replay_max_acceleration_rad_s2`", "`10.0`", "调整连续轨迹回放的加速度上限（`rad/s²`）"),
            ("`replay_smoothing_time_s`", "`0.05`", "调整离线平滑时间窗（`s`），越大越圆滑，`0` 为关闭"),
            ("`replay_max_smoothing_deviation_rad`", "`0.01`", "限制平滑对采样点产生的最大关节角偏移（`rad`）"),
            ("`replay_max_velocity_rad_s`", "`0.15`", "调整**回到起点**和**离散点回放**的速度上限（`rad/s`）"),
        ],
        col_widths_cm=[6.2, 2.2, 8.2],
    )
    b.add_step(3, "保存退出后，在 `~/Desktop/Zekeeparm` 下直接通过 `--config` 指定源码配置启动测试，**无需重新编译**：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 run zekeep_teach teach_replay --config src/zekeep_teach/config/default.yaml"
    )
    b.add_step(4, "如果希望以后省略 `--config` 也默认使用新参数，编译更新安装目录即可：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "colcon build --packages-select zekeep_teach"
    )
    b.add_note("正在运行的示教程序不会实时读取修改后的配置文件，需先退出并在下次启动 `teach_replay` 时生效。")

    # =======================================================================
    # Chapter 5
    # =======================================================================
    b.add_h1("5. Web 上位机控制台")
    b.add_p(
        "ZK-EM600 擎栈提供统一的一键式浏览器 3D 上位机控制台。无需分多终端、无需切换启动版本，一条命令即可自动拉起"
        "网页 3D 界面、rosbridge、真机驱动、MoveIt 2、视觉抓取（YOLO + GraspNet）与 AI 文本控制全部服务。"
    )

    b.add_h2("5.1 一键启动网页控制台")
    b.add_step(1, "先关闭之前单独打开的驱动、MoveIt 或相机预览终端（避免端口或串口冲突）。")
    b.add_step(2, "打开一个终端，直接运行统一启动脚本（无需附加参数）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "./tools/start_web.sh"
    )
    b.add_p("若实际 USB-CAN 串口不是默认配置，可追加 `--channel /dev/ttyACM1` 指定串口。")
    b.add_step(3, "稍等视觉模型与服务加载完成，打开本机浏览器（推荐 Chrome / Edge）访问：")
    b.add_code("http://127.0.0.1:3001")
    b.add_p("页面默认连接本机 ROS 桥接地址 `ws://127.0.0.1:9090`。连接成功后，3D 视图中的主模型会实时同步 `/zekeep/joint_states` 反馈姿态。")
    b.add_figure("fig_5_1")
    b.add_note(
        [
            "启动脚本会自动隔离 ROS 与视觉 Python 环境；启动后**不会自动使能电机**，所有运动均需在网页内手动确认。",
            "如需使用网页内的 **“LLM / MCP 文本控制”**，请先按 **第 8.1 节** 在 `tools/environment.sh` 中填入自己的 DeepSeek `ZKEEP_LLM_API_KEY` 再启动。",
            "结束使用时，在启动终端按一次 `Ctrl + C`，脚本会自动先让真机驱动完成 MoveIt 回零退出，再依次关闭 MoveIt、视觉与网页服务。",
        ]
    )

    b.add_h2("5.2 网页控制、Pose 预览、示教与 AI 视觉抓取")
    b.add_p("网页默认处于**只读安全状态**，操作真机运动按以下流程进行：")
    b.add_step(1, "确认左侧状态栏显示 ROS 已连接、网页 3D 模型姿态与真机实际姿态一致。")
    b.add_step(2, "勾选 **“允许网页向真实机械臂发控制”**（前端控制锁），再点击 **“使能”** 按钮使能机械臂。")
    b.add_step(3, "**姿态预设与关节微调**：可选择 `零位` / `Ready` 预设姿态预览后再点击 **“执行到所选姿态”**，或拖动 6 轴滑块与夹爪开口滑块（总开口 `0–62 mm`）微调目标位置。")
    b.add_step(4, "**末端 Pose 预览与 IK 运动**：点击 **“获取当前 Pose”** 读取当前 `base_link` 坐标（米），修改 `X / Y / Z`（范围 `X/Y: -0.65 ~ 0.65 m`、`Z: 0 ~ 0.74 m`）与时长后，先点 **“预览目标”** 查看目标小球与半透明虚影动画；确认可达无红球告警后，再点击 **“IK 运动”** 发送真机执行。")
    b.add_step(5, "**网页示教与实机示教**：在可折叠示教面板中可记录多段轨迹点并回放；重新录制实机示教前先点击 **“清除本次记录”**。")
    b.add_step(6, "**AI 文本控制与视觉抓取**：切至 `Ready` 姿态并保持机械臂静止，在 **“LLM / MCP 文本控制”** 面板输入自然语言指令（如 `当前桌上有什么`、`抓取红色物块`、`仅夹取红块，不放置`、`放置已夹住的物体`），核对计划并勾选现场监督后点击 **“确认执行计划”**。")
    b.add_step(7, "需要立即停下时，点击界面醒目的 **“停止并保持”** 按钮（底层调用 `/zekeep/stop` 并取消当前任务）。")
    b.add_figure("fig_5_2")
    b.add_note("网页普通控制默认将关节速度限制在 `0.30 rad/s`，轨迹时长会自动按最大位移和速度上限安全延长。")

    # =======================================================================
    # Chapter 6
    # =======================================================================
    b.add_h1("6. 主从遥操作臂控制")
    b.add_p(
        "`zekeep_teleop` 通过 LeRobot 将七轴舵机主臂（含夹爪）的动作以 **50 Hz** 实时映射到 ZK-EM600 擎栈从臂，"
        "实现直观、低延迟的同构主从遥操作。该模块使用独立的 `lerobot` Python 环境，**无需启动 ROS 驱动或 MoveIt**。"
    )
    b.add_note(
        "主从遥操作会直接占用达妙 USB-CAN 串口，启动前**必须先关闭所有 ROS 真机驱动（`driver.launch.py` / `start_web.sh`）及其他占用串口的程序**。",
        kind="warn",
        title="⚠ 运行前注意：与 ROS 驱动互斥",
    )

    b.add_h2("6.1 硬件连接、串口识别与主臂通信检查")
    b.add_step(1, "参照下图将七轴舵机主臂（经 `ZLink V1.0.3` 转接板，串口波特率 `115200`）与 ZK-EM600 擎栈从臂的达妙 USB-CAN 驱动板分别接入 Ubuntu 主机 USB 接口，并分别为两台设备接通 `12V 2A`（主臂）与 `24V`（从臂）直流电源。")
    b.add_figure("fig_6_wire")
    b.add_step(2, "在终端查看系统识别到的主臂与从臂端口，确认无其他进程占用：")
    b.add_code(
        "ls -l /dev/ttyUSB* /dev/ttyACM* /dev/serial/by-id/ 2>/dev/null\n"
        "fuser -v /dev/ttyUSB0 /dev/ttyACM0"
    )
    b.add_p("根据实际识别结果核对配置文件 `src/zekeep_teleop/configs/zhongling_b601_teleop.yaml` 中的端口（长期部署建议将从臂 `robot.port` 设为 `/dev/serial/by-id/...` 稳定路径）：")
    b.add_code(
        "robot:\n"
        "  port: /dev/ttyACM0   # 或 /dev/serial/by-id/... 实际从臂端口\n"
        "teleop:\n"
        "  port: /dev/ttyUSB0   # 实际主臂串口"
    )
    b.add_step(3, "此时先不要使能从臂。将主臂摆放到标准机械零位，使用只读工具检查主臂舵机 `001 ~ 007` 是否全部正常响应：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "bash tools/env.sh teleop python src/zekeep_teleop/tools/servo_probe.py \\\n"
        "  --port /dev/ttyUSB0 --start 1 --end 7"
    )
    b.add_figure("fig_6_1")
    b.add_p("主臂舵机 ID 与从臂 CAN ID 一一对应（遥操作模块采用独立角度制标定）：")
    b.add_table(
        headers=["主臂舵机 ID", "关节名称", "从臂 CAN ID", "程序动作范围（度）"],
        rows=[
            ("`001`", "`shoulder_pan`（J1）", "`001`", "`-149.54° ~ +149.54°`"),
            ("`002`", "`shoulder_lift`（J2）", "`002`", "`-211.99° ~ 0°`"),
            ("`003`", "`elbow_flex`（J3）", "`003`", "`-211.99° ~ 0°`"),
            ("`004`", "`wrist_flex`（J4）", "`004`", "`-89.95° ~ +89.95°`"),
            ("`005`", "`wrist_yaw`（J5）", "`005`", "`-89.95° ~ +89.95°`"),
            ("`006`", "`wrist_roll`（J6）", "`006`", "`-89.95° ~ +89.95°`"),
            ("`007`", "`gripper`（夹爪）", "`007`", "`0° ~ 74.48°`（从臂侧反向）"),
        ],
        col_widths_cm=[3.0, 5.2, 3.0, 5.4],
    )

    b.add_h2("6.2 启动实时主从遥操作")
    b.add_step(1, "确认主臂保持在标准机械零位（舵机 `002`、`003` 需接近 PWM `2400 ± 60`），确认从臂周围无人员与障碍物。")
    b.add_step(2, "在终端运行主从遥操作主入口（首次测试请手扶从臂附近，先小幅单轴试动确认方向与限位）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "# tools/env.sh teleop 会自动进入 lerobot 环境并隔离 ROS 变量，无需手动 conda activate\n"
        "bash tools/env.sh teleop zhongling-teleoperate \\\n"
        "  --config_path=src/zekeep_teleop/configs/zhongling_b601_teleop.yaml"
    )
    b.add_p("启动成功后，程序会自动采集当前主臂启动姿态作为本次会话零位，终端打印以下正常状态日志：")
    b.add_code(
        "ZhonglingLeader captured startup pose as session zero\n"
        "ZhonglingLeader connected on /dev/ttyUSB0 @ 115200\n"
        "SeeedB601DMFollower connected\n"
        "Teleop: 49.x Hz ... target 50 Hz"
    )
    b.add_figure("fig_6_2")
    b.add_step(3, "平稳移动主臂各关节与主臂夹爪，从臂即以 50 Hz 同步跟随动作。")
    b.add_step(4, "**安全退出**：先将从臂带回安全支撑姿态并用手托稳从臂，再在终端按下 `Ctrl + C`。程序会先断开从臂并释放电机力矩，随后关闭主臂串口。")
    b.add_note(
        [
            "主臂目标默认开启 `40 ms` 一阶平滑（`smoothing_time_constant_s: 0.04`）以抑制抖动，可在下方第 6.3 节按需调节。",
            "若需要监控单个主臂舵机实时 PWM，可运行 `cd ~/Desktop/Zekeeparm && bash tools/env.sh teleop zhongling-tune --config-path=src/zekeep_teleop/configs/zhongling_b601_teleop.yaml --servo-id=3 --monitor`。",
        ]
    )

    b.add_h2("6.3 遥操作跟随速度与跟手度调节")
    b.add_p("如需调整从臂跟随快慢、平滑抑抖程度（“跟手度”与“丝滑度”的平衡）或单步幅度保护，可直接编辑 `src/zekeep_teleop/configs/zhongling_b601_teleop.yaml`：")
    b.add_step(1, "用 VS Code 打开主从遥操作配置文件：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "code src/zekeep_teleop/configs/zhongling_b601_teleop.yaml"
    )
    b.add_step(2, "重点关注以下速度与手感相关参数：")
    b.add_code(
        "robot:\n"
        "  pos_vel_velocity: [60, 60, 60, 90, 90, 90, 120]  # 从臂 7 轴运动速度上限（J1~J6, 夹爪）\n\n"
        "teleop:\n"
        "  smoothing_time_constant_s: 0.04   # 一阶低通平滑时间常数 (s)，0 表示关闭平滑\n"
        "  max_step_deg: 12.0                # 单周期最大允许角度步进 (°)\n"
        "  max_velocity_deg_s: 360.0         # 主臂目标最大角速度限幅 (°/s)\n\n"
        "fps: 50                             # 主从控制循环频率 (Hz)"
    )
    b.add_figure("fig_6_3")
    b.add_table(
        headers=["调节目标", "对应参数", "默认值", "手感与效果说明"],
        rows=[
            ("跟手度 vs 丝滑防抖", "`teleop.smoothing_time_constant_s`", "`0.04`", "调小（如 `0.02` 或 `0`）更跟手、延迟最低；调大（`0.06~0.08`）更稳更抑手抖"),
            ("从臂各轴跟随快慢", "`robot.pos_vel_velocity`", "`[60..120]`", "新手低速练习可整体调小（如减半）；熟练后恢复默认提速"),
            ("防猛甩限幅保护", "`teleop.max_step_deg` / `max_velocity_deg_s`", "`12.0` / `360.0`", "限制单次最大跳变与角速度，调小可进一步抑制突冲"),
            ("控制刷新频率", "`fps`", "`50`", "保持 `50 Hz` 即可兼顾流畅与通信稳定"),
        ],
        col_widths_cm=[3.2, 5.2, 2.2, 6.0],
    )
    b.add_step(3, "保存文件后**无需重新编译**，直接重新运行第 6.2 节的 `zhongling-teleoperate` 命令即可生效。")

    # =======================================================================
    # Chapter 7
    # =======================================================================
    b.add_h1("7. 视觉应用与标定指南")
    b.add_p(
        "本章涵盖腕部 RGB-D 相机画面预览、直接 SDK 鼠标点选/连续抓取，"
        "以及出厂标定异常时的校准参考（网页一体化视觉抓取入口见第 5 章）。"
    )

    b.add_h2("7.1 相机画面预览")
    b.add_p("运行视觉功能前，可先打开相机预览窗口，确认奥比中光 RGB-D 相机画面与深度图正常：")
    b.add_step(1, "确认没有其他程序正在占用相机，在终端运行预览脚本：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "bash tools/env.sh vision python src/zekeep_grasp/scripts/camera_preview.py"
    )
    b.add_step(2, "预览窗口弹出后，按键盘 `D` 键可切换显示深度伪彩图，按 `Q` 或 `Esc` 键关闭预览窗口。")
    b.add_figure("fig_7_1")

    b.add_h2("7.2 直接 SDK 鼠标点选与连续抓取")
    b.add_p(
        "`zekeep_grasp` 提供两款交互直观的桌面视觉抓取脚本："
        "**鼠标点选抓取（`click_grasp.py`）**与**同类目标连续抓取（`continuous_grasp.py`）**。"
    )
    b.add_note(
        "直接 SDK 抓取脚本会直接连接底层 USB-CAN 串口，启动前**必须先关闭所有 ROS 驱动（`driver.launch.py` / `start_web.sh`）与其他相机程序**。",
        kind="warn",
        title="⚠ 运行前注意：与 ROS 驱动互斥",
    )
    b.add_h3("1. 鼠标点选抓取（指哪抓哪）")
    b.add_step(1, "在终端进入 `zekeep_grasp` 目录并启动鼠标点选抓取：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "bash tools/env.sh vision python src/zekeep_grasp/scripts/click_grasp.py"
    )
    b.add_step(2, "启动后机械臂会自动移动到准备位并弹出识别画面。用**鼠标左键**点击画面中任意已识别的物体，机械臂即自动抓取并放置到对应区域。")
    b.add_step(3, "每轮完成后画面停留显示结果，点击**鼠标右键**或按 `R` 键刷新实时画面继续下一轮；按 `Q` 或 `Esc` 键回零并安全退出。")

    b.add_h3("2. 同类目标连续抓取")
    b.add_p("可指定颜色或类别，让机械臂依次抓取桌面上识别到的全部同类方块（红/蓝/绿方块会自动分拣到对应放置点）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n\n"
        "# 连续抓取桌面上所有红色方块\n"
        "bash tools/env.sh vision python src/zekeep_grasp/scripts/continuous_grasp.py --target-class \"red cube\"\n\n"
        "# 连续抓取桌面上识别到的所有颜色方块\n"
        "bash tools/env.sh vision python src/zekeep_grasp/scripts/continuous_grasp.py --target-class cube"
    )
    b.add_figure("fig_7_2")

    b.add_h2("7.3 视觉抓取速度、高度与分类放置调节")
    b.add_p("视觉抓取的运动节拍、预抓/抬升安全高度、YOLO 识别类别灵敏度以及红/蓝/绿分类放置点，均在 `src/zekeep_grasp/config/default.yaml` 中统一管理。")
    b.add_step(1, "用 VS Code 打开视觉抓取配置文件：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "code src/zekeep_grasp/config/default.yaml"
    )
    b.add_step(2, "按实际桌面场景修改对应参数（以下为常用调节项）：")
    b.add_code(
        "detection:\n"
        "  conf_threshold: 0.3             # 检测置信度阈值（漏检调小、误检调大）\n\n"
        "yolo:\n"
        "  custom_classes:                 # 支持开放词汇增删待抓物体名称\n"
        "    - \"red block\"\n"
        "    - \"blue block\"\n"
        "    - \"green block\"\n"
        "    - \"purple block\"\n\n"
        "official_sdk:\n"
        "  segment_duration_s: 2.67        # 抓取段默认运动时长 (s)，越小越快\n"
        "  transit_duration_s: 1.67        # 过渡搬运段默认时长 (s)\n\n"
        "place:\n"
        "  pre_grasp_wait_s: 1.0           # 闭爪前/抓后/放前停顿稳姿时间 (s)\n"
        "  joint_duration_s: 2.67          # 移至放置点运动时长 (s)\n"
        "  return_ready_after_release: true\n"
        "  named_joint_targets_rad:        # 各颜色放置点的 6 轴关节角 (rad)\n"
        "    red_place:   [...]\n"
        "    blue_place:  [...]\n"
        "    green_place: [...]\n\n"
        "grasp_pipeline:\n"
        "  grasp:\n"
        "    pregrasp_offset_m: 0.080      # 预抓点在目标正上方的抬高量 (m)\n"
        "    retreat_offset_m: 0.080       # 抓起后的垂直抬升高度 (m)\n\n"
        "safety:\n"
        "  table_z_m: 0.0                  # 桌面基准 Z 高度 (m)\n"
        "  table_clearance_m: 0.005        # 夹爪距桌面最小安全余量 (m)"
    )
    b.add_figure("fig_7_3")
    b.add_table(
        headers=["调节目标", "对应参数", "默认值", "调优方向参考"],
        rows=[
            ("整体抓放快慢", "`segment_duration_s` / `transit_duration_s` / `joint_duration_s`", "`2.67` / `1.67` / `2.67`", "适当减小加快节拍；初次调试建议增大以求稳"),
            ("夹取前后稳姿停顿", "`place.pre_grasp_wait_s` / `post_grasp_wait_s`", "`1.0 s`", "缩短可提高连抓效率，保留 `0.5~1.0 s` 防晃动"),
            ("预抓与抓后抬升高度", "`pregrasp_offset_m` / `retreat_offset_m`", "`0.080 m`", "抓取较高物体时适当增大，避免横移碰倒周边物块"),
            ("桌面防撞高度保护", "`safety.table_z_m` / `table_clearance_m`", "`0.0` / `0.005 m`", "桌面垫高后相应抬高 `table_z_m` 防止夹爪碰桌"),
            ("目标识别灵敏度与类别", "`detection.conf_threshold` / `yolo.custom_classes`", "`0.3` / 见上", "漏检可微降至 `0.25`，误检升至 `0.4`；可增删英文类名"),
            ("自定义分类放置位置", "`place.named_joint_targets_rad` / `class_targets`", "红/蓝/绿/默认", "替换为实测 6 轴弧度角即可更改摆放区，首次低速验证"),
        ],
        col_widths_cm=[3.2, 5.2, 2.4, 5.8],
    )
    b.add_step(3, "保存后**无需重新编译**，重启 `click_grasp.py`、`continuous_grasp.py` 或网页视觉抓取脚本即自动读取新参数。")

    b.add_h2("7.4 视觉标定（出厂已标定，偏差大时参考）")
    b.add_note(
        [
            "机械臂出厂前已完成眼在手上标定，日常开箱使用**无需重复标定**，本节仅供维护参考。",
            "相机内参由程序启动时直接从 Orbbec 机身固件实时读取，**更换同型号相机无需手动更新内参文件**；但更换相机、重装相机支架或视觉抓取定位出现明显偏差时，需按本节重做眼在手上标定。如需重新核对电机 ID 或机械零位，请参见第 `1.5 ~ 1.6` 节。",
        ]
    )

    b.add_h3("1. 相机内参说明与实时核对（Orbbec Gemini 2）")
    b.add_p(
        "奥比中光 Gemini 2 相机出厂时已在机身固件中烧录好各分辨率对应的 RGB 内参（焦距 `fx / fy`、主点 `cx / cy`）与畸变参数。本系统所有在线视觉入口（直接 SDK 抓取、网页视觉节点及眼在手上标定）均在打开相机时通过 `pyorbbecsdk` **直接从硬件实时读取当前分辨率内参**，**无需打印棋盘格标定，也无需在更换相机后手动导出或更新本地内参文件**。"
    )
    b.add_step(
        1,
        "**分辨率与畸变配置**：如需调整相机分辨率或畸变模式，直接编辑 `src/zekeep_grasp/config/default.yaml` 的 `camera:` 段（默认 `color_width: 1280`、`color_height: 800`、`color_distortion_mode: zero`），曝光与增益预设保存在 `src/zekeep_grasp/config/camera/orbbec_gemini2_viewer.json`，每次启动自动下发到相机，换相机不会丢失。",
    )
    b.add_step(
        2,
        "**（可选）实时查看相机内参**：如需核对当前接入相机上报的实时内参矩阵 `K`，关闭占用相机的程序后运行预览脚本（只打开相机，不连接机械臂）：",
    )
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "bash tools/env.sh vision python src/zekeep_grasp/scripts/camera_preview.py"
    )
    b.add_p(
        "核对要点：终端打印的焦距 `fx / fy` 应为正常正值，主点 `cx` 约等于 `width/2`、`cy` 约等于 `height/2`。仅离线单像素反投影排查工具（`scripts/backproject_pixel.py`）需要本地快照文件时，可按需运行 `scripts/save_orbbec_intrinsics.py` 导出。**若更换了相机或拆装过支架，直接执行下一小节的眼在手上标定即可。**"
    )

    b.add_h3("2. 眼在手上标定（ArUco 标定板）")
    b.add_step(1, "**准备标定板**：打印仓库内附带的 ArUco 标定板（`src/zekeep_grasp/aruco100x100.pdf`，默认字典 `DICT_4X4_50`、编号 `0`、黑框外沿实测 `100 mm`），平整粘贴固定在桌面上，采集全程不可移动。")
    b.add_step(2, "**先启动 ROS 真机驱动与 MoveIt**：关闭占用相机的预览程序，按第 `3.1` 节在**终端 1**启动真机驱动 `driver.launch.py`、在**终端 2**启动 MoveIt `hardware.launch.py`（无需手动开启重力补偿，标定脚本会自动连接并切入）。")
    b.add_step(3, "**启动手动标定采集（`--manual`）**：确保手扶机械臂且周围无障碍，在**终端 3**运行（必须使用 `ros` 环境以同时加载 `rclpy` 与相机驱动）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "bash tools/env.sh ros python src/zekeep_grasp/scripts/collect_handeye_eih.py --manual"
    )
    b.add_step(4, "**多角度采集样本（在终端窗口操作）**：待弹出 `Eye-in-Hand Calibration (operate in terminal)` 预览窗口且机械臂进入重力补偿后，手动拖动机械臂变换多组不同高度与俯仰/偏航/滚转倾角；每次确认预览画面中标定板出现绿色检测框与坐标轴（`[ID=0]`）并停稳后，**在终端 3 按 `Enter`（回车）**记录一组样本（最少 `5` 组，**建议采满 `15` 组**；拖动大倾角时注意腕部相机 USB 线余量，防止拉扯掉线）。")
    b.add_step(5, "**结束求解与安全退出**：采满样本后，在**终端 3 输入 `c`（或 `q`）并按回车**。程序会自动退出重力补偿（机械臂恢复位置保持）、求解外参并校验闭环误差（平移 RMSE ≤ `10 mm`、旋转 ≤ `3°`），合格后自动保存至 `src/zekeep_grasp/config/calibration/orbbec_gemini2/hand_eye.npz`（超限则拒绝覆盖原文件并另存为 `hand_eye_rejected.npz`）。完成后按第 `3.3` 节先关闭终端 1 驱动、再关闭终端 2 MoveIt。")
    b.add_figure("fig_7_4")

    # =======================================================================
    # Chapter 8
    # =======================================================================
    b.add_h1("8. 语音与自然语言 LLM 控制（zekeep_llm）")
    b.add_p(
        "`zekeep_llm` 基于 DeepSeek 生成结构化机械臂工具计划，并集成完全离线的本地 CPU 中文语音识别（SenseVoiceSmall ONNX），"
        "推荐直接通过**桌面语音与文本助手（`desktop`）**一条命令使用——系统会在需要时自动按需拉起真机驱动、MoveIt 2、视觉识别与任务后端，"
        "无需预先手动启动多个终端；无图形界面场景也提供命令行终端助手（`terminal`）。"
    )

    b.add_h2("8.1 配置 DeepSeek API 密钥与模型参数（tools/environment.sh）")
    b.add_p(
        "出厂/镜像默认不包含个人 API Key。首次使用语音助手、终端助手或第 5 章网页 AI 文本控制前，"
        "需先在统一配置文件 `tools/environment.sh` 中填入您的 DeepSeek 密钥："
    )
    b.add_step(1, "用 VS Code 打开环境配置文件：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "code tools/environment.sh"
    )
    b.add_step(2, "在文件末尾的 `DeepSeek / LLM 配置` 段落填入 `ZKEEP_LLM_API_KEY`（其余三项按需调整）：")
    b.add_code(
        'export ZKEEP_LLM_API_KEY="${ZKEEP_LLM_API_KEY:-sk-在此填入您的DeepSeek密钥}"\n'
        'export ZKEEP_LLM_BASE_URL="${ZKEEP_LLM_BASE_URL:-https://api.deepseek.com/chat/completions}"\n'
        'export ZKEEP_LLM_MODEL="${ZKEEP_LLM_MODEL:-deepseek-flash}"\n'
        'export ZKEEP_LLM_PROXY_URL="${ZKEEP_LLM_PROXY_URL:-}"'
    )
    b.add_figure("fig_8_1")
    b.add_table(
        headers=["配置项", "默认值", "作用与调整说明"],
        rows=[
            ("`ZKEEP_LLM_API_KEY`", "空（必填）", "DeepSeek API 密钥；**制作系统镜像或打包分发前务必清空**，防止个人额度泄露"),
            ("`ZKEEP_LLM_BASE_URL`", "`https://api.deepseek.com/chat/completions`", "OpenAI 兼容接口地址，默认直连 DeepSeek 官方接口，可替换为兼容中转地址"),
            ("`ZKEEP_LLM_MODEL`", "`deepseek-flash`", "默认规划模型名，可按需切换为 `deepseek-chat` 等兼容模型"),
            ("`ZKEEP_LLM_PROXY_URL`", "空（可选）", "可选 HTTP/HTTPS 代理地址（如 `http://127.0.0.1:7890`）；仅配置地址，不自动启代理"),
        ],
        col_widths_cm=[4.2, 5.2, 7.2],
    )
    b.add_step(3, "保存后无需重新编译。新开终端运行无硬件 `--dry-run` 测试，确认密钥与网络正常（仅生成计划，不连接或驱动机械臂）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        'ros2 run zekeep_llm terminal --dry-run "查询机械臂状态"'
    )
    b.add_note("`tools/activate_ros.sh`、`tools/start_web.sh` 与 `tools/env.sh` 均自动加载 `tools/environment.sh`；若当前终端手动 `export` 了同名变量，以外部值为准。")

    b.add_h2("8.2 桌面语音与文本助手（推荐主入口）")
    b.add_p(
        "桌面助手基于 PyQt5 提供中文语音与文本对话界面。本地语音识别使用工作区内置的 `$ZKEEP_WS/.models/asr/SenseVoiceSmall-onnx` 模型，音频全程在本机 CPU 处理，不上传云端。"
    )
    b.add_step(1, "**麦克风前提检查**（首次使用语音前确认）：在 Ubuntu **系统设置 → 声音** 中确认默认输入麦克风有音量波动，并确认系统已安装 `parec` 录音工具（`which parec`，缺失时执行 `sudo apt install -y pulseaudio-utils`）。")
    b.add_step(2, "**一键启动桌面语音助手**（现场监督下授权实机运动；驱动、MoveIt、视觉与任务后端均会按需自动启动，若已在运行 `./tools/start_web.sh` 则直接复用）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "ros2 run zekeep_llm desktop --authorize-motion"
    )
    b.add_figure("fig_8_2")
    b.add_step(3, "**语音或文本下达指令**：点击输入框右侧的 **“语音”** 按钮开始录音（单次最长 20 秒），说完中文指令后点击 **“结束并发送”**，识别文本会自动发给 DeepSeek 规划并执行；录音或执行中可随时点 **“取消本轮”** 中止。")
    b.add_step(4, "**快捷操作与日志**：左侧 **“常用任务”** 可一键填入高频指令；右上角 **“执行日志”** 查看底层 ROS 工具调用参数与返回详情；左下角 **“新建对话”** 清空上下文开始新一轮。")
    b.add_step(5, "**安全关闭窗口**：直接关闭桌面助手窗口时，程序会自动完成安全回零、失能与状态确认，再依次关闭由本工作区拉起的视觉、驱动与 MoveIt 后台。")
    b.add_note(
        [
            "如果只想体验对话与只读状态查询、禁止任何真机运动，启动时省略 `--authorize-motion` 即可（即 `ros2 run zekeep_llm desktop`）。",
            "关闭窗口时若回零/失能失败，或夹爪仍夹持有物体，窗口会拦截关闭并显示错误提示，请先在现场放稳物体并排障后再关闭。",
        ],
        kind="warn",
        title="⚠ 退出保护提示",
    )

    b.add_h2("8.3 常用自然语言指令速查与终端模式")
    b.add_p("桌面语音助手、终端助手与第 5 章网页 AI 面板共用同一套底层工具集，常用中文指令示例如下：")
    b.add_table(
        headers=["场景类别", "自然语言指令示例", "对应行为与安全说明"],
        rows=[
            ("状态与基础控制", "`查询机械臂状态` / `使能机械臂` / `回准备位`", "查询状态或使能/移动；驱动自动启动后仍需显式指令使能"),
            ("末端相对微调", "`末端向下移动3厘米` / `绕末端Z轴旋转15度`", "调用 `move_cartesian_relative` / `rotate_cartesian_relative`，自动校验限位"),
            ("关节与夹爪", "`打开夹爪` / `把夹爪张开到40毫米` / `左右摆动2次`", "夹爪总开口 `0–62 mm`；往复摆动先校验全部端点限位"),
            ("桌面视觉查询", "`当前桌上有什么？` / `有哪些放置点和识别类别？`", "按需拉起相机/YOLO 检测当前桌面物块及已配置放置点（`red_place` 等）"),
            ("颜色抓放与拆分", "`仅夹取红色物块，不放置` → `把已夹住的物体放到 red_place`", "支持先夹取抬升保持，再单独放置；也可直接说 `把红色物块放到 blue_place`"),
            ("物块双层堆叠", "`把红色物块堆到蓝色物块上面`", "支持两块不同颜色、实测边长 `20–60 mm` 的桌面立方体堆叠（不支持多层塔）"),
        ],
        col_widths_cm=[3.2, 6.2, 7.2],
    )
    b.add_p("在无图形界面或 SSH 调试场景下，也可使用**命令行终端助手**（写操作会先打印计划，输入精确的 `yes` 才执行；支持 `--timeout 60` 调整模型请求超时）：")
    b.add_code(
        "cd ~/Desktop/Zekeeparm\n"
        "source tools/activate_ros.sh\n"
        "# 交互对话模式（按需自动拉起驱动、MoveIt 与视觉任务后端）\n"
        "ros2 run zekeep_llm terminal --authorize-motion\n\n"
        "# 单次指令执行后自动退出\n"
        'ros2 run zekeep_llm terminal --authorize-motion "打开夹爪，然后回准备位"'
    )
    b.add_note("终端助手输入 `exit` / `quit` 或按 `Ctrl + C` 退出时，不会自动让机械臂回零或失能；请先放稳物体再按第 3.3 节安全关闭驱动。")

    b.add_h2("8.4 语音与 LLM 常见问题排查")
    b.add_table(
        headers=["常见现象 / 报错", "可能原因", "排查与解决方法"],
        rows=[
            ("提示 `缺少环境变量 ZKEEP_LLM_API_KEY` 或 `401`", "未填写密钥、密钥无效或改完未重启进程", "按第 8.1 节核对 `tools/environment.sh` 密钥并重启助手，先跑 `--dry-run` 验证"),
            ("提示 `LLM TLS 连接被出口链路截断` 或请求超时", "网络/代理异常或模型响应较慢", "检查网络或设置 `ZKEEP_LLM_PROXY_URL`；长任务启动时可加 `--timeout 60`"),
            ("点击语音提示缺 `parec` 或 `没有识别到清晰语音`", "未装 `pulseaudio-utils`、麦克风静音或录音过短", "安装 `pulseaudio-utils`，在系统设置确认默认麦克风输入波动，单次录音 2–20 秒"),
            ("提示 `本地语音识别模型或依赖尚未安装`", "工作区缺少离线 SenseVoiceSmall 模型目录", "检查 `~/Desktop/Zekeeparm/.models/asr/SenseVoiceSmall-onnx` 与 `runtime` 是否完整"),
            ("关闭桌面窗口被拦截并报错", "回零/失能失败，或夹爪仍夹持有物体", "先发送指令放下物体、确认回零路径无障碍物，再重新关闭窗口"),
            ("自动拉起驱动或 MoveIt 失败", "串口被占用或节点启动异常", "优先查看后台日志 `~/.local/share/zekeep/llm_driver.log` 与 `llm_moveit.log`"),
        ],
        col_widths_cm=[4.6, 4.4, 7.6],
    )

    # =======================================================================
    # Appendix
    # =======================================================================
    b.add_h1("附录：常用 ROS 2 接口与排错速查表")

    b.add_h2("A.1 常用 ROS 2 接口速查")
    b.add_table(
        headers=["类别", "接口名称（默认命名空间 /zekeep）", "类型", "主要用途"],
        rows=[
            ("Topic", "`/zekeep/joint_states`", "`sensor_msgs/msg/JointState`", "6 轴关节角/速度/力矩与夹爪状态"),
            ("Topic", "`/zekeep/arm_status`", "`zekeep_msgs/msg/ArmStatus`", "控制模式、使能状态、状态机与错误码"),
            ("Topic", "`/zekeep/joints/<joint>/state`", "`zekeep_msgs/msg/JointMotorState`", "单关节底层电机反馈"),
            ("Topic", "`/zekeep/gripper/state`", "`zekeep_msgs/msg/JointMotorState`", "夹爪电机实时反馈"),
            ("Service", "`/zekeep/enable` / `disable`", "`std_srvs/srv/Trigger`", "使能 / 失能机械臂（失能前需支撑）"),
            ("Service", "`/zekeep/stop`", "`std_srvs/srv/Trigger`", "立即停止运动并保持当前位置"),
            ("Service", "`/zekeep/safe_home` / `return_ready`", "`std_srvs/srv/Trigger`", "经 MoveIt 校验安全回零 / 回准备位"),
            ("Service", "`/zekeep/set_zero`", "`zekeep_msgs/srv/SetZero`", "设置单轴或全轴零位（`confirm: true`）"),
            ("Service", "`/zekeep/move_to_pose_ik`", "`zekeep_msgs/srv/MoveToPoseIK`", "末端位姿只读 IK 预检查"),
            ("Service", "`/zekeep/gripper/open|close|set`", "`zekeep_msgs/srv/GripperCommand` / `zekeep_msgs/srv/SetGripper`", "夹爪打开、闭合或设指定角度"),
            ("Service", "`/zekeep/gravity_compensation/start|stop|status`", "`std_srvs/srv/Trigger`", "启停或查询控制器内部重力补偿"),
            ("Action", "`/zekeep/follow_joint_trajectory`", "`control_msgs/action/FollowJointTrajectory`", "标准关节轨迹执行接口"),
            ("Action", "`/zekeep/move_to_pose`", "`zekeep_msgs/action/MoveToPose`", "末端笛卡尔位姿规划与执行"),
            ("Action", "`/zekeep/gripper/grasp`", "`zekeep_msgs/action/GripperGrasp`", "力矩闭合抓取与物体接触检测"),
        ],
        col_widths_cm=[1.6, 5.0, 5.4, 4.6],
    )

    b.add_h2("A.2 核心配置文件与启动入口速查")
    b.add_table(
        headers=["模块", "工作区相对路径", "作用说明"],
        rows=[
            ("环境与 LLM 配置", "`tools/environment.sh` / `tools/activate_ros.sh`", "配置 Conda 路径与 DeepSeek API 密钥，激活 ROS/SDK 工作区"),
            ("硬件参数配置", "`src/zekeep_bringup/config/zekeep_hardware.yaml`", "电机 ID、方向、限位、POS_VEL/MIT 与重力补偿参数"),
            ("真机驱动入口", "`src/zekeep_bringup/launch/driver.launch.py`", "仅启动真机驱动（不启动 MoveIt）"),
            ("MoveIt 仿真/真机", "`src/zekeep_moveit_config/launch/demo.launch.py` / `hardware.launch.py`", "无真机演示与真机规划碰撞校验"),
            ("基础控制示例", "`src/zekeepcontroller/zekeepcontroller/examples/`", "`MoveTo`、`MoveToPose`、`GripperControl`、`GravityCompensation`"),
            ("拖动示教", "`src/zekeep_teach/`", "`teach_replay` 终端示教与轨迹复现"),
            ("一键网页控制台", "`tools/start_web.sh`", "单终端一键启动网页 3D、MoveIt、视觉、AI 与真机驱动"),
            ("主从遥操作臂", "`src/zekeep_teleop/configs/zhongling_b601_teleop.yaml`", "主从串口配置、7 轴映射方向与平滑参数"),
            ("视觉抓取配置", "`src/zekeep_grasp/config/default.yaml`", "相机参数、YOLO 类别、抓取偏移与放置点"),
            ("语音与 LLM 助手", "`src/zekeep_llm/`", "`desktop`（语音+文本 GUI）、`terminal`（终端对话）、`web_agent`（网页 AI）"),
        ],
        col_widths_cm=[3.2, 7.2, 6.2],
    )

    b.add_h2("A.3 常见报错排查")
    b.add_table(
        headers=["常见现象 / 报错信息", "可能原因", "排查与解决方法"],
        rows=[
            ("`Package 'zekeepcontroller' not found`", "当前终端未加载工作区环境", "在终端先执行 `cd ~/Desktop/Zekeeparm && source tools/activate_ros.sh`"),
            ("`Permission denied: '/dev/ttyACM0'`", "当前用户无串口读写权限或端口变化", "用 `ls /dev/ttyACM*` 核对端口，执行 `sudo usermod -aG dialout $USER` 后重新登录"),
            ("`joint_states not available` / `action not available`", "真机驱动未运行、崩溃或串口被占用", "检查终端 1 驱动日志，运行 `ros2 topic list | grep /zekeep` 确认节点在线"),
            ("`offering incompatible QoS`", "订阅 `/zekeep/joint_states` 未使用 sensor-data QoS", "代码订阅时采用 `qos_profile_sensor_data`，命令行可直接用 `ros2 topic echo`"),
            ("`trajectory exceeds configured joint velocity limits`", "单次运动位移较大而 `--duration` 太短", "增大 `--duration`（如改为 `4` 或 `5` 秒），并确认目标在关节限位内"),
            ("驱动按 `Ctrl+C` 无法退出回零", "提前关闭了 MoveIt 或回零路径被障碍阻挡", "保持 MoveIt 运行，清除障碍后在驱动终端再次按 `Ctrl+C` 重试，切勿强杀进程"),
            ("主从遥操作报 `is not at startup zero` / `No valid PRAD response`", "主臂未摆回机械零位或主臂总线通信异常", "将主臂 002/003 摆回零位（PWM `2400±60`），用 `servo_probe.py` 逐一排查主臂供电与 001~007 舵机响应"),
            ("视觉提示 `NO RGB-D FRAME` 或相机打不开", "相机被其他预览/视觉进程占用或线缆接触不良", "关闭其他占用相机的程序，重新插拔 USB 3.0 线缆后再启动"),
            ("语音识别 / DeepSeek LLM 相关报错", "API 密钥、代理、麦克风或离线 ASR 模型配置异常", "详见第 8.4 节语音与 LLM 常见问题排查"),
        ],
        col_widths_cm=[4.6, 4.4, 7.6],
    )

    b.save(OUTPUT_DOCX)
    print(f"[OK] Saved Word manual: {OUTPUT_DOCX}")
    print(f"     Embedded images: {b.embedded_count}, Placeholders: {b.placeholder_count}")


def write_capture_checklist() -> None:
    lines: list[str] = [
        "# ZK-EM600 擎栈 示例使用说明 — 素材采集命令清单",
        "",
        "本清单与 [ZK-EM600擎栈示例使用说明.docx](../ZK-EM600擎栈示例使用说明.docx) 中的全部配图占位框一一对应。",
        "",
        "## 使用方式（两阶段自动回填）",
        "",
        "1. 按下表依次拍照或运行命令截图，将图片按**目标文件名**保存到本目录：",
        "   `docs/manual_assets/`（支持 `.png` / `.jpg` / `.jpeg`）。",
        "2. 放完后（哪怕先只放了一部分）直接告诉我，或自行运行以下命令，即可**一键把所有已采集的图片自动替换进 Word 手册并统一排版尺寸**：",
        "",
        "```bash",
        "python3 ~/Desktop/Zekeeparm/docs/manual_assets/build_manual.py",
        "```",
        "",
        "---",
        "",
        "## 待采集素材总表（共 " + str(len(FIGURES)) + " 张）",
        "",
        "| 编号 | 所属章节 | 目标文件名 | 采集方式 | 状态 |",
        "| --- | --- | --- | --- | --- |",
    ]
    for spec in FIGURES.values():
        exists = any((ASSETS_DIR / f"{spec.fig_id}{ext}").is_file() for ext in (".png", ".jpg", ".jpeg", ".bmp"))
        status = "✅ 已就绪" if exists else "⬜ 待采集"
        lines.append(
            f"| {spec.label} | {spec.section} | `{spec.fig_id}.png` | {spec.capture_type} | {status} |"
        )

    lines.extend(["", "---", "", "## 逐图采集命令与画面要点", ""])
    for spec in FIGURES.values():
        lines.extend(
            [
                f"### {spec.label}：`{spec.fig_id}.png` — {spec.title}",
                "",
                f"- **所属章节**：{spec.section}",
                f"- **采集方式**：{spec.capture_type}",
                f"- **画面要点**：{spec.guide}",
                "- **对应命令**：",
                "",
                "```bash",
                spec.command,
                "```",
                "",
            ]
        )

    CHECKLIST_MD.write_text("\n".join(lines), encoding="utf-8")
    print(f"[OK] Saved capture checklist: {CHECKLIST_MD}")


if __name__ == "__main__":
    build_manual()
    write_capture_checklist()
