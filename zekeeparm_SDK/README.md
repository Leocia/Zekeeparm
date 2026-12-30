# zekeeparm_SDK

Zekeeparm 机械臂 Python 控制 SDK，包含电机分组控制、正逆运动学、动力学、末端控制和轨迹规划。

标准安装见 [SDK 安装说明](../docs/SDK_INSTALL.md)。ROS 与视觉共用 `zekeeparm`，使用 Python 3.10、NumPy 1.26.4、Conda Pinocchio 3.9.0 和 MotorBridge 0.6.1。安装器会自动安装 `motion` 依赖组。手动补装时从工作区根目录运行：

```bash
bash tools/env.sh ros python -m pip install -e "./zekeeparm_SDK[motion]"
```

ACT、π0.5 和数采使用基础电机接口，安装命令为 `python -m pip install -e ./zekeeparm_SDK`。独立 PyPI 安装的运动学与原生库依赖组为 `motion,pypi`，使用前须核对 NumPy 及 Pinocchio 版本。SDK 源码支持 Python 3.10–3.12。

唯一默认硬件配置为 `config/rebotarm_dm.yaml`（达妙电机）。
SDK 模型 `../src/zekeep_grasp/config/sixaxis.urdf` 与 ROS 主模型的六轴关节和 TCP 保持一致；
SDK 模型将两根夹指关节固定，ROS 模型保留其平移自由度，两份 URDF 并非逐字相同。
保留 `official_tcp` 坐标系兼容现有位姿命令；夹爪目标限制为 `0–1.30 rad`。
交付标定的总开口范围为 `0–62 mm`，`1.30 rad` 对应 `62 mm`。
ROS 控制器仍可传入已合并的运行时硬件配置。

```python
from zekeeparm_SDK.actuator import RebotArm
from zekeeparm_SDK.controllers import RebotArmEndPose
```

包名由 `reBotArm_control_py` 改为 `zekeeparm_SDK`，控制类名保持不变。
完整安装说明见 [SDK 安装说明](../docs/SDK_INSTALL.md)。


## 0.1.4 反馈与生命周期接口

```python
from zekeeparm_SDK import RebotArm

arm = RebotArm()
print(arm.connected)
```

连接后调用 `arm.read_joint_states()` 按关节名读取电机反馈。缺失样本返回 `None`。
`refresh=False` 读取已有缓存。`get_state()`、`get_positions()` 和 `get_velocities()` 等数值接口需要完整、有限且在 0.10 s 内的反馈，否则抛出 `RuntimeError`。读取诊断用原始反馈仍可使用 `read_joint_states()`。
上下文管理器 `with RebotArmEndPose(arm)` 会启动控制器，
按照 muse-codex-bridge 的夹爪释放行为，未指定标定开口时，`open_gripper()` 发送零 MIT 增益，连续调用仍保持释放状态。
`close_gripper()` 或显式位置目标会恢复配置中的 MIT 增益。已标定的打开目标继续使用位置控制，目标遵守 0–1.30 rad 限制。

## 0.1.5 六轴逆运动学

SDK 固定 UFCA IK 0.2.2。六轴常规逆解优先使用解析多解求解，
通过关节限位和 Pinocchio 正运动学复核后，选择离种子关节角最近的一个有效解。
未找到有效解时继续使用数值 CLIK；笛卡尔轨迹的逐点跟踪继续使用 CLIK。

以下示例在离线环境中列出全部有效候选解，角度单位为 rad。

```python
import numpy as np
import pinocchio as pin
from zekeeparm_SDK.kinematics import (
    load_robot_model, compute_fk, get_end_effector_frame_id, solve_ik_all,
)

model = load_robot_model()
q = np.array([0.1, 0.7, 0.7, -0.6, 0.1, 0.1])
target = pin.SE3(compute_fk(model, q)[2])
for solution in solve_ik_all(model, model.createData(),
                             get_end_effector_frame_id(model), target, q + 0.02):
    print(solution.q, solution.error)
```

候选解经过关节限位和末端位姿校验，实际执行还需要原有路径和碰撞检查。
求解器源码见 [UFCA IK](https://github.com/wanweiwei07/ufca_ik)。

## 0.1.6 空载 MIT 短程抬升

`zekeeparm_SDK.controllers.run_mit_short_lift(arm, *, workspace, trace_path)` 是单独的同步实机入口。
调用将连接总线、配置 MIT、使能并执行一次约 10 秒的往返。正常结束后失能断开，模式保留为 MIT。
发生故障可能在当前位置直接失能，不会自动回零。现有 `RebotArmEndPose`、ROS 和视觉抓取控制流程保持原样。

仅适用于已标定的 ZK-XM115、水平底座、空夹爪和原支撑起点。使用前确保独立防坠覆盖全程、
现场有人能立即切断电机电源、人员离开扫掠范围、无其他控制程序占用串口。不能依赖通信中断自动失能。
此次试验未测量支撑反力，不能据此推断其他姿态、负载或大行程下的补偿效果。

- `arm` 为未连接、未进行坐标映射的独立 `RebotArm()`。七个电机必须失能且静止。
- `workspace` 为配套 Zekeeparm 工作区根目录，需包含 `src/zekeep_bringup` 的硬件配置、URDF 和网格，以及 `src/zekeep_moveit_config/config/zekeep.srdf`。安装 wheel 后仍需这些现场资产。
- `trace_path` 为新 CSV 路径，已有文件会拒绝覆盖。程序断开后写入目标角、前馈、角度、速度、力矩、驱动和转子温度。CSV 使用电机方向，六轴与模型方向相反。
- 起点电机角依次为 `[-0.002098, -0.013161, -0.030327, 0.032998, 0.010490, -0.000191, 0.018501]` rad，容差 0.001 rad。预检拒绝时应排查原因，不要修改起点或放宽阈值强行运行。

从支撑位置分段加载，J2 随 J3 实际进度运动，保持 1.5 秒后回程卸载。保持阶段模型方向前馈为
J2 1.68325 N·m、J3 7.73 N·m、J4 基准 1.58 N·m（反馈微调，上限 1.60 N·m）。此入口直接发送电机指令，不调用通用 MIT 重力前馈。
J3 反馈绝对值达到 9 N·m 或电机角小于 −0.0395 rad 时中止。J4 误差达到 0.003 rad 时暂停轨迹推进，超过 0.010 rad 时中止。标定数据仅覆盖约 4 mm 目标位移，J3 在模型角约 0.041 rad 处的停滞仍待排查。

## 0.1.7 通用 MIT 按姿态计算重力前馈

现有 `RebotArmEndPose(arm, arm_control_mode="mit", use_gravity_ff=True)` 在保持、逆解运动和轨迹运动中使用同一个控制循环。
每周期轮询电机返回的关节角，按当前 URDF 计算六轴平衡力矩 `g(q)`，再转回电机方向。J2、J3 不再附加经验倍率。
动力学运算使用独立的 Pinocchio Data，避免与逆解线程共用临时数据。空反馈和非有限角度会触发异常，不按零位计算。
`use_gravity_ff=False` 仍关闭前馈，默认控制模式仍为 POS_VEL。

随附配置的六轴为零偏置、单位传动比，`model_direction` 均为 −1。MIT 逆解和轨迹使用同一坐标约定。
自定义 YAML 缺少该字段时按 +1 处理，使用前应核对实际标定。视觉适配器已安装关节映射时，只由适配器执行出站转换。
视觉应用的独立正负向修正由其配置决定。更新桌面工作区时应一起更新两个视觉驱动文件，避免旧版再次折算力矩。

通用前馈计算的是模型重力矩，不包含短程试验的支撑接触、摩擦、额外负载或固定力矩。
此前的短程接口保留用于兼容。通用控制器未继承短程试验专用的保护阈值，未通过全姿态实机验证。

## 独立重力补偿拖动

`GravityCompensation` 直接使用 SDK 的关节反馈、URDF 和 MIT 电机接口。机械臂静止且反馈、关节角和力矩通过检查时，以当前关节角作为起点。控制器先建立重力前馈，再降到低刚度并让位置目标跟随反馈。补偿倍率为 1.0，拖动使用模型关节限位。夹爪保持原来的使能状态。

```python
from zekeeparm_SDK import RebotArm
from zekeeparm_SDK.controllers import GravityCompensation

arm = RebotArm("/path/to/rebotarm_dm.yaml")
try:
    with GravityCompensation(arm) as drag:
        print("拖动已就绪。结束时先让机械臂回到支撑上，再按 Ctrl+C。")
        while not drag.wait(timeout=0.2):
            pass
except KeyboardInterrupt:
    pass
```

`start()` 返回时已就绪，`stop()` 失能六轴并核对反馈，`wait()` 将后台故障交给调用者。拖动需要 MotorBridge 的反馈时间戳和序号接口，该接口在 0.6.1 已验证；SDK 自 0.1.8 起统一固定 MotorBridge 0.6.1（pyproject、本文档与 tools/ 依赖清单一致），不再按旧版安装。
退出时最多尝试三次失能。连续三组新鲜反馈都显示六轴状态码为 0 后，才报告失能已确认。无法确认时，脚本会报错并关闭串口。两个真机测试命令都处理 Ctrl+C、SIGTERM 和 SIGHUP。SIGKILL、主机掉电或通信中断时，软件无法保证送达失能指令。

启动前让机械臂空载、静止且有可靠支撑，确保串口由本控制器独占。故障退出可能在当前位置失能，独立防坠支撑须覆盖整个测试范围。
启动静止判定使用连续五帧位置反馈。拖动期间不按速度读数触发失能，位置、力矩和反馈时效检查继续生效。
前馈及反馈力矩使用 URDF 的 effort 上限（当前 J1～J3 为 27 N·m，J4～J6 为 12.5 N·m）。前馈限幅并继续跟随，起点需求超过该上限时拒绝使能，反馈超过该上限时失能。该上限为峰值，超过电机额定力矩的姿态仅用于短时测试，避免持续过载。驱动故障、温度、关节限位和反馈时效检查继续生效。

## 0.1.8 通用层护栏与 POS_VEL 坐标映射

- 分组 `enable()`/`disable()` 改为逐电机执行，只作用于本组电机（`gripper.disable()` 不再失能六轴）；失败汇总后抛 `CallError`，不再只打印。
- `estop()` 先停控制循环再失能全部电机；控制循环回调抛异常时自动失能全部电机、记录到 `arm.control_loop_error` 并置停止状态，不再保持使能静默死亡。
- `send_mit`/`send_pos_vel`/`send_vel` 校验长度、有限值、非负 MIT 增益、POS_VEL 速度上限和夹爪位置幅值上限（配置 `gripper.position_limits`，当前不超过 1.30 rad，执行器直发同样受限；末端层目标仍为 0–1.30 rad）；逐关节 `CallError` 汇总后抛出，不再吞错。
- POS_VEL 寄存器（达妙 25–28）写入后回读校验，读回与配置不一致时模式切换返回 `False` 且不更新模式状态；未知 vendor 不再假报成功。
- POS_VEL 末端运动必须先安装关节映射，否则 `move_to_ik`/`move_to_traj` 直接报错拒绝，不猜轴方向：

```python
arm = RebotArm()
arm.connect()
arm.set_joint_mapping()  # directions 缺省取 YAML 的 model_direction，零偏缺省 0
# 或显式: arm.set_joint_mapping([-1]*6, encoder_zeros, model_zeros)
```

安装映射后，分组 `send_*`/`get_positions`/`get_velocities` 与 `arm.get_state()` 使用模型（URDF）坐标，转换在电机边界完成；`read_joint_states()` 始终返回原始电机反馈。抓取适配器已安装映射时同样视为已安装，不要重复调用。MIT 模式内部做方向转换，不受此限制。
- wheel 构建时把 `config/rebotarm_dm.yaml` 与其引用的 URDF 打入包内（源码树不留第二份配置副本）；包内 YAML 仅 `urdf_path` 改为包内路径，增益与源码配置逐字一致，有单测断言。
