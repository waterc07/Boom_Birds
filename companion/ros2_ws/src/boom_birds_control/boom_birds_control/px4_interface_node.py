# ******************************************************************************
# @file           : px4_interface_node.py
# @brief          : 接收规划或任务设定点，管理控制会话并通过后端向 PX4 发送控制指令。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

"""规划输出 → Px4Interface → PX4 的高层控制接口与失效处理（脱机 / SITL）。

链路位置
--------
    EGO traj_server ──/position_cmd────► px4_interface_node ──Px4Backend──► PX4
    pose_adapter ────/boom_birds/vio/odom_ego┘        （MAVLink；SITL 或后续实机）
    mavlink_imu_node ─/boom_birds/imu───────┘

不可含糊的边界
------------------
1. **只发高层 setpoint**（需求 FC-004）：本节点与 `Px4Backend` 都没有 PWM/DShot/电机指令接口。
   `px4_backend.assertNoActuatorSurface()` 会在测试里对协议与实现做真实断言。
2. **通信后端被隔离**（需求 SW-001）：生产通信使用 MAVROS。`px4_position` 输出位置目标；
   `companion_attitude` 使用 VIO 位置闭环，输出姿态和归一化推力，PX4 执行姿态/角速度闭环。
3. **`px4_position` 对齐未完成不发位置 setpoint**。EGO 的 `world` 与 PX4 局部 NED 是**两个**局部系：
   轴翻转只解决"哪个轴朝哪"，原点与水平朝向不会自动一致。放行位置需要**两项独立证据**：
   - **水平朝向**：`YawAlignmentResidual` 的被动核实，或 `frame_alignment_observed=true`；
   - **原点/平移**：`frame_alignment_origin_evidence=true`（外部视觉融合把 EKF 原点定义在
     VIO 原点上，或已实测标定 `translation_m`）。

   **航向核实不能替代原点证据**：两个系可以朝向完全一致而原点相隔很远。
   任一项缺失即拒绝下发位置 setpoint（原因码 `local_frame_not_aligned`），
   速度/加速度同样不发——只发速度会让位置语义以另一种形式继续误导。
4. **位置模式换算是一次完成的**。位置、速度、加速度、偏航、偏航角速率由
   `px4_frames.rosLocalToNedSetpoint` 统一换算：
   前三者走 `R(φ)`（平移只作用于位置），偏航为 `−(yaw+φ)`，偏航角速率为 `−yaw_dot`。
   只对位置施加旋转、其它分量走零偏移轴映射，会让同一个 setpoint 里各字段方向互相矛盾。
5. **停发 ≠ 飞控已悬停**。规划拒绝、轨迹失效、VIO/IMU/相机断流、链路超时、飞控重启时，
   本节点停止发送 setpoint（`allow_setpoint=False`）并把原因发布到
   `/boom_birds/control/status`。飞控侧的实际反应取决于 PX4 failsafe 配置
   （`COM_OF_LOSS_T` 默认 1.0 s、`COM_OBL_RC_ACT` 默认 Position）——**必须在 SITL/实机验证**。

坐标系与量纲
------------
`/position_cmd` 的 frame_id 是 EGO 的 `world`（重力对齐、Z 轴向上），契约里对应 `global`；
PX4 局部系是 NED。转换与校验的唯一实现在 `px4_frames`（含单测锁定轴向与偏航符号），
本节点只调用它，不自己算第二遍。原点关系未核实时直接闭锁，不假定两系同原点。
"""

from __future__ import annotations
from boom_birds_control.runtime_config import DEFAULTS, trialFreshness

import json
from collections import Counter, deque
import math
import numpy as np
import os
import time
from dataclasses import dataclass, field, replace

import rclpy
import signal
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu, CameraInfo
from std_msgs.msg import String

from .px4_failsafe import (
    FailsafeConfig,
    Px4FailsafeMonitor,
    SignalId,
)
from .px4_frames import (
    FrameValidationError,
    RosLocalSetpoint,
    TypeMask,
    YawMode,
    LocalFrameAlignment,
    YawAlignmentResidual,
    rosLocalToNedSetpoint,
)

from .px4_backend import MANUAL_FLIGHT_MODES

QOS_SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST)
QOS_RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                          history=HistoryPolicy.KEEP_LAST)

# quadrotor_msgs/PositionCommand.trajectory_flag
FLAG_READY = 1

#: 明确写进状态与日志的边界说明：不要把"我们停发了"读成"飞控已经安全"。
STOP_NOTE = (
    "allow_setpoint=false 只表示本节点停止发送高层 setpoint："
    "既不代表 PX4 已经悬停，也不代表已进入安全接管；"
    "PX4 的实际反应取决于 failsafe 配置（COM_OF_LOSS_T / COM_OBL_RC_ACT），"
    "必须在 SITL 与实机分别验证"
)


@dataclass
class ControlOutcome:
    """一次控制周期的结果，供测试直接断言（不依赖 ROS）。"""

    allow_setpoint: bool
    sent: bool
    state: str
    reasons: list = field(default_factory=list)
    note: str = STOP_NOTE
    detail: dict = field(default_factory=dict)

    def stopFor(self, reasonCode: str, detail: str = "") -> None:
        """把结果显式置为"已停发"。

        为什么必须显式：`state` 原先直接沿用失效监控器的判定，于是出现
        「allow_setpoint=false 但 state=OK」这种自相矛盾的输出——闸门拦住了指令，
        状态却报告一切正常。停发原因与状态必须一致，所以由**停发方**强制改写。
        """
        self.allow_setpoint = False
        self.state = "STOPPED"
        self.detail["stopped_by"] = reasonCode
        if detail:
            self.detail["stop_detail"] = detail


class Px4InterfaceCore:
    """与 ROS 无关的控制逻辑：失效判定、时间校验、坐标转换、下发。

    ROS 节点只负责订阅/发布与参数；判定与转换都在这里，因此失效行为可以纯函数式单测。
    """

    def __init__(self, backend, config: FailsafeConfig, *, yaw_mode: str = "yaw",
                 send_acceleration: bool = True,
                 alignment: "LocalFrameAlignment | None" = None,
                 positionGate=None, outputHandler=None) -> None:
        self.backend = backend
        # 局部系对齐：默认 identity 保持既有纯函数行为；真实部署由节点注入
        self.alignment = alignment if alignment is not None else LocalFrameAlignment()
        # positionGate() -> (allowPosition: bool, reasonCode: str)
        # 说明：对齐未经核实时**连速度也不发**——只发速度会让位置语义以另一种形式继续误导。
        self._positionGate = positionGate
        self.outputHandler = outputHandler
        self.config = config
        self.monitor = Px4FailsafeMonitor(config)
        self.yaw_mode = YawMode(yaw_mode) if not isinstance(yaw_mode, YawMode) else yaw_mode
        self.send_acceleration = bool(send_acceleration)
        self._bootId: str | None = None
        #: 最近一次观测到的轨迹号，以及"规划拒绝发生时"的轨迹号。
        #: 拒绝闭锁只能由**新**轨迹号清除：同一轨迹号继续出现不算重新建立
        #: （否则"规划器仍在拒绝同一个目标"会被误读成已恢复）。
        self._lastTrajId: int | None = None
        self._rejectedTrajId: int | None = None
        self.counters = {
            "position_cmd_received": 0,
            "position_cmd_flagged": 0,
            "position_cmd_frame_mismatch": 0,
            "setpoints_sent": 0,
            "setpoints_blocked": 0,
            "backend_send_failed": 0,
            "conversion_errors": 0,
            "last_block_reasons": None,
            "last_conversion_error": None,
            "last_flag": None,
            "position_blocked_by_alignment": 0,
            "last_alignment_reason": None,
        }

    # ---------------------------------------------------------------- 输入事件

    def onPositionCmd(self, cmd, now_mono_s: float) -> bool:
        """收到 `/position_cmd`。只有 READY 才被接受为可用轨迹。

        失效协议：`traj_server` 在规划拒绝/轨迹失效时**停止发布**；本项目另有显式的
        失效消息（order=0 且 pos_pts 为空）。这里按同一约定处理 flag：非 READY 一律
        视为失效并立即停发，而不是等超时。
        """
        self.counters["position_cmd_received"] += 1
        flag = int(getattr(cmd, "trajectory_flag", 0))
        self.counters["last_flag"] = flag
        if flag != FLAG_READY:
            self.counters["position_cmd_flagged"] += 1
            self.monitor.noteTrajectoryInvalidated(now_mono_s, detail=f"trajectory_flag={flag}")
            return False
        trajId = int(getattr(cmd, "trajectory_id", 0))
        # noteSetpoint 同时记录新鲜度与轨迹号：轨迹号变化才算"新轨迹"，
        # 用于判定"轨迹失效后是否真的拿到了新轨迹"。
        self.monitor.noteSetpoint(now_mono_s, trajId)
        # 规划拒绝是**外部事件闭锁**，文档要求"规划器恢复后必须显式
        # clearPlanningRejected()"。这个"恢复"信号必须是一条**新轨迹**：
        # 同一轨迹号继续出现只说明规划器还在拒绝同一个目标，不算重新建立。
        # 不清的话闸门永远打不开（SIH 实测：开会话后被永久闭锁、setpoints_sent
        # 恒为 0）；清得太宽则会把"仍在拒绝"误判成已恢复（既有回归测试锁定）。
        if trajId != self._rejectedTrajId:
            self.monitor.clearPlanningRejected()
            self._rejectedTrajId = None
        self._lastTrajId = trajId
        return True

    def onPlanningRejected(self, now_mono_s: float, reason: str = "") -> None:
        self.monitor.notePlanningRejected(now_mono_s, detail=reason)
        # 记下"拒绝发生在哪条轨迹上"：只有换到别的轨迹号才算重新建立。
        self._rejectedTrajId = self._lastTrajId

    # ---------------------------------------------------------------- 周期评估

    @staticmethod
    def _reasonToDict(reason) -> dict:
        """`SafetyReason` → JSON 友好字典（不依赖它是否有 as_dict）。"""
        signal = getattr(reason, "signal", None)
        age = getattr(reason, "age_s", None)
        limit = getattr(reason, "limit_s", None)
        return {
            "code": getattr(getattr(reason, "code", None), "value", str(getattr(reason, "code", ""))),
            "severity": getattr(getattr(reason, "severity", None), "value",
                                str(getattr(reason, "severity", ""))),
            "signal": getattr(signal, "value", None),
            "age_s": None if age is None else float(age),
            "limit_s": None if limit is None else float(limit),
            "detail": getattr(reason, "detail", "") or "",
        }

    def step(self, cmd, now_mono_s: float, frameIdOk: bool = True) -> ControlOutcome:
        """一次控制周期：链路与信号健康 → 时间有效性 → 坐标转换 → 下发。"""
        self._updateLinkSignals(now_mono_s)

        decision = self.monitor.evaluate(now_mono_s)

        outcome = ControlOutcome(
            allow_setpoint=bool(decision.allow_setpoint),
            sent=False,
            state=decision.state.value,
            reasons=[self._reasonToDict(r) for r in decision.reasons],
            detail={"signal_ages_s": {k.value: v for k, v in decision.signal_ages_s.items()},
                    "recovery_streak": decision.recovery_streak},
        )
        outcome.detail["sensors_ready"] = all(
            0 <= decision.signal_ages_s.get(signal, float("inf")) <= self.config.timeoutOf(signal)
            for signal in (SignalId.VIO_POSE, SignalId.ODOM_EGO, SignalId.IMU, SignalId.CAMERA))
        if not decision.allow_setpoint:
            self.counters["setpoints_blocked"] += 1
            self.counters["last_block_reasons"] = [r.code.value for r in decision.reasons]
            # decision.state 已经是非 OK（监控器判定），这里保持不动
            return outcome

        if cmd is None or not frameIdOk:
            self.counters["setpoints_blocked"] += 1
            outcome.allow_setpoint = False
            outcome.reasons.append({"code": "no_usable_trajectory"})
            outcome.stopFor("no_usable_trajectory")
            return outcome

        if not self._alignmentAllowsOutput(outcome):
            return outcome
        return self._sendCommand(cmd, outcome)

    def _updateLinkSignals(self, now_mono_s: float) -> None:
        linkState = {}
        if hasattr(self.backend, "linkState"):
            try:
                linkState = self.backend.linkState() or {}
            except Exception as exc:  # noqa: BLE001
                linkState = {"error": str(exc)}

        # LINK 使用连接状态；HEARTBEAT 使用后端报告的年龄，不在每周期刷新。
        # restart_epoch 只在后端确认飞控重启时变化。
        epoch = int(linkState.get("restart_epoch", 0) or 0)
        self._bootId = f"px4-epoch-{epoch}"
        if linkState.get("connected"):
            self.monitor.noteMavlinkLink(now_mono_s)
        heartbeatAge = linkState.get("heartbeat_age_s")
        if heartbeatAge is not None and heartbeatAge != float("inf"):
            # 用"现在的本地时钟 − 报告年龄"换算观测时刻，年龄本身仍由监控器按自己的
            # 超时判定，避免这里替它做判断。
            self.monitor.noteHeartbeat(now_mono_s - float(heartbeatAge), self._bootId)

    def _alignmentAllowsOutput(self, outcome: ControlOutcome) -> bool:
        # 位置路线要求原点/航向对齐；姿态路线由同一入口核验姿态参考。
        # 未核实时拦住整个输出，不单独放行速度或加速度。
        if self._positionGate is not None:
            allowPosition, alignmentReason, alignmentMissing = self._positionGate()
            outcome.detail["alignment"] = alignmentReason
            outcome.detail["alignment_missing"] = list(alignmentMissing)
            if not allowPosition:
                self.counters["position_blocked_by_alignment"] += 1
                self.counters["last_alignment_reason"] = alignmentReason
                self.counters["setpoints_blocked"] += 1
                outcome.reasons.append({
                    "code": "local_frame_not_aligned",
                    "detail": (
                        "VIO/PX4 姿态参考未就绪或采样不可用" if self.outputHandler is not None else
                        "VIO 世界系与 PX4 局部 NED 未完成刚体对齐（原点/水平朝向）；"
                        "发位置 setpoint 无法证明落在 PX4 认为的目标处"
                    ),
                    "alignment": alignmentReason,
                    "missing_evidence": list(alignmentMissing),
                })
                # 停发与状态必须一致：不能 allow_setpoint=false 却报 OK
                outcome.stopFor("local_frame_not_aligned", alignmentReason)
                return False

        return True

    def _sendCommand(self, cmd, outcome: ControlOutcome) -> ControlOutcome:
        # 坐标与量纲转换（唯一实现在 px4_frames，含校验）
        try:
            rosSp = RosLocalSetpoint(
                position_m=(cmd.position.x, cmd.position.y, cmd.position.z),
                velocity_m_s=(cmd.velocity.x, cmd.velocity.y, cmd.velocity.z),
                acceleration_m_s2=(cmd.acceleration.x, cmd.acceleration.y, cmd.acceleration.z),
                yaw_rad=float(cmd.yaw),
                # 字段名注意：ROS 侧是 `yaw_dot_rad_s`、PX4 侧是 `yaw_rate_rad_s`；
                # `quadrotor_msgs/PositionCommand` 里的名字是 **`yaw_dot`**（不是 yaw_rate）。
                # 写错属性名会静默取到 0，所以这里显式读 yaw_dot 并保留回退。
                yaw_dot_rad_s=float(getattr(cmd, "yaw_dot", getattr(cmd, "yaw_rate", 0.0))),
            )
            # 加速度前馈是否启用由参数决定；type_mask 因此必须与模式一致
            # （PX4 会把被忽略的轴写成 NaN，模式与掩码不一致就是发错轴）。
            if self.outputHandler is not None:
                if not self.send_acceleration:
                    rosSp = replace(rosSp, acceleration_m_s2=(0., 0., 0.))
                outcome.sent = bool(self.outputHandler(rosSp))
                if outcome.sent:
                    self.counters["setpoints_sent"] += 1
                else:
                    self.counters["backend_send_failed"] += 1
                    outcome.stopFor("attitude_output_rejected")
                return outcome
            mode = ("position_velocity_acceleration" if self.send_acceleration
                    else "position_velocity")
            # 位置减平移后旋转；速度/加速度只旋转；偏航与偏航角速率同时换算。
            setpoint = rosLocalToNedSetpoint(rosSp, alignment=self.alignment)
            mask = TypeMask.forMode(mode, self.yaw_mode)
        except (FrameValidationError, ValueError) as exc:
            self.counters["conversion_errors"] += 1
            self.counters["last_conversion_error"] = str(exc)
            outcome.allow_setpoint = False
            outcome.reasons.append({"code": "frame_conversion", "detail": str(exc)})
            outcome.stopFor("frame_conversion", str(exc))
            return outcome

        # 下发：dry_run 由后端决定是否真的发出；后端返回 False 表示"没有成功发出"，
        # 因此如实反映，不把"没发出去"记成成功。
        sent = bool(self.backend.sendSetpoint(setpoint, type_mask=int(mask)))
        outcome.sent = sent
        if sent:
            self.counters["setpoints_sent"] += 1
        else:
            self.counters["backend_send_failed"] += 1
            try:
                diagnostics = self.backend.streamDiagnostics()
            except Exception:  # noqa: BLE001
                diagnostics = {}
            outcome.detail["backend_last_refusal"] = diagnostics.get("last_refusal")
        return outcome


LIFT_SOFT_VERTICAL_SPEED_M_S = .55


class Px4InterfaceNode(Node):
    def __init__(self, *, context=None, parameter_overrides=None) -> None:
        super().__init__("boom_birds_px4_interface", context=context, parameter_overrides=parameter_overrides)

        from .diagnostic_throttle import DiagnosticThrottle
        self.declare_parameter("diagnostic_rate_hz", 5.0)
        self._diagnosticThrottle = DiagnosticThrottle(float(self.get_parameter("diagnostic_rate_hz").value))
        self.declare_parameter("control_mode", "px4_position")
        self.declare_parameter("attitude_config_file", "")
        self.declare_parameter("allow_non_loopback", False)
        self.declare_parameter("allow_hardware_actions", False)
        self.declare_parameter("hardware_validation_note", "")
        self.control_mode = str(self.get_parameter("control_mode").value)
        if self.control_mode not in ("px4_position", "companion_attitude", "px4_velocity"):
            raise ValueError("unknown control_mode")
        self.declare_parameter("px4_local_feedback", False)
        self.px4LocalFeedback = bool(self.get_parameter("px4_local_feedback").value)
        self.declare_parameter("airborne_landing", False)
        self.airborneLanding = bool(self.get_parameter("airborne_landing").value)
        if self.airborneLanding and not self.px4LocalFeedback:
            raise ValueError("airborne_landing_requires_px4_local_feedback")
        self._localFeedback = None
        self._localFrameEpoch = None
        self._localPoseStamp = None
        self._localFeedbackNotBefore = -math.inf
        self._localObservedEpoch = None
        self._liftStarted = None
        self._liftGroundZ = None
        self._liftComplete = self.airborneLanding
        self._liftResetReference = None
        self._liftResetUsed = False
        self._liftOutputAt = None
        self._liftUpSpeed = 0.
        self._liftOverspeedSince = None
        self.declare_parameter("external_vision", False)
        if self.px4LocalFeedback and (self.control_mode != "px4_velocity"
                                     or self.get_parameter("external_vision").value):
            raise ValueError("px4_local_feedback_requires_velocity_without_external_vision")
        self.declare_parameter("external_vision_feedback_startup",False)
        self._fastVisionStartup=bool(self.get_parameter("external_vision_feedback_startup").value)
        from .external_vision import ExternalVisionStartup
        self._externalVisionStartup=ExternalVisionStartup()
        self._externalVisionReason="disabled"
        self._externalVisionPrepared=0
        self._externalVisionWarmUntil=None
        self._externalVisionLastStamp=None
        self._externalVisionLastPosition=None
        self.declare_parameter("recovery_mode", "off")
        self.declare_parameter("max_resume_gap_s", 1.0)
        self.declare_parameter("max_resume_position_jump_m", 0.3)
        self.declare_parameter("max_resume_attitude_jump_rad", 0.2)
        self.attitude_controller = None
        self.touchdown = None
        self._vioFeedback = None
        self._attitudeFeedbackError = "vio_missing"
        self._pendingAttitudeOdom = deque()
        self._attitudeFeedbackCounters = Counter()
        self._lastVioInputStampNs = None
        self._attitudeFeedbackEpoch = None
        self._attitudeConfigVerified = False
        self._flightTrialAuthorized = False
        if self.control_mode in ("companion_attitude", "px4_velocity"):
            from .attitude_control import AttitudeConfig, AttitudeController, TouchdownRamp
            from .velocity_guidance import VelocityConfig, VelocityGuidance
            import yaml
            path = str(self.get_parameter("attitude_config_file").value)
            if not path: raise ValueError("companion_attitude requires attitude_config_file")
            with open(path, encoding="utf-8") as f: profile = yaml.safe_load(f)
            controllerClass = VelocityGuidance if self.control_mode == "px4_velocity" else AttitudeController
            configClass = VelocityConfig if self.control_mode == "px4_velocity" else AttitudeConfig
            controllerSettings = dict(profile["controller"])
            if self._fastVisionStartup and self.control_mode == "px4_velocity":
                controllerSettings["alignment_samples"] = 3
            self.attitude_controller = controllerClass(
                configClass(**controllerSettings),
                recovery_mode=str(self.get_parameter("recovery_mode").value),
                max_resume_gap_s=float(self.get_parameter("max_resume_gap_s").value),
                max_resume_position_jump_m=float(self.get_parameter("max_resume_position_jump_m").value),
                max_resume_attitude_jump_rad=float(self.get_parameter("max_resume_attitude_jump_rad").value))
            self.touchdown = (None if self.control_mode == "px4_velocity" else
                              TouchdownRamp(self.attitude_controller.config.min_thrust))
            self._attitudeConfigVerified = (not self._fastVisionStartup and profile.get("hardware_verified") is True
                and bool(str(profile.get("evidence", "")).strip()))
            from .flight_trial import flightTrialApproved
            self._flightTrialAuthorized = self.control_mode == "px4_velocity" and flightTrialApproved(profile)
            self.attitudeProfileSource = str(profile.get("source", ""))
            if self.px4LocalFeedback and (not self._flightTrialAuthorized
                                          or controllerSettings.get("acceleration_feedforward", False)):
                raise ValueError("px4_local_feedback_requires_task1_trial_velocity_only")
        self.declare_parameter("position_cmd_topic", "/position_cmd")
        self.declare_parameter("odom_topic", DEFAULTS.odom_topic)
        self.declare_parameter("imu_topic", DEFAULTS.imu_topic)
        self.declare_parameter("depth_topic", DEFAULTS.depth_topic)
        self.declare_parameter("camera_health_topic", "")
        self.declare_parameter("status_topic", DEFAULTS.control_status_topic)
        # 允许的输入坐标系名：EGO 的 `world` 与契约里的 `global` 指的是同一个
        # 重力对齐、Z 轴向上的局部系（README 的目标架构里两者混用），因此都接受；
        # 其它名字一律拒绝（不做隐式坐标假设）。
        self.declare_parameter("frame_world", DEFAULTS.world_frame)
        self.declare_parameter("frame_world_aliases", ["world", "global", "map"])

        # ---- 局部系对齐（P1-2）：轴翻转之外的原点与水平朝向 ----
        # none                 : 只做轴变换，**不发位置 setpoint**（默认，最保守）
        # declared             : 声明 yaw 偏移（+可选平移），仍要求实测残差核实
        # identity             : 显式声明"两系同向且原点重合"（同源世界系/SITL），仍要求核实
        # unverified_test_only : 仅离线测试；跳过位置闸门，启动时打 ERROR
        self.declare_parameter("frame_alignment", "none")
        self.declare_parameter("frame_alignment_observed", False)
        #: 原点/平移关系的**证据**。航向核实证明不了原点：两个系可以朝向一致但原点相隔很远。
        #: true 表示"原点关系已核实"（例如 PX4 的 EKF 原点已由外部视觉融合定义在 VIO 原点上，
        #: 或已用实测数据标定出 translation_m）。未置位时位置 setpoint 不会被放行。
        self.declare_parameter("frame_alignment_origin_evidence", False)
        #: 原点证据的文字说明（写进状态，便于复核是谁、凭什么核实的）
        self.declare_parameter("frame_alignment_origin_note", "")
        self.declare_parameter("frame_alignment_yaw_offset_rad", 0.0)
        self.declare_parameter("frame_alignment_translation_m", [0.0, 0.0, 0.0])
        self.declare_parameter("frame_alignment_tolerance_rad", 0.0872664626)   # 5°
        self.declare_parameter("frame_alignment_required_samples", 10)
        self.declare_parameter("frame_alignment_max_tilt_rad", 0.35)            # 20°
        self.declare_parameter("frame_alignment_max_yaw_rate_rad_s", 0.5)

        self.declare_parameter("control_rate_hz", 50.0)
        self.declare_parameter("yaw_mode", "yaw")              # yaw | yaw_rate
        self.declare_parameter("send_acceleration", True)
        if self.control_mode in ("companion_attitude", "px4_velocity") and str(self.get_parameter("yaw_mode").value) != "yaw":
            raise ValueError("companion_attitude requires yaw angle mode")

        self.declare_parameter("backend", "fake")              # fake | mavros
        self.declare_parameter("dry_run", True)
        self.declare_parameter("fcu_url", "udp://127.0.0.1:14540@127.0.0.1:14580")
        self.declare_parameter("mavros_namespace", "/mavros")
        self.declare_parameter("allow_arming", False)
        self.declare_parameter("read_timeout_s", 0.05)
        # 后端自己的心跳超时（决定 isConnected()/能否发 setpoint）。
        # 必须与上面的 heartbeat_timeout_s 同量级，否则失效判定自相矛盾：
        # 默认 1.0 与 PX4 COM_OF_LOSS_T 对齐；不显式传参时后端自身默认 3.0。
        self.declare_parameter("backend_heartbeat_timeout_s", DEFAULTS.heartbeat_timeout_s)
        # 真实后端只在 connect() 里建链/绑定本地端口，不连就没法收发。
        # 因此启动时必须显式连接一次；连不上不致命（节点继续跑并把
        # connected=false / last_error 如实写进状态话题），但绝不静默跳过。
        self.declare_parameter("connect_on_start", True)

        # 失效阈值：唯一来源是 RuntimeConfig（config/runtime.yaml）。这里只用它作为
        # 声明默认值，节点实际生效值仍可被 -p / params 文件覆盖，但默认值不得另写一套。
        self.declare_parameter("setpoint_timeout_s", DEFAULTS.setpoint_timeout_s)
        self.declare_parameter("vio_timeout_s", DEFAULTS.vio_timeout_s)
        self.declare_parameter("imu_timeout_s", DEFAULTS.imu_timeout_s)
        self.declare_parameter("camera_timeout_s", DEFAULTS.camera_timeout_s)
        self.declare_parameter("heartbeat_timeout_s", DEFAULTS.heartbeat_timeout_s)
        self.declare_parameter("link_timeout_s", DEFAULTS.link_timeout_s)
        self.declare_parameter("recovery_required_samples", DEFAULTS.recovery_required_samples)

        self.frame_world = str(self.get_parameter("frame_world").value)
        aliases = self.get_parameter("frame_world_aliases").value
        self.frame_world_ok = {str(a) for a in (aliases or []) if str(a)} | {self.frame_world}
        self._cmd = None
        self._cmdFrameOk = True
        self.declare_parameter("sih_pid", 0)
        self.declare_parameter("sih_pause_setpoint", False)
        self.declare_parameter("sih_reject_offboard", False)
        self.declare_parameter("require_session", False)
        self.require_session = bool(self.get_parameter("require_session").value)
        if self.control_mode in ("companion_attitude", "px4_velocity") and not self.require_session:
            raise ValueError("companion_attitude requires session protocol")
        from boom_birds_control.control_protocol import ControlIngress
        self.ingress = ControlIngress(DEFAULTS.command_timeout_s)
        self._protocolAccepted = False
        self._protocolReason = "no_session"
        self._lastOutcome = None
        self._controlEpoch = None
        self._controlTrajectoryIndex = 0
        self._controlTrajectoryKey = None

        self.backend = self._makeBackend()
        self._sihSafety = None
        if str(self.get_parameter("backend").value) == "mavros":
            from .sih_guard import verifySihProcess
            sihPid = int(self.get_parameter("sih_pid").value)
            if verifySihProcess(sihPid):
                from .sih_safety import SihSafetyReader
                self._sihSafety = SihSafetyReader(sihPid, self.backend.readVehicleState)
        # PX4 重启可重建 EKF 局部原点；原有对齐证据在新启动周期不能沿用。
        self._alignmentEpoch: int | None = None
        self._alignmentRestartLatched = False
        # 阈值取自 RuntimeConfig（唯一来源），再用节点上实际生效的参数覆盖，
        # 因此不会出现"默认值抄错"或"文档与代码不一致"。
        requiredSignals = tuple(SignalId) if self.require_session else FailsafeConfig.required_signals
        advisorySignals = () if self.require_session else FailsafeConfig.advisory_signals
        if self.px4LocalFeedback:
            if not self.require_session or str(self.get_parameter("backend").value) != "mavros":
                raise ValueError("px4_local_feedback_requires_mavros_session")
            advisorySignals = (SignalId.VIO_POSE, SignalId.ODOM_EGO, SignalId.IMU, SignalId.CAMERA)
            requiredSignals = tuple(signal for signal in SignalId if signal not in advisorySignals)
        config = FailsafeConfig(
            timeouts={
                SignalId.SETPOINT: float(self.get_parameter("setpoint_timeout_s").value),
                SignalId.VIO_POSE: float(self.get_parameter("vio_timeout_s").value),
                SignalId.IMU: float(self.get_parameter("imu_timeout_s").value),
                SignalId.CAMERA: float(self.get_parameter("camera_timeout_s").value),
                SignalId.MAVLINK_LINK: float(self.get_parameter("link_timeout_s").value),
                SignalId.PX4_HEARTBEAT: float(self.get_parameter("heartbeat_timeout_s").value),
                SignalId.ODOM_EGO: float(self.get_parameter("vio_timeout_s").value),
            },
            required_signals=requiredSignals,
            advisory_signals=advisorySignals,
            recovery_fresh_samples=int(self.get_parameter("recovery_required_samples").value),
        )
        # 对齐必须在 Core 之前建立好（Core 用它做位置换算与闸门）
        self.alignment = self._makeAlignment()
        self._alignmentObserved = bool(
            self.get_parameter("frame_alignment_observed").value
        ) or bool(self.alignment.verified)
        self._alignmentResidual: YawAlignmentResidual | None = None
        if self.alignmentMode in ("declared", "identity") and not self._alignmentObserved:
            # 被动核实：拿 VIO 航向与 PX4 航向的残差判断两系是否真的对齐
            self._alignmentResidual = YawAlignmentResidual(
                tolerance_rad=float(self.get_parameter("frame_alignment_tolerance_rad").value),
                required_samples=int(
                    self.get_parameter("frame_alignment_required_samples").value
                ),
                max_tilt_rad=float(self.get_parameter("frame_alignment_max_tilt_rad").value),
                max_yaw_rate_rad_s=float(
                    self.get_parameter("frame_alignment_max_yaw_rate_rad_s").value
                ),
            )
        self.core = Px4InterfaceCore(
            self.backend, config,
            yaw_mode=str(self.get_parameter("yaw_mode").value),
            send_acceleration=bool(self.get_parameter("send_acceleration").value),
            alignment=self.alignment,
            positionGate=self._positionAllowedByAlignment,
            outputHandler=(self._sendVelocity if self.control_mode == "px4_velocity" else
                           self._sendAttitude if self.attitude_controller is not None else None),
        )

        from quadrotor_msgs.msg import PositionCommand

        if self.require_session:
            from boom_birds_interfaces.msg import ControlCommand, ExecutionStatus
            from boom_birds_interfaces.srv import VehicleAction
            self.create_subscription(ControlCommand, DEFAULTS.command_topic, self._onControlCommand, QOS_RELIABLE)
            self.pubExecution = self.create_publisher(ExecutionStatus, DEFAULTS.status_topic, QOS_RELIABLE)
            self.create_service(VehicleAction, DEFAULTS.action_service, self._vehicleAction)
        else:
            self.create_subscription(PositionCommand, self.get_parameter("position_cmd_topic").value,
                                     self._onPositionCmd, QOS_RELIABLE)
        if self.px4LocalFeedback:
            self._localPosePub = self.create_publisher(Odometry, "/boom_birds/px4/local_pose", QOS_RELIABLE)
        else:
            self.create_subscription(Odometry, self.get_parameter("odom_topic").value,
                                     self._onOdom, QOS_RELIABLE)
            self.create_subscription(Imu, self.get_parameter("imu_topic").value,
                                     self._onImu, QOS_SENSOR)
            cameraHealthTopic = (str(self.get_parameter("camera_health_topic").value)
                                 or str(self.get_parameter("depth_topic").value))
            self.create_subscription(CameraInfo if self._fastVisionStartup else Image,
                                     cameraHealthTopic, self._onDepth, QOS_RELIABLE)
        self.pubStatus = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), 10
        )

        rate = max(float(self.get_parameter("control_rate_hz").value), 1.0)
        self.create_timer(1.0 / rate, self._tick)
        # 显式建链：MavlinkPx4Backend 的 socket 只在 connect() 里创建，
        # 之前漏掉这一步会让节点永远收不到心跳、也永远不知道对端地址。
        self.declare_parameter("platform_config_file", "")
        self.declare_parameter("platform_test_only", False)
        self.platform = None
        platformPath = str(self.get_parameter("platform_config_file").value)
        if platformPath:
            from .platform_bridge import PlatformBridge
            self.platform = PlatformBridge(self, platformPath,
                bool(self.get_parameter("platform_test_only").value))
        if bool(self.get_parameter("connect_on_start").value):
            self._connectBackend()
        self.get_logger().info(
            f"Px4Interface 启动：backend={self.get_parameter('backend').value} "
            f"dry_run={self.get_parameter('dry_run').value} "
            f"arming={'ALLOWED' if self.get_parameter('allow_arming').value else 'disabled'} "
            f"rate={rate}Hz cmd={self.get_parameter('position_cmd_topic').value}"
        )
        self.get_logger().warn(
            "只发高层 setpoint；停发 setpoint 不等于 PX4 已悬停或已安全接管——"
            "飞控侧动作取决于 failsafe 配置，必须在 SITL/实机验证"
        )
        # 对齐状态必须在启动时就讲清楚，不能让"能发位置"这件事被默认为已成立
        allowed, reason, missing = self._positionAllowedByAlignment()
        if self.attitude_controller is not None:
            if not allowed:
                self.get_logger().warn(f"速度导引反馈尚未就绪（{reason}）")
        elif self.alignmentMode == "unverified_test_only":
            self.get_logger().error(
                "frame_alignment=unverified_test_only：已跳过坐标系对齐闸门，"
                "位置 setpoint 未经验证。此模式**只允许用于离线测试**，绝不可用于实机。"
            )
        elif not allowed:
            self.get_logger().warn(
                f"坐标系对齐不完整（reason={reason}）：**不会下发位置 setpoint**。"
                "缺失的证据：" + "；".join(missing) +
                "。注意航向核实（YawAlignmentResidual）**只**覆盖水平朝向，"
                "证明不了原点——两个系可以朝向一致但原点相隔很远。"
            )

    @property
    def alignmentMode(self) -> str:
        return str(self.get_parameter("frame_alignment").value)

    def _makeAlignment(self) -> LocalFrameAlignment:
        mode = str(self.get_parameter("frame_alignment").value)
        if mode not in ("none", "declared", "identity", "unverified_test_only"):
            raise RuntimeError(
                f"未知 frame_alignment：{mode}"
                "（可用：none | declared | identity | unverified_test_only）"
            )
        if mode == "unverified_test_only":
            backendKind = str(self.get_parameter("backend").value)
            dryRun = bool(self.get_parameter("dry_run").value)
            if backendKind != "fake" and not dryRun:
                raise RuntimeError(
                    "frame_alignment=unverified_test_only 只允许 Fake 后端或 "
                    "dry_run=true；真实 MAVLink 发送必须提供对齐证据"
                )
        rawT = self.get_parameter("frame_alignment_translation_m").value or [0.0, 0.0, 0.0]
        translation = tuple(float(v) for v in list(rawT)[:3])
        if len(translation) != 3:
            raise RuntimeError("frame_alignment_translation_m 必须是 3 个分量")
        yaw = float(self.get_parameter("frame_alignment_yaw_offset_rad").value)
        observed = bool(self.get_parameter("frame_alignment_observed").value)

        # identity 的语义是"两系同向且原点重合"。若同时配了非零偏移/平移，
        # 配置自相矛盾：不能一边声明"同向同原点"一边给出偏移量，否则放行依据就说不清。
        if mode == "identity":
            if abs(yaw) > 1e-12:
                raise RuntimeError(
                    "frame_alignment=identity 却配置了非零 "
                    f"frame_alignment_yaw_offset_rad={yaw}：identity 表示两系同向同原点，"
                    "需要用 declared 表达非零偏移"
                )
            if max(abs(v) for v in translation) > 1e-12:
                raise RuntimeError(
                    "frame_alignment=identity 却配置了非零 "
                    f"frame_alignment_translation_m={translation}：identity 表示原点重合，"
                    "需要用 declared 表达非零平移"
                )
        return LocalFrameAlignment(
            yaw_offset_rad=yaw,
            translation_m=translation,       # type: ignore[arg-type]
            verified=observed,
            source=mode,
        )

    def _originEvidence(self) -> bool:
        """原点/平移关系是否有证据。**航向核实不能替代它。**"""
        return (
            not self._alignmentRestartLatched
            and bool(self.get_parameter("frame_alignment_origin_evidence").value)
        )

    def _refreshAlignmentEpoch(self) -> None:
        """PX4 启动周期变化后闭锁旧对齐；须重新核实并重启本节点。"""
        try:
            state = self.backend.readVehicleState()
            value = state.restart_epoch
            resetEpoch = state.frame_reset_epoch
            if value is None:
                return
            epoch = value
        except (RuntimeError, AttributeError) as exc:
            # 后端失联由 Core 处理；状态诊断不得崩溃，但必须留痕。
            counters = getattr(getattr(self, "core", None), "counters", None)
            if isinstance(counters, dict):
                counters["alignment_epoch_read_errors"] = counters.get("alignment_epoch_read_errors", 0) + 1
            self.get_logger().debug(f"对齐 epoch 读取失败：{exc}")
            return
        if self._alignmentEpoch is None:
            self._alignmentEpoch = epoch
        elif (epoch != self._alignmentEpoch
              or resetEpoch != getattr(self, "_alignmentResetEpoch", resetEpoch)):
            self._alignmentEpoch = epoch
            self._alignmentRestartLatched = True
            if self._alignmentResidual is not None:
                self._alignmentResidual.reset()
            self.get_logger().error(
                "PX4 重启或估计器重置：旧航向与原点对齐证据已失效；停止位置 setpoint。"
                "重新核实两项证据后重启本节点。"
            )

        self._alignmentResetEpoch = resetEpoch

    def _yawEvidence(self) -> tuple[bool, str]:
        """水平朝向是否已核实。返回 (已核实, 说明)。"""
        if self._alignmentRestartLatched:
            return False, "alignment_invalidated_after_px4_restart"
        if self._alignmentObserved:
            return True, "frame_alignment_observed"
        residual = self._alignmentResidual
        if residual is None:
            return False, "yaw_residual_not_configured"
        if not residual.yaw_verified:
            return False, "yaw_not_verified"
        # 首次通过时记录一次，避免每帧重复刷日志
        if not getattr(self, "_yawVerifiedLogged", False):
            self._yawVerifiedLogged = True
            self.get_logger().info(
                "水平朝向已核实：yaw 残差均值="
                f"{residual.mean_residual_rad:.6f} rad（{residual.samples} 个样本，容差 "
                f"{residual.tolerance_rad:.6f} rad）。注意这**只**覆盖航向，"
                "原点/平移仍需单独证据。"
            )
        return True, "yaw_verified"

    def _positionAllowedByAlignment(self) -> tuple[bool, str, list]:
        """位置 setpoint 是否允许下发 → (allow, reason, missing_evidence)。"""
        if getattr(self, "px4LocalFeedback", False):
            ready, reason = self._localFeedbackReady()
            return ready, reason, [] if ready else ["PX4 local position/attitude"]
        if self.attitude_controller is not None:
            if self.control_mode == "px4_velocity":
                ready, reason = self._velocityReady()
                if not ready: return False, reason, ["PX4 velocity estimate"]
            if self.attitude_controller.ready and self._vioFeedback is not None:
                state = self.backend.readVehicleState()
                age = state.attitude_age_s
                if age is not None and 0 <= age <= DEFAULTS.pose_timeout_s:
                    return True, "attitude_reference_verified_no_position_origin_required", []
            return False, self.attitude_controller.latched or self._attitudeFeedbackError, ["VIO/FCU attitude samples"]
        self._refreshAlignmentEpoch()
        mode = self.alignmentMode
        if mode == "none":
            return False, "frame_alignment_none", [
                "水平朝向未核实", "原点/平移未核实",
            ]
        if self._alignmentRestartLatched:
            return False, "alignment_invalidated_after_px4_restart", [
                "PX4 重启后须重新核实水平朝向及原点/平移，并重启本节点",
            ]
        if mode == "unverified_test_only":
            return True, "frame_alignment_unverified_test_only", []

        yawOk, yawReason = self._yawEvidence()
        originOk = self._originEvidence()
        missing = []
        if not yawOk:
            missing.append("水平朝向未核实（等 VIO/PX4 航向残差达标）")
        if not originOk:
            missing.append(
                "原点/平移无证据（需 frame_alignment_origin_evidence=true："
                "外部视觉融合把 EKF 原点定义在 VIO 原点上，或已实测标定 translation_m）"
            )
        if yawOk and originOk:
            return True, f"yaw_verified+origin_evidence({mode})", []
        reason = "yaw_verified_origin_unknown" if yawOk else f"not_aligned({yawReason})"
        return False, reason, missing

    def alignmentReport(self) -> dict:
        allow, reason, missing = self._positionAllowedByAlignment()
        if self.control_mode in ("companion_attitude", "px4_velocity"):
            return dict(mode="vio_attitude_reference", covers="gravity_and_yaw_only", position_allowed=allow,
                position_reason=reason, missing_evidence=list(missing),
                yaw_offset_rad=self.attitude_controller.offset,
                position_origin_alignment_required=False, latched=self.attitude_controller.latched)
        report = self.alignment.to_dict()
        report.update({
            "mode": self.alignmentMode,
            "observed_yaw": bool(self._alignmentObserved and not self._alignmentRestartLatched),
            "origin_evidence": self._originEvidence(),
            "configured_yaw_evidence": bool(self._alignmentObserved),
            "configured_origin_evidence": bool(
                self.get_parameter("frame_alignment_origin_evidence").value
            ),
            "origin_note": str(self.get_parameter("frame_alignment_origin_note").value),
            "px4_restart_epoch": self._alignmentEpoch,
            "invalidated_after_px4_restart": self._alignmentRestartLatched,
            "position_allowed": allow,
            "position_reason": reason,
            "missing_evidence": list(missing),
            "covers": (
                "unverified_test_only" if self.alignmentMode == "unverified_test_only"
                else "yaw_and_origin" if allow else "not_fully_aligned"
            ),
        })
        if self._alignmentResidual is not None:
            report["yaw_residual"] = self._alignmentResidual.to_dict()
        return report

    def noteYawObservation(self, rosYawRad: float, rosMonoS: float | None = None) -> None:
        """用 VIO 航向与 PX4 航向的残差被动核实**航向**（不发任何指令）。

        姿态缺失/过期、或两个消息的本机到达时刻差过大时，采样会被拒绝
        （并计入诊断）。到达时差不是曝光/姿态测量时差，真机仍须核验。
        绝不把缺失的姿态当成 0：那会把"没观测到"读成"水平且不转"。
        """
        self._refreshAlignmentEpoch()
        residual = self._alignmentResidual
        if residual is None or self._alignmentObserved or self._alignmentRestartLatched:
            return
        try:
            state = self.backend.readVehicleState()
        except Exception:  # noqa: BLE001 —— 读不到就只是"还没法核实"
            return
        if state is None:
            return
        px4Yaw = getattr(state, "yaw_rad", None)
        if px4Yaw is None:
            return
        residual.observe(
            rosYawRad=float(rosYawRad),
            px4YawRad=float(px4Yaw),
            declaredYawOffsetRad=float(self.alignment.yaw_offset_rad),
            # 缺失就传 None（不可用 0 顶替）
            roll_rad=getattr(state, "roll_rad", None),
            pitch_rad=getattr(state, "pitch_rad", None),
            yaw_rate_rad_s=getattr(state, "yaw_rate_rad_s", None),
            rosMonoS=rosMonoS,
            px4MonoS=getattr(state, "attitude_received_mono_s", None),
            attitude_age_s=getattr(state, "attitude_age_s", None),
        )

    def _makeBackend(self):
        kind = str(self.get_parameter("backend").value)
        if kind == "fake":
            from .px4_backend import FakePx4Backend

            return FakePx4Backend(
                heartbeat_timeout_s=float(
                    self.get_parameter("backend_heartbeat_timeout_s").value
                )
            )
        if kind == "mavros":
            from .mavros_backend import MavrosPx4Backend

            return MavrosPx4Backend(self,
                observation_topic='/boom_birds/mavros/control_observations' if self._fastVisionStartup else None,
                fcu_url=str(self.get_parameter("fcu_url").value),
                namespace=str(self.get_parameter("mavros_namespace").value),
                control_mode=self.control_mode,
                sih_pid=int(self.get_parameter("sih_pid").value),
                allow_non_loopback=bool(self.get_parameter("allow_non_loopback").value),
                allow_arming_on_non_loopback=bool(self.get_parameter("allow_hardware_actions").value),
                dry_run=bool(self.get_parameter("dry_run").value),
                allow_arming=bool(self.get_parameter("allow_arming").value),
                read_timeout_s=float(self.get_parameter("read_timeout_s").value),
                heartbeat_timeout_s=float(
                    self.get_parameter("backend_heartbeat_timeout_s").value
                ),
            )
        raise RuntimeError(f"未知 backend：{kind}（可用：fake | mavros）")

    def _connectBackend(self) -> bool:
        """启动时建链一次。失败不抛异常：状态话题里的 backend 字段会如实反映。"""
        try:
            ok = bool(self.backend.connect())
        except Exception as exc:  # noqa: BLE001 —— 建链失败必须可见但不应致命
            self.get_logger().error(f"后端建链异常：{exc}")
            return False
        try:
            diagnostics = self.backend.streamDiagnostics()
        except Exception:  # noqa: BLE001
            diagnostics = {}
        self.get_logger().info(
            f"后端建链{'成功' if ok else '失败'}：connection={diagnostics.get('connection')!r} "
            f"local_endpoint={diagnostics.get('local_endpoint')!r} "
            f"connected={diagnostics.get('connected')!r} "
            f"last_error={diagnostics.get('last_error')!r}"
        )
        if not ok:
            self.get_logger().warn(
                "后端未建链：不会下发任何 setpoint，直到链路建立（状态话题里 connected=false）"
            )
        return ok

    # ---------------------------------------------------------------- 回调

    def _onPositionCmd(self, msg) -> None:
        if getattr(self, "platform", None) is not None and self.platform.ownsOutput:
            return
        now = time.monotonic()
        frameId = str(getattr(msg.header, "frame_id", "") or "")
        if not frameId or frameId not in self.frame_world_ok:
            # 坐标系不匹配是安全相关错误：不做隐式假设，直接当失效处理
            self._cmdFrameOk = False
            self.core.counters["position_cmd_frame_mismatch"] += 1
            self.core.onPlanningRejected(now, f"frame_id={frameId} 不在允许集合")
            self._cmd = None
            self.get_logger().warn(
                f"PositionCommand.frame_id={frameId!r} 不在允许集合 "
                f"{sorted(self.frame_world_ok)} 中：拒绝该指令（不做隐式坐标假设）",
                throttle_duration_sec=5.0,
            )
            return
        self._cmdFrameOk = True
        if self.core.onPositionCmd(msg, now):
            self._cmd = msg
        else:
            self._cmd = None      # 非 READY：立即失效，不沿用旧轨迹

    def _onControlCommand(self, msg):
        if getattr(self, "platform", None) is not None and self.platform.ownsOutput:
            self._protocolAccepted = False
            return
        from boom_birds_control.control_protocol import Command, CANCEL
        from types import SimpleNamespace
        vector = lambda v: (v.x, v.y, v.z)
        cmd = Command(msg.session_id, msg.trajectory_id, msg.sequence,
                      msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                      msg.valid_for.sec + msg.valid_for.nanosec * 1e-9,
                      msg.command_type, msg.header.frame_id, vector(msg.position),
                      vector(msg.velocity), vector(msg.acceleration), msg.yaw, msg.yaw_rate,
                      getattr(msg,"landing",False), getattr(msg,"ground_z_world_m",0.))
        self._protocolAccepted, self._protocolReason = self.ingress.receive(
            cmd, self.get_clock().now().nanoseconds * 1e-9, time.monotonic())
        if not self._protocolAccepted:
            return
        if cmd.kind == CANCEL:
            self._cmd = None
            self.core.onPlanningRejected(time.monotonic(), "cancelled")
            return
        key = (msg.session_id, msg.trajectory_id)
        if key != self._controlTrajectoryKey:
            self._controlTrajectoryIndex += 1
            self._controlTrajectoryKey = key
        legacy = SimpleNamespace()
        legacy.header = msg.header
        legacy.trajectory_id = self._controlTrajectoryIndex
        legacy.trajectory_flag = FLAG_READY
        legacy.position = msg.position
        legacy.velocity = msg.velocity
        legacy.acceleration = msg.acceleration
        legacy.yaw = msg.yaw
        legacy.yaw_dot = msg.yaw_rate
        legacy.landing = cmd.landing
        legacy.ground_z_world_m = cmd.ground_z_world_m
        self._onPositionCmd(legacy)
        if self._cmd is None:
            self.ingress.cancel("frame_or_planner_rejected")
            self._protocolAccepted = False

    def _vehicleAction(self, request, response):
        from boom_birds_interfaces.srv import VehicleAction
        action = request.action
        response.accepted = False
        response.session_id = self.ingress.session
        response.reason = "rejected"
        if getattr(self, "platform", None) is not None and self.platform.ownsOutput:
            if action in (VehicleAction.Request.CANCEL, VehicleAction.Request.LAND):
                self.platform.executor.cancel("manual_cancel")
            else:
                response.reason = "platform_owns_output"
                return response
        if action == VehicleAction.Request.OPEN_SESSION:
            if getattr(self, "airborneLanding", False):
                state = self.backend.readVehicleState()
                self._observeControlEpoch(state)
                self._updateLocalFeedback()
                if (self.ingress.session or not self._airborneManual(state) or not state.armed
                        or state.landed_state != 2 or state.landed_age_s is None
                        or not 0 <= state.landed_age_s <= DEFAULTS.landed_state_timeout_s):
                    response.reason = "airborne_manual_session_required"
                    return response
                ready, reason = self._localFeedbackReady()
                if not ready:
                    response.reason = reason
                    return response
            self._cmd = None
            # 开会话本身**不是**规划拒绝：早先这里调 onPlanningRejected("newSession")，
            # 于是每次开会话都把闸门永久闭锁（该原因只能由 clearPlanningRejected
            # 清除，而没有任何地方调它），整条会话链路一个 setpoint 都发不出去。
            # 正确语义：开会话 = 清掉上一轮的规划拒绝闭锁，等新轨迹重新武装。
            self.core.monitor.clearPlanningRejected()
            if self.touchdown is not None: self.touchdown.reset()
            if self.control_mode == "px4_velocity": self.attitude_controller.resetOutput()
            if getattr(self, "px4LocalFeedback", False):
                self._liftStarted = self._liftGroundZ = self._liftResetReference = None
                self._liftComplete = getattr(self, "airborneLanding", False)
                self._liftResetUsed = False
                self._liftOutputAt = self._liftOverspeedSince = None
                self._liftUpSpeed = 0.
            response.session_id = self.ingress.openSession()
            # 会话在**开会话这一刻**绑定到观测到的飞控启动周期：之后只要 PX4 重启，
            # 旧会话立即作废，必须重新开会话。先前只在周期评估里建立基线，于是
            # "开会话之后、第一次 tick 之前"发生的重启会被漏掉（旧会话被沿用到
            # 一个已经重启过的飞控上）。
            try:
                self._controlEpoch = self.backend.readVehicleState().restart_epoch
            except Exception:  # noqa: BLE001 —— 读不到就不建立基线，交由周期评估处理
                self._controlEpoch = None
            response.accepted = True
            response.reason = "session_opened"
            return response
        if not self.ingress.session or request.session_id != self.ingress.session:
            response.reason = "old_session"
            return response
        if action == VehicleAction.Request.CANCEL:
            self._cmd = None
            self.ingress.close("manual_cancel")
            self.core.onPlanningRejected(time.monotonic(), "manual_cancel")
            response.accepted = True
            response.reason = "cancelled"
            return response
        if action == VehicleAction.Request.OFFBOARD and (self._lastOutcome is None or not self._lastOutcome.sent or self.ingress.active(self.get_clock().now().nanoseconds * 1e-9, time.monotonic()) is None):
            response.reason = "setpoint_not_streaming"
            return response
        if str(self.get_parameter("backend").value) == "mavros":
            from boom_birds_control.sih_guard import verifySihProcess
            if not verifySihProcess(int(self.get_parameter("sih_pid").value)) and not self._hardwareActionsAllowed():
                response.reason = "sih_or_hardware_authorization_missing"
                return response
        if action == VehicleAction.Request.OFFBOARD and bool(self.get_parameter("sih_reject_offboard").value):
            from boom_birds_control.sih_guard import verifySihProcess
            if verifySihProcess(int(self.get_parameter("sih_pid").value)):
                response.reason = "sih_injected_mode_rejection"
                return response
        if self.control_mode in ("companion_attitude", "px4_velocity") and action in (
                VehicleAction.Request.TAKEOFF, VehicleAction.Request.HOLD, VehicleAction.Request.RETURN):
            response.reason = "position_mode_action_not_supported"
            return response
        if action == VehicleAction.Request.DISARM:
            state = self.backend.readVehicleState()
            if state.landed_state == 1 and state.landed_age_s is not None and state.landed_age_s <= DEFAULTS.landed_state_timeout_s:
                response.accepted = self.backend.arm(False)
            else:
                response.reason = "disarm_requires_fresh_landed"
                return response
        elif action == VehicleAction.Request.ARM:
            if getattr(self, "airborneLanding", False):
                response.reason = "airborne_landing_disallows_arm"
                return response
            if self.attitude_controller is not None and (not self._positionAllowedByAlignment()[0]
                    or not self.backend.readVehicleState().is_offboard
                    or self._lastOutcome is None or not self._lastOutcome.sent):
                response.reason = "attitude_reference_unverified"
                return response
            response.accepted = self.backend.arm(True)
        else:
            modes = {VehicleAction.Request.TAKEOFF: "auto:takeoff", VehicleAction.Request.HOLD: "auto:loiter",
                     VehicleAction.Request.OFFBOARD: "offboard", VehicleAction.Request.LAND: "auto:land",
                     VehicleAction.Request.RETURN: "auto:rtl"}
            if action in modes:
                response.accepted = self.backend.set_mode(modes[action])
        response.reason = "command_sent_await_observation" if response.accepted else "backend_rejected"
        return response

    def _publishExecution(self, outcome):
        from boom_birds_interfaces.msg import ExecutionStatus
        started = time.monotonic()
        state = self.backend.readVehicleState()
        afterState = time.monotonic()
        msg = ExecutionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.control_mode = self.control_mode
        msg.control_pose_age_s = float("inf")
        msg.control_yaw_world_rad = float("nan")
        local = getattr(self, "px4LocalFeedback", False)
        feedback = self._localFeedback if local else self._vioFeedback
        if self.attitude_controller is not None and feedback is not None:
            p, v, q, observed = feedback
            msg.control_pose_age_s = max(0., time.monotonic() - observed)
            msg.control_pose_known = msg.control_pose_age_s <= DEFAULTS.pose_timeout_s
            msg.control_position_world.x, msg.control_position_world.y, msg.control_position_world.z = p
            msg.control_velocity_world.x, msg.control_velocity_world.y, msg.control_velocity_world.z = v
            from .frames import quatToRot
            rv = quatToRot(q)
            msg.control_yaw_world_rad = math.atan2(rv[1,0], rv[0,0])
        msg.session_id = self.ingress.session
        msg.trajectory_id = self.ingress.trajectory
        msg.sequence = self.ingress.sequence
        msg.accepted = self._protocolAccepted and self.ingress.current is not None
        msg.sending = outcome.sent
        msg.offboard_confirmed = state.connected and state.is_offboard and state.heartbeat_age_s is not None and state.heartbeat_age_s <= DEFAULTS.heartbeat_timeout_s
        msg.connected, msg.armed = state.connected, state.armed
        # 速度路线请求 5 Hz 落地状态，失联窗口沿用原配置。
        msg.landed_known = (state.landed_state is not None and state.landed_age_s is not None
                            and state.landed_age_s <= DEFAULTS.landed_state_timeout_s)
        msg.landed_state = state.landed_state or 0
        msg.mode = state.mode_name or "unknown"
        # 只报主模式区分不了 AUTO Land 与 AUTO Return（mainMode 都是 auto）。
        # 这里发**实际观测到**的完整模式名，恢复逻辑与验收都按它判断。
        msg.mode_detail = state.mode_detail or "unknown"
        msg.custom_main_mode = int(state.custom_main_mode or 0)
        msg.custom_sub_mode = int(state.custom_sub_mode or 0)
        msg.restart_epoch = state.restart_epoch
        msg.current_mode_detail = state.current_mode_detail or "unknown"
        msg.intended_mode_detail = state.intended_mode_detail or "unknown"
        msg.current_mode_age_s = state.current_mode_age_s if state.current_mode_age_s is not None else float("inf")
        msg.frame_reset_epoch = state.frame_reset_epoch
        msg.frame_reset_known = state.frame_reset_age_s is not None
        msg.frame_reset_age_s = state.frame_reset_age_s if state.frame_reset_age_s is not None else float("inf")
        safety = self._sihSafety.snapshot() if self._sihSafety is not None else ("unknown", "", float("inf"))
        msg.px4_safety_mode, msg.px4_failsafe_cause, msg.px4_safety_age_s = safety
        msg.heartbeat_age_s = state.heartbeat_age_s if state.heartbeat_age_s is not None else float("inf")
        msg.position_age_s = state.position_age_s if state.position_age_s is not None else float("inf")
        msg.landed_age_s = state.landed_age_s if state.landed_age_s is not None else float("inf")
        msg.position_known = state.position_ned_m is not None and state.velocity_ned_m_s is not None
        if msg.position_known:
            msg.position_ned.x, msg.position_ned.y, msg.position_ned.z = state.position_ned_m
            msg.velocity_ned.x, msg.velocity_ned.y, msg.velocity_ned.z = state.velocity_ned_m_s
        msg.sensors_ready = outcome.detail.get("sensors_ready", False)
        msg.attitude_known = state.yaw_rad is not None and state.attitude_age_s is not None
        msg.yaw_ned_rad = float(state.yaw_rad) if state.yaw_rad is not None else float("nan")
        msg.attitude_age_s = state.attitude_age_s if state.attitude_age_s is not None else float("inf")
        msg.alignment_valid = (self.attitude_controller.ready if self.attitude_controller is not None
                               else self._positionAllowedByAlignment()[0])
        if local:
            msg.alignment_valid = ((self._localFrameEpoch is not None or self._liftResetReference is not None)
                                   and not self.attitude_controller.latched)
            msg.sensors_ready = self._localFeedbackReady()[0]
        elif self.control_mode == "px4_velocity":
            msg.sensors_ready = msg.sensors_ready and self._velocityReady()[0]
        msg.alignment_yaw_offset_rad = self.alignment.yaw_offset_rad
        msg.alignment_translation_m.x, msg.alignment_translation_m.y, msg.alignment_translation_m.z = self.alignment.translation_m
        msg.reasons = [str(r.get("code", "unknown")) for r in outcome.reasons]
        if self._protocolReason != "accepted":
            msg.reasons.append(self._protocolReason)
        beforePublish = time.monotonic()
        self.pubExecution.publish(msg)
        finished = time.monotonic()
        if finished - started > .05:
            self.get_logger().warning(
                f"BB_EXECUTION_DELAY state={afterState-started:.6f} "
                f"message={beforePublish-afterState:.6f} "
                f"publish={finished-beforePublish:.6f}")

    @staticmethod
    def _yawFromQuaternion(q) -> float:
        """四元数 → yaw（仅用于对齐核实，不参与控制换算）。"""
        import math

        x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def _onOdom(self, msg, info=None) -> None:
        """VIO 里程计到达：记新鲜度 + 用其航向被动核实坐标系对齐。"""
        if self.attitude_controller is not None and info is not None:
            gid = bytes(info.publisher_gid)
            previous = getattr(self,"_vioPublisherGid",None)
            if previous is not None and gid != previous:
                self.attitude_controller.invalidate("vio_producer_changed")
                self._vioFeedback = None
                if hasattr(self, "_pendingAttitudeOdom"):
                    self._pendingAttitudeOdom.clear()
                return
            self._vioPublisherGid = gid
        self.noteYawObservation(
            self._yawFromQuaternion(msg.pose.pose.orientation),
            rosMonoS=time.monotonic(),
        )
        if self.attitude_controller is not None:
            self._queueAttitudeOdom(msg)
        else:
            self._onOdomImpl(msg)

    def _hardwareActionsAllowed(self):
        return (self.control_mode in ("companion_attitude", "px4_velocity")
                and bool(self.get_parameter("allow_hardware_actions").value)
                and bool(str(self.get_parameter("hardware_validation_note").value).strip())
                and (self._attitudeConfigVerified or getattr(self,"_flightTrialAuthorized",False)))

    @staticmethod
    def _airborneManual(state):
        return state.connected and state.mode_name in MANUAL_FLIGHT_MODES

    def _clearLocalFeedback(self):
        self._localFeedback = self._localPoseStamp = self._localFrameEpoch = None
        self._localFeedbackNotBefore = time.monotonic()
        self._localObservedEpoch = None

    def _updateLocalFeedback(self):
        from .attitude_control import NED_TO_ENU, px4AttitudeEnuFlu
        from .frames import rotToQuat
        from rclpy.time import Time

        state = self.backend.readVehicleState()
        epoch = (state.restart_epoch, state.frame_reset_epoch)
        previousEpoch = self._localObservedEpoch if self.airborneLanding else self._localFrameEpoch
        self._localObservedEpoch = epoch
        if previousEpoch is not None and epoch != previousEpoch:
            flowReset = (self._liftStarted is not None and not self._liftComplete
                         and not self._liftResetUsed and self._localFeedback is not None
                         and epoch[0] == previousEpoch[0])
            if flowReset:
                self._liftResetUsed = True
                self._liftResetReference = self._localFeedback
            manualBeforeSession = (self.airborneLanding and not self.ingress.session
                                   and self._airborneManual(state))
            self._localFeedback = self._localPoseStamp = self._localFrameEpoch = None
            if self.airborneLanding:
                self._localFeedbackNotBefore = time.monotonic()
            if (self.ingress.session or state.armed) and not (flowReset or manualBeforeSession):
                self.attitude_controller.invalidate("px4_local_frame_reset")
        age = state.position_age_s
        if (self.attitude_controller.latched or not state.connected or age is None
                or not 0 <= age <= DEFAULTS.pose_timeout_s
                or state.position_ned_m is None or state.velocity_ned_m_s is None):
            return
        observed = time.monotonic() - age
        if self._localFeedback is not None and observed <= self._localFeedback[3] + .001:
            return
        tolerance = DEFAULTS.depth_pose_sync_tolerance_s
        # 位置及可与它配对的姿态都须晚于重置检测。
        if observed - tolerance <= self._localFeedbackNotBefore:
            return
        angles = self.backend.attitudeAt(observed, tolerance)
        if angles is None or not all(math.isfinite(x) for x in (*state.position_ned_m, *state.velocity_ned_m_s, *angles)):
            return
        position = tuple(NED_TO_ENU @ state.position_ned_m)
        velocity = tuple(NED_TO_ENU @ state.velocity_ned_m_s)
        attitude = rotToQuat(px4AttitudeEnuFlu(*angles))
        if self._liftResetReference is not None:
            oldPosition, _, oldAttitude, oldObserved = self._liftResetReference
            if (not 0 < observed-oldObserved <= DEFAULTS.pose_timeout_s
                    or abs(position[2]-oldPosition[2]) > .08
                    or math.dist(position[:2],oldPosition[:2]) > .15
                    or abs(float(np.dot(attitude, oldAttitude))) < math.cos(.05)):
                self.attitude_controller.invalidate("px4_local_frame_reset")
                return
            self._liftResetReference = None
        sampleStamp = getattr(self.backend, "localFeedbackStamp", None)
        stamp = (sampleStamp(state) if sampleStamp is not None else
                 self.get_clock().now().nanoseconds - int(age * 1e9))
        if stamp == self._localPoseStamp:
            return
        if stamp <= 0 or (self._localPoseStamp is not None and stamp < self._localPoseStamp):
            self._localFeedback = None
            # 等 MAVROS 确认时钟代次，再接收新时间线上的位姿。
            if not (self.airborneLanding and not self.ingress.session and self._airborneManual(state)):
                self.attitude_controller.invalidate("px4_local_pose_clock_reset")
            return
        self._localFrameEpoch = epoch
        self._localPoseStamp = stamp
        self._localFeedback = position, velocity, attitude, observed
        msg = Odometry()
        msg.header.stamp = Time(nanoseconds=stamp).to_msg()
        msg.header.frame_id = self.frame_world
        msg.child_frame_id = DEFAULTS.body_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = position
        q = msg.pose.pose.orientation
        q.x, q.y, q.z, q.w = attitude
        self._localPosePub.publish(msg)

    def _localFeedbackReady(self):
        ready, reason = self._velocityReady()
        if not ready:
            return ready, reason
        if (self._localFeedback is None
                or not 0 <= time.monotonic()-self._localFeedback[3] <= DEFAULTS.pose_timeout_s):
            return False, "px4_local_pose_or_attitude_stale"
        return True, "ready"

    def _velocityReady(self):
        if getattr(self, "px4LocalFeedback", False):
            if self.attitude_controller.latched:
                return False, self.attitude_controller.latched
            if not getattr(self, "_liftComplete", True):
                return self.backend.localLiftReady()
            ready, reason = self.backend.localEstimatorReady()
            return self.backend.hoverEstimatorReady() if ready else (ready, reason)
        self.backend.external_vision_required=bool(self.get_parameter("external_vision").value)
        check = getattr(self.backend, "velocityControlReady", None)
        if check is None:
            return False, "px4_velocity_evidence_unavailable"
        ready, reason = check()
        if not ready: return ready, reason
        reference=self.attitude_controller
        if reference.ready and self._vioFeedback is not None:
            from .velocity_guidance import VelocitySetpoint,velocityToNed
            predicted=velocityToNed(VelocitySetpoint(self._vioFeedback[1],(0.,0.,0.),0.),reference.offset)
            actual=self.backend.readVehicleState().velocity_ned_m_s
            if np.linalg.norm(np.asarray(actual)-predicted.velocity_m_s)>reference.config.max_feedback_velocity_error:
                return False,"px4_vio_velocity_disagreement"
        hover = getattr(self.backend, "hoverEstimatorReady", None)
        ready,reason=hover() if hover is not None else (False, "PX4_hover_estimator_evidence_missing")
        if ready and bool(self.get_parameter("external_vision").value):
            check=getattr(self.backend,"externalVisionReady",None)
            return check() if check is not None else (False,"external_vision_evidence_missing")
        return ready,reason

    def _restartVisionBootstrap(self):
        c = self.attitude_controller
        if (getattr(self,"control_mode",None) != "px4_velocity" or c.latched or c.offset is not None
                or not getattr(self,"require_session",False)
                or getattr(getattr(self,"ingress",None),"session",None) != ""
                or getattr(self, "_externalVisionBootstrapRestarts", 0) >= 2):
            return False
        state = self.backend.readVehicleState()
        self._externalVisionBootstrapDetail=dict(connected=state.connected,armed=state.armed,
            landed_state=state.landed_state,heartbeat_age_s=state.heartbeat_age_s,landed_age_s=state.landed_age_s)
        if (not state.connected or state.armed is not False or state.landed_state != 1
                or state.heartbeat_age_s is None or not 0 <= state.heartbeat_age_s <= trialFreshness(1.5)
                or state.landed_age_s is None or not 0 <= state.landed_age_s <= trialFreshness(1.5)):
            return False
        c.candidate = None
        c.samples = 0
        c.lastStamp = c.lastPosition = c.lastQ = None
        self._pendingAttitudeOdom.clear()
        self._externalVisionWarmUntil = None
        if hasattr(self,"_externalVisionStartup"):self._externalVisionStartup.reset()
        self._externalVisionBootstrapRestarts = getattr(self, "_externalVisionBootstrapRestarts", 0)+1
        return True

    def _publishExternalVision(self, message):
        if self.attitude_controller.latched:
            self._externalVisionReason="vio_reference_latched"
            return
        from .external_vision import externalVisionOdometry
        prepared=externalVisionOdometry(message,self.get_clock().now().nanoseconds*1e-9,
            worldFrame=self.frame_world, bodyFrame=DEFAULTS.body_frame, maxAge=trialFreshness(.2))
        stamp=prepared.header.stamp.sec+prepared.header.stamp.nanosec*1e-9
        position=np.array((prepared.pose.pose.position.x,prepared.pose.pose.position.y,prepared.pose.pose.position.z))
        linear=prepared.twist.twist.linear
        if math.sqrt(linear.x**2+linear.y**2+linear.z**2)>self.attitude_controller.config.max_velocity:
            raise ValueError("vio_velocity_limit")
        if self._externalVisionLastStamp is not None:
            dt=stamp-self._externalVisionLastStamp
            if dt<=0:
                raise ValueError("vio_gap_reference_invalid")
            if dt>2*DEFAULTS.pose_timeout_s and not Px4InterfaceNode._restartVisionBootstrap(self):
                raise ValueError("vio_gap_reference_invalid")
            if np.linalg.norm(position-self._externalVisionLastPosition)>self.attitude_controller.config.max_velocity*dt+self.attitude_controller.config.reset_position_margin:
                raise ValueError("vio_position_reset")
        self._externalVisionLastStamp=stamp;self._externalVisionLastPosition=position
        self._externalVisionPrepared+=1
        if bool(self.get_parameter("dry_run").value):
            self._externalVisionReason="dry_run_suppressed"
            return
        from .sih_guard import verifySihProcess
        sih=(verifySihProcess(int(self.get_parameter("sih_pid").value))
             and bool(getattr(self.backend,"_linkIsLoopback",False)))
        if not self._hardwareActionsAllowed() and not sih:
            self._externalVisionReason="hardware_profile_or_authorization_missing"
            return
        now=time.monotonic()
        previous=getattr(self,"_externalVisionLastSentAt",None)
        if previous is not None and now-previous<.05:
            self._externalVisionReason="rate_limited_20hz"
            return
        sent=self.backend.sendExternalVision(prepared)
        if sent:self._externalVisionLastSentAt=now
        self._externalVisionReason="sent" if sent else "external_vision_not_ready_or_conflict"
        if sent and self._externalVisionWarmUntil is None:
            now=time.monotonic()
            self._externalVisionWarmUntil=now+(0. if getattr(self,"_fastVisionStartup",False) else 10.)
            if hasattr(self,"_externalVisionStartup"):self._externalVisionStartup.markSent(now)

    def _sendVelocity(self, desired):
        from .sih_guard import verifySihProcess
        if (str(self.get_parameter("backend").value) == "mavros"
                and not bool(self.get_parameter("dry_run").value)
                and not verifySihProcess(int(self.get_parameter("sih_pid").value))
                and not self._hardwareActionsAllowed()):
            raise ValueError("velocity_profile_or_authorization_missing")
        local = getattr(self, "px4LocalFeedback", False)
        ready, reason = self._localFeedbackReady() if local else self._velocityReady()
        if not ready:
            raise ValueError(reason)
        feedback = self._localFeedback if local else self._vioFeedback
        if feedback is None:
            raise ValueError("vio_missing")
        p, v, q, observed = feedback
        now = time.monotonic()
        if not 0 <= now-observed <= DEFAULTS.pose_timeout_s:
            raise ValueError("px4_local_pose_stale" if local else "vio_stale")
        if local and not getattr(self, "_liftComplete", True):
            state = self.backend.readVehicleState()
            if self._liftGroundZ is None:
                self._liftGroundZ = p[2]
            if state.armed and self._liftStarted is None:
                self._liftStarted = now
            if (state.armed and state.landed_state == 2 and .08 <= p[2]-self._liftGroundZ <= .32
                    and now-self._liftStarted < 6. and abs(v[2]) <= LIFT_SOFT_VERTICAL_SPEED_M_S
                    and self.backend.localEstimatorReady()[0]):
                self._liftComplete = True
            else:
                return self._sendVerticalLift(desired, p, v, q, state.armed, now)
        if local:
            result = self.attitude_controller.calculate(desired, p, v, q, now=now, px4Local=True)
        else:
            result = self.attitude_controller.calculate(desired, p, v, q, now=now)
        from .px4_frames import TypeMask
        from .velocity_guidance import velocityToNed
        wire = velocityToNed(result, 0. if local else self.attitude_controller.offset)
        mode = "velocity_acceleration" if self.attitude_controller.config.acceleration_feedforward else "velocity"
        sent = self.backend.sendSetpoint(wire, type_mask=int(TypeMask.forMode(mode, "yaw")))
        if not sent: self.attitude_controller.resetOutput()
        return sent

    def _sendVerticalLift(self, desired, position, velocity, attitude, armed, now):
        from .frames import quatToRot
        from .px4_frames import Px4LocalSetpoint, VERTICAL_LIFT_MASK, normalizeAnglePi
        rise = position[2] - self._liftGroundZ
        if (self._liftStarted is not None and now-self._liftStarted >= 6.) or rise > .32:
            self.attitude_controller.invalidate("px4_vertical_lift_limit")
            raise ValueError("px4_vertical_lift_limit")
        rotation = quatToRot(attitude)
        speed = abs(velocity[2])
        if not armed or speed <= LIFT_SOFT_VERTICAL_SPEED_M_S:
            self._liftOverspeedSince = None
        elif self._liftOverspeedSince is None:
            self._liftOverspeedSince = now
        sustained = self._liftOverspeedSince is not None and now-self._liftOverspeedSince >= .35
        if rotation[2,2] < math.cos(self.attitude_controller.config.max_tilt_rad) or speed > .8 or sustained:
            self.attitude_controller.invalidate("px4_vertical_lift_motion_limit")
            raise ValueError("px4_vertical_lift_motion_limit")
        # A finite vz routes thrust through PX4's vertical controller and takeoff ramp.
        target = min(self._liftGroundZ+.22, desired.position_m[2])
        upSpeed = 0.
        if armed:
            upSpeed = min(.18, max(-.15, 1.5*(target-position[2])))
            if abs(velocity[2]) > LIFT_SOFT_VERTICAL_SPEED_M_S:
                upSpeed = 0.
            elif velocity[2] >= -.10:
                dt = .02 if self._liftOutputAt is None else min(.05, max(0., now-self._liftOutputAt))
                upSpeed = min(upSpeed, self._liftUpSpeed+.25*dt)
        yaw = normalizeAnglePi(math.pi/2-desired.yaw_rad)
        wire = Px4LocalSetpoint((0.,)*3, (0.,0.,-upSpeed), (0.,)*3, yaw, 0.)
        sent = self.backend.sendSetpoint(wire, type_mask=VERTICAL_LIFT_MASK, verticalLift=True)
        if sent:
            self._liftOutputAt = now
            self._liftUpSpeed = upSpeed
        return sent

    def _sendAttitude(self, desired):
        from .sih_guard import verifySihProcess
        if (str(self.get_parameter("backend").value) == "mavros"
                and not bool(self.get_parameter("dry_run").value)
                and not verifySihProcess(int(self.get_parameter("sih_pid").value))
                and not self._hardwareActionsAllowed()):
            raise ValueError("hardware_profile_or_authorization_missing")
        if self._vioFeedback is None: raise ValueError("vio_missing")
        p, v, q, observed = self._vioFeedback
        if not 0 <= time.monotonic()-observed <= DEFAULTS.pose_timeout_s: raise ValueError("vio_stale")
        result = self.attitude_controller.calculate(desired, p, v, q)
        result = self.touchdown.apply(result, position=p, velocity=v,
            groundZ=getattr(self._cmd,"ground_z_world_m",0.), now=time.monotonic(),
            landing=bool(getattr(self._cmd,"landing",False)))
        self._lastAttitudeResult = result
        send = getattr(self.backend, "sendAttitudeSetpoint", None)
        if send is None: raise ValueError("backend_has_no_attitude_output")
        return send(result)

    def _queueAttitudeOdom(self, msg):
        stampNs = msg.header.stamp.sec*1000000000 + msg.header.stamp.nanosec
        observed = self._observationTime(msg)
        age = self.get_clock().now().nanoseconds*1e-9 - stampNs*1e-9
        if observed is None or not 0 <= age <= DEFAULTS.pose_timeout_s:
            self._attitudeFeedbackError = "vio_stale_or_future"
            self._attitudeFeedbackCounters["vio_stale_or_future"] += 1
            return
        previous = self._lastVioInputStampNs
        if previous is not None and stampNs < previous:
            self.attitude_controller.invalidate("vio_clock_reset")
            self._vioFeedback = None
            self._pendingAttitudeOdom.clear()
            self._attitudeFeedbackCounters["vio_clock_reset"] += 1
            return
        if previous == stampNs:
            self._attitudeFeedbackCounters["duplicate"] += 1
            return
        self._lastVioInputStampNs = stampNs
        if self.control_mode=="px4_velocity" and bool(self.get_parameter("external_vision").value):
            try:self._publishExternalVision(msg)
            except (ValueError,TypeError) as exc:
                self.attitude_controller.invalidate(str(exc));self._vioFeedback=None
                self._attitudeFeedbackError=str(exc);return
        if getattr(self, "_fastVisionStartup", False) and self.control_mode == "px4_velocity":
            if not hasattr(self, "_vioSourceHistory"):
                self._vioSourceHistory = deque(maxlen=128)
            p = msg.pose.pose.position
            self._vioSourceHistory.append((msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9, (p.x, p.y, p.z)))
        # 队列只等待配对，不改采样时间、不延长反馈有效期。
        self._drainAttitudeOdom()
        if len(self._pendingAttitudeOdom) >= 16:
            self._attitudeFeedbackCounters["overflow"] += 1
            return
        self._pendingAttitudeOdom.append((msg, observed))
        self._drainAttitudeOdom()

    def _drainAttitudeOdom(self):
        controller = self.attitude_controller
        if controller is None:
            return
        state = self.backend.readVehicleState()
        epoch = (state.restart_epoch, state.frame_reset_epoch)
        if self._attitudeFeedbackEpoch is not None and epoch != self._attitudeFeedbackEpoch:
            if self.control_mode=="px4_velocity" and epoch[0]==self._attitudeFeedbackEpoch[0]:
                # ODOMETRY 合并计数包括位置重置；速度输出不使用 PX4 位置原点。
                # 撤销旧反馈/输出，等待新 epoch 的速度与成对姿态；不重写冻结航向。
                controller.resetOutput()
            else:controller.invalidate("flight_controller_reference_changed")
            self._vioFeedback = None
        self._attitudeFeedbackEpoch = epoch
        if controller.latched:
            self._vioFeedback = None
            self._pendingAttitudeOdom.clear()
            return
        while self._pendingAttitudeOdom:
            msg, observed = self._pendingAttitudeOdom[0]
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            before = time.monotonic() - observed
            rosAge = self.get_clock().now().nanoseconds*1e-9 - stamp
            monoAge = time.monotonic() - observed
            # 两次读钟间的调度延迟不是时钟跳变。
            if rosAge-monoAge > .05 or rosAge-before < -.05:
                controller.invalidate("vio_clock_reset")
                self._vioFeedback = None
                self._pendingAttitudeOdom.clear()
                self._attitudeFeedbackCounters["vio_clock_reset"] += 1
                return
            if not 0 <= monoAge <= DEFAULTS.pose_timeout_s:
                self._pendingAttitudeOdom.popleft()
                self._attitudeFeedbackCounters["expired"] += 1
                continue
            reason = self._observeAttitudeOdom(msg, observed=observed)
            if reason in ("vio_fcu_attitude_pair_mismatch", "fcu_attitude_missing_or_stale"):
                self._attitudeFeedbackCounters[reason+"_attempts"] += 1
                return
            self._pendingAttitudeOdom.popleft()
            self._attitudeFeedbackCounters[reason or "accepted"] += 1
            if controller.latched:
                self._pendingAttitudeOdom.clear()
                return

    def _observeAttitudeOdom(self, msg, *, observed=None):
        from .attitude_control import px4AttitudeEnuFlu, rotation
        if observed is None:
            observed = self._observationTime(msg)
        if observed is None: return "vio_stale_or_future"
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if stamp == self.attitude_controller.lastStamp: return "duplicate"
        if (self.control_mode=="px4_velocity" and bool(self.get_parameter("external_vision").value)
                and not self.attitude_controller.ready):
            if getattr(self,"_fastVisionStartup",False):
                warm=self._externalVisionStartup.ready(time.monotonic(),self.backend.velocityControlReady()[0])
            else:
                warm=self._externalVisionWarmUntil is not None and time.monotonic()>=self._externalVisionWarmUntil
            if not warm:
                self._attitudeFeedbackError="external_vision_initializing"
                self._onOdomImpl(msg,observed=observed)
                return "external_vision_initializing"
        try:
            if msg.header.frame_id != self.frame_world or msg.child_frame_id != DEFAULTS.body_frame:
                raise ValueError("vio_world_or_body_frame_mismatch")
            age = self.get_clock().now().nanoseconds*1e-9 - stamp
            if not 0 <= age <= DEFAULTS.pose_timeout_s: raise ValueError("vio_stale_or_future")
            state = self.backend.readVehicleState()
            if state.attitude_age_s is None or not 0 <= state.attitude_age_s <= DEFAULTS.pose_timeout_s:
                raise ValueError("fcu_attitude_missing_or_stale")
            getter = getattr(self.backend, "attitudeAt", None)
            pairTolerance = DEFAULTS.depth_pose_sync_tolerance_s
            if getattr(self, "_fastVisionStartup", False) and not self.attitude_controller.ready:
                pairTolerance = max(pairTolerance, trialFreshness(.1))
            angles = getter(observed, pairTolerance) if getter else (state.roll_rad,state.pitch_rad,state.yaw_rad)
            if angles is None: raise ValueError("vio_fcu_attitude_pair_mismatch")
            p, v, q = msg.pose.pose.position, msg.twist.twist.linear, msg.pose.pose.orientation
            position, quaternion = (p.x,p.y,p.z), (q.x,q.y,q.z,q.w)
            # Odometry twist is in child_frame_id (body FLU); position feedback uses world velocity.
            velocity = tuple(rotation(quaternion) @ (v.x,v.y,v.z))
            rp = px4AttitudeEnuFlu(*angles)
            if getattr(self, "_fastVisionStartup", False) and self.control_mode == "px4_velocity":
                self.attitude_controller.observe(position, velocity, quaternion, rp, stamp, state.armed,
                    sourceSamples=getattr(self, "_vioSourceHistory", ()))
            else:
                self.attitude_controller.observe(position, velocity, quaternion, rp, stamp, state.armed)
            self._vioFeedback = position, velocity, quaternion, observed
            self._attitudeFeedbackError = "attitude_alignment_pending" if not self.attitude_controller.ready else ""
            self._onOdomImpl(msg, observed=observed)
            return ""
        except (ValueError, TypeError) as exc:
            self._attitudeFeedbackError = str(exc)
            if str(exc) in ("vio_world_or_body_frame_mismatch", "quaternion_not_unit", "non_finite_or_wrong_shape"):
                self.attitude_controller.invalidate(str(exc))
            if self.attitude_controller.latched:
                self._vioFeedback = None
            # 无对应姿态的新样本不能取代上一份有效反馈；旧反馈仍按采样年龄失效。
            return str(exc)

    def _observationTime(self, msg):
        now = time.monotonic()
        if not self.require_session:
            return now
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if age < -.03:
            return None
        return now - max(0., age)

    def _onOdomImpl(self, msg, *, observed=None) -> None:
        if observed is None:
            observed = self._observationTime(msg)
        if observed is not None:
            self.core.monitor.noteVioPose(observed)
            self.core.monitor.noteOdom(observed)

    def _onImu(self, msg) -> None:
        observed = self._observationTime(msg)
        if observed is not None:
            self.core.monitor.noteImu(observed)

    def _onDepth(self, msg) -> None:
        observed = self._observationTime(msg)
        if observed is not None:
            self.core.monitor.noteCamera(observed)

    # ---------------------------------------------------------------- 周期

    def _observeControlEpoch(self, state):
        if self._controlEpoch is not None and state.restart_epoch != self._controlEpoch:
            events = getattr(self.backend, "restart_events", ())
            local = getattr(self, "px4LocalFeedback", False)
            clockStep = (state.restart_epoch == self._controlEpoch + 1
                         and bool(events) and events[-1]["epoch"] == state.restart_epoch
                         and events[-1]["reason"] == "ros_clock_changed")
            # 对时会清掉后端心跳。断开的这一拍可用上一次有效的遥控模式回读。
            land = getattr(self, "airborneLanding", False)
            manual = (land and (self._airborneManual(state) if state.connected
                                else getattr(self, "_controlLastManual", False)))
            disarmed = not state.armed and getattr(self, "_controlLastArmed", None) is False
            recover = local and clockStep and not self.ingress.session and (manual if land else disarmed)
            reason = "ros_clock_changed" if recover else "flight_controller_restart"
            self.ingress.close(reason)
            self._cmd = None
            if local:
                self._clearLocalFeedback()
            if self.attitude_controller is not None and not recover:
                self.attitude_controller.invalidate(reason)
        self._controlEpoch = state.restart_epoch
        if state.connected:
            self._controlLastArmed = state.armed
        if getattr(self, "airborneLanding", False):
            self._controlLastManual = self._airborneManual(state)

    def _tick(self) -> None:
        now = time.monotonic()
        # 平台或后备 Land 持有输出时，本周期不得再运行导航发送路径。
        if getattr(self, "platform", None) is not None and self.platform.tick(now):
            return
        if hasattr(self.backend, "sih_setpoint_inhibited"):
            from .sih_guard import verifySihProcess
            self.backend.sih_setpoint_inhibited = (
                bool(self.get_parameter("sih_pause_setpoint").value)
                and verifySihProcess(int(self.get_parameter("sih_pid").value)))
        requestStreams = getattr(self.backend, "requestObservationStreams", None)
        if requestStreams is not None and self.backend.isConnected():
            requestStreams()
        if self.require_session:
            self._observeControlEpoch(self.backend.readVehicleState())
            if self.ingress.active(self.get_clock().now().nanoseconds * 1e-9, now) is None:
                self._cmd = None
        if getattr(self, "px4LocalFeedback", False):
            self._updateLocalFeedback()
        elif self.attitude_controller is not None:
            self._drainAttitudeOdom()
        outcome = self.core.step(self._cmd, now, frameIdOk=self._cmdFrameOk)
        afterCore = time.monotonic()
        self._lastOutcome = outcome
        if self.require_session:
            self._publishExecution(outcome)
        afterExecution = time.monotonic()
        if not outcome.allow_setpoint:
            self._cmd = None      # 失效后必须重新拿到新鲜且 READY 的轨迹才恢复
        self._publishStatus(outcome)
        finished = time.monotonic()
        if finished - now > .05:
            self.get_logger().warning(
                f"BB_CONTROL_TICK_DELAY core={afterCore-now:.6f} "
                f"execution={afterExecution-afterCore:.6f} "
                f"status={finished-afterExecution:.6f} total={finished-now:.6f}")

    def _publishStatus(self, outcome: ControlOutcome) -> None:
        controller = self.attitude_controller
        local = getattr(self, "px4LocalFeedback", False)
        referenceReady = controller is not None and controller.ready
        feedbackError = self._attitudeFeedbackError
        if local:
            referenceReady, reason = self._localFeedbackReady()
            feedbackError = "" if referenceReady else reason
        key = (outcome.state, outcome.allow_setpoint,
               tuple((r.get("signal"), r.get("code")) for r in outcome.reasons),
               None if controller is None else (referenceReady, controller.latched),
               feedbackError)
        if not self._diagnosticThrottle.due(time.monotonic(), key):
            return
        diagnostics = {}
        if hasattr(self.backend, "streamDiagnostics"):
            try:
                diagnostics = self.backend.streamDiagnostics()
            except Exception as exc:  # noqa: BLE001
                diagnostics = {"error": str(exc)}
        velocityReady, velocityReason = (
            self._velocityReady() if self.control_mode == "px4_velocity" else (False, ""))
        stats = {
            "control_mode": self.control_mode,
            "attitude_controller": None if self.attitude_controller is None else dict(
                ready=self.attitude_controller.ready, latched=self.attitude_controller.latched,
                recovery_mode=self.attitude_controller.recovery_mode,
                recovery_count=self.attitude_controller.recovery_count,
                last_gap_s=self.attitude_controller.last_gap_s,
                last_recovery=self.attitude_controller.last_recovery,
                samples=self.attitude_controller.samples, required_samples=self.attitude_controller.config.alignment_samples, source_bridge_count=self.attitude_controller.sourceBridgeCount, yaw_offset=self.attitude_controller.offset,
                feedback_error=self._attitudeFeedbackError, hardware_profile_verified=self._attitudeConfigVerified,
                flight_trial_authorized=getattr(self,"_flightTrialAuthorized",False),
                pending=len(self._pendingAttitudeOdom), feedback_counters=dict(self._attitudeFeedbackCounters),
                touchdown_since=None if self.touchdown is None else self.touchdown.since,
                last_output=getattr(self,"_lastAttitudeResult",None).__dict__ if getattr(self,"_lastAttitudeResult",None) else None),
            "external_vision": dict(enabled=bool(self.get_parameter("external_vision").value),
                prepared=self._externalVisionPrepared,reason=self._externalVisionReason,
                bootstrap_restarts=getattr(self,"_externalVisionBootstrapRestarts",0),
                bootstrap_detail=getattr(self,"_externalVisionBootstrapDetail",None),
                warmup_remaining_s=(None if self._externalVisionWarmUntil is None else max(0.,self._externalVisionWarmUntil-time.monotonic()))),
            "feedback_source": "px4_local" if local else "vio",
            "local_takeoff_phase": ("velocity" if self._liftComplete else "vertical_lift") if local else None,
            "velocity_controller": (dict(ready=referenceReady,
                latched=self.attitude_controller.latched, feedback_error=feedbackError,
                hardware_profile_verified=self._attitudeConfigVerified,
                flight_trial_authorized=getattr(self,"_flightTrialAuthorized",False),
                estimator_ready=velocityReady, estimator_reason=velocityReason,
                acceleration_feedforward=self.attitude_controller.config.acceleration_feedforward)
                if self.control_mode == "px4_velocity" else None),
            "state": outcome.state,
            "allow_setpoint": outcome.allow_setpoint,
            "setpoint_sent_this_tick": outcome.sent,
            "reasons": outcome.reasons,
            "signal_ages_s": outcome.detail.get("signal_ages_s", {}),
            "counters": dict(self.core.counters),
            "note": outcome.note,
            "backend": diagnostics,
            "frame_alignment": self.alignmentReport(),
        }
        msg = String()
        msg.data = json.dumps(stats, ensure_ascii=False, default=str, sort_keys=True)
        self.pubStatus.publish(msg)

    def shutdown(self) -> None:
        self._pendingAttitudeOdom.clear()
        if getattr(self, "platform", None) is not None: self.platform.close()
        try:
            self.backend.close()
        except Exception:  # noqa: BLE001
            pass



def main(argv=None) -> None:
    # 同步 DDS write 曾阻塞控制周期 >0.27 s；可靠消息由中间件发送线程处理。
    # 显式环境配置优先，其他 RMW 不使用此 Fast DDS 专用变量。
    os.environ.setdefault("RMW_FASTRTPS_PUBLICATION_MODE", "ASYNCHRONOUS")
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    stopping=False
    def requestStop(signum,frame):
        nonlocal stopping
        stopping=True
    previousHandlers={number:signal.signal(number,requestStop)
                      for number in (signal.SIGINT,signal.SIGTERM)}
    executor=SingleThreadedExecutor()
    node = None
    try:
        node = Px4InterfaceNode()
        executor.add_node(node)
        while rclpy.ok() and not stopping:
            executor.spin_once(timeout_sec=.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:  # noqa: BLE001
        print(f"[boom_birds_control] px4_interface_node 启动失败：{exc}")
        raise
    finally:
        if node is not None:
            executor.remove_node(node)
            node.shutdown()
            if node._sihSafety is not None:
                node._sihSafety.close()
            node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
        for number,handler in previousHandlers.items():signal.signal(number,handler)


if __name__ == "__main__":
    main()
