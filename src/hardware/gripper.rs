use super::{ArmBus, MeowMotorLogic, Servo, ToolEncoder, node_error};
use crate::{GripperKind, GripperSpec, JointSpec, Result, ToolModel, invalid};
use hex_motor::{
    canopen::sdo,
    meow_motor::{
        MeowMotorMode, MeowMotorTarget, MeowProfileLimits, SignedQ8_24, build_max_torque_sdo_write,
    },
};
use std::time::Duration;

/// GP80 full opening, measured between the two fingers in metres.
#[derive(Debug, Clone, Copy)]
pub enum GripperTarget {
    Open,
    Closed,
    Width(f64),
}

/// GP80 width units refer to the motion of both fingers together. Torque is the
/// drive's maximum torque in permille.
#[derive(Debug, Clone, Copy)]
pub struct GripperLimits {
    pub width_speed_m_s: f64,
    pub width_acceleration_m_s2: f64,
    pub max_torque_permille: u16,
}

#[derive(Debug, Clone, Copy)]
pub struct GripperState {
    pub width_m: f64,
    pub width_velocity_m_s: Option<f64>,
    pub torque_permille: Option<i16>,
    pub mode: MeowMotorLogic,
}

/// GR80 independent jaw joint angle in radians, with model-defined endpoints.
#[derive(Debug, Clone, Copy)]
pub enum Gr80Target {
    Open,
    Closed,
    Angle(f64),
}

/// GR80 profile in input joint units and the drive's torque ceiling in permille.
#[derive(Debug, Clone, Copy)]
pub struct Gr80Limits {
    pub speed_rad_s: f64,
    pub acceleration_rad_s2: f64,
    pub max_torque_permille: u16,
}

#[derive(Debug, Clone, Copy)]
pub struct Gr80State {
    pub angle_rad: f64,
    /// Feedback projected onto the legal jaw stroke.
    pub model_angle_rad: f64,
    pub velocity_rad_s: Option<f64>,
    pub torque_permille: Option<i16>,
    pub mode: MeowMotorLogic,
}

/// Command a gripper by endpoint or by GP80 full width (m) or GR80 angle (rad).
#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MountedGripperTarget {
    Open,
    Closed,
    Position(f64),
}

/// Profile in command units (m or rad) per second and per second squared.
#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
pub struct MountedGripperLimits {
    pub speed: f64,
    pub acceleration: f64,
    pub max_torque_permille: u16,
}

/// Feedback in independent URDF joint coordinates (GP80 single-finger m or GR80 rad).
#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct MountedGripperState {
    pub position: f64,
    /// Position projected onto the legal joint stroke for kinematics.
    pub model_position: f64,
    pub velocity: Option<f64>,
    pub torque_permille: Option<i16>,
    pub mode_display: Option<u8>,
    /// Logical drive state, including detailed faults when available.
    #[serde(skip)]
    pub mode: Option<MeowMotorLogic>,
}

impl MountedGripperState {
    fn healthy_mode(&self) -> Result<MeowMotorLogic> {
        match self.mode {
            Some(mode @ MeowMotorLogic::Error { .. }) => {
                Err(invalid(format!("gripper fault: {mode:?}")))
            }
            Some(mode) => Ok(mode),
            None => Err(invalid("missing gripper mode")),
        }
    }

    /// Check whether the observed drive state can accept a new gripper command.
    pub fn command_mode(&self) -> Result<MeowMotorLogic> {
        match self.healthy_mode()? {
            mode @ (MeowMotorLogic::Disabled
            | MeowMotorLogic::Enabled(MeowMotorMode::ProfilePosition)) => Ok(mode),
            _ => Err(invalid("gripper must be Disabled or in Profile Position")),
        }
    }

    fn gp80(self, mode: MeowMotorLogic) -> GripperState {
        let units = GripperKind::Gp80.opening_per_joint_unit();
        GripperState {
            width_m: units * self.position,
            width_velocity_m_s: self.velocity.map(|v| units * v),
            torque_permille: self.torque_permille,
            mode,
        }
    }

    fn gr80(self, mode: MeowMotorLogic) -> Gr80State {
        Gr80State {
            angle_rad: self.position,
            model_angle_rad: self.model_position,
            velocity_rad_s: self.velocity,
            torque_permille: self.torque_permille,
            mode,
        }
    }
}

impl ArmBus {
    pub(super) fn read_gripper(
        &self,
        spec: GripperSpec<'_>,
        node: u8,
        encoder: ToolEncoder,
    ) -> Result<MountedGripperState> {
        if encoder.joint_index != 0 {
            return Err(node_error(
                node,
                "gripper encoder must bind its independent joint",
            ));
        }
        let state = self.checked_state(self.config.arm_nodes.len(), node)?;
        let ticks = state
            .measurements
            .position
            .ok_or_else(|| node_error(node, "missing gripper position"))?;
        let (position, model_position) =
            encoder.project_gripper(ticks, spec.joint, spec.kind, node)?;
        Ok(MountedGripperState {
            position,
            model_position,
            velocity: state
                .measurements
                .velocity_rev_per_s
                .map(|v| encoder.units_per_rev * v),
            torque_permille: state.measurements.torque_permille,
            mode_display: state.measurements.mode_display,
            mode: state.logic,
        })
    }
}

struct PreparedCommand {
    opening: f64,
    position: SignedQ8_24,
    profile: MeowProfileLimits,
}

impl GripperSpec<'_> {
    /// Check target travel, torque, encoder range and drive profile without CAN I/O.
    /// Execution also verifies the live drive mode and session.
    pub fn validate_command(
        &self,
        target: MountedGripperTarget,
        limits: MountedGripperLimits,
        encoder: ToolEncoder,
    ) -> Result<()> {
        self.prepare_command(target, limits, encoder).map(|_| ())
    }

    fn prepare_command(
        &self,
        target: MountedGripperTarget,
        limits: MountedGripperLimits,
        encoder: ToolEncoder,
    ) -> Result<PreparedCommand> {
        let units = self.kind.opening_per_joint_unit();
        let q = match target {
            MountedGripperTarget::Open => self.open,
            MountedGripperTarget::Closed => self.closed,
            MountedGripperTarget::Position(opening) => opening / units,
        };
        self.joint.check_position(q)?;
        if !limits.speed.is_finite()
            || limits.speed <= 0.
            || !limits.acceleration.is_finite()
            || limits.acceleration <= 0.
        {
            return Err(invalid(
                "gripper speed and acceleration must be finite and positive",
            ));
        }
        build_max_torque_sdo_write(limits.max_torque_permille)
            .map_err(|e| invalid(e.to_string()))?;
        if encoder.joint_index != 0
            || !encoder.units_per_rev.is_finite()
            || encoder.units_per_rev == 0.
            || !encoder.offset.is_finite()
        {
            return Err(invalid("invalid gripper encoder calibration"));
        }
        let speed = limits.speed / units;
        let acceleration = limits.acceleration / units;
        let scale = encoder.units_per_rev.abs();
        let profile = MeowProfileLimits {
            velocity_rev_per_s: (speed.min(self.joint.velocity) / scale) as f32,
            acceleration_rev_per_s2: (acceleration.min(self.joint.acceleration) / scale) as f32,
            deceleration_rev_per_s2: (acceleration.min(self.joint.deceleration) / scale) as f32,
        };
        profile.validate().map_err(|e| invalid(e.to_string()))?;
        let position = SignedQ8_24::from_revolutions((q - encoder.offset) / encoder.units_per_rev)
            .map_err(|e| invalid(e.to_string()))?;
        Ok(PreparedCommand {
            opening: q * units,
            position,
            profile,
        })
    }
}

impl ToolEncoder {
    /// Return the reported joint position and the position used for kinematics.
    pub fn gripper_positions(
        self,
        position: SignedQ8_24,
        tool: &ToolModel,
        node: u8,
    ) -> Result<(f64, f64)> {
        let spec = tool.gripper()?;
        self.project_gripper(position, spec.joint, spec.kind, node)
    }

    fn project_gripper(
        self,
        position: SignedQ8_24,
        joint: &JointSpec,
        kind: GripperKind,
        node: u8,
    ) -> Result<(f64, f64)> {
        let q = self
            .units_per_rev
            .mul_add(position.to_revolutions(), self.offset);
        let count = self.units_per_rev.abs() / (1_u32 << SignedQ8_24::FRACTIONAL_BITS) as f64;
        let tolerance = match kind {
            GripperKind::Gp80 => count,
            GripperKind::Gr80 => 0.005_f64.max(count),
        };
        let model =
            super::servo::feedback_model_position(joint, q, tolerance).map_err(|e| match kind {
                GripperKind::Gp80 => {
                    node_error(node, "gripper encoder outside the calibrated stroke")
                }
                GripperKind::Gr80 => node_error(node, e.to_string()),
            })?;
        Ok((if kind == GripperKind::Gr80 { q } else { model }, model))
    }
}

impl Servo<'_> {
    fn gripper_drive(&self, kind: GripperKind) -> Result<(u8, ToolEncoder, GripperSpec<'_>)> {
        let spec = self
            .model()
            .tool()
            .ok_or_else(|| invalid("no gripper mounted"))?
            .gripper()?;
        if spec.kind != kind {
            return Err(invalid(format!(
                "expected {kind:?}, mounted {:?}",
                spec.kind
            )));
        }
        let node = self
            .hardware
            .config
            .tool
            .ok_or_else(|| invalid("no gripper node configured"))?;
        let encoder = node
            .encoder
            .filter(|e| e.joint_index == 0)
            .ok_or_else(|| invalid(format!("{} requires a calibrated encoder", spec.joint.name)))?;
        Ok((node.node_id, encoder, spec))
    }

    /// Read the GP80 full opening directly from calibrated motor feedback.
    pub fn gripper_state(&self) -> Result<GripperState> {
        self.gripper_feedback(GripperKind::Gp80)
            .map(|(state, mode)| state.gp80(mode))
    }

    /// Read the GR80 input joint angle and angular velocity.
    pub fn gr80_state(&self) -> Result<Gr80State> {
        self.gripper_feedback(GripperKind::Gr80)
            .map(|(state, mode)| state.gr80(mode))
    }

    /// Read the specified mounted gripper in its independent URDF joint coordinates.
    pub fn mounted_gripper_state(&self, kind: GripperKind) -> Result<MountedGripperState> {
        self.gripper_feedback(kind).map(|(state, _)| state)
    }

    fn gripper_feedback(&self, kind: GripperKind) -> Result<(MountedGripperState, MeowMotorLogic)> {
        let (node, encoder, spec) = self.gripper_drive(kind)?;
        let reading = self.hardware.read_gripper(spec, node, encoder)?;
        let mode = reading
            .healthy_mode()
            .map_err(|e| node_error(node, e.to_string()))?;
        Ok((reading, mode))
    }

    /// Issue a GP80 profile-position command with a verified motor torque ceiling.
    /// Returns the accepted target width. The arm continues ticking during SDO
    /// writes and mode confirmation; the tool drive executes its own profile.
    /// A lower ceiling takes effect first. A higher ceiling is sent only after
    /// the new position target is read back. Dropping the future stops further
    /// writes; the drive can continue moving with the writes already sent.
    /// Reissuing the command reads the current ceiling and programs the full
    /// profile and target again. Use `disable_gripper` to release the drive.
    pub async fn command_gripper(
        &mut self,
        target: GripperTarget,
        limits: GripperLimits,
        arm_period: Duration,
    ) -> Result<f64> {
        self.command_mounted_gripper(
            GripperKind::Gp80,
            match target {
                GripperTarget::Open => MountedGripperTarget::Open,
                GripperTarget::Closed => MountedGripperTarget::Closed,
                GripperTarget::Width(width) => MountedGripperTarget::Position(width),
            },
            MountedGripperLimits {
                speed: limits.width_speed_m_s,
                acceleration: limits.width_acceleration_m_s2,
                max_torque_permille: limits.max_torque_permille,
            },
            arm_period,
        )
        .await
    }

    /// Command a GR80 in Profile Position and return the accepted input joint angle in radians.
    /// Torque changes and cancellation follow [`Self::command_gripper`].
    pub async fn command_gr80(
        &mut self,
        target: Gr80Target,
        limits: Gr80Limits,
        arm_period: Duration,
    ) -> Result<f64> {
        self.command_mounted_gripper(
            GripperKind::Gr80,
            match target {
                Gr80Target::Open => MountedGripperTarget::Open,
                Gr80Target::Closed => MountedGripperTarget::Closed,
                Gr80Target::Angle(angle) => MountedGripperTarget::Position(angle),
            },
            MountedGripperLimits {
                speed: limits.speed_rad_s,
                acceleration: limits.acceleration_rad_s2,
                max_torque_permille: limits.max_torque_permille,
            },
            arm_period,
        )
        .await
    }

    /// Execute a profile and return its accepted GP80 full width (m) or GR80 angle (rad).
    /// The expected product must match the mounted model. See [`Self::command_gripper`]
    /// for torque sequencing and cancellation semantics.
    pub async fn command_mounted_gripper(
        &mut self,
        kind: GripperKind,
        target: MountedGripperTarget,
        limits: MountedGripperLimits,
        arm_period: Duration,
    ) -> Result<f64> {
        let (id, encoder, spec) = self.gripper_drive(kind)?;
        let PreparedCommand {
            opening,
            position,
            profile,
        } = spec.prepare_command(target, limits, encoder)?;
        let max_torque_permille = limits.max_torque_permille;
        let mode = self
            .hardware
            .read_gripper(spec, id, encoder)?
            .command_mode()
            .map_err(|e| node_error(id, e.to_string()))?;
        let pp = MeowMotorLogic::Enabled(MeowMotorMode::ProfilePosition);
        if arm_period.is_zero() {
            return Err(invalid("servo period must be positive"));
        }
        self.tick().await?;
        let manager = self.hardware.manager.clone();
        let bus = self.hardware.bus.clone();
        let timeout = Some(self.hardware.options.sdo_timeout);
        let fence = self.hardware.fences[self.hardware.config.arm_nodes.len()];
        self.service_while(arm_period, async move {
            let pp_display = MeowMotorMode::ProfilePosition.command_code();
            let display = sdo::upload_u8(bus.as_ref(), id, 0x4402, 0, timeout).await?;
            if display != 0 && display != pp_display {
                return Err(node_error(
                    id,
                    format!("unexpected gripper mode 0x{display:02x}"),
                ));
            }
            let current = sdo::upload_u16(bus.as_ref(), id, 0x4572, 0, timeout).await?;
            if max_torque_permille < current {
                manager.set_max_torque(id, max_torque_permille).await?;
            }
            manager.set_profile_limits(id, profile).await?;
            let target = MeowMotorTarget::ProfilePosition { position };
            // After an interrupted mode change, the status PDO can lag the drive.
            // In that case preload the target and obtain a fresh mode confirmation.
            if display == pp_display && mode == pp {
                manager.set_target_sdo(id, target).await?;
            } else {
                manager.set_mode_sdo(id, target).await?;
            }
            let observed = sdo::upload_u32(bus.as_ref(), id, 0x457A, 0, timeout).await? as i32;
            if observed != position.raw() {
                return Err(node_error(
                    id,
                    format!(
                        "gripper target read-back mismatch: expected {}, got {observed}",
                        position.raw()
                    ),
                ));
            }
            let confirmed = sdo::upload_u8(bus.as_ref(), id, 0x4402, 0, timeout).await?;
            let state = manager.status(id)?;
            if confirmed != pp_display
                || (state.session_epoch, state.nmt_revision) != fence
                || state.logic != Some(pp)
            {
                return Err(node_error(
                    id,
                    "gripper session or mode changed during command",
                ));
            }
            if max_torque_permille > current {
                manager.set_max_torque(id, max_torque_permille).await?;
            }
            Ok(())
        })
        .await?;
        Ok(opening)
    }

    /// Wait for measured opening and speed. Contact may prevent a commanded
    /// close from reaching its endpoint; torque and measured width remain readable.
    pub async fn wait_gripper(
        &mut self,
        width_m: f64,
        tolerance_m: f64,
        speed_tolerance_m_s: f64,
        arm_period: Duration,
        timeout: Duration,
    ) -> Result<GripperState> {
        self.wait_gripper_opening(
            GripperKind::Gp80,
            width_m,
            tolerance_m,
            speed_tolerance_m_s,
            arm_period,
            timeout,
        )
        .await
        .map(|(state, mode)| state.gp80(mode))
    }

    /// Wait for the measured GR80 input joint angle and angular velocity to settle.
    pub async fn wait_gr80(
        &mut self,
        angle_rad: f64,
        tolerance_rad: f64,
        speed_tolerance_rad_s: f64,
        arm_period: Duration,
        timeout: Duration,
    ) -> Result<Gr80State> {
        self.wait_gripper_opening(
            GripperKind::Gr80,
            angle_rad,
            tolerance_rad,
            speed_tolerance_rad_s,
            arm_period,
            timeout,
        )
        .await
        .map(|(state, mode)| state.gr80(mode))
    }

    async fn wait_gripper_opening(
        &mut self,
        kind: GripperKind,
        opening: f64,
        tolerance: f64,
        speed_tolerance: f64,
        arm_period: Duration,
        timeout: Duration,
    ) -> Result<(MountedGripperState, MeowMotorLogic)> {
        let opening_per_joint_unit = kind.opening_per_joint_unit();
        let (_, _, spec) = self.gripper_drive(kind)?;
        spec.joint
            .check_position(opening / opening_per_joint_unit)?;
        if ![tolerance, speed_tolerance]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0)
            || arm_period.is_zero()
            || timeout.is_zero()
        {
            return Err(invalid("invalid gripper wait tolerances or timing"));
        }
        let wait = async {
            let mut timer = tokio::time::interval(arm_period);
            timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            loop {
                timer.tick().await;
                self.tick().await?;
                let (state, mode) = self.gripper_feedback(kind)?;
                if mode != MeowMotorLogic::Enabled(MeowMotorMode::ProfilePosition) {
                    return Err(invalid("gripper left Profile Position while waiting"));
                }
                if (state.position * opening_per_joint_unit - opening).abs() <= tolerance
                    && state
                        .velocity
                        .is_some_and(|v| v.abs() * opening_per_joint_unit <= speed_tolerance)
                {
                    return Ok((state, mode));
                }
            }
        };
        tokio::time::timeout(timeout, wait)
            .await
            .map_err(|_| match kind {
                GripperKind::Gp80 => crate::Error::GripperTimeout {
                    width_m: opening,
                    timeout,
                },
                GripperKind::Gr80 => crate::Error::Gr80Timeout {
                    angle_rad: opening,
                    timeout,
                },
            })?
    }

    /// Release the tool drive independently before detaching it.
    pub async fn disable_gripper(&mut self, arm_period: Duration) -> Result<()> {
        let kind = self
            .model()
            .tool()
            .and_then(ToolModel::gripper_kind)
            .ok_or_else(|| invalid("no supported gripper mounted"))?;
        let (id, _, _) = self.gripper_drive(kind)?;
        let manager = self.hardware.manager.clone();
        self.service_while(arm_period, async move {
            manager.disable(id).await?;
            Ok(())
        })
        .await
    }
}
