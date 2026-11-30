use super::{MeowMotorLogic, Servo, ToolEncoder, node_error};
use crate::{JointSpec, Result, ToolModel, invalid, model::GripperKind};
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

/// GR80 single-jaw angle in radians. Open and Closed use the URDF limits.
#[derive(Debug, Clone, Copy)]
pub enum Gr80Target {
    Open,
    Closed,
    Angle(f64),
}

/// GR80 profile in single-jaw units and the drive's torque ceiling in permille.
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

/// Feedback in the independent URDF joint's coordinates.
struct JointFeedback {
    position: f64,
    model_position: f64,
    velocity: Option<f64>,
    torque_permille: Option<i16>,
    mode: MeowMotorLogic,
}

impl JointFeedback {
    fn gp80(self) -> GripperState {
        GripperState {
            width_m: 2.0 * self.position,
            width_velocity_m_s: self.velocity.map(|v| 2.0 * v),
            torque_permille: self.torque_permille,
            mode: self.mode,
        }
    }

    fn gr80(self) -> Gr80State {
        Gr80State {
            angle_rad: self.position,
            model_angle_rad: self.model_position,
            velocity_rad_s: self.velocity,
            torque_permille: self.torque_permille,
            mode: self.mode,
        }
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
        let kind = tool
            .gripper_kind()
            .ok_or_else(|| invalid("unknown gripper"))?;
        self.project_gripper(position, tool.gripper_joint(kind)?, kind, node)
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
    fn gripper_drive(&self, kind: GripperKind) -> Result<(u8, ToolEncoder, &JointSpec)> {
        let joint = self
            .model()
            .tool()
            .ok_or_else(|| invalid("no gripper mounted"))?
            .gripper_joint(kind)?;
        let node = self
            .hardware
            .config
            .tool
            .ok_or_else(|| invalid("no gripper node configured"))?;
        let encoder = node
            .encoder
            .filter(|e| e.joint_index == 0)
            .ok_or_else(|| invalid(format!("{} requires a calibrated encoder", joint.name)))?;
        Ok((node.node_id, encoder, joint))
    }

    /// Read the GP80 full opening directly from calibrated motor feedback.
    pub fn gripper_state(&self) -> Result<GripperState> {
        self.gripper_feedback(GripperKind::Gp80)
            .map(JointFeedback::gp80)
    }

    /// Read the GR80 single-jaw angle and angular velocity.
    pub fn gr80_state(&self) -> Result<Gr80State> {
        self.gripper_feedback(GripperKind::Gr80)
            .map(JointFeedback::gr80)
    }

    fn gripper_feedback(&self, kind: GripperKind) -> Result<JointFeedback> {
        let (node, encoder, joint) = self.gripper_drive(kind)?;
        let state = self
            .hardware
            .checked_state(self.hardware.config.arm_nodes.len(), node)?;
        let mode = state
            .logic
            .ok_or_else(|| node_error(node, "missing gripper mode"))?;
        if matches!(mode, MeowMotorLogic::Error { .. }) {
            return Err(node_error(node, format!("gripper fault: {mode:?}")));
        }
        let position = state
            .measurements
            .position
            .ok_or_else(|| node_error(node, "missing gripper position"))?;
        let (position, model_position) = encoder.project_gripper(position, joint, kind, node)?;
        Ok(JointFeedback {
            position,
            model_position,
            velocity: state
                .measurements
                .velocity_rev_per_s
                .map(|v| encoder.units_per_rev * v),
            torque_permille: state.measurements.torque_permille,
            mode,
        })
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
        let q = self
            .command_gripper_joint(
                GripperKind::Gp80,
                |joint| match target {
                    GripperTarget::Open => joint.upper,
                    GripperTarget::Closed => joint.lower,
                    GripperTarget::Width(width) => width / 2.0,
                },
                limits.width_speed_m_s / 2.0,
                limits.width_acceleration_m_s2 / 2.0,
                limits.max_torque_permille,
                arm_period,
            )
            .await?;
        Ok(2.0 * q)
    }

    /// Command a GR80 in Profile Position and return the accepted single-jaw angle in radians.
    /// Torque changes and cancellation follow [`Self::command_gripper`].
    pub async fn command_gr80(
        &mut self,
        target: Gr80Target,
        limits: Gr80Limits,
        arm_period: Duration,
    ) -> Result<f64> {
        self.command_gripper_joint(
            GripperKind::Gr80,
            |joint| {
                // Current GR80 models open toward negative angles, older ones toward positive.
                let (closed, open) = if joint.upper <= 0.0 {
                    (joint.upper, joint.lower)
                } else {
                    (joint.lower, joint.upper)
                };
                match target {
                    Gr80Target::Open => open,
                    Gr80Target::Closed => closed,
                    Gr80Target::Angle(angle) => angle,
                }
            },
            limits.speed_rad_s,
            limits.acceleration_rad_s2,
            limits.max_torque_permille,
            arm_period,
        )
        .await
    }

    async fn command_gripper_joint(
        &mut self,
        kind: GripperKind,
        target: impl FnOnce(&JointSpec) -> f64,
        speed: f64,
        acceleration: f64,
        max_torque_permille: u16,
        arm_period: Duration,
    ) -> Result<f64> {
        let (id, encoder, joint) = self.gripper_drive(kind)?;
        let q = target(joint);
        joint.check_position(q)?;
        if !speed.is_finite() || speed <= 0. || !acceleration.is_finite() || acceleration <= 0. {
            return Err(invalid(
                "gripper speed and acceleration must be finite and positive",
            ));
        }
        build_max_torque_sdo_write(max_torque_permille).map_err(|e| invalid(e.to_string()))?;
        let scale = encoder.units_per_rev.abs();
        let profile = MeowProfileLimits {
            velocity_rev_per_s: (speed.min(joint.velocity) / scale) as f32,
            acceleration_rev_per_s2: (acceleration.min(joint.acceleration) / scale) as f32,
            deceleration_rev_per_s2: (acceleration.min(joint.deceleration) / scale) as f32,
        };
        profile.validate().map_err(|e| invalid(e.to_string()))?;
        let position = SignedQ8_24::from_revolutions((q - encoder.offset) / encoder.units_per_rev)
            .map_err(|e| invalid(e.to_string()))?;
        let mode = self.gripper_feedback(kind)?.mode;
        let pp = MeowMotorLogic::Enabled(MeowMotorMode::ProfilePosition);
        if mode != MeowMotorLogic::Disabled && mode != pp {
            return Err(node_error(
                id,
                "gripper must be Disabled or in Profile Position",
            ));
        }
        if arm_period.is_zero() {
            return Err(invalid("servo period must be positive"));
        }
        self.tick().await?;
        let manager = self.hardware.manager()?.clone();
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
        Ok(q)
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
        .map(JointFeedback::gp80)
    }

    /// Wait for the measured GR80 jaw angle and angular velocity to settle.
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
        .map(JointFeedback::gr80)
    }

    async fn wait_gripper_opening(
        &mut self,
        kind: GripperKind,
        opening: f64,
        tolerance: f64,
        speed_tolerance: f64,
        arm_period: Duration,
        timeout: Duration,
    ) -> Result<JointFeedback> {
        let opening_per_joint_unit = match kind {
            GripperKind::Gp80 => 2.0,
            GripperKind::Gr80 => 1.0,
        };
        let (_, _, joint) = self.gripper_drive(kind)?;
        joint.check_position(opening / opening_per_joint_unit)?;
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
                let state = self.gripper_feedback(kind)?;
                if state.mode != MeowMotorLogic::Enabled(MeowMotorMode::ProfilePosition) {
                    return Err(invalid("gripper left Profile Position while waiting"));
                }
                if (state.position * opening_per_joint_unit - opening).abs() <= tolerance
                    && state
                        .velocity
                        .is_some_and(|v| v.abs() * opening_per_joint_unit <= speed_tolerance)
                {
                    return Ok(state);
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
        let manager = self.hardware.manager()?.clone();
        self.service_while(arm_period, async move {
            manager.disable(id).await?;
            Ok(())
        })
        .await
    }
}
