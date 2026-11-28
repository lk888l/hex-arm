use super::friction::{AxisFriction, FrictionIntent, FrictionOptions, HandGuidingSource};
use super::{ArmBus, BusConfig, MAX_SHARED_AXES, MeowMotorLogic, node_error};
use crate::{
    ArmModel, AxisLimits, CartesianTarget, Error, IkOptions, Isometry3, JointSpec, JointState,
    JointTrajectory, LinearOptions, Result, ToolModel, invalid,
};
use hex_motor::meow_motor::{CompressedMitTarget, MeowMotorMode, pack_shared_frame};
use std::f64::consts::TAU;
use std::time::{Duration, Instant};

const FEEDBACK_LIMIT_TOLERANCE_RAD: f64 = 0.003;

#[derive(Debug, Clone, Copy)]
pub enum Direction {
    Positive,
    Negative,
}
impl Direction {
    fn sign(self) -> f64 {
        match self {
            Self::Positive => 1.,
            Self::Negative => -1.,
        }
    }
}

/// Direct output-shaft rotary joint. q = zero_offset_rad + sign * 2π * encoder_rev.
/// Both gravity and the PD gains are scaled into motor raw torque units.
#[derive(Debug, Clone)]
pub struct AxisControl {
    pub joint: String,
    pub node_id: u8,
    pub direction: Direction,
    pub zero_offset_rad: f64,
    /// Raw motor N·m per physical N·m, e.g. from the drive's factory torque calibration.
    pub raw_nm_per_nm: f64,
    pub kp_nm_per_rad: f64,
    pub kd_nm_s_per_rad: f64,
}

impl AxisControl {
    /// Check whether both joint-side gains can be sent with this calibration and bus configuration.
    pub fn validate_gains(&self, config: &BusConfig) -> Result<()> {
        self.encoded_gains(config).map(drop)
    }

    fn encoded_gains(&self, config: &BusConfig) -> Result<(f32, f32)> {
        let factor = self.raw_nm_per_nm;
        if !factor.is_finite() || factor <= 0. {
            return Err(node_error(self.node_id, "invalid raw torque factor"));
        }
        let map = &config.mapping;
        let encode = |gain: f64, min: f32, max: f32, name: &str| {
            let wire = (gain * factor * TAU) as f32;
            if gain >= 0. && wire.is_finite() && (min..=max).contains(&wire) {
                Ok(wire)
            } else {
                Err(node_error(
                    self.node_id,
                    format!(
                        "{name} gain {gain} encodes to {wire}, outside MIT range [{min},{max}]"
                    ),
                ))
            }
        };
        Ok((
            encode(self.kp_nm_per_rad, map.kp_min, map.kp_max, "Kp")?,
            encode(self.kd_nm_s_per_rad, map.kd_min, map.kd_max, "Kd")?,
        ))
    }

    pub fn joint_position(&self, rev: f64) -> f64 {
        self.zero_offset_rad + self.direction.sign() * TAU * rev
    }

    /// Convert output-shaft speed to signed joint radians per second.
    pub fn joint_velocity(&self, rev_per_s: f64) -> f64 {
        self.direction.sign() * TAU * rev_per_s
    }
}

impl BusConfig {
    /// Apply the compressed MIT velocity range to a rotary joint's requested planning limits.
    /// Use the same configuration for offline previews and execution.
    pub fn axis_limits(&self, requested: AxisLimits) -> Result<AxisLimits> {
        if !requested.valid() {
            return Err(invalid(
                "velocity, acceleration and jerk must be finite and positive",
            ));
        }
        let map = &self.mapping;
        let wire_speed = TAU * f64::from(map.velocity_max.min(-map.velocity_min));
        if !map.velocity_min.is_finite() || !map.velocity_max.is_finite() || wire_speed <= 0. {
            return Err(invalid("MIT velocity range must support both directions"));
        }
        Ok(AxisLimits {
            velocity: requested.velocity.min(wire_speed),
            ..requested
        })
    }
}

/// Joint-side tracking thresholds for confirming arrival on real feedback.
#[derive(Debug, Clone, Copy)]
pub struct GoalTolerance {
    pub position_rad: f64,
    pub velocity_rad_s: f64,
}

impl Default for GoalTolerance {
    fn default() -> Self {
        Self {
            position_rad: 0.005,
            velocity_rad_s: 0.02,
        }
    }
}

impl GoalTolerance {
    fn validate(self) -> Result<()> {
        if [self.position_rad, self.velocity_rad_s]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0)
        {
            Ok(())
        } else {
            Err(invalid("invalid arrival tolerances"))
        }
    }
}

#[derive(Debug)]
pub struct CycleReport {
    /// Calibrated encoder positions in radians, including any excursion past a joint limit.
    pub measured_q: Vec<f64>,
    pub measured_velocity_rad_s: Vec<Option<f64>>,
    /// Desired joint state evaluated at the time of this update.
    pub reference: JointState,
    /// Velocity encoded in each lane, converted back to joint rad/s, before quantization.
    pub commanded_velocity_rad_s: Vec<f64>,
    /// Gravity effort from the model, before per-joint compensation scaling.
    pub requested_gravity_nm: Vec<f64>,
    /// Physical joint torque after scaling and torque limits, before quantization.
    pub commanded_gravity_nm: Vec<f64>,
    /// The time profile has reached its endpoint. Tracking error can be evaluated
    /// by comparing measured_q and reference.position.
    pub at_trajectory_end: bool,
    /// Every arm axis supplied fresh position feedback after the first endpoint
    /// command frame was sent. Evaluated for the measurements in this report.
    pub has_endpoint_feedback: bool,
}

impl CycleReport {
    /// Whether this cycle observed every joint within both tolerances on fresh
    /// position feedback received after the endpoint frame.
    pub fn at_goal(&self, tolerance: GoalTolerance) -> bool {
        self.at_trajectory_end
            && self.has_endpoint_feedback
            && tolerance.validate().is_ok()
            && self
                .reference
                .position
                .iter()
                .zip(&self.measured_q)
                .all(|(target, q)| (target - q).abs() <= tolerance.position_rad)
            && self
                .measured_velocity_rad_s
                .iter()
                .all(|v| v.is_some_and(|v| v.abs() <= tolerance.velocity_rad_s))
    }
}

struct ArmFeedback {
    position: Vec<f64>,
    velocity: Vec<Option<f64>>,
    generation: Vec<u64>,
    oldest_position_at: Instant,
}

/// Fresh calibrated measurements from the initialized bus, in model joint order.
#[derive(Debug)]
pub struct MonitorReport {
    pub measured_q: Vec<f64>,
    pub measured_velocity_rad_s: Vec<Option<f64>>,
    pub gripper: Option<super::MountedGripperState>,
}

enum Command {
    Hold(JointState),
    HandGuiding(HandGuidingSource),
    Follow {
        trajectory: JointTrajectory,
        since: Instant,
        braking: bool,
    },
}
impl Command {
    fn sample(&self, measured: &[f64]) -> Result<(JointState, bool)> {
        match self {
            Self::Hold(s) => Ok((s.clone(), true)),
            Self::HandGuiding(_) => Ok((JointState::at_rest(measured), true)),
            Self::Follow {
                trajectory, since, ..
            } => {
                let t = since.elapsed().as_secs_f64();
                Ok((trajectory.sample(t)?, t >= trajectory.duration_s()))
            }
        }
    }
}

/// Application-owned servo. Call tick at the desired control rate, including
/// while holding position. Changing the goal has no effect until it is planned.
pub struct Servo<'a> {
    pub(super) hardware: &'a mut ArmBus,
    model: ArmModel,
    axes: Vec<AxisControl>,
    gravity_scale: Vec<f64>,
    raw_torque_bounds: Vec<(f64, f64)>,
    friction_options: Vec<FrictionOptions>,
    friction_state: [AxisFriction; MAX_SHARED_AXES],
    external_torque: Option<(Instant, Vec<f64>)>,
    last_feedback_at: Option<Instant>,
    commanded_friction_nm: [f64; MAX_SHARED_AXES],
    commanded_feedforward_nm: [f64; MAX_SHARED_AXES],
    command: Command,
    endpoint_sent_at: Option<Instant>,
    bare_flange_only: bool,
}

impl ArmBus {
    /// Read the current PDO samples and update the mounted tool's kinematic position.
    /// Monitoring requires the commissioned node mapping and encoder offsets. Torque
    /// calibration, gains and drive mode are irrelevant to these measurements.
    pub fn monitor(&self, model: &mut ArmModel, axes: &[AxisControl]) -> Result<MonitorReport> {
        self.check_axis_mapping(model, axes)?;
        let mut q = Vec::with_capacity(axes.len());
        let mut velocity = Vec::with_capacity(axes.len());
        for (i, a) in axes.iter().enumerate() {
            let state = self.checked_state(i, a.node_id)?;
            q.push(position(a, &state)?);
            velocity.push(
                state
                    .measurements
                    .velocity_rev_per_s
                    .map(|v| a.joint_velocity(v)),
            );
        }
        let tool_drive = self
            .config
            .tool
            .and_then(|node| node.encoder.map(|e| (node.node_id, e)));
        let gripper = match (model.tool(), tool_drive) {
            (Some(tool), Some((node, encoder))) if tool.gripper_kind().is_some() => {
                let reading = self.read_gripper(tool.gripper()?, node, encoder)?;
                if tool.positions()[0] != reading.model_position {
                    model
                        .tool_mut()
                        .expect("mounted gripper")
                        .set_positions(&[reading.model_position])?;
                }
                Some(reading)
            }
            _ => {
                self.update_tool(model)?;
                None
            }
        };
        Ok(MonitorReport {
            measured_q: q,
            measured_velocity_rad_s: velocity,
            gripper,
        })
    }

    fn check_axis_mapping(&self, model: &ArmModel, axes: &[AxisControl]) -> Result<()> {
        if !model.rotary() || model.dof() != axes.len() || axes.len() != self.config.arm_nodes.len()
        {
            return Err(invalid(
                "CAN arm requires one calibrated output-shaft rotary drive per model joint",
            ));
        }
        for ((axis, joint), &node) in axes.iter().zip(model.joints()).zip(&self.config.arm_nodes) {
            if axis.node_id != node || axis.joint != joint.name || !axis.zero_offset_rad.is_finite()
            {
                return Err(invalid(format!(
                    "invalid encoder offset or node mapping for {}",
                    joint.name
                )));
            }
        }
        Ok(())
    }

    /// Explicitly preloads a pose-matched gravity hold then selects MIT on arm
    /// lanes only. On a partial confirmation error, inspect node_status. Retrying
    /// from a mixture of Disabled and already-MIT nodes refreshes the hold.
    pub async fn enable_hold(
        &mut self,
        model: ArmModel,
        axes: Vec<AxisControl>,
    ) -> Result<Servo<'_>> {
        self.begin_hold(model, axes, None, None, false).await
    }

    /// Apply a per-joint multiplier to gravity feedforward from the first preload frame.
    pub async fn enable_hold_with_gravity_scale(
        &mut self,
        model: ArmModel,
        axes: Vec<AxisControl>,
        gravity_scale: &[f64],
    ) -> Result<Servo<'_>> {
        self.begin_hold(model, axes, Some(gravity_scale), None, false)
            .await
    }

    /// Enter gravity-compensated hand guiding with zero position stiffness.
    /// Each axis retains its configured velocity damping. Encoder motion is
    /// the initial intent source for calibrated static-friction assistance.
    pub async fn enable_hand_guiding_with_gravity_scale(
        &mut self,
        model: ArmModel,
        mut axes: Vec<AxisControl>,
        gravity_scale: &[f64],
    ) -> Result<Servo<'_>> {
        for axis in &mut axes {
            axis.kp_nm_per_rad = 0.;
        }
        let mut servo = self
            .enable_hold_with_gravity_scale(model, axes, gravity_scale)
            .await?;
        servo.command = Command::HandGuiding(HandGuidingSource::EncoderMotion);
        servo.endpoint_sent_at = None;
        Ok(servo)
    }

    /// Cap the magnitude of gravity feedforward independently at each joint, in physical N·m.
    /// Limits apply to the preload and every subsequent MIT frame, including while carrying a tool.
    pub async fn enable_hold_limited(
        &mut self,
        model: ArmModel,
        axes: Vec<AxisControl>,
        gravity_limit_nm: &[f64],
    ) -> Result<Servo<'_>> {
        self.begin_hold(model, axes, None, Some(gravity_limit_nm), false)
            .await
    }

    pub(super) async fn begin_hold(
        &mut self,
        mut model: ArmModel,
        axes: Vec<AxisControl>,
        gravity_scale: Option<&[f64]>,
        gravity_limit_nm: Option<&[f64]>,
        bare_flange_only: bool,
    ) -> Result<Servo<'_>> {
        if let Some(limits) = gravity_limit_nm
            && (limits.len() != axes.len() || limits.iter().any(|v| !v.is_finite() || *v < 0.0))
        {
            return Err(invalid(
                "expected a finite nonnegative gravity limit in N·m for each axis",
            ));
        }
        self.check_axis_mapping(&model, &axes)?;
        for a in &axes {
            a.validate_gains(&self.config)?;
        }
        self.update_tool(&mut model)?;
        let mut q = Vec::with_capacity(axes.len());
        let mut generation = Vec::with_capacity(axes.len());
        for (i, a) in axes.iter().enumerate() {
            let s = self.checked_state(i, a.node_id)?;
            if !matches!(
                s.logic,
                Some(MeowMotorLogic::Disabled | MeowMotorLogic::Enabled(MeowMotorMode::Mit))
            ) {
                return Err(node_error(
                    a.node_id,
                    format!("cannot enter MIT hold from {:?}", s.logic),
                ));
            }
            q.push(position(a, &s)?);
            generation.push(s.measurements.tpdo1_generation);
        }
        let model_q = feedback_model_positions(model.joints(), &q)?;
        let hold = JointState::at_rest(&model_q);
        let command = Command::Hold(hold.clone());
        let map = self.config.mapping;
        let raw_torque_bounds = axes
            .iter()
            .enumerate()
            .map(|(i, axis)| {
                let limit =
                    gravity_limit_nm.map_or(f64::INFINITY, |caps| caps[i] * axis.raw_nm_per_nm);
                (
                    f64::from(map.torque_min).max(-limit),
                    f64::from(map.torque_max).min(limit),
                )
            })
            .collect();
        let mut servo = Servo {
            hardware: self,
            model,
            gravity_scale: vec![1.; axes.len()],
            friction_options: vec![FrictionOptions::default(); axes.len()],
            friction_state: Default::default(),
            external_torque: None,
            last_feedback_at: None,
            commanded_friction_nm: [0.; MAX_SHARED_AXES],
            commanded_feedforward_nm: [0.; MAX_SHARED_AXES],
            axes,
            raw_torque_bounds,
            bare_flange_only,
            command,
            endpoint_sent_at: None,
        };
        if let Some(scale) = gravity_scale {
            servo.set_gravity_scale(scale)?;
        }
        let preload = ArmFeedback {
            position: q,
            velocity: vec![None; servo.axes.len()],
            generation,
            oldest_position_at: Instant::now(),
        };
        servo.transmit(hold, preload, &model_q, true).await?;
        let mut before = Vec::with_capacity(servo.axes.len());
        for (i, a) in servo.axes.iter().enumerate() {
            let state = servo.hardware.checked_state(i, a.node_id)?;
            if !matches!(
                state.logic,
                Some(MeowMotorLogic::Disabled | MeowMotorLogic::Enabled(MeowMotorMode::Mit))
            ) {
                return Err(node_error(a.node_id, "drive mode changed before enable"));
            }
            before.push(state.measurements.tpdo2_generation);
        }
        let modes = vec![MeowMotorMode::Mit.command_code(); servo.axes.len()];
        servo.hardware.send_host_pdo(1, &modes).await?;
        servo.endpoint_sent_at = Some(Instant::now());
        let deadline = Instant::now() + servo.hardware.options.mode_confirm_timeout;
        loop {
            let mut pending = Vec::new();
            for (i, a) in servo.axes.iter().enumerate() {
                let s = servo.hardware.checked_state(i, a.node_id)?;
                if matches!(s.logic, Some(MeowMotorLogic::Error { .. })) {
                    return Err(node_error(
                        a.node_id,
                        format!("enable feedback {:?}", s.logic),
                    ));
                }
                if s.measurements.tpdo2_generation == before[i]
                    || s.logic != Some(MeowMotorLogic::Enabled(MeowMotorMode::Mit))
                {
                    pending.push(a.node_id);
                }
            }
            if pending.is_empty() {
                return Ok(servo);
            }
            if Instant::now() >= deadline {
                return Err(invalid(format!(
                    "MIT confirmation timed out for {pending:?}"
                )));
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }
}

fn position(axis: &AxisControl, state: &super::MeowMotorLiveState) -> Result<f64> {
    let rev = state
        .measurements
        .position
        .ok_or_else(|| node_error(axis.node_id, "missing output-shaft position"))?
        .to_revolutions();
    Ok(axis.joint_position(rev))
}

/// Convert calibrated rotary-arm feedback (radians, in model joint order) to
/// positions for a hold or a planning start. Excursions up to 0.003 rad use
/// the nearest joint limit. Larger excursions and non-finite readings fail.
pub fn feedback_model_positions(joints: &[JointSpec], measured_q: &[f64]) -> Result<Vec<f64>> {
    if joints.len() != measured_q.len() {
        return Err(invalid(format!(
            "expected {} arm encoder positions, received {}",
            joints.len(),
            measured_q.len()
        )));
    }
    joints
        .iter()
        .zip(measured_q)
        .map(|(joint, &q)| feedback_model_position(joint, q, FEEDBACK_LIMIT_TOLERANCE_RAD))
        .collect()
}

pub(super) fn feedback_model_position(joint: &JointSpec, q: f64, tolerance: f64) -> Result<f64> {
    if !q.is_finite() || q < joint.lower - tolerance || q > joint.upper + tolerance {
        return Err(invalid(format!(
            "{} measured position {q} rad outside [{}, {}] rad (feedback tolerance {tolerance} rad)",
            joint.name, joint.lower, joint.upper
        )));
    }
    Ok(q.clamp(joint.lower, joint.upper))
}

impl Servo<'_> {
    pub fn model(&self) -> &ArmModel {
        &self.model
    }

    /// Set one arm motor's breakaway parameters. A scale of zero disables assistance.
    pub fn set_friction_options(&mut self, node_id: u8, options: FrictionOptions) -> Result<()> {
        options.validate()?;
        let i = self
            .axes
            .iter()
            .position(|a| a.node_id == node_id)
            .ok_or_else(|| node_error(node_id, "unknown arm motor"))?;
        self.friction_options[i] = options;
        Ok(())
    }

    /// Applied static-friction feedforward in physical joint N·m, after limits
    /// and before quantization, for the most recent successfully sent RPDO.
    pub fn commanded_friction_nm(&self) -> &[f64] {
        &self.commanded_friction_nm[..self.axes.len()]
    }

    /// Gravity plus friction in physical joint N·m for the same RPDO.
    pub fn commanded_feedforward_nm(&self) -> &[f64] {
        &self.commanded_feedforward_nm[..self.axes.len()]
    }

    /// Select the intent signal for an active hand-guiding session.
    pub fn set_hand_guiding_source(&mut self, source: HandGuidingSource) -> Result<()> {
        let Command::HandGuiding(current) = &mut self.command else {
            return Err(invalid("hand guiding is not active"));
        };
        if *current != source {
            *current = source;
            self.clear_friction_intent();
        }
        Ok(())
    }

    /// Supply an independent estimate of the operator's torque in physical
    /// joint N·m, in arm axis order, timestamped at acquisition. Send zeros
    /// when the operator releases the arm. Old samples expire per axis.
    pub fn set_external_joint_torques(
        &mut self,
        sampled_at: Instant,
        torque_nm: &[f64],
    ) -> Result<()> {
        if !matches!(
            self.command,
            Command::HandGuiding(HandGuidingSource::ExternalTorque)
        ) {
            return Err(invalid("select external torque hand guiding first"));
        }
        if let Err(error) = crate::values("external joint torques", torque_nm, self.axes.len()) {
            self.interrupt_friction_feedback();
            self.external_torque = None;
            return Err(error);
        }
        if sampled_at > Instant::now()
            || self
                .external_torque
                .as_ref()
                .is_some_and(|(last, _)| sampled_at < *last)
        {
            return Err(invalid(
                "external torque timestamp is in the future or out of order",
            ));
        }
        match &mut self.external_torque {
            Some((time, values)) => {
                *time = sampled_at;
                values.copy_from_slice(torque_nm);
            }
            slot => *slot = Some((sampled_at, torque_nm.to_vec())),
        }
        Ok(())
    }

    fn clear_friction_intent(&mut self) {
        self.friction_state = Default::default();
        self.external_torque = None;
    }

    fn interrupt_friction_feedback(&mut self) {
        for state in &mut self.friction_state {
            state.feedback_interrupted();
        }
    }

    /// Replace all gravity feedforward multipliers for the next frame. A scale of
    /// one uses the model effort. Zero removes the gravity term on that joint.
    pub fn set_gravity_scale(&mut self, scale: &[f64]) -> Result<()> {
        if scale.len() != self.axes.len() || scale.iter().any(|v| !v.is_finite() || *v < 0.) {
            return Err(invalid(
                "expected a finite nonnegative gravity scale for each axis",
            ));
        }
        self.gravity_scale.copy_from_slice(scale);
        Ok(())
    }

    /// Update the model after a physical tool change while holding. The new tool
    /// is validated with its configured encoder before replacing the old one.
    pub fn set_tool(&mut self, mut tool: Option<ToolModel>) -> Result<()> {
        if !matches!(self.command, Command::Hold(_)) {
            return Err(invalid("tool changes require a hold command"));
        }
        if self.bare_flange_only && tool.is_some() {
            return Err(invalid("use a loaded-arm calibration to mount a tool"));
        }
        if self
            .model
            .tool()
            .and_then(ToolModel::gripper_kind)
            .is_some()
            && self.hardware.config.tool.and_then(|n| n.encoder).is_some()
            && self
                .tool_status()?
                .is_some_and(|s| s.logic != Some(MeowMotorLogic::Disabled))
        {
            return Err(invalid(
                "disable the gripper before removing or replacing it",
            ));
        }
        if let Some(t) = &mut tool
            && let Some(positions) = self.hardware.tool_feedback(t)?
        {
            t.set_positions(&positions)?;
        }
        self.model.set_tool(tool);
        Ok(())
    }

    pub fn set_tool_positions(&mut self, positions: &[f64]) -> Result<()> {
        self.model
            .tool_mut()
            .ok_or_else(|| invalid("no tool installed"))?
            .set_positions(positions)
    }

    pub fn set_payload(&mut self, mass_kg: f64, com_tcp: crate::Point3<f64>) -> Result<()> {
        if self.bare_flange_only && mass_kg > 0.0 {
            return Err(invalid("use a loaded-arm calibration to carry a payload"));
        }
        self.model.set_payload(mass_kg, com_tcp)
    }

    pub fn tool_status(&self) -> Result<Option<super::MeowMotorLiveState>> {
        self.hardware
            .config
            .tool
            .map(|t| self.hardware.checked_state(self.axes.len(), t.node_id))
            .transpose()
    }

    fn feedback(&self) -> Result<ArmFeedback> {
        let mut q = Vec::with_capacity(self.axes.len());
        let mut v = Vec::with_capacity(self.axes.len());
        let mut generation = Vec::with_capacity(self.axes.len());
        let mut oldest_position_at = Instant::now();
        for (i, a) in self.axes.iter().enumerate() {
            let s = self.hardware.checked_state(i, a.node_id)?;
            if s.logic != Some(MeowMotorLogic::Enabled(MeowMotorMode::Mit)) {
                return Err(node_error(
                    a.node_id,
                    format!("expected MIT feedback, observed {:?}", s.logic),
                ));
            }
            q.push(position(a, &s)?);
            let received = s
                .connection
                .last_tpdo1
                .ok_or_else(|| node_error(a.node_id, "missing position feedback timestamp"))?;
            oldest_position_at = oldest_position_at.min(received);
            generation.push(s.measurements.tpdo1_generation);
            v.push(
                s.measurements
                    .velocity_rev_per_s
                    .map(|v| a.joint_velocity(v)),
            );
        }
        Ok(ArmFeedback {
            position: q,
            velocity: v,
            generation,
            oldest_position_at,
        })
    }

    fn start_state(&mut self) -> Result<JointState> {
        if matches!(self.command, Command::HandGuiding(_)) {
            return Err(invalid("enter position control before planning arm motion"));
        }
        self.hardware.update_tool(&mut self.model)?;
        let feedback = self.feedback()?;
        let position = feedback_model_positions(self.model.joints(), &feedback.position)?;
        let velocity = feedback
            .velocity
            .into_iter()
            .enumerate()
            .map(|(i, x)| {
                x.ok_or_else(|| {
                    node_error(self.axes[i].node_id, "velocity unavailable for planning")
                })
            })
            .collect::<Result<_>>()?;
        let acceleration = self.command.sample(&position)?.0.acceleration;
        Ok(JointState {
            position,
            velocity,
            acceleration,
        })
    }

    fn wire_limits(&self, limits: &[AxisLimits]) -> Result<Vec<AxisLimits>> {
        limits
            .iter()
            .map(|&l| self.hardware.config.axis_limits(l))
            .collect()
    }

    /// Replan a joint-space point-to-point move from measured feedback.
    pub fn move_joints(&mut self, goal: &[f64], limits: &[AxisLimits]) -> Result<f64> {
        let start = self.start_state()?;
        let path = self
            .model
            .plan_joints(&start, goal, &self.wire_limits(limits)?)?;
        self.follow(path, false)
    }

    /// Replace the current motion with a jerk-limited brake from measured feedback.
    pub fn stop(&mut self, limits: &[AxisLimits]) -> Result<f64> {
        let start = self.start_state()?;
        let path = self.model.plan_stop(&start, &self.wire_limits(limits)?)?;
        self.follow(path, true)
    }

    /// Solve the Cartesian endpoint on a worker while servicing the current
    /// command at `period`. Start the new joint trajectory from feedback at
    /// commit time. Dropping the future leaves the current command in effect.
    pub async fn move_to(
        &mut self,
        target: CartesianTarget,
        limits: &[AxisLimits],
        ik: IkOptions,
        period: Duration,
    ) -> Result<f64> {
        if period.is_zero() {
            return Err(invalid("servo period must be positive"));
        }
        let seed = self.start_state()?.position;
        let limits = self.wire_limits(limits)?;
        let mount = self.model.flange_to_tcp();
        let model = self.model.clone();
        let planner = tokio::task::spawn_blocking(move || model.inverse(target, &seed, ik));
        let goal = self
            .service_while(period, async {
                planner
                    .await
                    .map_err(|e| Error::Trajectory(e.to_string()))?
            })
            .await?;
        let start = self.start_state()?;
        if self.model.flange_to_tcp() != mount {
            return Err(invalid("tool moved while solving the Cartesian endpoint"));
        }
        let path = self.model.plan_joints(&start, &goal, &limits)?;
        self.follow(path, false)
    }

    /// Plan the Cartesian path on a worker while continuing to send hold
    /// frames. Commit only if the measured starting pose is still current.
    pub async fn move_linear(
        &mut self,
        target: Isometry3<f64>,
        limits: &[AxisLimits],
        ik: IkOptions,
        options: LinearOptions,
        period: Duration,
    ) -> Result<f64> {
        if period.is_zero() || !matches!(self.command, Command::Hold(_)) {
            return Err(invalid(
                "linear execution requires a hold and a positive servo period",
            ));
        }
        let tolerance = GoalTolerance::default();
        let (held, start_q) = self.tick_with_model_positions().await?;
        if !held.at_goal(tolerance) {
            return Err(invalid(
                "the arm must settle before starting a Cartesian line",
            ));
        }
        // Continue the stationary hold reference from the measured position.
        // One encoder count between feedback frames is not a commanded launch velocity.
        let start = JointState::at_rest(&start_q);
        let start_tcp = self.model.tcp_pose(&start.position)?;
        let mount = self.model.flange_to_tcp();
        let model = self.model.clone();
        let limits = self.wire_limits(limits)?;
        let initial = start.clone();
        let planner = tokio::task::spawn_blocking(move || {
            model.plan_linear(&initial, target, &limits, ik, options)
        });
        let path = self
            .service_while(period, async {
                planner
                    .await
                    .map_err(|e| Error::Trajectory(e.to_string()))?
            })
            .await?;
        let (latest, latest_q) = self.tick_with_model_positions().await?;
        let tcp = self.model.tcp_pose(&latest_q)?;
        if !latest.at_goal(tolerance)
            || self.model.flange_to_tcp() != mount
            || latest
                .measured_q
                .iter()
                .zip(&held.measured_q)
                .any(|(q, p)| (q - p).abs() > tolerance.position_rad)
            || (tcp.translation.vector - start_tcp.translation.vector).norm()
                > options.position_tolerance_m
            || tcp.rotation.angle_to(&start_tcp.rotation) > options.orientation_tolerance_rad
        {
            return Err(invalid(
                "arm or tool moved while planning the Cartesian line",
            ));
        }
        self.follow(path, false)
    }

    fn follow(&mut self, mut trajectory: JointTrajectory, braking: bool) -> Result<f64> {
        let map = self.hardware.config.mapping;
        // A trajectory already in flight stays in place if a new goal would leave
        // the configured encoder range anywhere along its path, including overshoot.
        for (axis, extrema) in self.axes.iter().zip(trajectory.extrema()) {
            let a = axis.joint_position(f64::from(map.position_min));
            let b = axis.joint_position(f64::from(map.position_max));
            if extrema.min < a.min(b) - 1e-10 || extrema.max > a.max(b) + 1e-10 {
                return Err(node_error(
                    axis.node_id,
                    "planned path exceeds the configured position PDO range",
                ));
            }
        }
        let duration = trajectory.duration_s();
        self.command = Command::Follow {
            trajectory,
            since: Instant::now(),
            braking,
        };
        self.clear_friction_intent();
        self.endpoint_sent_at = None;
        Ok(duration)
    }

    /// One feedback → gravity compensation → shared RPDO cycle, also at rest.
    pub async fn tick(&mut self) -> Result<CycleReport> {
        Ok(self.tick_with_model_positions().await?.0)
    }

    async fn tick_with_model_positions(&mut self) -> Result<(CycleReport, Vec<f64>)> {
        let result = self.update_cycle().await;
        if result.is_err() {
            self.interrupt_friction_feedback();
            self.external_torque = None;
            self.last_feedback_at = None;
        }
        result
    }

    async fn update_cycle(&mut self) -> Result<(CycleReport, Vec<f64>)> {
        self.hardware.update_tool(&mut self.model)?;
        let feedback = self.feedback()?;
        let received = feedback.oldest_position_at;
        if self.last_feedback_at.is_some_and(|last| {
            received.saturating_duration_since(last) > self.hardware.position_feedback_max_age
        }) {
            self.interrupt_friction_feedback();
            // Discard intent from before the gap. A sensor sample acquired
            // after feedback resumed can be evaluated against this cycle.
            self.external_torque
                .take_if(|(sampled_at, _)| *sampled_at < received);
        }
        let model_q = feedback_model_positions(self.model.joints(), &feedback.position)?;
        let (desired, done) = self.command.sample(&model_q)?;
        let mut report = self.transmit(desired, feedback, &model_q, done).await?;
        self.last_feedback_at = Some(received);
        if done && matches!(self.command, Command::Follow { .. }) {
            self.endpoint_sent_at = Some(Instant::now());
            self.command = Command::Hold(report.reference.clone());
        }
        report.has_endpoint_feedback = self.endpoint_sent_at.is_some_and(|sent| {
            received > sent && received.elapsed() <= self.hardware.position_feedback_max_age
        });
        Ok((report, model_q))
    }

    pub(super) async fn service_while<T>(
        &mut self,
        period: Duration,
        operation: impl std::future::Future<Output = Result<T>>,
    ) -> Result<T> {
        if period.is_zero() {
            return Err(invalid("servo period must be positive"));
        }
        let mut timer = tokio::time::interval(period);
        timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        tokio::pin!(operation);
        loop {
            tokio::select! {
                result = &mut operation => return result,
                _ = timer.tick() => { self.tick().await?; }
            }
        }
    }

    /// Periodically update feedforward and tracking until the caller's condition
    /// is met. Missed cycles are skipped, and trajectory time uses the monotonic clock.
    pub async fn run_until(
        &mut self,
        period: Duration,
        mut done: impl FnMut(&CycleReport) -> bool,
    ) -> Result<CycleReport> {
        if period.is_zero() {
            return Err(invalid("servo period must be positive"));
        }
        let mut timer = tokio::time::interval(period);
        timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            timer.tick().await;
            let report = self.tick().await?;
            if done(&report) {
                return Ok(report);
            }
        }
    }

    /// Keep servicing the motors until feedback confirms arrival or the deadline expires.
    pub async fn run_until_settled(
        &mut self,
        period: Duration,
        timeout: Duration,
        tolerance: GoalTolerance,
    ) -> Result<CycleReport> {
        tolerance.validate()?;
        if timeout.is_zero() {
            return Err(invalid("arrival timeout must be positive"));
        }
        tokio::time::timeout(timeout, self.run_until(period, |r| r.at_goal(tolerance)))
            .await
            .map_err(|_| Error::MotionTimeout(timeout))?
    }

    fn friction_intent(
        &self,
        axis: usize,
        desired: &JointState,
        feedback: &ArmFeedback,
        done: bool,
    ) -> Option<FrictionIntent> {
        match &self.command {
            Command::Follow { braking: false, .. } if !done => Some(FrictionIntent::Trajectory {
                reference_velocity_rad_s: desired.velocity[axis],
                position_error_rad: desired.position[axis] - feedback.position[axis],
            }),
            Command::HandGuiding(HandGuidingSource::EncoderMotion) => {
                Some(FrictionIntent::EncoderMotion)
            }
            Command::HandGuiding(HandGuidingSource::ExternalTorque) => self
                .external_torque
                .as_ref()
                .map(|(sampled_at, torques)| FrictionIntent::ExternalTorque {
                    torque_nm: torques[axis],
                    sampled_at: *sampled_at,
                }),
            _ => None,
        }
    }

    async fn transmit(
        &mut self,
        desired: JointState,
        feedback: ArmFeedback,
        model_q: &[f64],
        done: bool,
    ) -> Result<CycleReport> {
        let gravity = self.model.gravity_effort(model_q)?;
        let map = self.hardware.config.mapping;
        let axis_count = self.axes.len();
        let mut targets = [CompressedMitTarget::ZERO; MAX_SHARED_AXES];
        let mut applied = Vec::with_capacity(axis_count);
        let mut velocities = Vec::with_capacity(axis_count);
        let now = Instant::now();
        let mut states = self.friction_state.clone();
        let mut friction_nm = [0.; MAX_SHARED_AXES];
        let mut feedforward_nm = [0.; MAX_SHARED_AXES];
        for (i, axis) in self.axes.iter().enumerate() {
            let sign = axis.direction.sign();
            let factor = axis.raw_nm_per_nm;
            let torque = gravity[i] * sign * factor;
            if !torque.is_finite() {
                return Err(node_error(axis.node_id, "non-finite gravity effort"));
            }
            let (min, max) = self.raw_torque_bounds[i];
            let gravity_raw = (torque * self.gravity_scale[i]).clamp(min, max);
            let mut raw = gravity_raw;
            if let (Some(cal), Some(intent)) = (
                self.hardware.static_friction_for_axis(i),
                self.friction_intent(i, &desired, &feedback, done),
            ) {
                let q = feedback.position[i];
                let fraction = states[i].update(
                    &self.friction_options[i],
                    intent,
                    now,
                    feedback.generation[i],
                    q,
                    feedback.velocity[i],
                );
                let joint = &self.model.joints()[i];
                if (fraction > 0. && q < joint.upper) || (fraction < 0. && q > joint.lower) {
                    let motor_fraction = sign * fraction;
                    let magnitude = if motor_fraction > 0. {
                        cal.static_pos_raw_nm
                    } else {
                        cal.static_neg_raw_nm
                    };
                    raw = (gravity_raw + motor_fraction * magnitude).clamp(min, max);
                }
            } else {
                states[i].feedback_interrupted();
            }
            let in_range = |v: f64, min: f32, max: f32, label: &str| -> Result<f32> {
                let wire = v as f32;
                if wire.is_finite() && wire >= min && wire <= max {
                    Ok(wire)
                } else {
                    Err(node_error(
                        axis.node_id,
                        format!("{label} {v} outside PDO range [{min},{max}]"),
                    ))
                }
            };
            // A moving initial state may exceed a new velocity limit. Keep
            // supplying gravity while the planned profile decelerates.
            let velocity = (sign * desired.velocity[i] / TAU)
                .clamp(map.velocity_min.into(), map.velocity_max.into());
            let (kp, kd) = axis.encoded_gains(&self.hardware.config)?;
            targets[i] = CompressedMitTarget {
                position: in_range(
                    sign * (desired.position[i] - axis.zero_offset_rad) / TAU,
                    map.position_min,
                    map.position_max,
                    "position (rev)",
                )?,
                velocity: velocity as f32,
                kp,
                kd,
                torque: raw as f32,
            };
            applied.push(gravity_raw * sign / factor);
            friction_nm[i] = (raw - gravity_raw) * sign / factor;
            feedforward_nm[i] = raw * sign / factor;
            velocities.push(velocity * sign * TAU);
        }
        let mappings = [map; MAX_SHARED_AXES];
        let bytes = pack_shared_frame(&targets[..axis_count], &mappings[..axis_count]);
        self.hardware.send_host_pdo(0, &bytes).await?;
        self.friction_state = states;
        self.commanded_friction_nm = friction_nm;
        self.commanded_feedforward_nm = feedforward_nm;
        Ok(CycleReport {
            measured_q: feedback.position,
            measured_velocity_rad_s: feedback.velocity,
            reference: desired,
            commanded_velocity_rad_s: velocities,
            requested_gravity_nm: gravity,
            commanded_gravity_nm: applied,
            at_trajectory_end: done,
            has_endpoint_feedback: false,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encoder_tolerance_includes_both_endpoints_and_requires_finite_feedback() {
        let joint = JointSpec {
            name: "joint_2".into(),
            lower: -1.57,
            upper: 2.09,
            velocity: 1.,
            acceleration: 1.,
            deceleration: 1.,
            jerk: 1.,
            effort: 1.,
        };
        let project = |q| feedback_model_positions(std::slice::from_ref(&joint), &[q]);
        for invalid_count in [&[][..], &[0., 0.][..]] {
            assert!(feedback_model_positions(std::slice::from_ref(&joint), invalid_count).is_err());
        }
        let lower = joint.lower - 0.003;
        let upper = joint.upper + 0.003;
        for (q, expected) in [
            (lower, joint.lower),
            (joint.lower + 0.0001, joint.lower + 0.0001),
            (joint.upper - 0.0001, joint.upper - 0.0001),
            (upper, joint.upper),
        ] {
            assert_eq!(project(q).unwrap(), [expected]);
        }
        for q in [
            lower.next_down(),
            upper.next_up(),
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ] {
            let error = project(q).unwrap_err().to_string();
            assert!(error.contains("joint_2") && error.contains(&q.to_string()));
            assert!(error.contains("[-1.57, 2.09]"));
        }
    }
}
