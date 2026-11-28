use crate::{ArmModel, CartesianTarget, Error, IkOptions, Result, invalid, values};
use rsruckig::prelude::*;

/// Requested maxima in joint units per s, s² and s³ respectively.
#[derive(Clone, Copy, Debug)]
pub struct AxisLimits {
    pub velocity: f64,
    pub acceleration: f64,
    pub jerk: f64,
}

impl AxisLimits {
    pub(crate) fn valid(self) -> bool {
        [self.velocity, self.acceleration, self.jerk]
            .iter()
            .all(|v| v.is_finite() && *v > 0.)
    }
}

#[derive(Debug, Clone)]
pub struct JointState {
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub acceleration: Vec<f64>,
}

impl JointState {
    pub fn at_rest(q: &[f64]) -> Self {
        Self {
            position: q.to_vec(),
            velocity: vec![0.; q.len()],
            acceleration: vec![0.; q.len()],
        }
    }

    pub(crate) fn validate(&self, n: usize) -> Result<()> {
        values("position", &self.position, n)?;
        values("velocity", &self.velocity, n)?;
        values("acceleration", &self.acceleration, n)
    }
}

#[derive(Debug, Clone)]
pub struct JointTrajectory {
    path: Trajectory<0>,
}

impl JointTrajectory {
    pub fn duration_s(&self) -> f64 {
        self.path.get_duration()
    }

    pub(crate) fn joint_steps_within(&self, limit: f64) -> bool {
        self.path.get_profiles().iter().all(|section| {
            section.iter().all(|p| {
                let ext = p.get_position_extrema();
                ext.max - ext.min <= limit
            })
        })
    }

    pub(crate) fn section_ends(&self) -> &[f64] {
        self.path.get_intermediate_durations()
    }

    pub(crate) fn extrema(&mut self) -> &[rsruckig::profile::Bound] {
        self.path.get_position_extrema()
    }

    /// Samples the common time axis. Times past arrival return the stationary endpoint.
    pub fn sample(&self, time_s: f64) -> Result<JointState> {
        if !time_s.is_finite() || time_s < 0. {
            return Err(invalid("sample time must be finite and nonnegative"));
        }
        let s = self.path.state_at(time_s.min(self.duration_s()));
        Ok(JointState {
            position: s.position.to_vec(),
            velocity: s.velocity.to_vec(),
            acceleration: s.acceleration.to_vec(),
        })
    }
}

impl ArmModel {
    /// Cartesian endpoint, synchronized joint-space point-to-point motion.
    pub fn plan_to(
        &self,
        start: &JointState,
        target: CartesianTarget,
        limits: &[AxisLimits],
        ik: IkOptions,
    ) -> Result<JointTrajectory> {
        let goal = self.inverse(target, &start.position, ik)?;
        self.plan_joints(start, &goal, limits)
    }

    /// Starts at the given measured/commanded state and comes to rest at the goal.
    pub fn plan_joints(
        &self,
        start: &JointState,
        goal: &[f64],
        limits: &[AxisLimits],
    ) -> Result<JointTrajectory> {
        self.plan_through(start, goal, Vec::new(), limits, false)
    }

    pub(crate) fn plan_through(
        &self,
        start: &JointState,
        goal: &[f64],
        via: Vec<Vec<f64>>,
        limits: &[AxisLimits],
        strict_start: bool,
    ) -> Result<JointTrajectory> {
        values("goal", goal, self.dof())?;
        for (joint, &q) in self.joints().iter().zip(goal) {
            joint.check_position(q)?;
        }
        let mut input = self.motion_input(start, limits)?;
        input.target_position.copy_from_slice(goal);
        input.intermediate_positions = via.into_iter().map(DataArrayOrVec::Heap).collect();
        self.calculate_trajectory(input, strict_start)
    }

    /// Brake to zero velocity and acceleration within the joint position limits.
    pub fn plan_stop(&self, start: &JointState, limits: &[AxisLimits]) -> Result<JointTrajectory> {
        let mut input = self.motion_input(start, limits)?;
        input.control_interface = ControlInterface::Velocity;
        input.synchronization = Synchronization::None;
        self.calculate_trajectory(input, false)
    }

    fn motion_input(&self, start: &JointState, limits: &[AxisLimits]) -> Result<InputParameter<0>> {
        let n = self.dof();
        start.validate(n)?;
        if limits.len() != n {
            return Err(invalid("one motion limit set is required per joint"));
        }
        let dofs = Some(n);
        let mut input = InputParameter::<0>::new(dofs);
        input.current_position.copy_from_slice(&start.position);
        input.current_velocity.copy_from_slice(&start.velocity);
        input
            .current_acceleration
            .copy_from_slice(&start.acceleration);
        let mut lower = Vec::with_capacity(n);
        let mut upper = Vec::with_capacity(n);
        for (i, (joint, limit)) in self.joints().iter().zip(limits).enumerate() {
            joint.check_position(start.position[i])?;
            if !limit.valid() {
                return Err(invalid(format!(
                    "invalid velocity, acceleration or jerk for {}",
                    joint.name
                )));
            }
            input.max_velocity[i] = limit.velocity.min(joint.velocity);
            input.max_acceleration[i] = limit
                .acceleration
                .min(joint.acceleration)
                .min(joint.deceleration);
            input.max_jerk[i] = limit.jerk.min(joint.jerk);
            lower.push(joint.lower);
            upper.push(joint.upper);
        }
        input.min_position = Some(DataArrayOrVec::Heap(lower));
        input.max_position = Some(DataArrayOrVec::Heap(upper));
        Ok(input)
    }

    fn calculate_trajectory(
        &self,
        input: InputParameter<0>,
        strict_start: bool,
    ) -> Result<JointTrajectory> {
        let dofs = Some(self.dof());
        let mut path = Trajectory::new(dofs);
        // Offline, continuous-time calculation. The servo samples at its own cadence.
        let mut solver = Ruckig::<0, ThrowErrorHandler>::new(dofs, 0.0);
        if strict_start {
            solver
                .validate_input(&input, true, true)
                .map_err(|e| Error::Trajectory(e.to_string()))?;
        }
        // Preserve the initial smooth through-waypoint solution. Optimizing for
        // minimum duration here can move the TCP further from the requested line.
        solver.waypoint_refinement_sweeps = 0;
        let result = solver
            .calculate(&input, &mut path)
            .map_err(|e| Error::Trajectory(e.to_string()))?;
        if !matches!(result, RuckigResult::Working | RuckigResult::Finished)
            || !path.get_duration().is_finite()
        {
            return Err(Error::Trajectory(format!("{result:?}")));
        }
        for (extrema, joint) in path.get_position_extrema().iter().zip(self.joints()) {
            joint.check_position(extrema.min)?;
            joint.check_position(extrema.max)?;
        }
        Ok(JointTrajectory { path })
    }
}
