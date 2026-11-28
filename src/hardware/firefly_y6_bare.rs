//! Meow MIT deployment parameters for the upright Firefly Y6 with an empty flange.
//! Joint coordinates and motor torque calibration belong to the installation.
use super::{ArmBus, AxisControl, Direction, Servo};
use crate::firefly_y6::{self, JOINTS};
use crate::{ArmModel, AxisLimits, Description, Result, Vector3, invalid};
const KP_NM_PER_RAD: [f64; 6] = [100., 100., 150., 110., 80., 80.];
const KD_NM_S_PER_RAD: f64 = 15.;
const GRAVITY_LIMIT_NM: [f64; 6] = [0.2, 5., 5., 1., 0.2, 0.1];
const HARDWARE_VELOCITY_RAD_S: f64 = 2.2340214425527414;
const HARDWARE_ACCELERATION_RAD_S2: f64 = 1.2566370614359172;

/// Installation measurements in the coordinate system of the selected arm URDF.
#[derive(Debug, Clone, Copy)]
pub struct AxisCalibration {
    pub direction: Direction,
    pub zero_offset_rad: f64,
    /// Drive raw N·m per physical N·m.
    pub raw_nm_per_nm: f64,
}

/// Bare-arm gravity and hardware motion limits for both offline and CAN planning.
pub fn model(description: Description) -> Result<ArmModel> {
    let (mut model, _) = firefly_y6::model(description)?;
    model.set_gravity(Vector3::new(0., 0., -9.81))?;
    for joint in &mut model.tree.drivers {
        joint.velocity = joint.velocity.min(HARDWARE_VELOCITY_RAD_S);
        joint.acceleration = joint.acceleration.min(HARDWARE_ACCELERATION_RAD_S2);
        joint.deceleration = joint.deceleration.min(HARDWARE_ACCELERATION_RAD_S2);
    }
    Ok(model)
}

/// Deployment planning limits in joint SI units. ROS 2 leaves jerk unspecified.
pub fn planning_limits(jerk_rad_s3: [f64; 6]) -> [AxisLimits; 6] {
    jerk_rad_s3.map(|jerk| AxisLimits {
        velocity: 2.0106192982974673,
        acceleration: 0.9375,
        jerk,
    })
}

/// Explicitly enter the existing MIT hold with the bare-arm gains and gravity limits.
/// Supply the six calibrations in joint order, using the node IDs from the bus config.
pub async fn enable_hold(
    bus: &mut ArmBus,
    description: Description,
    calibration: [AxisCalibration; 6],
) -> Result<Servo<'_>> {
    if bus.config.tool.is_some() || bus.config.arm_nodes.len() != JOINTS.len() {
        return Err(invalid(
            "bare Firefly Y6 requires six arm nodes and no tool node",
        ));
    }
    let model = model(description)?;
    let mut axes = Vec::with_capacity(JOINTS.len());
    for (i, c) in calibration.into_iter().enumerate() {
        axes.push(AxisControl {
            joint: JOINTS[i].into(),
            node_id: bus.config.arm_nodes[i],
            direction: c.direction,
            zero_offset_rad: c.zero_offset_rad,
            raw_nm_per_nm: c.raw_nm_per_nm,
            kp_nm_per_rad: KP_NM_PER_RAD[i],
            kd_nm_s_per_rad: KD_NM_S_PER_RAD,
        });
    }
    bus.begin_hold(model, axes, None, Some(&GRAVITY_LIMIT_NM), true)
        .await
}
