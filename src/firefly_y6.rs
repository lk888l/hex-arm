//! Firefly Y6 model and joint presets, usable with either an empty flange or a mounted tool.
use crate::{ArmModel, Description, Result, invalid};

pub(crate) const JOINTS: [&str; 6] = [
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6",
];

/// Exact storage target in radians. Planning checks this target against the selected model.
pub const PARK_POSITION: [f64; 6] = [0., -1.57, 1.57, 0., 0., 0.];

// Product reference in radians at joint_3 origin pitch zero.
#[allow(clippy::approx_constant)]
const FOLDED_ELBOW_RAD: f64 = 3.14;

#[derive(Debug, Clone, Copy)]
pub struct Presets {
    /// Initial preview position, bounded by the imported joint limits.
    pub home: [f64; 6],
    /// Joint readings for offset calibration in the physically folded pose.
    pub folded: [f64; 6],
}

/// Load the product's base-to-flange chain from an imported URDF.
pub fn from_urdf(xml: &str) -> Result<(ArmModel, Presets)> {
    model(Description::from_urdf(xml, "base_link", "link_6")?)
}

/// Validate the joint layout and derive presets in the description's coordinates.
/// Gains, payload and hardware-specific motion limits are selected separately.
pub fn model(description: Description) -> Result<(ArmModel, Presets)> {
    // Versions 1 and 2 use different joint_3 origin pitches for the same physical elbow.
    let pitch = description
        .robot
        .joints
        .iter()
        .find_map(|joint| {
            let [roll, pitch, yaw] = joint.origin.rpy.0;
            let [x, y, z] = joint.axis.xyz.0;
            (joint.name == "joint_3"
                && joint.joint_type == urdf_rs::JointType::Revolute
                && x == 0.
                && y > 0.
                && z == 0.
                && roll == 0.
                && yaw == 0.)
                .then_some(pitch)
        })
        .unwrap_or(0.);
    let model = ArmModel::new(description)?;
    if !model.rotary()
        || model.flange_name() != "link_6"
        || !model.joints().iter().map(|j| j.name.as_str()).eq(JOINTS)
    {
        return Err(invalid(
            "Firefly Y6 requires rotary joint_1 through joint_6 ending at link_6",
        ));
    }
    let home = std::array::from_fn(|i| {
        let j = &model.joints()[i];
        PARK_POSITION[i].clamp(j.lower, j.upper)
    });
    let folded = [0., -1.57, FOLDED_ELBOW_RAD - pitch, 0., 0., 0.];
    Ok((model, Presets { home, folded }))
}
