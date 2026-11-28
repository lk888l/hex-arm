#![doc = include_str!("../README.md")]
mod description;
pub mod firefly_y6;
pub mod hardware;
mod ik;
mod linear;
mod model;
mod serial;
mod trajectory;

pub use description::{Description, JointSpec};
pub use ik::{CartesianTarget, IkOptions};
pub use linear::LinearOptions;
pub use model::{ArmModel, GripperKind, GripperSpec, ToolModel};
pub use nalgebra;
pub use nalgebra::{Isometry3, Point3, Vector3};
use thiserror::Error;
pub use trajectory::{AxisLimits, JointState, JointTrajectory};

pub type Result<T> = std::result::Result<T, Error>;

#[derive(Debug, Error)]
pub enum Error {
    #[error("{0}")]
    Invalid(String),
    #[error("URDF: {0}")]
    Urdf(#[from] urdf_rs::UrdfError),
    #[error("product manifest: {0}")]
    Manifest(#[from] serde_yaml::Error),
    #[error("I/O: {0}")]
    Io(#[from] std::io::Error),
    #[error(
        "IK did not converge: position error {position_m:.6} m, orientation error {angle_rad:.6} rad"
    )]
    Ik { position_m: f64, angle_rad: f64 },
    #[error("trajectory: {0}")]
    Trajectory(String),
    #[error("measured joints did not settle within {0:?}")]
    MotionTimeout(std::time::Duration),
    #[error("gripper did not settle at {width_m:.6} m within {timeout:?}")]
    GripperTimeout {
        width_m: f64,
        timeout: std::time::Duration,
    },
    #[error("GR80 did not settle at {angle_rad:.6} rad within {timeout:?}")]
    Gr80Timeout {
        angle_rad: f64,
        timeout: std::time::Duration,
    },
    #[error(transparent)]
    Motor(#[from] hex_motor::Error),
    #[error(transparent)]
    Can(#[from] can_transport::CanIoError),
    #[error("CAN node 0x{node:02X}: {reason}")]
    Node { node: u8, reason: String },
    #[error("PDO initialization failed on nodes {0:?}")]
    Batch(Vec<(u8, String)>),
}

pub(crate) fn invalid(message: impl Into<String>) -> Error {
    Error::Invalid(message.into())
}

pub(crate) fn values(label: &str, v: &[f64], n: usize) -> Result<()> {
    if v.len() != n || !v.iter().all(|x| x.is_finite()) {
        return Err(invalid(format!(
            "{label} requires {n} finite values, received {v:?}"
        )));
    }
    Ok(())
}
