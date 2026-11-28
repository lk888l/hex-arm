use crate::description::{Tree, valid_pose};
use crate::serial::SerialDynamics;
use crate::{Description, JointSpec, Result, invalid};
use nalgebra::{DMatrix, Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};
use std::path::Path;

/// Product and units used by the mounted gripper command interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum GripperKind {
    Gp80,
    Gr80,
}

impl GripperKind {
    /// GP80 commands use full width in metres. GR80 commands use the URDF input angle in radians.
    pub fn opening_per_joint_unit(self) -> f64 {
        match self {
            Self::Gp80 => 2.0,
            Self::Gr80 => 1.0,
        }
    }

    fn endpoints(self, joint: &JointSpec) -> (f64, f64) {
        // GR80's revised input joint opens in the negative direction. The
        // original nonnegative joint and the prismatic GP80 open toward upper.
        if self == Self::Gr80 && joint.upper <= 0.0 {
            (joint.upper, joint.lower)
        } else {
            (joint.lower, joint.upper)
        }
    }
}

/// A recognized, validated gripper and its endpoints in independent URDF joint units.
#[derive(Debug, Clone, Copy)]
#[non_exhaustive]
pub struct GripperSpec<'a> {
    pub kind: GripperKind,
    pub joint: &'a JointSpec,
    pub closed: f64,
    pub open: f64,
}

/// A separate URDF tree mounted to the arm flange. Its independent joints are
/// configured in URDF units (metres for a prismatic finger, radians for a rotary jaw).
/// Mimics are derived.
#[derive(Debug, Clone)]
pub struct ToolModel {
    tree: Tree,
    mount: Isometry3<f64>,
    tcp_offset: Isometry3<f64>,
    positions: Vec<f64>,
    flange_to_tip: Isometry3<f64>,
    mass: f64,
    first_moment: Vector3<f64>,
}

impl ToolModel {
    pub fn new(
        description: Description,
        flange_to_root: Isometry3<f64>,
        positions: &[f64],
    ) -> Result<Self> {
        Self::from_tree(Tree::build(description)?, flange_to_root, positions)
    }

    fn from_tree(tree: Tree, flange_to_root: Isometry3<f64>, positions: &[f64]) -> Result<Self> {
        if !valid_pose(&flange_to_root) {
            return Err(invalid("invalid tool mount"));
        }
        let mut tool = Self {
            tree,
            mount: flange_to_root,
            tcp_offset: Isometry3::identity(),
            positions: Vec::new(),
            flange_to_tip: Isometry3::identity(),
            mass: 0.0,
            first_moment: Vector3::zeros(),
        };
        tool.set_positions(positions)?;
        Ok(tool)
    }

    /// Mount a GP80 product description at the calibrated flange transform.
    /// The API takes the full distance between the two fingers in metres.
    pub fn gp80(
        directory: impl AsRef<Path>,
        flange_to_root: Isometry3<f64>,
        width_m: f64,
    ) -> Result<Self> {
        Self::from_gripper_description(
            Description::from_product_dir(directory)?,
            flange_to_root,
            Some(width_m / GripperKind::Gp80.opening_per_joint_unit()),
            Some(GripperKind::Gp80),
        )
    }

    /// Mount a GR80 at the specified URDF input joint angle in radians.
    pub fn gr80(
        directory: impl AsRef<Path>,
        flange_to_root: Isometry3<f64>,
        angle_rad: f64,
    ) -> Result<Self> {
        Self::from_gripper_description(
            Description::from_product_dir(directory)?,
            flange_to_root,
            Some(angle_rad),
            Some(GripperKind::Gr80),
        )
    }

    /// Load a closed GP80 or GR80, identifying the product from its URDF.
    pub fn closed_gripper(
        directory: impl AsRef<Path>,
        flange_to_root: Isometry3<f64>,
    ) -> Result<Self> {
        Self::closed_gripper_from_description(
            Description::from_product_dir(directory)?,
            flange_to_root,
        )
    }

    /// Mount a GP80 or GR80 at its closed endpoint, including from an in-memory URDF.
    pub fn closed_gripper_from_description(
        description: Description,
        flange_to_root: Isometry3<f64>,
    ) -> Result<Self> {
        Self::from_gripper_description(description, flange_to_root, None, None)
    }

    fn from_gripper_description(
        description: Description,
        flange_to_root: Isometry3<f64>,
        position: Option<f64>,
        expected: Option<GripperKind>,
    ) -> Result<Self> {
        let tree = Tree::build(description)?;
        let gripper = tree.gripper()?;
        if expected.is_some_and(|kind| kind != gripper.kind) {
            return Err(invalid("gripper product does not match the requested type"));
        }
        let q = position.unwrap_or(gripper.closed);
        Self::from_tree(tree, flange_to_root, &[q])
    }

    /// Identify a GP80 or GR80 and inspect its stroke, including for imported URDFs.
    pub fn gripper(&self) -> Result<GripperSpec<'_>> {
        self.tree.gripper()
    }

    pub(crate) fn gripper_kind(&self) -> Option<GripperKind> {
        self.tree.gripper_kind()
    }

    pub fn joints(&self) -> &[JointSpec] {
        &self.tree.drivers
    }
    pub fn positions(&self) -> &[f64] {
        &self.positions
    }
    pub fn mass_kg(&self) -> f64 {
        self.mass
    }

    pub fn set_positions(&mut self, positions: &[f64]) -> Result<()> {
        let frames = self.tree.frames(positions, true)?;
        let mut mass = 0.0;
        let mut first_moment = Vector3::zeros();
        for (l, frame) in self.tree.links.iter().zip(&frames) {
            mass += l.mass;
            first_moment += l.mass * (self.mount * frame * l.com).coords;
        }
        self.flange_to_tip = self.mount * frames[self.tree.tip];
        self.mass = mass;
        self.first_moment = first_moment;
        self.positions = positions.to_vec();
        Ok(())
    }

    /// Apply a calibrated transform from the URDF tip to the physical TCP.
    pub fn set_tcp_offset(&mut self, tip_to_tcp: Isometry3<f64>) -> Result<()> {
        if !valid_pose(&tip_to_tcp) {
            return Err(invalid("invalid tool-center offset"));
        }
        self.tcp_offset = tip_to_tcp;
        Ok(())
    }

    pub fn flange_to_tcp(&self) -> Isometry3<f64> {
        self.flange_to_tip * self.tcp_offset
    }
}

impl Tree {
    fn gripper_kind(&self) -> Option<GripperKind> {
        match self.name.as_str() {
            "gp80" => Some(GripperKind::Gp80),
            "gr80" => Some(GripperKind::Gr80),
            _ => None,
        }
    }

    fn gripper(&self) -> Result<GripperSpec<'_>> {
        let kind = self
            .gripper_kind()
            .ok_or_else(|| invalid("expected a GP80 or GR80 product description"))?;
        let (name, linear) = match kind {
            GripperKind::Gp80 => ("finger_joint1", true),
            GripperKind::Gr80 => ("jaw_joint1", false),
        };
        if let [joint] = self.drivers.as_slice()
            && joint.name == name
            && joint.lower.is_finite()
            && joint.upper.is_finite()
            && self
                .links
                .iter()
                .filter_map(|l| l.edge.as_ref())
                .any(|e| !e.mimic && e.linear == linear && e.drive.index == 0)
        {
            let (closed, open) = kind.endpoints(joint);
            return Ok(GripperSpec {
                kind,
                joint,
                closed,
                open,
            });
        }
        let joint_type = if linear { "prismatic" } else { "revolute" };
        Err(invalid(format!(
            "expected {kind:?} with one independent bounded {joint_type} {name}"
        )))
    }
}

/// Fixed-base serial arm. Fixed side links contribute mass at their actual
/// attachment points. Tool degrees of freedom are independent of the arm IK.
#[derive(Debug, Clone)]
pub struct ArmModel {
    pub(crate) tree: Tree,
    serial: Option<SerialDynamics>,
    tool: Option<ToolModel>,
    gravity: Vector3<f64>,
    payload_mass: f64,
    payload_com: Point3<f64>,
}

impl ArmModel {
    pub fn new(description: Description) -> Result<Self> {
        let tree = Tree::build(description)?;
        let mut on_path = vec![false; tree.links.len()];
        let mut i = tree.tip;
        while i != 0 {
            on_path[i] = true;
            i = tree.links[i].parent;
        }
        for (i, link) in tree.links.iter().enumerate() {
            if let Some(e) = &link.edge
                && (!on_path[i] || e.mimic)
            {
                return Err(invalid(
                    "arm coordinates must be independent joints on the base-to-flange path",
                ));
            }
        }
        if tree.drivers.is_empty() {
            return Err(invalid("arm has no movable joints"));
        }
        Ok(Self {
            serial: SerialDynamics::from_tree(&tree),
            tree,
            tool: None,
            gravity: Vector3::new(0., 0., -9.80665),
            payload_mass: 0.,
            payload_com: Point3::origin(),
        })
    }

    pub fn joints(&self) -> &[JointSpec] {
        &self.tree.drivers
    }
    pub fn dof(&self) -> usize {
        self.tree.drivers.len()
    }
    pub fn tool(&self) -> Option<&ToolModel> {
        self.tool.as_ref()
    }
    pub fn tool_mut(&mut self) -> Option<&mut ToolModel> {
        self.clear_load_cache();
        self.tool.as_mut()
    }

    /// Replace the tool and clear the previous grasped payload.
    pub fn set_tool(&mut self, tool: Option<ToolModel>) {
        self.clear_load_cache();
        self.tool = tool;
        self.payload_mass = 0.0;
        self.payload_com = Point3::origin();
    }

    /// Additional grasped mass and center of mass expressed in the active TCP.
    pub fn set_payload(&mut self, mass_kg: f64, com_tcp: Point3<f64>) -> Result<()> {
        if !mass_kg.is_finite() || mass_kg < 0. || !com_tcp.coords.iter().all(|x| x.is_finite()) {
            return Err(invalid("invalid TCP payload"));
        }
        self.clear_load_cache();
        self.payload_mass = mass_kg;
        self.payload_com = com_tcp;
        Ok(())
    }

    fn clear_load_cache(&mut self) {
        if let Some(serial) = &mut self.serial {
            serial.clear_load();
        }
    }

    /// Total tool and grasped mass, and its first moment in the flange frame.
    fn flange_load(&self) -> (f64, Vector3<f64>) {
        let mut mass = self.payload_mass;
        let mut moment = self.payload_mass * (self.flange_to_tcp() * self.payload_com).coords;
        if let Some(tool) = &self.tool {
            mass += tool.mass;
            moment += tool.first_moment;
        }
        (mass, moment)
    }

    /// Gravitational acceleration in the base frame (m/s²), including a tilted base.
    pub fn set_gravity(&mut self, gravity: Vector3<f64>) -> Result<()> {
        if !gravity.iter().all(|x| x.is_finite()) {
            return Err(invalid("non-finite gravity vector"));
        }
        self.gravity = gravity;
        Ok(())
    }

    pub fn flange_name(&self) -> &str {
        &self.tree.tip_name
    }
    pub fn tcp_name(&self) -> &str {
        self.tool
            .as_ref()
            .map_or(self.flange_name(), |t| t.tree.tip_name.as_str())
    }
    pub(crate) fn flange_to_tcp(&self) -> Isometry3<f64> {
        self.tool
            .as_ref()
            .map_or_else(Isometry3::identity, ToolModel::flange_to_tcp)
    }

    pub fn flange_pose(&self, q: &[f64]) -> Result<Isometry3<f64>> {
        match &self.serial {
            Some(serial) => serial.flange_pose(q),
            None => Ok(self.tree.frames(q, false)?[self.tree.tip]),
        }
    }

    pub fn tcp_pose(&self, q: &[f64]) -> Result<Isometry3<f64>> {
        Ok(self.flange_pose(q)? * self.flange_to_tcp())
    }

    /// Geometric TCP Jacobian in the base frame, [linear velocity; angular velocity].
    pub fn jacobian(&self, q: &[f64]) -> Result<DMatrix<f64>> {
        let frames = self.tree.frames(q, false)?;
        let tcp = frames[self.tree.tip] * self.flange_to_tcp();
        Ok(self.jacobian_at(&frames, tcp.translation.vector))
    }

    pub(crate) fn jacobian_at(&self, frames: &[Isometry3<f64>], tcp: Vector3<f64>) -> DMatrix<f64> {
        let mut jac = DMatrix::zeros(6, self.dof());
        for (link, frame) in self.tree.links.iter().zip(frames) {
            if let Some(e) = &link.edge {
                let axis = frame.rotation * e.axis.as_ref();
                let linear = if e.linear {
                    axis
                } else {
                    axis.cross(&(tcp - frame.translation.vector))
                };
                jac.fixed_view_mut::<3, 1>(0, e.drive.index)
                    .copy_from(&linear);
                if !e.linear {
                    jac.fixed_view_mut::<3, 1>(3, e.drive.index)
                        .copy_from(&axis);
                }
            }
        }
        jac
    }

    /// Static inverse dynamics at measured coordinates. Returns the effort the
    /// actuator must apply to balance gravity (N·m for revolute joints, N for linear).
    pub fn gravity_effort(&self, measured_q: &[f64]) -> Result<Vec<f64>> {
        let (load_mass, load_moment) = self.flange_load();
        if let Some(serial) = &self.serial {
            return serial.gravity_effort(measured_q, self.gravity, load_mass, load_moment);
        }
        let frames = self.tree.frames(measured_q, false)?;
        let mut loads: Vec<_> = self
            .tree
            .links
            .iter()
            .zip(&frames)
            .map(|(l, f)| (l.mass, l.mass * (f * l.com).coords))
            .collect();
        let flange = frames[self.tree.tip];
        let (mass, moment) = &mut loads[self.tree.tip];
        *mass += load_mass;
        *moment += flange.rotation * load_moment + load_mass * flange.translation.vector;
        let mut effort = vec![0.0; self.dof()];
        for i in (1..frames.len()).rev() {
            let link = &self.tree.links[i];
            let frame = &frames[i];
            let (mass, moment) = loads[i];
            if let Some(e) = &link.edge {
                let axis = frame.rotation * e.axis.as_ref();
                let wrench = if e.linear {
                    -self.gravity * mass
                } else {
                    (moment - mass * frame.translation.vector).cross(&-self.gravity)
                };
                effort[e.drive.index] = axis.dot(&wrench);
            }
            loads[link.parent].0 += mass;
            loads[link.parent].1 += moment;
        }
        Ok(effort)
    }

    pub(crate) fn rotary(&self) -> bool {
        self.tree
            .links
            .iter()
            .all(|l| l.edge.as_ref().is_none_or(|edge| !edge.linear))
    }
}
