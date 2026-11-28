use crate::{Result, invalid, values};
use nalgebra::{Isometry3, Point3, Translation3, Unit, UnitQuaternion, Vector3};
use serde::Deserialize;
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use urdf_rs::{Joint, JointType, Robot};

/// URDF model, base link and selected flange or tool-center link.
pub struct Description {
    pub(crate) robot: Robot,
    root: String,
    tip: String,
    order: Option<Vec<String>>,
}

impl Description {
    pub fn from_urdf(xml: &str, root: &str, tip: &str) -> Result<Self> {
        Ok(Self {
            robot: urdf_rs::read_from_string(xml)?,
            root: root.into(),
            tip: tip.into(),
            order: None,
        })
    }

    pub fn from_file(path: impl AsRef<Path>, root: &str, tip: &str) -> Result<Self> {
        Self::from_urdf(&std::fs::read_to_string(path)?, root, tip)
    }

    /// Reads model.yaml and follows its urdf, root_link, tip_link and joint_names.
    pub fn from_product_dir(directory: impl AsRef<Path>) -> Result<Self> {
        #[derive(Deserialize)]
        struct Manifest {
            urdf: PathBuf,
            root_link: String,
            tip_link: String,
            joint_names: Vec<String>,
        }
        let directory = directory.as_ref();
        let manifest: Manifest =
            serde_yaml::from_reader(std::fs::File::open(directory.join("model.yaml"))?)?;
        let mut desc = Self::from_file(
            directory.join(manifest.urdf),
            &manifest.root_link,
            &manifest.tip_link,
        )?;
        desc.order = Some(manifest.joint_names);
        Ok(desc)
    }
}

#[derive(Debug, Clone)]
pub struct JointSpec {
    pub name: String,
    pub lower: f64,
    pub upper: f64,
    pub velocity: f64,
    pub acceleration: f64,
    pub deceleration: f64,
    pub jerk: f64,
    /// Nominal generalized effort from the URDF (N·m or N).
    pub effort: f64,
}

impl JointSpec {
    fn of(j: &Joint) -> Result<Self> {
        let l = &j.limit;
        let (lower, upper) = match j.joint_type {
            JointType::Continuous => (f64::NEG_INFINITY, f64::INFINITY),
            _ => (l.lower, l.upper),
        };
        if !(lower < upper
            && lower < f64::INFINITY
            && upper > f64::NEG_INFINITY
            && l.velocity > 0.0
            && l.acceleration > 0.0
            && l.deceleration > 0.0
            && l.jerk > 0.0)
        {
            return Err(invalid(format!("invalid kinematic limits for {}", j.name)));
        }
        Ok(Self {
            name: j.name.clone(),
            lower,
            upper,
            velocity: l.velocity,
            acceleration: l.acceleration,
            deceleration: l.deceleration,
            jerk: l.jerk,
            effort: l.effort,
        })
    }

    pub(crate) fn check_position(&self, value: f64) -> Result<()> {
        if !value.is_finite() || value < self.lower - 1e-10 || value > self.upper + 1e-10 {
            return Err(invalid(format!(
                "{} position {value} outside [{}, {}]",
                self.name, self.lower, self.upper
            )));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Drive {
    pub index: usize,
    scale: f64,
    offset: f64,
}

#[derive(Debug, Clone)]
pub(crate) struct Edge {
    pub axis: Unit<Vector3<f64>>,
    pub linear: bool,
    pub mimic: bool,
    pub drive: Drive,
    joint: JointSpec,
}

#[derive(Debug, Clone)]
pub(crate) struct Link {
    pub parent: usize,
    pub origin: Isometry3<f64>,
    pub edge: Option<Edge>,
    pub mass: f64,
    pub com: Point3<f64>,
}

/// Parent-before-child ordering permits one forward and one reverse pass.
#[derive(Debug, Clone)]
pub(crate) struct Tree {
    pub name: String,
    pub links: Vec<Link>,
    pub drivers: Vec<JointSpec>,
    pub tip: usize,
    pub tip_name: String,
}

pub(crate) fn valid_pose(pose: &Isometry3<f64>) -> bool {
    pose.translation.vector.iter().all(|v| v.is_finite())
        && (pose.rotation.quaternion().norm_squared() - 1.0).abs() < 1e-9
}

fn pose(origin: &urdf_rs::Pose) -> Result<Isometry3<f64>> {
    let [r, p, y] = origin.rpy.0;
    let iso = Isometry3::from_parts(
        Translation3::from(origin.xyz.0),
        UnitQuaternion::from_euler_angles(r, p, y),
    );
    if !valid_pose(&iso) {
        return Err(invalid("non-finite URDF origin"));
    }
    Ok(iso)
}

fn binding(
    joint: &Joint,
    all: &HashMap<&str, &Joint>,
    drivers: &HashMap<&str, usize>,
) -> Result<Drive> {
    let (mut scale, mut offset) = (1.0, 0.0);
    let mut current = joint;
    let mut visited = HashSet::new();
    while let Some(mimic) = &current.mimic {
        if !visited.insert(current.name.as_str()) {
            return Err(invalid(format!("mimic cycle at {}", current.name)));
        }
        offset += scale * mimic.offset.unwrap_or(0.0);
        scale *= mimic.multiplier.unwrap_or(1.0);
        current = all
            .get(mimic.joint.as_str())
            .ok_or_else(|| invalid(format!("unknown mimic source {}", mimic.joint)))?;
    }
    let index = *drivers
        .get(current.name.as_str())
        .ok_or_else(|| invalid(format!("missing independent joint {}", current.name)))?;
    if !f64::is_finite(scale) || !f64::is_finite(offset) {
        return Err(invalid("non-finite mimic transform"));
    }
    Ok(Drive {
        index,
        scale,
        offset,
    })
}

impl Tree {
    pub fn build(d: Description) -> Result<Self> {
        let links: HashMap<_, _> = d.robot.links.iter().map(|l| (l.name.as_str(), l)).collect();
        let joints: HashMap<_, _> = d
            .robot
            .joints
            .iter()
            .map(|j| (j.name.as_str(), j))
            .collect();
        if links.len() != d.robot.links.len() || joints.len() != d.robot.joints.len() {
            return Err(invalid("duplicate link or joint name"));
        }
        let root = *links
            .get(d.root.as_str())
            .ok_or_else(|| invalid(format!("unknown root {}", d.root)))?;
        let mut children: HashMap<&str, Vec<&Joint>> = HashMap::new();
        let mut has_parent = HashSet::new();
        for j in &d.robot.joints {
            if !links.contains_key(j.parent.link.as_str())
                || !links.contains_key(j.child.link.as_str())
                || !has_parent.insert(&j.child.link)
                || j.child.link == d.root
            {
                return Err(invalid(format!(
                    "invalid link parentage at joint {}",
                    j.name
                )));
            }
            children.entry(&j.parent.link).or_default().push(j);
        }
        let mut ordered = vec![(root, None, 0)];
        let mut i = 0;
        while i < ordered.len() {
            let name = ordered[i].0.name.as_str();
            if let Some(edges) = children.get(name) {
                for &j in edges {
                    ordered.push((links[j.child.link.as_str()], Some(j), i));
                }
            }
            i += 1;
        }
        if ordered.len() != links.len() {
            return Err(invalid("URDF tree has a disconnected component or cycle"));
        }
        let independent: Vec<_> = ordered
            .iter()
            .filter_map(|(_, j, _)| *j)
            .filter(|j| j.joint_type != JointType::Fixed && j.mimic.is_none())
            .collect();
        let names = d
            .order
            .unwrap_or_else(|| independent.iter().map(|j| j.name.clone()).collect());
        let indices: HashMap<_, _> = names
            .iter()
            .enumerate()
            .map(|(i, n)| (n.as_str(), i))
            .collect();
        if names.len() != independent.len()
            || indices.len() != names.len()
            || independent
                .iter()
                .any(|j| !indices.contains_key(j.name.as_str()))
        {
            return Err(invalid(
                "joint_names must list each independent joint exactly once",
            ));
        }
        let drivers = names
            .iter()
            .map(|name| JointSpec::of(joints[name.as_str()]))
            .collect::<Result<_>>()?;
        let tip = ordered
            .iter()
            .position(|(l, _, _)| l.name == d.tip)
            .ok_or_else(|| invalid(format!("unknown tip {}", d.tip)))?;
        let mut nodes = Vec::with_capacity(ordered.len());
        for (l, j, parent) in ordered {
            let mass = l.inertial.mass.value;
            let com = Point3::from(l.inertial.origin.xyz.0);
            if !mass.is_finite() || mass < 0.0 || !com.coords.iter().all(|v| v.is_finite()) {
                return Err(invalid(format!(
                    "invalid mass or center of mass on {}",
                    l.name
                )));
            }
            let mut node = Link {
                parent,
                origin: Isometry3::identity(),
                edge: None,
                mass,
                com,
            };
            if let Some(j) = j {
                node.origin = pose(&j.origin)?;
                if j.joint_type != JointType::Fixed {
                    if !matches!(
                        j.joint_type,
                        JointType::Continuous | JointType::Revolute | JointType::Prismatic
                    ) {
                        return Err(invalid(format!("unsupported joint type on {}", j.name)));
                    }
                    let a = Vector3::from(j.axis.xyz.0);
                    if !a.norm().is_finite() {
                        return Err(invalid(format!("invalid axis on {}", j.name)));
                    }
                    let axis = Unit::try_new(a, 1e-12)
                        .ok_or_else(|| invalid(format!("zero axis on {}", j.name)))?;
                    node.edge = Some(Edge {
                        axis,
                        linear: j.joint_type == JointType::Prismatic,
                        mimic: j.mimic.is_some(),
                        drive: binding(j, &joints, &indices)?,
                        joint: JointSpec::of(j)?,
                    });
                }
            }
            nodes.push(node);
        }
        Ok(Self {
            name: d.robot.name,
            links: nodes,
            drivers,
            tip,
            tip_name: d.tip,
        })
    }

    pub fn frames(&self, q: &[f64], check_limits: bool) -> Result<Vec<Isometry3<f64>>> {
        values("joint coordinates", q, self.drivers.len())?;
        let mut frames = Vec::with_capacity(self.links.len());
        frames.push(Isometry3::identity());
        for l in &self.links[1..] {
            let mut transform = frames[l.parent] * l.origin;
            if let Some(e) = &l.edge {
                let x = q[e.drive.index] * e.drive.scale + e.drive.offset;
                if check_limits {
                    e.joint.check_position(x)?;
                }
                if e.linear {
                    transform *= Translation3::from(e.axis.as_ref() * x);
                } else {
                    transform *= UnitQuaternion::from_axis_angle(&e.axis, x);
                }
            }
            frames.push(transform);
        }
        Ok(frames)
    }
}
