mod common;
use hex_arm::{
    AxisLimits, CartesianTarget, Description, IkOptions, Isometry3, JointState, Point3, ToolModel,
    Vector3,
};

const TOOL: &str = r#"<robot name="test_tool">
<link name="base_link"><inertial><origin xyz="0.1 0 0"/><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
<link name="passive"><inertial><mass value="0.3"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
<link name="active"><inertial><mass value="0.2"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
<link name="tcp"/>
<joint name="follower" type="prismatic"><parent link="base_link"/><child link="passive"/><axis xyz="1 0 0"/><limit lower="0" upper="1" effort="1" velocity="2"/><mimic joint="slide" multiplier="2" offset="0.1"/></joint>
<joint name="slide" type="prismatic"><parent link="base_link"/><child link="active"/><axis xyz="1 0 0"/><limit lower="0" upper="0.4" effort="1" velocity="1"/></joint>
<joint name="contact" type="fixed"><parent link="passive"/><child link="tcp"/><origin xyz="0.1 0 0"/></joint>
</robot>"#;

fn tool(q: f64) -> ToolModel {
    ToolModel::new(
        Description::from_urdf(TOOL, "base_link", "tcp").unwrap(),
        Isometry3::translation(0.2, 0., 0.),
        &[q],
    )
    .unwrap()
}

#[test]
fn arm_gravity_matches_analytic_potential_gradient_including_fixed_side_branch() {
    let mut a = common::arm();
    a.set_gravity(Vector3::new(0., 0., -10.)).unwrap();
    for q in [[0., 0.], [0.4, 1.2], [-0.7, 0.3]] {
        let tau = a.gravity_effort(&q).unwrap();
        let elbow = -4.9 * (q[0] + q[1]).cos();
        assert!((tau[1] - elbow).abs() < 1e-11);
        assert!((tau[0] - (-22.2 * q[0].cos() + elbow)).abs() < 1e-11);
    }
    a.set_gravity(Vector3::new(-10., 0., 0.)).unwrap();
    assert!(
        a.gravity_effort(&[0., 0.])
            .unwrap()
            .iter()
            .all(|t| t.abs() < 1e-11)
    );
}

#[test]
fn gripper_mimic_tcp_payload_and_unmount_use_the_same_model() {
    let mut a = common::arm();
    a.set_gravity(Vector3::new(0., 0., -10.)).unwrap();
    let bare = a.gravity_effort(&[0., 0.]).unwrap();
    a.set_tool(Some(tool(0.2)));
    assert_eq!(a.dof(), 2);
    assert_eq!(a.tcp_name(), "tcp");
    assert!((a.tool().unwrap().mass_kg() - 1.5).abs() < 1e-12);
    assert!((a.tcp_pose(&[0., 0.]).unwrap().translation.x - 2.6).abs() < 1e-12);
    let t = a.gravity_effort(&[0., 0.]).unwrap();
    // Centers are at x=2.1,2.5,2.2 in base coordinates.
    assert!((t[0] - bare[0] + 10. * (2.1 + 0.3 * 2.5 + 0.2 * 2.2)).abs() < 1e-11);
    a.tool_mut().unwrap().set_positions(&[0.3]).unwrap();
    let expected = a.tcp_pose(&[0., 0.]).unwrap();
    assert!((expected.translation.x - 2.8).abs() < 1e-12);
    assert!(a.tool_mut().unwrap().set_positions(&[2.]).is_err());
    assert_eq!(a.tcp_pose(&[0., 0.]).unwrap(), expected);
    a.tool_mut()
        .unwrap()
        .set_tcp_offset(Isometry3::translation(0.1, 0., 0.))
        .unwrap();
    let empty = a.gravity_effort(&[0., 0.]).unwrap();
    a.set_payload(0.5, Point3::new(0.1, 0., 0.)).unwrap();
    let loaded = a.gravity_effort(&[0., 0.]).unwrap();
    assert!((loaded[0] - empty[0] + 15.).abs() < 1e-11);
    a.set_tool(None);
    assert_eq!(a.tcp_name(), "flange");
    assert_eq!(a.gravity_effort(&[0., 0.]).unwrap(), bare);
}

#[test]
fn jacobian_agrees_with_finite_differences_with_rotated_mount() {
    let mut a = common::arm();
    a.set_tool(Some(
        ToolModel::new(
            Description::from_urdf(TOOL, "base_link", "tcp").unwrap(),
            Isometry3::new(Vector3::new(0.1, 0.2, -0.1), Vector3::new(0.4, 0.3, -0.2)),
            &[0.2],
        )
        .unwrap(),
    ));
    let q = [0.3, 0.8];
    let jac = a.jacobian(&q).unwrap();
    for i in 0..2 {
        let mut pos = q;
        let mut neg = q;
        pos[i] += 1e-6;
        neg[i] -= 1e-6;
        let p = a.tcp_pose(&pos).unwrap();
        let m = a.tcp_pose(&neg).unwrap();
        let dp = (p.translation.vector - m.translation.vector) / 2e-6;
        let dw = (p.rotation * m.rotation.inverse()).scaled_axis() / 2e-6;
        assert!((dp - jac.fixed_view::<3, 1>(0, i)).norm() < 1e-7);
        assert!((dw - jac.fixed_view::<3, 1>(3, i)).norm() < 1e-7);
    }
}

#[test]
fn xyz_and_pose_ik_reach_installed_tcp_from_singular_seed() {
    let mut a = common::arm();
    a.set_tool(Some(tool(0.1)));
    let target = a.tcp_pose(&[-0.3, 0.9]).unwrap();
    for t in [
        CartesianTarget::Position(target.translation.vector.into()),
        CartesianTarget::Pose(target),
    ] {
        let q = a.inverse(t, &[0., 0.], IkOptions::default()).unwrap();
        let reached = a.tcp_pose(&q).unwrap();
        assert!((reached.translation.vector - target.translation.vector).norm() <= 1e-5);
        if matches!(t, CartesianTarget::Pose(_)) {
            assert!(reached.rotation.angle_to(&target.rotation) <= 1e-4);
        }
    }
    assert!(
        a.inverse(
            CartesianTarget::Position(Point3::new(50., 0., 0.)),
            &[0., 0.],
            IkOptions::default()
        )
        .is_err()
    );
}

#[test]
fn ik_checks_the_last_accepted_step_for_convergence_and_best_residual() {
    let xml = r#"<robot name="slide"><link name="base"/><link name="tip"/>
        <joint name="slide" type="prismatic"><parent link="base"/><child link="tip"/>
        <axis xyz="1 0 0"/><limit lower="0" upper="1" effort="1" velocity="1"/>
        </joint></robot>"#;
    let arm = hex_arm::ArmModel::new(Description::from_urdf(xml, "base", "tip").unwrap()).unwrap();
    let target = CartesianTarget::Position(Point3::new(0.05, 0., 0.));
    let options = IkOptions {
        max_iterations: 1,
        ..IkOptions::default()
    };
    let q = arm.inverse(target, &[0.], options).unwrap();
    let residual = (0.05 - arm.tcp_pose(&q).unwrap().translation.x).abs();
    assert!((residual - 1.25e-6).abs() < 1e-9);

    let strict = IkOptions {
        position_tolerance_m: 1e-12,
        ..options
    };
    let Err(hex_arm::Error::Ik {
        position_m,
        angle_rad,
    }) = arm.inverse(target, &[0.], strict)
    else {
        panic!("expected a residual above the stricter tolerance");
    };
    assert!(position_m > strict.position_tolerance_m && position_m <= residual);
    assert_eq!(angle_rad, 0.);
}

#[test]
fn synchronized_trajectory_honors_limits_and_stays_at_the_endpoint() {
    let a = common::arm();
    let start = JointState::at_rest(&[-0.1, 0.2]);
    let goal = [0.7, 1.2];
    let limits = [
        AxisLimits {
            velocity: 5.,
            acceleration: 1.8,
            jerk: 5.,
        },
        AxisLimits {
            velocity: 0.6,
            acceleration: 1.,
            jerk: 3.,
        },
    ];
    let path = a.plan_joints(&start, &goal, &limits).unwrap();
    let mut old = start;
    let dt = path.duration_s() / 200.;
    for i in 1..=200 {
        let s = path.sample(i as f64 * dt).unwrap();
        for (j, limit) in limits.iter().enumerate() {
            assert!(s.velocity[j].abs() <= limit.velocity.min(a.joints()[j].velocity) + 1e-9);
            assert!(s.acceleration[j].abs() <= limit.acceleration + 1e-9);
            assert!((s.acceleration[j] - old.acceleration[j]).abs() <= limit.jerk * dt + 1e-9);
        }
        old = s;
    }
    let s = path.sample(path.duration_s() + 2.).unwrap();
    for (i, end) in goal.into_iter().enumerate() {
        assert!(
            (s.position[i] - end).abs() < 1e-10
                && s.velocity[i].abs() < 1e-10
                && s.acceleration[i].abs() < 1e-10
        );
    }
    assert!(path.sample(f64::NAN).is_err());
    assert!(a.plan_joints(&old, &[0., 3.1], &limits).is_err());
    assert!(
        a.plan_joints(&JointState::at_rest(&goal), &goal, &limits)
            .unwrap()
            .duration_s()
            < 1e-10
    );
}

#[test]
fn moving_start_cannot_overshoot_a_joint_stop() {
    let a = common::arm();
    let mut s = JointState::at_rest(&[0., 2.799]);
    s.velocity[1] = 0.8;
    assert!(
        a.plan_joints(
            &s,
            &[0., 2.65],
            &[AxisLimits {
                velocity: 1.,
                acceleration: 1.,
                jerk: 3.
            }; 2]
        )
        .is_err()
    );
}

#[test]
fn rejects_invalid_mimic_cycles_axes_and_nonfinite_samples() {
    let cycle = TOOL.replace("mimic joint=\"slide\"", "mimic joint=\"follower\"");
    assert!(
        ToolModel::new(
            Description::from_urdf(&cycle, "base_link", "tcp").unwrap(),
            Isometry3::identity(),
            &[0.]
        )
        .is_err()
    );
    let bad = common::ARM.replace("axis xyz=\"0 1 0\"", "axis xyz=\"0 0 0\"");
    assert!(
        hex_arm::ArmModel::new(Description::from_urdf(&bad, "base_link", "flange").unwrap())
            .is_err()
    );
    assert!(common::arm().gravity_effort(&[f64::NAN, 0.]).is_err());
}

#[test]
fn moving_start_matches_upstream_cpp_ruckig() {
    // Upstream C++ Ruckig in ROS Jazzy, same state, continuous-time position interface.
    let start = JointState {
        position: vec![0.0, 0.3],
        velocity: vec![0.13, -0.05],
        acceleration: vec![0.02, -0.08],
    };
    let path = common::arm()
        .plan_joints(
            &start,
            &[0.6, 0.8],
            &[
                AxisLimits {
                    velocity: 0.5,
                    acceleration: 0.8,
                    jerk: 3.,
                },
                AxisLimits {
                    velocity: 0.4,
                    acceleration: 0.7,
                    jerk: 4.,
                },
            ],
        )
        .unwrap();
    assert!((path.duration_s() - 2.10724745238095).abs() < 1e-10);
    let s = path.sample(0.37 * path.duration_s()).unwrap();
    for (actual, expected) in s
        .position
        .iter()
        .chain(&s.velocity)
        .chain(&s.acceleration)
        .zip([
            0.229004663699046,
            0.418398504603962,
            0.390434754813860,
            0.392962644730501,
            0.,
            0.237273770476191,
        ])
    {
        assert!((actual - expected).abs() < 1e-10);
    }
}

#[test]
fn controlled_stop_finishes_at_rest_inside_joint_limits() {
    let arm = common::arm();
    let limits = [AxisLimits {
        velocity: 0.8,
        acceleration: 1.0,
        jerk: 4.0,
    }; 2];
    let mut start = JointState {
        position: vec![0.1, 0.5],
        velocity: vec![0.3, -0.1],
        acceleration: vec![0.1, 0.0],
    };
    let path = arm.plan_stop(&start, &limits).unwrap();
    let end = path.sample(path.duration_s()).unwrap();
    assert!(end.position[0] > start.position[0] && end.position[1] < start.position[1]);
    assert!(
        end.velocity
            .iter()
            .chain(&end.acceleration)
            .all(|v| v.abs() < 1e-9)
    );
    start.position[0] = arm.joints()[0].upper - 0.001;
    assert!(arm.plan_stop(&start, &limits).is_err());
}

#[test]
fn override_gravity_for_one_measurement_retains_the_model_default() {
    let mut arm = common::arm();
    let q = [0.4, 0.3];
    let initial = arm.gravity_effort(&q).unwrap();
    let tilt = hex_arm::Vector3::new(1.5, -3., -8.);
    let tilted = arm.gravity_effort_with(&q, tilt).unwrap();
    assert_eq!(arm.gravity_effort(&q).unwrap(), initial);
    arm.set_gravity(tilt).unwrap();
    assert_eq!(arm.gravity_effort(&q).unwrap(), tilted);
    assert!(
        arm.gravity_effort_with(&q, hex_arm::Vector3::new(f64::NAN, 0., 0.))
            .is_err()
    );
}
