//! Product regressions use the canonical product directories supplied by the caller.
#[path = "common/firefly.rs"]
mod firefly;
use hex_arm::{
    ArmModel, AxisLimits, CartesianTarget, Description, IkOptions, Isometry3, JointState,
    LinearOptions, Point3, ToolModel, Vector3, nalgebra::UnitQuaternion,
};
use std::path::PathBuf;

fn products() -> PathBuf {
    std::env::var_os("HEX_ARM_PRODUCTS")
        .expect("set HEX_ARM_PRODUCTS to meow-descriptions/products")
        .into()
}

#[test]
#[ignore = "requires HEX_ARM_PRODUCTS with Firefly Y6 and GP80 product descriptions"]
fn gp80_opening_changes_gravity_and_unmount_restores_the_bare_arm() {
    let dir = products();
    let mut arm =
        ArmModel::new(Description::from_product_dir(dir.join("firefly_y6")).unwrap()).unwrap();
    let q = firefly::configuration(&arm);
    arm.set_gravity(Vector3::new(1.4, -2., -9.4)).unwrap();
    let bare = arm.gravity_effort(&q).unwrap();

    arm.set_tool(Some(
        ToolModel::gp80(dir.join("gp80"), Isometry3::identity(), 0.).unwrap(),
    ));
    assert_eq!(arm.dof(), 6);
    assert_eq!(arm.tcp_name(), "tcp");
    arm.set_payload(0.25, Point3::new(0.02, -0.01, 0.03))
        .unwrap();
    let closed = arm.gravity_effort(&q).unwrap();
    arm.tool_mut().unwrap().set_positions(&[0.03825]).unwrap();
    assert_ne!(arm.gravity_effort(&q).unwrap(), closed);

    arm.set_tool(None);
    assert_eq!(arm.tcp_name(), "link_6");
    assert_eq!(arm.gravity_effort(&q).unwrap(), bare);
}

#[test]
#[ignore = "requires HEX_ARM_PRODUCTS with Firefly Y6, GP80 and GR80 product descriptions"]
fn endpoint_and_linear_plans_for_bare_and_mounted_y6() {
    let dir = products();
    let mut arm =
        ArmModel::new(Description::from_product_dir(dir.join("firefly_y6")).unwrap()).unwrap();
    let q = firefly::configuration(&arm);
    let limits = [AxisLimits {
        velocity: 0.5,
        acceleration: 1.,
        jerk: 4.,
    }; 6];
    let start = JointState::at_rest(&q);
    let options = LinearOptions::default();
    let mount = Isometry3::identity();
    let gr80_dir = dir.join("gr80");
    let closed = ToolModel::closed_gripper(&gr80_dir, mount).unwrap();
    let jaw = &closed.joints()[0];
    assert_eq!(jaw.name, "jaw_joint1");
    assert_eq!(closed.positions(), &[0.0]);
    let halfway = (jaw.lower + jaw.upper) / 2.0;
    let gr80 = ToolModel::gr80(&gr80_dir, mount, halfway).unwrap();
    assert_eq!(gr80.positions(), &[halfway]);
    assert!(ToolModel::gr80(dir.join("gp80"), mount, 0.).is_err());
    assert!(ToolModel::gp80(dir.join("gr80"), mount, 0.).is_err());
    for outside in [jaw.lower - 0.01, jaw.upper + 0.01] {
        assert!(ToolModel::gr80(&gr80_dir, mount, outside).is_err());
    }
    for tool in [
        None,
        Some(ToolModel::gp80(dir.join("gp80"), mount, 0.04).unwrap()),
        Some(gr80),
    ] {
        arm.set_tool(tool);
        assert_eq!(arm.dof(), 6);
        let initial = arm.tcp_pose(&q).unwrap();
        for (distance, angle) in [(0.025, 0.), (0., 0.12), (0.025, 0.06), (0., 0.)] {
            let mut target = initial;
            target.translation.x += distance;
            target.rotation *= UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle);
            let ptp = arm
                .plan_to(
                    &start,
                    CartesianTarget::Pose(target),
                    &limits,
                    IkOptions::default(),
                )
                .unwrap();
            let q_end = ptp.sample(ptp.duration_s()).unwrap().position;
            let end = arm.tcp_pose(&q_end).unwrap();
            assert!((end.translation.vector - target.translation.vector).norm() <= 1e-5);
            assert!(end.rotation.angle_to(&target.rotation) <= 1e-4);
            let path = arm
                .plan_linear(&start, target, &limits, IkOptions::default(), options)
                .unwrap();
            let mut prev = initial;
            let mut previous_acceleration = start.acceleration.clone();
            let dt = path.duration_s() / 300.;
            for n in 1..=300 {
                let state = path.sample(dt * n as f64).unwrap();
                let p = arm.tcp_pose(&state.position).unwrap();
                let u = if distance > 0. {
                    ((p.translation.x - initial.translation.x) / distance).clamp(0., 1.)
                } else if angle > 0. {
                    (p.rotation.angle_to(&initial.rotation) / angle).clamp(0., 1.)
                } else {
                    0.
                };
                let expected = initial.translation.vector
                    + (target.translation.vector - initial.translation.vector) * u;
                assert!((p.translation.vector - expected).norm() <= options.position_tolerance_m);
                assert!(
                    p.rotation
                        .angle_to(&initial.rotation.slerp(&target.rotation, u))
                        <= options.orientation_tolerance_rad
                );
                assert!(
                    (p.translation.vector - prev.translation.vector).norm()
                        <= dt * options.translation_speed_m_s + 3e-7
                );
                assert!(
                    p.rotation.angle_to(&prev.rotation) <= dt * options.rotation_speed_rad_s + 3e-7
                );
                for (i, j) in arm.joints().iter().enumerate() {
                    assert!((j.lower..=j.upper).contains(&state.position[i]));
                    assert!(state.velocity[i].abs() <= limits[i].velocity + 1e-9);
                    assert!(state.acceleration[i].abs() <= limits[i].acceleration + 1e-9);
                    assert!(
                        (state.acceleration[i] - previous_acceleration[i]).abs()
                            <= dt * limits[i].jerk + 1e-9
                    );
                }
                previous_acceleration = state.acceleration;
                prev = p;
            }
        }
        let mut unreachable = initial;
        unreachable.translation.z += 3.;
        assert!(
            arm.plan_linear(&start, unreachable, &limits, IkOptions::default(), options)
                .is_err()
        );
    }
}
