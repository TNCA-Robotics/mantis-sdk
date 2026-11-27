use super::*;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 2e-10, "{a} != {b}");
}
fn assert_position(model: Model, q: [f64; 3], p: [f64; 3]) {
    let actual = model.forward(q).unwrap().position;
    for i in 0..3 {
        close(actual[i], p[i]);
    }
}
#[test]
fn model_and_zero_pose() {
    assert_eq!(mantis_kinematics_abi_version(), 1);
    assert_eq!(mantis_kinematics_model_count(), 2);
    for (mm, z) in [(140, 0.46119740338313797), (200, 0.521197403383138)] {
        assert_eq!(mantis_kinematics_model_status(mm), 0);
        let model = Model::new(mm).unwrap();
        let pose = model.forward([0.0; 3]).unwrap();
        close(pose.position[0], 0.0267443995170449);
        close(pose.position[1], -0.000750);
        close(pose.position[2], z);
        for (actual, expected) in pose
            .rotation
            .iter()
            .flatten()
            .zip([0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        {
            close(*actual, expected);
        }
        let limits = model.joint_limits();
        assert_eq!(limits.lower, [-PI, -FRAC_PI_2, -FRAC_PI_4]);
        assert_eq!(limits.upper, [PI, FRAC_PI_2, PI]);
    }
    for mm in [0, 139, 141, 199, 201, u32::MAX] {
        assert_eq!(
            mantis_kinematics_model_status(mm),
            Error::ModelUnavailable as u32
        );
    }
}
#[test]
fn round_trip_limits_and_multiple_branches() {
    for mm in [140, 200] {
        let m = Model::new(mm).unwrap();
        let l = m.joint_limits();
        for q1 in [l.lower[0], -0.8, 0.0, 1.7, l.upper[0]] {
            for q2 in [l.lower[1], -0.3, 0.0, 0.9, l.upper[1]] {
                for q3 in [l.lower[2], 0.0, 0.5, 2.2, l.upper[2]] {
                    let q = [q1, q2, q3];
                    let p = m.forward(q).unwrap().position;
                    let selected = m.inverse(p, q).unwrap();
                    assert_position(m, selected, p);
                    for i in 0..3 {
                        assert!(
                            (q[i] - selected[i]).abs() < 2e-7,
                            "{mm}: {q:?} -> {selected:?}"
                        );
                    }
                    let all = m.inverse_all(p).unwrap();
                    assert!((1..=8).contains(&all.count));
                    for s in &all.joints[..all.count as usize] {
                        assert_position(m, *s, p);
                        for i in 0..3 {
                            assert!(s[i] >= l.lower[i] && s[i] <= l.upper[i]);
                        }
                    }
                }
            }
        }
        let p = m.forward([0.4, 0.2, 0.5]).unwrap().position;
        let all = m.inverse_all(p).unwrap();
        assert!(all.count >= 4, "{all:?}");
        for q in &all.joints[..all.count as usize] {
            let selected = m.inverse(p, *q).unwrap();
            for i in 0..3 {
                close(selected[i], q[i]);
            }
        }
    }
}
#[test]
fn bounded_base_joint_preserves_both_endpoints() {
    for mm in [140, 200] {
        let m = Model::new(mm).unwrap();
        let p = m.forward([PI, 0.2, 0.5]).unwrap().position;
        close(m.inverse(p, [PI, 0.2, 0.5]).unwrap()[0], PI);
        close(m.inverse(p, [-PI, 0.2, 0.5]).unwrap()[0], -PI);
    }
}
#[test]
fn tangent_radius_and_straight_elbow() {
    let a: [f64; 2] = [0.236815132922094, 0.0300023995170449];
    for (mm, extension) in [(140, 0.0), (200, 0.06)] {
        let m = Model::new(mm).unwrap();
        let b: [f64; 2] = [0.175623 + extension, -0.003258];
        let q3 = a[1].atan2(a[0]) - b[1].atan2(b[0]);
        for q in [
            [0.7, 0.2, q3],
            [0.7, -(a[1] + b[1]).atan2(a[0] + b[0]), 0.0],
        ] {
            let p = m.forward(q).unwrap().position;
            let all = m.inverse_all(p).unwrap();
            for s in &all.joints[..all.count as usize] {
                assert_position(m, *s, p);
            }
            let selected = m.inverse(p, q).unwrap();
            for i in 0..3 {
                assert!((selected[i] - q[i]).abs() < 2e-6);
            }
        }
    }
}
#[test]
fn invalid_unreachable_and_limited_targets() {
    for (mm, b) in [(140, 0.175623_f64), (200, 0.235623_f64)] {
        let m = Model::new(mm).unwrap();
        let l = m.joint_limits();
        for p in [
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.2],
            [0.0, -0.000750, 0.048759270461044],
        ] {
            assert_eq!(m.inverse_all(p), Err(Error::Unreachable));
        }
        let reach = 0.236815132922094_f64.hypot(0.0300023995170449) + b.hypot(-0.003258);
        assert_eq!(
            m.inverse_all([0.0, -0.000750, 0.048759270461044 - reach]),
            Err(Error::JointLimit)
        );
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(m.forward([bad, 0.0, 0.0]), Err(Error::InvalidArgument));
            assert_eq!(m.inverse_all([0.0, bad, 0.0]), Err(Error::InvalidArgument));
            assert_eq!(
                m.inverse([0.1, 0.1, 0.1], [0.0, 0.0, bad]),
                Err(Error::InvalidArgument)
            );
        }
        for i in 0..3 {
            for v in [l.lower[i] - 1e-8, l.upper[i] + 1e-8] {
                let mut q = [0.0; 3];
                q[i] = v;
                assert_eq!(m.forward(q), Err(Error::JointLimit));
                assert_eq!(m.inverse([0.1, 0.1, 0.1], q), Err(Error::JointLimit));
            }
        }
    }
}
