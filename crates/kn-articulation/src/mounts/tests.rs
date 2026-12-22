use super::*;

fn mount(at: DVec3, k: [f64; 3]) -> Mount {
    Mount { at, stiffness: k.map(NewtonsPerMeter::new), ..Mount::default() }
}

/// Four equal mounts at the corners of a 0.8 × 0.5 m rectangle, 0.2 m under the axes' origin: their centre is the
/// rectangle's, and about it the stiffnesses are the hand sums: `4 k` along each axis, `4 k_y b²` in roll about `x`
/// (`b` 0.25 m), `4 k_y a²` in pitch about `z` (`a` 0.4 m) and `4 (k_x b² + k_z a²)` in yaw.
#[test]
fn four_equal_mounts_add_up_at_their_middle() {
    let (a, b, k) = (0.4, 0.25, [1e5, 3e5, 1.5e5]);
    let corner = |x: f64, z: f64| mount(DVec3::new(x, -0.2, z), k);
    let m = Mounting::new(&[corner(a, b), corner(a, -b), corner(-a, b), corner(-a, -b)]).unwrap();
    assert!((m.centre - DVec3::new(0.0, -0.2, 0.0)).length() < 1e-12, "{}", m.centre);
    let along = m.bushing.linear.map(NewtonsPerMeter::value);
    let about = m.bushing.angular.map(NewtonMetersPerRadian::value);
    let hand = [4.0 * k[1] * b * b, 4.0 * (k[0] * b * b + k[2] * a * a), 4.0 * k[1] * a * a];
    for i in 0..3 {
        assert!((along[i] / (4.0 * k[i]) - 1.0).abs() < 1e-12, "{along:?}");
        assert!((about[i] / hand[i] - 1.0).abs() < 1e-12, "{about:?} against {hand:?}");
    }
}

/// Mounts of any places, axes and stiffnesses: at the centre found, the coupling of travel with turn is symmetric
/// (the elastic centre's definition), and their frame's axes are the sum's principal axes. Moved elsewhere together,
/// they have the same centre among them.
#[test]
fn the_elastic_centre_leaves_a_symmetric_coupling() {
    let turn = |x: f64, y: f64, z: f64| DQuat::from_scaled_axis(DVec3::new(x, y, z));
    let mounts = [
        Mount { axes: turn(0.7, 0.0, 0.1), ..mount(DVec3::new(0.3, 0.1, 0.4), [1e5, 4e5, 2e5]) },
        Mount { axes: turn(-0.6, 0.2, 0.0), ..mount(DVec3::new(0.35, 0.0, -0.3), [2e5, 5e5, 1e5]) },
        Mount { axes: turn(0.0, 0.0, 0.3), ..mount(DVec3::new(-0.6, 0.2, 0.1), [8e4, 9e5, 8e4]) },
    ];
    let m = Mounting::new(&mounts).unwrap();
    let (total, coupling) = m.mounts.iter().fold((DMat3::ZERO, DMat3::ZERO), |(k, a), m| {
        let own = m.matrix(m.stiffness.map(NewtonsPerMeter::value));
        (k + own, a + own * skew(m.at))
    });
    let size = 1e6 * 0.5;
    assert!(axial(coupling).length() < 1e-9 * size, "{coupling:?}");
    let off = DVec3::new(total.x_axis.y, total.x_axis.z, total.y_axis.z);
    assert!(off.length() < 1e-9 * 1e6, "{total:?}");
    let by = DVec3::new(5.0, -2.0, 1.0);
    let moved = Mounting::new(&mounts.map(|m| Mount { at: m.at + by, ..m })).unwrap();
    assert!((moved.centre - m.centre - by).length() < 1e-9, "{} and {}", moved.centre, m.centre);
}

/// Mounts that hold one line alone stand at their middle, and a set with a bad number is refused.
#[test]
fn odd_sets_are_taken_or_refused() {
    let one = |x: f64| mount(DVec3::new(x, 0.0, 0.0), [0.0, 1e5, 0.0]);
    assert_eq!(Mounting::new(&[one(0.0), one(1.0)]).unwrap().centre, DVec3::new(0.5, 0.0, 0.0));
    assert!(Mounting::new(&[]).is_none());
    assert!(Mounting::new(&[one(f64::NAN)]).is_none());
    assert!(Mounting::new(&[mount(DVec3::ZERO, [1e5, -1.0, 1e5])]).is_none());
}
