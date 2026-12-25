//! The occlusion table's tests: §7.1's AERO-03.

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, PascalSeconds};

use crate::Occlusion;
use crate::panel::{Flow, Shape, box_panels};

/// Sea-level air at `velocity` (ISO 2533).
fn air(velocity: DVec3) -> Flow {
    Flow {
        air: velocity,
        spin: DVec3::ZERO,
        density: KilogramsPerCubicMeter::new(1.225),
        viscosity: PascalSeconds::new(1.789e-5),
    }
}

/// A 2 m cube shell (its six faces first, the front one, facing −x, second) holding ten 0.3 m boxes.
fn shell_with_parts() -> Shape {
    let mut shape = Shape::cuboid(DVec3::splat(2.0), Meters::new(0.0));
    for k in 0..10_u32 {
        let x = -0.7 + 0.35 * f64::from(k / 2);
        let y = if k % 2 == 0 { -0.5 } else { 0.5 };
        let z = -0.5 + 0.25 * f64::from(k % 5);
        shape.panels.extend(box_panels(DVec3::new(x, y, z), DVec3::splat(0.15), Meters::new(0.0)));
    }
    shape
}

/// The share of the force carried by everything but the shell: the whole shape against the bare shell alone.
fn inner_share(shape: &Shape, occlusion: Option<&Occlusion>, flow: &Flow) -> f64 {
    let whole = shape.loads(flow, occlusion).force;
    let shell = Shape { panels: shape.panels.iter().take(6).copied().collect(), ..Shape::default() };
    (whole - shell.loads(flow, None).force).length() / whole.length()
}

/// AERO-03: an engine's worth of parts inside a closed bonnet carries under 1 % of the drag, head-on and in an
/// oblique wind (30° yaw, 10° pitch), where without the table they would carry a large share; with the front face
/// opened the air reaches them and their front faces are fully exposed again.
#[test]
fn aero_03_parts_inside_a_closed_shell_feel_no_wind() {
    let mut shape = shell_with_parts();
    let table = Occlusion::build(&shape);
    let oblique = DVec3::new(30_f64.to_radians().cos(), 30_f64.to_radians().sin(), 10_f64.to_radians().sin());
    for wind in [DVec3::X * 25.0, oblique.normalize() * 25.0] {
        let flow = air(wind);
        let hidden = inner_share(&shape, Some(&table), &flow);
        assert!(hidden < 0.01, "{wind:?}: hidden share {hidden}");
        let bare = inner_share(&shape, None, &flow);
        assert!(bare > 0.1, "{wind:?}: without the table {bare}");
    }
    // Every inner box's front face (the second of its six) is hidden, until the shell's front is opened.
    let fronts: Vec<usize> = (0..10).map(|k| 6 + 6 * k + 1).collect();
    assert!(fronts.iter().all(|&i| table.exposure(i, DVec3::X) == 0.0));
    if let Some(front) = shape.panels.get_mut(1) {
        front.porosity = 1.0;
    }
    let open = Occlusion::build(&shape);
    for &i in &fronts {
        let e = open.exposure(i, DVec3::X);
        assert!(e > 0.95, "panel {i}: {e} with the front open");
    }
    assert!(shape.loads(&air(DVec3::X * 25.0), Some(&open)).force.x > 0.0);
}

/// AERO-03, partial shadow: a box 2 m tall stands 1 m in front of one 3 m tall, both 2 m wide on the same ground;
/// two thirds of the taller box's front is hidden, so its exposure is 1/3, within the 32-cell grid's one row (0.04).
#[test]
fn aero_03_a_taller_box_behind_a_shorter_one_is_two_thirds_hidden() {
    let mut shape =
        Shape { panels: box_panels(DVec3::new(0.0, 0.0, 1.0), DVec3::ONE, Meters::new(0.0)), ..Shape::default() };
    shape.panels.extend(box_panels(DVec3::new(3.0, 0.0, 1.5), DVec3::new(1.0, 1.0, 1.5), Meters::new(0.0)));
    let table = Occlusion::build(&shape);
    let e = table.exposure(7, DVec3::X);
    assert!((e - 1.0 / 3.0).abs() < 0.04, "exposure {e}");
    assert!((table.exposure(1, DVec3::X) - 1.0).abs() < 1e-12, "the front box's face");
}

/// A lone convex box hides nothing from itself: every face is fully exposed from all 26 directions, and its loads
/// with the table are its loads without, head-on and oblique.
#[test]
fn a_convex_box_hides_nothing() {
    let truck = Shape::cuboid(DVec3::new(8.0, 3.2, 2.5), Meters::new(0.15));
    let table = Occlusion::build(&truck);
    assert!((0..6).all(|i| table.exposed[i * 26..(i + 1) * 26].iter().all(|&b| b == 255)), "{table:?}");
    for wind in [DVec3::new(25.0, 0.0, 0.0), DVec3::new(20.0, 9.0, -4.0), DVec3::new(21.3, 12.3, 4.3)] {
        let with = truck.loads(&air(wind), Some(&table));
        let without = truck.loads(&air(wind), None);
        assert!((with.force - without.force).length() < 1e-9 * without.force.length(), "{with:?} {without:?}");
        assert!((with.moment - without.moment).length() < 1e-9 * (1.0 + without.moment.length()));
    }
}

/// The table is what it was built with on each of the 26 directions, and goes evenly from one to the next with no step anywhere between: on a
/// table whose every direction holds a number of its own.
#[test]
fn the_table_answers_with_its_own_on_each_of_the_26_and_with_no_steps_between() {
    let table = Occlusion { exposed: (0..26_u8).map(|k| k.wrapping_mul(97)).collect() };
    let seen = |d: DVec3| table.exposure(0, d) * 255.0;
    for (d, k) in super::directions().into_iter().zip(0_u8..) {
        assert!((seen(d * 3.0) - f64::from(k.wrapping_mul(97))).abs() < 1e-9, "{d}: {}", seen(d));
    }
    let mut before = None;
    for i in 0..200_000_u32 {
        let t = f64::from(i) * 1e-4;
        let d = DVec3::new((1.3 * t).cos() * (0.7 * t).sin(), (1.3 * t).sin(), (0.9 * t).cos() * (0.4 * t).cos());
        if d.length() < 0.2 {
            before = None;
            continue;
        }
        let now = seen(d);
        assert!(before.is_none_or(|b: f64| (now - b).abs() < 2.0), "{t}: {before:?} to {now}");
        before = Some(now);
    }
}
