//! What a tyre turns its wheel with: the sideways force comes in behind the patch's middle and turns the wheel back
//! toward its travel, less as the patch slides; and the load comes in to the side of a cambered or a pushed tyre
//! (`tyres.md` §2.2, §2.3). The rig is [`super::life`]'s, 450 kg on a 205/55R16 with no life of its own.

use kn_math::DVec3;
use kn_tyre::brush::{Savkoor, Slip};
use kn_tyre::load::scrub_moment;
use kn_tyre::patch::half_length;
use kn_tyre::thermal::Tread;
use kn_units::{Kelvin, Meters, MetersPerSecond, Newtons, Radians};

use super::life::{Rig, leant};
use crate::Life;

/// The rig drawn at `speed` along `x`, its wheel turning about `axle`, settled.
fn settled(speed: f64, axle: DVec3) -> Rig {
    let mut r = leant(speed, axle);
    r.tyre.life = None;
    r.run(2.0);
    r
}

/// The road's moment on the wheel about its patch's middle, its rolling radius under its centre in its own plane.
fn moment(r: &Rig, axle: DVec3) -> DVec3 {
    let centre = r.world.pose(r.wheel).unwrap().position;
    let plane = DVec3::Y - axle * axle.y;
    let foot = centre - plane.normalize() * r.tyre.state.radius;
    let [normal, along, across, _, _, turn] = r.tyre.rows;
    let mut loads = Vec::new();
    for row in [normal, along, across, turn] {
        r.world.row_loads(row, r.wheel, &mut loads);
    }
    loads.iter().map(|l| l.moment + (l.at - foot).cross(l.force)).sum()
}

/// Steered a little, its tyre turns it back by the brush's own aligning moment and its bent carcass's scrub, `a / 3` of
/// trail to within 4 %; the moment peaks and, near the most the tyre holds, is all but gone.
#[test]
fn a_steered_tyre_turns_back_until_it_slides() {
    let mut peak = 0.0_f64;
    for degrees in [0.5_f64, 1.0, 2.0, 4.0, 6.0, 16.0] {
        let angle = degrees.to_radians();
        let axle = DVec3::new(libm::sin(angle), 0.0, libm::cos(angle));
        let r = settled(5.0, axle);
        let size = *r.tyre.size();
        let [fx, fy] = r.tyre.force();
        let load = r.tyre.load();
        let deflection = size.free.value() - r.world.pose(r.wheel).unwrap().position.y;
        let half = half_length(size.free, Meters::new(deflection), size.construction);
        let brush = size.load.brush(load, r.tyre.pressure(), half, 1.0);
        let ratio = Savkoor::DRY.ratio(MetersPerSecond::new(5.0 * libm::sin(angle)));
        let f = brush.force(Slip { x: 0.0, y: libm::tan(angle) * fy.value().signum() }, load, ratio);
        // About the road's normal, up, the kn-tyre frame's moment is the other way round: its `y` is the left.
        let hand = -(f.aligning.value() + scrub_moment([fx, fy], size.carcass().spring[1]).value());
        let got = moment(&r, axle).y;
        println!("{degrees} deg: {:.0} N, {got:.2} N·m against {hand:.2}, half {:.4}", fy.value(), half.value());
        // It turns the wheel's heading toward the way it is drawn.
        peak = peak.max(got.abs());
        if degrees <= 2.0 {
            assert!((got - hand).abs() < 0.04 * hand.abs(), "at {degrees} deg {got} against {hand}");
        }
        if degrees > 10.0 {
            assert!(got.abs() < 0.1 * peak, "{got} of {peak}");
        }
    }
}

/// Leaning 4°, the wheel carries its load on the shoulder it leans on, by its crown, and out by its carcass's bend under
/// the thrust: the moment about its heading is the load's times both.
#[test]
fn a_leaning_tyre_stands_on_its_shoulder() {
    let lean = 4.0_f64.to_radians();
    let axle = DVec3::new(0.0, -libm::sin(lean), libm::cos(lean));
    let r = settled(5.0, axle);
    let size = *r.tyre.size();
    let load = r.tyre.load().value();
    let centre = r.world.pose(r.wheel).unwrap().position.y;
    let deflection = Meters::new(size.free.value() - centre / libm::cos(lean));
    let crown = size.crown().lateral_load(Radians::new(lean), deflection).centre.value();
    let thrust: Newtons = r.tyre.force()[1];
    let bent = thrust.value() / size.carcass().spring[1];
    let m = moment(&r, axle);
    let hand = load * (crown + bent);
    println!(
        "crown {:.1} mm, carcass {:.1} mm; roll {:.1} N·m against {hand:.1}; spin {:.2}",
        crown * 1e3,
        bent * 1e3,
        m.x,
        m.y
    );
    // The top leans toward `+z`, and the load comes in there: about `+x`, up times `+z` is a turn back toward upright.
    assert!(crown > 0.0 && thrust.value() > 0.0);
    assert!((m.x.abs() - hand).abs() < 0.02 * hand, "{} against {hand}", m.x);
}

/// Steered 3° and leaning 4° on a soft compound, it wears its two halves as its crown shares its load between them, and
/// stood up straight again it pulls toward the shoulder it wore, as much as the cone's lean would push it.
#[test]
fn a_leaning_tyre_wears_its_shoulder_and_pulls_to_it_after() {
    let (lean, steer) = (4.0_f64.to_radians(), 3.0_f64.to_radians());
    let axle = DVec3::new(libm::sin(steer), -libm::sin(lean), libm::cos(lean) * libm::cos(steer)).normalize();
    let mut r = leant(5.0, axle);
    let size = *r.tyre.size();
    let at = Kelvin::new(293.15).unwrap();
    // Four thousand times as soft as a road tyre's, so ten seconds stand for eleven hours.
    r.tyre.live(Life::new(&size, r.tyre.pressure(), at).with_tread(Tread::new(size.tread_depth, 4_000.0)));
    r.run(10.0);
    let share = 0.5 * (1.0 + r.tyre.state.lopsided);
    let life = *r.tyre.life().unwrap();
    let [away, toward] = life.halves().map(|h| size.tread_depth.value() - h.value());
    println!(
        "wore {:.2} and {:.2} mm, {:.3} of it where {share:.3} of the load is",
        away * 1e3,
        toward * 1e3,
        toward / (away + toward)
    );
    assert!(toward > 1e-3 && share > 0.55, "{toward} {share}");
    assert!((toward / (away + toward) - share).abs() < 0.01);

    let mut up = leant(5.0, DVec3::Z);
    up.tyre.live(life);
    up.run(2.0);
    let cone = 2.0 * (toward - away) / size.tread.value();
    let mut leaning = leant(5.0, DVec3::new(0.0, -libm::sin(cone), libm::cos(cone)));
    leaning.tyre.live(Life::new(&size, up.tyre.pressure(), at));
    leaning.run(2.0);
    let (got, want) = (up.tyre.force()[1].value(), leaning.tyre.force()[1].value());
    println!("a cone of {:.2} deg pulls {got:.1} N, a lean of it {want:.1}", cone.to_degrees());
    assert!(got > 0.0 && (got / want - 1.0).abs() < 0.05, "{got} against {want}");
}
