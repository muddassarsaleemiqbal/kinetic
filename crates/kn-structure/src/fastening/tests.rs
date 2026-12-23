//! STR-04 and STR-05 by hand.

use kn_units::{
    KilogramMetersSquared, Meters, NewtonMeters, Newtons, NewtonsPerMeter, Pascals, Radians, RadiansPerSecond,
    SquareMeters,
};

use kn_body::Material;
use kn_math::DVec3;

use super::{Bolt, Bolted, Clamp, Fillet, ImpactDrive, Nut, Tempered};
use crate::{Member, Section};

/// `a` within `tolerance` (a fraction) of `b`.
fn near(a: f64, b: f64, tolerance: f64) -> bool {
    (a / b - 1.0).abs() <= tolerance
}

/// STR-04: an M12 class 10.9 bolt (P 1.75 mm, d₂ 10.863 mm, A_s 84.3 mm², r_km 7.525 mm, μ_G = μ_K = 0.14) preloaded
/// to 61.4 kN: VDI 2230-1 gives M_A = 135.70 N·m; one faying surface at μ 0.30 slips at 18.42 kN; the bolt shears
/// off through its threads at 0.50 × 1,040 MPa × 84.3 mm² = 43.84 kN. All within 0.5 %.
#[test]
fn str_04_an_m12_bolt_tightened_slipped_and_sheared() {
    let bolt = Bolt {
        pitch: Meters::new(1.75e-3),
        pitch_diameter: Meters::new(10.863e-3),
        stress_area: SquareMeters::new(84.3e-6),
        head_radius: Meters::new(7.525e-3),
        thread_friction: 0.14,
        head_friction: 0.14,
        ultimate: Pascals::new(1_040e6),
        shear_factor: 0.5,
    };
    let preload = Newtons::new(61.4e3);
    assert!(near(bolt.torque(preload).value(), 135.70, 5e-3), "M_A {}", bolt.torque(preload).value());
    let clamp = Clamp { bolt, preload, faying_friction: 0.30, surfaces: 1 };
    assert!(near(clamp.slip().value(), 18.42e3, 5e-3), "slip {}", clamp.slip().value());
    assert!(near(bolt.shear_off().value(), 43.84e3, 5e-3), "shear-off {}", bolt.shear_off().value());
    let states = [10e3, 30e3, 50e3].map(|f| clamp.state(Newtons::new(f)));
    assert_eq!(states, [Bolted::Held, Bolted::Slipped, Bolted::Broken]);
}

/// STR-05: a 6 mm throat, 100 mm long, S355 (β_w 0.90, f_u 470 MPa), 120 kN across it: σ⊥ = τ⊥ = 141.42 MPa and
/// σ_eq = 282.84 MPa; it breaks at σ_eq = 522.22 MPa, 221.56 kN. Within 0.2 %.
#[test]
fn str_05_a_fillet_welds_throat() {
    let weld =
        Fillet { throat: Meters::new(6e-3), length: Meters::new(0.1), ultimate: Pascals::new(470e6), correlation: 0.9 };
    let t = weld.throat(Newtons::new(120e3), Newtons::new(0.0));
    assert!(near(t.normal.value(), 141.42e6, 2e-3) && near(t.across.value(), 141.42e6, 2e-3), "{t:?}");
    assert!(near(t.equivalent.value(), 282.84e6, 2e-3), "σ_eq {}", t.equivalent.value());
    assert!(near(weld.breaking_force().value(), 221.56e3, 2e-3), "F_u {}", weld.breaking_force().value());
}

/// STR-11: a sharp SHS 100 × 100 × 5 S355 cantilever, 1 m, welded all round at its root by a fillet of throat 3, 4, 5
/// or 6 mm (β_w 0.9, f_u 470 MPa), loaded at its tip. The design's research breaks the weld at 14.72, 19.63, 24.54 and
/// 29.45 kN; within 0.5 %. The member first yields at 20.35 kN and is a hinge at 24.05 kN, so the 3 and 4 mm welds
/// break before it yields and the 5 mm weld after its hinge.
#[test]
fn str_11_a_root_seam_against_the_members_yield() {
    use super::{Outline, Seam};
    use crate::{JointLoad, Profile};
    let q = Profile::Box {
        height: Meters::new(0.1),
        width: Meters::new(0.1),
        wall: Meters::new(0.005),
        corner: Meters::new(0.0),
    }
    .properties();
    let (first_yield, hinge) = (q.major.elastic.value() * 355e6, q.major.plastic.value() * 355e6);
    let expected = [14.72e3, 19.63e3, 24.54e3, 29.45e3];
    for (throat, breaks) in [3e-3, 4e-3, 5e-3, 6e-3].into_iter().zip(expected) {
        let seam = Seam {
            throat: Meters::new(throat),
            outline: Outline::Box { y: Meters::new(0.1), z: Meters::new(0.1) },
            ultimate: Pascals::new(470e6),
            correlation: 0.9,
        };
        // A tip load P on a 1 m arm: shear P along y and the moment P about z at the root.
        let unit = seam.throat(&JointLoad { force: kn_math::DVec3::Y, moment: kn_math::DVec3::Z }).utilisation;
        let p = 1.0 / unit;
        assert!(near(p, breaks, 5e-3), "{throat} m throat breaks at {p} N, not {breaks}");
        let order = (p < first_yield, p > hinge);
        let wanted = if throat < 4.5e-3 { (true, false) } else { (false, true) };
        assert_eq!(order, wanted, "{throat} m throat at {p} N");
    }
}

/// A plain M10 nut (P 1.5 mm, d₂ 9.026 mm, r_km 7 mm) at 25 kN on 30 mm of steel under Junker's machine, ±0.3 mm a
/// stroke: it holds most of its clamp for the first fifty strokes, has none after some hundreds (DIN 65151's published
/// curves: 200 to 1,000), and walks off its thread in the end. A locking nut keeps what its own torque holds, whatever
/// comes; and slipping is what does it.
#[test]
fn a_nut_works_loose_only_where_its_joint_slips() {
    let bolt = Bolt {
        pitch: Meters::new(1.5e-3),
        pitch_diameter: Meters::new(9.026e-3),
        stress_area: SquareMeters::new(58e-6),
        head_radius: Meters::new(7e-3),
        thread_friction: 0.12,
        head_friction: 0.12,
        ultimate: Pascals::new(800e6),
        shear_factor: 0.6,
    };
    let torque = bolt.torque(Newtons::new(25e3));
    let new = Nut::tightened(bolt, torque, NewtonsPerMeter::new(2.5e8), Meters::new(8e-3));
    let strokes = |mut nut: Nut, n: u32| {
        (0..n).for_each(|_| nut.slip(Meters::new(4.0 * 0.3e-3)));
        nut
    };
    assert!(near(new.preload().value(), 25e3, 1e-9));
    let early = strokes(new, 50).preload().value() / 25e3;
    let gone = (1..2_000).find(|&n| strokes(new, n).preload().value() <= 0.0).expect("it comes loose");
    println!("{early:.3} left after 50 strokes, none after {gone}");
    assert!((0.7..0.97).contains(&early) && (200..1_000).contains(&gone));
    let walked = strokes(new, 60_000);
    assert!(walked.off() && !strokes(new, 2_000).off());
    // A nylon ring's 3 N·m stands against the thread's F P / 2π at 12.6 kN.
    let locked = strokes(new.with_lock(NewtonMeters::new(3.0)), 60_000);
    assert!(near(locked.preload().value(), 3.0 * 2.0 * core::f64::consts::PI / 1.5e-3, 1e-6) && !locked.off());
}

/// EN 1999-1-1 §6.1.6: a 6082-T6 tube butt-welded all round gives at the weld at 125 MPa in place of 260, 5083-O at what
/// it always did; one 5 mm bead along an 80 × 5 mm tube (11.8 cm²) softens 2 cm² of it, a sixth.
#[test]
fn a_weld_takes_aluminiums_temper() {
    let tube = Section::Tube { outer_diameter: Meters::new(0.08), wall: Meters::new(0.005) };
    let member = |alloy: Tempered, share| Member { section: tube, material: alloy.of(Material::ALUMINIUM, share) };
    let holds = |m: Member| m.section.plastic_moment(DVec3::Z, 0.0, m.material.yield_strength).value();
    let (sound, welded) = (member(Tempered::AL_6082_T6, 0.0), member(Tempered::AL_6082_T6, 1.0));
    assert!(near(holds(welded) / holds(sound), 125.0 / 260.0, 1e-12));
    assert_eq!(member(Tempered::AL_5083_O, 0.0), member(Tempered::AL_5083_O, 1.0));
    let along = Tempered::along(&sound, 1, Meters::new(0.005));
    assert!(near(along, 2.0 / 11.78, 1e-3), "{along}");
    let yields = member(Tempered::AL_6082_T6, along).material.yield_strength.value();
    assert!(near(yields, 260e6 - 135e6 * along, 1e-12));
}

/// A lorry's wheel nut, M22 × 1.5 of class 10.9 (d₂ 21.03 mm, `A_s` 333 mm²), with 90 mm of stud in it.
fn wheel_nut(torque: f64) -> Nut {
    let bolt = Bolt {
        pitch: Meters::new(1.5e-3),
        pitch_diameter: Meters::new(21.03e-3),
        stress_area: SquareMeters::new(333e-6),
        head_radius: Meters::new(14e-3),
        thread_friction: 0.12,
        head_friction: 0.12,
        ultimate: Pascals::new(1_040e6),
        shear_factor: 0.5,
    };
    Nut::tightened(bolt, NewtonMeters::new(torque), NewtonsPerMeter::new(4e8), Meters::new(24e-3))
}

/// Turned on by hand its preload rises by `k P θ / 2π`, its torque with it, and it undoes at less than it went on by, by the
/// thread's slope twice over. Past its yield it clamps no harder, and turned on and on its stud parts.
#[test]
fn a_nut_is_turned_on_until_its_stud_draws() {
    let mut nut = wheel_nut(300.0);
    let (before, on) = (nut.preload().value(), nut.resists(true).value());
    nut.turn(Radians::new(0.2));
    let gained = 4e8 * 1.5e-3 * 0.2 / (2.0 * core::f64::consts::PI);
    assert!(near(on, 300.0, 1e-9) && near(nut.preload().value() - before, gained, 1e-9));
    let slope = 2.0 * nut.preload().value() * 1.5e-3 / (2.0 * core::f64::consts::PI);
    assert!(near(nut.resists(true).value() - nut.resists(false).value(), slope, 1e-9));
    nut.turn(Radians::new(-0.2));
    assert!(near(nut.preload().value(), before, 1e-9));
    nut.turn(Radians::new(4.0));
    assert!(near(nut.preload().value(), 0.81 * 1_040e6 * 333e-6, 1e-9) && !nut.parted());
    nut.turn(Radians::new(30.0));
    assert!(nut.parted() && nut.preload().value() <= 0.0);
}

/// Blows of 12 J bring a nut up to the torque that all of one's energy puts in the socket, `ω √(k J)`, each turning it less, and stop
/// there; softer ones never move it; and what they brought it to they undo in
/// some hundred.
#[test]
fn blows_tighten_to_the_hammers_torque_and_no_further() {
    let tool = ImpactDrive { hammer: KilogramMetersSquared::new(4.4e-4), stiffness: 2.3e4 };
    let speed = |energy: f64| RadiansPerSecond::new((2.0 * energy / 4.4e-4_f64).sqrt());
    let mut nut = wheel_nut(50.0);
    let most = tool.most(speed(12.0)).value();
    assert!(near(most, (2.0 * 2.3e4 * 12.0_f64).sqrt(), 1e-9));
    let mut turns = Vec::new();
    for _ in 0..400 {
        turns.push(tool.strike(speed(12.0), &mut nut, true).turned.value());
    }
    println!("{most:.0} N·m; {:.0} N·m on it after 400, {:?}", nut.resists(true).value(), &turns[..5]);
    assert!(turns.windows(2).all(|w| w[1] <= w[0] + 1e-12));
    assert!(near(nut.resists(true).value(), most, 0.02) && nut.resists(true).value() <= most);
    let held = nut.preload().value();
    assert_eq!(tool.strike(speed(8.0), &mut nut, false).turned.value(), 0.0);
    assert!(near(nut.preload().value(), held, 1e-12));
    let mut blows = 0;
    while nut.preload().value() > 0.0 && blows < 1_000 {
        tool.strike(speed(12.0), &mut nut, false);
        blows += 1;
    }
    println!("undone in {blows} blows");
    assert!((60..200).contains(&blows), "{blows}");
}

/// An M12 of stainless A2-70, its nut run on dry to the 56 N·m of a greased one, taken back and run on again: its threads gall at some 50 MPa, and
/// by the third time at the latest neither way goes under what twists the bolt off, 117 N·m by hand. Greased, it goes on and off for ever.
#[test]
fn dry_stainless_galls_and_twists_off() {
    let bolt = |friction: f64| Bolt {
        pitch: Meters::new(1.75e-3),
        pitch_diameter: Meters::new(10.863e-3),
        stress_area: SquareMeters::new(84.3e-6),
        head_radius: Meters::new(7.75e-3),
        thread_friction: friction,
        head_friction: friction,
        ultimate: Pascals::new(700e6),
        shear_factor: 0.6,
    };
    let rounds = |mut nut: Nut| {
        let step = Radians::new(0.01);
        for round in 1..=5 {
            for (on, way) in [(true, 1.0), (false, -1.0)] {
                loop {
                    let needs = nut.resists(on).value();
                    if needs >= nut.twists_off().value() {
                        return (round, on, nut);
                    }
                    // A wrench that clicks before the nut is down has more put on it.
                    if (on && needs >= 56.0 && nut.gap() <= Meters::ZERO) || (!on && nut.gap().value() > 1e-3) {
                        break;
                    }
                    nut.turn(step * way);
                }
            }
        }
        (0, true, nut)
    };
    let fresh = |friction: f64| {
        Nut::tightened(bolt(friction), NewtonMeters::new(0.0), NewtonsPerMeter::new(2.5e8), Meters::new(10e-3))
    };
    let dry = fresh(0.30).that_galls(Pascals::new(50e6));
    assert!((dry.twists_off().value() - 117.0).abs() < 2.0, "{:?}", dry.twists_off());
    let (round, on, mut gone) = rounds(dry);
    println!("dry: twists off in round {round}, {}", if on { "going on" } else { "coming off" });
    assert!((1..=3).contains(&round));
    gone.snap();
    assert!(gone.parted() && gone.preload() == Newtons::ZERO);
    let (none, _, greased) = rounds(fresh(0.12));
    assert!(none == 0 && greased.seized() == 0.0);
}
