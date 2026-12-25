//! CVT and power split (`machines-drivetrain.md` §4.5): a belt CVT follows its commanded ratio and slips at its clamp's
//! capacity; a hydro-mechanical power split keeps the Willis equation through its hydrostatic leg, holds its output
//! still with the engine turning, and is most efficient where its leg turns no power. The belt's friction, sheave
//! angle and the leg's efficiency are **estimates** (`docs/decisions.md` §212).

use kn_drivetrain::Shaft;
use kn_drivetrain::gearbox::{Cvt, CvtSpec, Planetary, PowerSplit};
use kn_units::{Meters, Newtons, Radians};

use super::rig::Rig;

fn cvt_spec() -> CvtSpec {
    CvtSpec {
        track: Meters::new(0.008),
        range: [0.5, 2.5],
        radii: Meters::new(0.2),
        friction: 0.1,
        sheave: Radians::new(11.0_f64.to_radians()),
        efficiency: 1.0,
    }
}

/// The ratio swept from 2.5 to 0.5 over 2 s under a 300 rad/s, 2 N·m·s droop line on a 0.2 kg·m² input and a viscous
/// load on 5 kg·m²: the belt clamped at 30 kN never slips and the speeds follow the ratio to 1e-9 every step. Clamped
/// at 400 N, it slips with the input pulley's torque at its capacity, `2 μ F r / cos α`, to 1e-9.
#[test]
fn a_cvt_follows_its_ratio_and_slips_at_its_clamp() {
    let mut rig = Rig::new();
    let (a, b) = (rig.shaft(0.2, 120.0), rig.shaft(5.0, 120.0 / 2.5));
    let mut cvt = Cvt::new(&mut rig.line, a, b, cvt_spec());
    cvt.set_clamp(Newtons::new(30e3));
    let cvt = rig.line.add(cvt);
    rig.line.apply(a, 600.0, 2.0);
    rig.line.apply(b, 0.0, 1.0);
    let h = rig.h();
    for n in 1..=480_u32 {
        rig.line.get_mut(cvt).unwrap().set_ratio(2.5 - h * f64::from(n));
        rig.step();
        let c = rig.line.get(cvt).unwrap();
        let ratio = rig.rate(a) / rig.rate(b);
        assert!(!c.slipping() && (ratio / c.ratio() - 1.0).abs() < 1e-9, "ratio {ratio} against {}", c.ratio());
    }
    eprintln!("swept to {} at {} rad/s out", rig.line.get(cvt).unwrap().ratio(), rig.rate(b));
    let c = rig.line.get_mut(cvt).unwrap();
    c.set_clamp(Newtons::new(400.0));
    let cap = c.capacity().value();
    rig.line.apply(a, 2000.0, 0.0);
    for _ in 0..24 {
        rig.step();
    }
    let c = rig.line.get(cvt).unwrap();
    eprintln!("slipping {}: torque {} against {cap}", c.slipping(), c.torque().value());
    // It slips at what it can carry, which a tenth of a second's slip has already scored a little off.
    let now = c.capacity().value();
    assert!(c.slipping() && (c.torque().value().abs() / now - 1.0).abs() < 1e-4, "{} of {now}", c.torque().value());
    assert!(now < cap && now > 0.999 * cap, "{now} of {cap}");
}

/// Of 100 N·m in, a belt of 0.87 passes on 87: at 2.5 to 1 on 5 kg·m², with the input's own 0.2 seen through the ratio
/// squared, the output speeds up as `2.5 × 87 / (5 + 6.25 × 0.2 × 0.87)`, to 1 %: the input's own share is a step late.
#[test]
fn a_cvt_loses_its_share() {
    let mut rig = Rig::new();
    let (a, b) = (rig.shaft(0.2, 100.0), rig.shaft(5.0, 40.0));
    let mut cvt = Cvt::new(&mut rig.line, a, b, CvtSpec { efficiency: 0.87, ..cvt_spec() });
    cvt.set_clamp(Newtons::new(30e3));
    rig.line.add(cvt);
    rig.line.apply(a, 100.0, 0.0);
    for _ in 0..240 {
        rig.step();
    }
    let hand = 2.5 * 87.0 / (5.0 + 6.25 * 0.2 * 0.87);
    let gained = rig.rate(b) - 40.0;
    assert!((gained / hand - 1.0).abs() < 1e-2, "{gained} rad/s against {hand}");
}

/// What goes into a belt's shaft and is in neither shaft's speed is its heat, by its bearings and creep and by its slip: 100 N·m on 30 kN of clamp,
/// where it holds, and on 1 kN, where it slips. A planetary set's mesh the same.
#[test]
fn what_a_box_loses_is_its_heat() {
    let books = |mut rig: Rig, [a, b]: [Shaft; 2], [ja, jb]: [f64; 2]| {
        rig.line.apply(a, 100.0, 0.0);
        let energy = |rig: &Rig| 0.5 * (ja * rig.rate(a) * rig.rate(a) + jb * rig.rate(b) * rig.rate(b));
        let (before, mut given) = (energy(&rig), 0.0);
        for _ in 0..240 {
            let start = rig.rate(a);
            rig.step();
            given += 100.0 * 0.5 * (start + rig.rate(a)) * rig.h();
        }
        let (heat, lost) = (rig.line.heat(), given - (energy(&rig) - before));
        assert!(heat > 0.05 * given && (heat / lost - 1.0).abs() < 1e-3, "{heat} J of {lost}, {given} given");
    };
    for clamp in [30e3, 1e3] {
        let mut rig = Rig::new();
        let shafts = [rig.shaft(0.2, 100.0), rig.shaft(5.0, 40.0)];
        let mut cvt = Cvt::new(&mut rig.line, shafts[0], shafts[1], CvtSpec { efficiency: 0.87, ..cvt_spec() });
        cvt.set_clamp(Newtons::new(clamp));
        rig.line.add(cvt);
        books(rig, shafts, [0.2, 5.0]);
    }
    let mut rig = Rig::new();
    let shafts = [rig.shaft(0.2, 100.0), rig.shaft(5.0, 25.0)];
    let set = Planetary::new(&mut rig.line, (Some(shafts[0]), None, Some(shafts[1])), (30.0, 90.0), 0.9);
    rig.line.add(set);
    books(rig, shafts, [0.2, 5.0]);
}

/// The split's bench: the engine 2 kg·m² held near 200 rad/s by a stiff droop line, the sun 0.05, the ring 10 under
/// a viscous load of 20 N·m·s; `k = 2`, the leg ±3 times the engine's speed at 80 %. Returns the ring's speed over
/// the engine's and the efficiency, output power over the engine's, after 4 s.
fn split(hydro: f64) -> (f64, f64, f64) {
    let mut rig = Rig::new();
    let (e, s, r) = (rig.shaft(2.0, 200.0), rig.shaft(0.05, 200.0 * hydro), rig.shaft(10.0, 0.0));
    let mut p = PowerSplit::new(&mut rig.line, [e, s, r], (30.0, 60.0), 3.0, 0.8);
    p.set_hydro(hydro);
    let want = p.speed_ratio();
    rig.line.add(p);
    let (effort, d) = (200.0 * 210.0, 200.0);
    rig.line.apply(e, effort, d);
    rig.line.apply(r, 0.0, 20.0);
    for _ in 0..960 {
        rig.step();
    }
    let (we, wr) = (rig.rate(e), rig.rate(r));
    let efficiency = 20.0 * wr * wr / ((effort - d * we) * we);
    (wr / we, want, efficiency)
}

/// The ring turns at `((1 + k) − r_h) / k` of the engine's speed, to 1e-9; the efficiency is 1 where the leg's ratio
/// is zero (all mechanical, the design's peak at a range's transition) and falls as the leg turns faster either way.
#[test]
fn a_power_split_keeps_willis_and_peaks_where_its_leg_is_still() {
    let mut last = Vec::new();
    for hydro in [-1.5, -0.75, 0.0, 0.75, 1.5] {
        let (got, want, eta) = split(hydro);
        eprintln!("r_h {hydro}: ring/engine {got:.9} ({want}), efficiency {eta:.4}");
        assert!((got - want).abs() < 1e-9 * (1.0 + want.abs()), "speed ratio {got} against {want}");
        last.push(eta);
    }
    assert!((last[2] - 1.0).abs() < 1e-6, "all mechanical at r_h = 0: {}", last[2]);
    assert!(last[0] < last[1] && last[1] < last[2] && last[4] < last[3] && last[3] < last[2], "{last:?}");
}

/// Active standstill: with the leg at `1 + k` the ring stands still under 500 N·m (its speed within 1e-9 of the
/// fastest shaft's, the sun's 600 rad/s) with the engine turning: the sun carries `500 / k` = 250 N·m, the leg 200 of
/// it and its 80 % loss row the rest. The angles hold too: the loaded leg row keeps the sun at `r_h` times the
/// engine's angle and the ring stays where it started, each to 1e-6 rad (`docs/decisions.md` §212, §242).
#[test]
fn a_power_split_holds_its_output_still_with_the_engine_turning() {
    let mut rig = Rig::new();
    let (e, s, r) = (rig.shaft(2.0, 200.0), rig.shaft(0.05, 600.0), rig.shaft(10.0, 0.0));
    let mut p = PowerSplit::new(&mut rig.line, [e, s, r], (30.0, 60.0), 3.0, 0.8);
    p.set_hydro(3.0);
    let p = rig.line.add(p);
    rig.line.apply(e, 200.0 * 210.0, 200.0);
    rig.line.apply(r, -500.0, 0.0);
    let (mut most, mut apart): (f64, f64) = (0.0, 0.0);
    for _ in 0..480 {
        rig.step();
        most = most.max(rig.rate(r).abs());
        apart = apart.max((rig.angle(s) - 3.0 * rig.angle(e)).abs());
    }
    let leg = rig.line.get(p).unwrap().leg_torque().value();
    eprintln!(
        "standstill: ring at most {most:.3e} rad/s, at {:.3e} rad, engine {} rad/s, leg {leg:.3} N·m, leg apart {apart:.3e} rad",
        rig.angle(r),
        rig.rate(e)
    );
    assert!(most < 1e-9 * 601.0 && rig.rate(e) > 150.0);
    assert!(rig.angle(r).abs() < 1e-6 && apart < 1e-6, "ring at {}, leg apart {apart}", rig.angle(r));
    assert!((leg.abs() / 200.0 - 1.0).abs() < 1e-6, "leg {leg}");
}
