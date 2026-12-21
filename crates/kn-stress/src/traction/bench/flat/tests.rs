//! The rig against hand calculations: the cornering stiffness, planing, a nail's blowdown and the kerb.

use kn_tyre::gas::{ATMOSPHERE, DISCHARGE, GAMMA, R_AIR};

use super::{FlatTrack, Ground, Specimen, Sweep};

fn rig(ground: Ground, sweep: Sweep) -> FlatTrack {
    FlatTrack::new(Specimen::Car, ground, sweep).unwrap()
}

#[test]
fn a_small_slip_angle_reads_the_cornering_stiffness_and_a_third_of_the_patch_as_its_trail() {
    // Pacejka 2012 §3.2: to first order `F_y = C_α tan α`, `t = a / 3`, less by about ψ and 3 ψ of themselves.
    let mut r = rig(Ground::Dry, Sweep::Angle);
    for _ in 0..3 {
        r.frame();
    }
    let got = r.reading();
    let tyre = *r.tyre();
    let load = tyre.load.nominal_load;
    let ca = tyre.load.cornering_stiffness(load, tyre.placard).value();
    let tan = libm::tan(got.slip.1);
    let psi = ca * tan / (3.0 * tyre.load.friction_at(load)[1] * load.value());
    let half = libm::sqrt((tyre.free.value() - got.deflection) * got.deflection);
    println!("F_y {:.1} N, C_α tan α {:.1} N, ψ {psi:.4}, trail {:?}, a {half:.4}", got.force[1], ca * tan, got.trail);
    assert!(psi > 0.0 && psi < 0.05);
    let first = ca * tan * (1.0 - psi);
    assert!((got.force[1] - first).abs() <= 0.001 * first);
    // Eqs. 3.11 and 3.39 for one friction: `t = (a / 3) (1 − ψ)³ / (1 − ψ + ψ² / 3)`.
    let trail = half / 3.0 * libm::pow(1.0 - psi, 3.0) / (1.0 - psi + psi * psi / 3.0);
    assert!((got.trail.unwrap() - trail).abs() <= 0.01 * trail);
}

#[test]
fn deep_water_planes_the_tyre_past_horne_and_drehers_speed() {
    // 2 mm, a new tread: 9 √p_psi knots, 94 km/h at 2.2 bar. At 1.35 times it a tenth of the grip is left.
    let hand = 9.0 * libm::sqrt(2.2e5 / 6894.757) * 1.852;
    let mut peaks = [0.0; 2];
    for (peak, up) in peaks.iter_mut().zip([0, 8]) {
        let mut r = rig(Ground::Wet, Sweep::Angle);
        for _ in 0..up {
            r.faster(true);
        }
        for _ in 0..180 {
            r.frame();
        }
        let got = r.reading();
        let onset = got.planing.unwrap() * 3.6;
        println!(
            "{:.0} km/h: peak {:.3}, planing from {onset:.1} km/h (by hand {hand:.1})",
            got.speed * 3.6,
            got.peak[1]
        );
        assert!((onset - hand).abs() < 0.03 * hand);
        *peak = got.peak[1];
    }
    assert!(peaks[1] < 0.2 * peaks[0]);
}

#[test]
fn a_nail_empties_it_at_the_choked_rate_and_side_force_then_takes_the_bead() {
    let mut r = rig(Ground::Dry, Sweep::Angle);
    r.frame();
    let start = r.reading().pressure + ATMOSPHERE.value();
    let t = *r.tyre();
    let (d, rim, w) = (2.0 * t.free.value(), t.rim.value(), t.width.value());
    let volume = 0.70 * core::f64::consts::FRAC_PI_4 * (d * d - rim * rim) * w;
    r.puncture();
    // Choked at a fixed room and temperature the air goes as `e^(−t / τ)`, `τ = V / (C_d A K √(R T))` (tyres.md §3.2).
    let hole = core::f64::consts::PI * 2.5e-3 * 2.5e-3;
    let factor = libm::sqrt(GAMMA) * libm::pow(2.0 / (GAMMA + 1.0), (GAMMA + 1.0) / (2.0 * (GAMMA - 1.0)));
    let tau = volume / (DISCHARGE * hole * factor * libm::sqrt(R_AIR * 293.15));
    let frames = 120;
    for _ in 0..frames {
        r.frame();
    }
    let now = r.reading().pressure + ATMOSPHERE.value();
    let hand = start * libm::exp(-2.0 / tau);
    println!("absolute {start:.0} Pa, after 2 s {now:.0} Pa, by hand {hand:.0} Pa (τ {tau:.1} s)");
    assert!(((start - now) - (start - hand)).abs() <= 0.1 * (start - hand));
    let mut off = None;
    for k in 0..3600 {
        r.frame();
        let got = r.reading();
        if got.unseated {
            off = Some((k, got.pressure));
            break;
        }
    }
    let (_, pressure) = off.expect("the bead stays on");
    println!("the bead goes at {pressure:.0} Pa");
    assert!(pressure < 50e3);
}

#[test]
fn the_kerb_lifts_the_wheel_its_own_height_and_pushes_back_on_the_way_up() {
    let mut r = rig(Ground::Kerb, Sweep::Free);
    let (mut top, mut back, mut forward, mut low) = (0.0_f64, 0.0_f64, 0.0_f64, 1.0_f64);
    for _ in 0..240 {
        r.frame();
        let got = r.reading();
        top = top.max(got.road.0);
        low = low.min(got.road.0);
        back = back.min(got.force[0]);
        forward = forward.max(got.force[0]);
    }
    println!("road {low:.4} to {top:.4} m, push {back:.0} to {forward:.0} N");
    assert!((top - 0.05).abs() < 1e-6 && low.abs() < 1e-6);
    // The same kerb up and down: the pushes mirror each other.
    assert!(back < -500.0 && (back + forward).abs() < 0.05 * forward);
}

#[test]
fn in_the_mud_it_sinks_drags_and_pulls_no_more_than_the_clay_is_strong() {
    let mut r = rig(Ground::Mud, Sweep::Ratio);
    for _ in 0..720 {
        r.frame();
        let got = r.reading();
        let (sinkage, _, drag) = got.mud.unwrap();
        assert!(sinkage > 0.0 && sinkage <= 0.15 + 1e-9 && drag > 0.0);
        assert!(got.force[0] < got.load && got.used <= 1.0);
    }
    let got = r.reading();
    println!("sunk {:?}, peak {:?}", got.mud, got.peak);
}
