//! The `tyres.md` §7 cases that live outside one module: TY-02's shape (its measured data are not in hand) and P1's
//! cost of the tyre's own arithmetic (the solver's rows wait for plan 1.14). Every other case is in its module's tests:
//! TY-01 and TY-01a in `brush`, TY-C1 in `patch`, TY-R1 and L1–L6 in `relax`, TY-03 in `gas`, TY-04 in `load` and
//! `wet`, TY-05 in `wet` and `thermal`, TY-06 in `soft`, TY-07 in `envelope`.

use std::hint::black_box;
use std::time::Instant;

use kn_units::{Kelvin, Meters, MetersPerSecond, Newtons, Seconds, SquareMeters, Watts};

use crate::brush::Slip;
use crate::envelope::{TandemCam, layout};
use crate::load::scrub_moment;
use crate::patch::{Construction, half_length};
use crate::size::{Designation, Generated};
use crate::thermal::{Heat, Surroundings, Temperatures, ThermalNetwork};

/// The generated 205/55R16 at 4 kN and 2.2 bar: its brush and its carcass's lateral stiffness.
fn car() -> (crate::brush::Brush, f64) {
    let g = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let load = Newtons::new(4000.0);
    let p = g.placard;
    let d = g.spring.deflection(load, p);
    let a = half_length(g.free, d, Construction::Radial);
    // The carcass's lateral stiffness: the cornering stiffness over a relaxation length of 0.4 m.
    let brush = g.load.brush(load, p, a, 1.0);
    (brush, brush.cornering_stiffness.value() / 0.4)
}

#[test]
fn combined_slip_has_the_brushs_shape_and_the_scrub_reversal() {
    // TY-02 as written needs measured combined-slip data (Pacejka 2012 ch. 4's figures or a flat-track set), which are
    // not in hand: its 8 % gate is data-blocked. What is checked is the shape: F_y falls monotonically as braking grows
    // at 4° and 8°, and the aligning moment with the carcass's scrub reverses under braking (Pacejka 2012 §3.4).
    let (brush, k_cy) = car();
    let load = Newtons::new(4000.0);
    for deg in [4.0_f64, 8.0] {
        let tan = libm::tan(deg.to_radians());
        let mut last = f64::INFINITY;
        let mut signs = (false, false);
        for i in 0..=30 {
            let kappa = -0.01 * f64::from(i);
            let f = brush.force(Slip::from_practical(kappa, tan), load, 1.0);
            let fy = f.force[1].value().abs();
            assert!(fy <= last + 1e-9, "{deg}° κ {kappa}: F_y {fy} after {last}");
            last = fy;
            let m = f.aligning.value() + scrub_moment(f.force, k_cy).value();
            let pure = f.force[1].value();
            if m * pure < 0.0 {
                signs.0 = true
            } else {
                signs.1 = true
            }
            if i % 10 == 0 {
                println!("{deg}° κ {kappa:.2}: F_x {:.0} N, F_y {:.0} N, M_z {m:.1} N·m", f.force[0].value(), pure);
            }
        }
        assert!(signs.0 && signs.1, "{deg}°: the aligning moment does not reverse");
    }
}

#[test]
fn the_tyres_own_arithmetic_per_step() {
    // P1 asks ≤ 2.5 µs a step for a whole tyre on the stress bench, the solver's rows included; those are plan 1.14's.
    // This prints what `kn-tyre` itself costs a 240 Hz step (brush, the inverse slope, enveloping, a quarter of the
    // 60 Hz thermal step), single-threaded on a shared machine: not gated.
    let (brush, _) = car();
    let load = Newtons::new(4000.0);
    let tandem = TandemCam::of(Meters::new(0.316), Meters::new(0.07));
    let (offsets, count) = layout(Meters::new(tandem.reach()), Meters::new(0.17), false);
    let heights = [Meters::new(0.0); 16];
    let net = ThermalNetwork::of(Meters::new(0.205), Meters::new(0.316), Meters::new(0.406), Meters::new(0.17), 0.1);
    let around = Surroundings {
        air: Kelvin::from_celsius(20.0).unwrap(),
        road: Kelvin::from_celsius(20.0).unwrap(),
        rim: Kelvin::from_celsius(20.0).unwrap(),
        speed: MetersPerSecond::new(20.0),
        half_length: Meters::new(0.07),
        patch: SquareMeters::new(0.024),
        wet: false,
    };
    let mut t = Temperatures::at(Kelvin::from_celsius(20.0).unwrap());
    let n = 100_000_u32;
    let time = |f: &mut dyn FnMut(u32) -> f64| {
        let start = Instant::now();
        let mut sink = 0.0;
        for i in 0..n {
            sink += f(i);
        }
        black_box(sink);
        start.elapsed().as_secs_f64() / f64::from(n) * 1e9
    };
    let slip = |i: u32| Slip::from_practical(-0.02 + 1e-7 * f64::from(i % 97), 0.03);
    let force = time(&mut |i| brush.force(black_box(slip(i)), load, 0.95).force[0].value());
    let f = brush.force(slip(0), load, 0.95).force;
    let slope = time(&mut |i| brush.slip_slope(black_box(f), Newtons::new(4000.0 + f64::from(i % 7)))[0][0]);
    let envelope =
        time(&mut |_| tandem.effective(&offsets, black_box(&heights), count, &[]).map_or(0.0, |r| r.height.value()));
    let heat = Heat::of(Watts::new(100.0), Watts::new(800.0));
    let thermal = time(&mut |_| {
        t = net.step(black_box(t), heat, &around, Seconds::new(1.0 / 60.0));
        t.surface.value()
    }) / 4.0;
    let total = force + slope + envelope + thermal;
    println!(
        "kn-tyre arithmetic a 240 Hz step: brush {force:.0} ns, inverse slope {slope:.0}, enveloping {envelope:.0}, \
         thermal {thermal:.0}: {total:.0} ns (P1's whole-tyre budget 2,500 ns with the rows, which are plan 1.14's)"
    );
}
