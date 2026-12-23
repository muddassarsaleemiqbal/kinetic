//! Goland's wing, and a light aeroplane's.

use super::*;
use crate::Section;
use kn_units::MetersPerSecond;

/// Goland's wing (Goland, *J. Applied Mechanics* 12, 1945; Goland and Luke, 1948): 20 ft long, 6 ft in chord, built in at one end.
const GOLAND: Spar = Spar {
    mass: 35.71,
    inertia: 8.64,
    axis: 0.33,
    heavy: 0.43,
    bends: 9.77e6,
    twists: 0.987e6,
    damping: 0.0,
    breaks: [f64::INFINITY; 2],
};

/// One half of it in `count` strips.
fn goland(count: u32) -> Wing {
    let whole = Wing::rectangular(Meters::new(2.0 * 6.096), Meters::new(1.8288), 2 * count, Section::thin(0.0));
    let half = whole.strips().iter().filter(|s| s.start.y > -1e-9).copied().collect();
    Wing::by_strips(half, DVec3::X)
}

/// How much greater its tip's swing is in the last second than in the one before, plucked in air at `speed` with no wake of its own, and the swing's rate, rad/s.
fn grows(speed: f64) -> (f64, f64) {
    let mut wing = goland(8);
    let mut flex = Flex::new(&wing, GOLAND, Meters::new(0.0));
    flex.halves[0].at = [1e-6, 0.0];
    let steps = 240_u32;
    let dt = Seconds::new(1.0 / f64::from(steps));
    let (mut most, mut was, mut turns) = ([0.0_f64; 3], 0.0, 0.0);
    for (second, most) in most.iter_mut().enumerate() {
        for _ in 0..steps {
            let air: Vec<DVec3> = (0..8).map(|i| DVec3::new(speed, 0.0, flex.adds(i))).collect();
            wing.solve(&air, KilogramsPerCubicMeter::new(1.225), MetersPerSecond::new(1e6));
            flex.step(&wing, KilogramsPerCubicMeter::new(1.225), Root::held([0.0; 2]), dt);
            let at = flex.halves[0].at[0];
            *most = most.max(at.abs());
            if second == 2 && at * was < 0.0 {
                turns += 0.5;
            }
            was = at;
        }
    }
    (most[2] / most[1], turns * 2.0 * PI)
}

/// It flutters from 137 m/s at 70.7 rad/s, as Goland's exact solution of the same wing has it (137.2 m/s, 70.7 rad/s): two shapes find it to within 1 %.
#[test]
fn golands_wing_flutters_where_it_should() {
    let (mut calm, mut wild) = (100.0, 145.0);
    assert!(grows(calm).0 < 1.0 && grows(wild).0 > 1.0);
    while wild - calm > 0.25 {
        let speed = 0.5 * (calm + wild);
        if grows(speed).0 > 1.0 { wild = speed } else { calm = speed }
    }
    let rate = grows(wild).1;
    println!("flutters from {wild:.1} m/s at {rate:.1} rad/s");
    assert!((wild / 137.2 - 1.0).abs() < 0.01 && (rate / 70.7 - 1.0).abs() < 0.04);
}

/// Its rates in still air by hand, 49.6 and 87.2 rad/s with rise and twist apart (`(1.875/l)² √(EI/m)`, `(π/2l) √(GJ/I)`); and a steady push along it lifts
/// its tip as a beam's, `w l⁴ / 8 EI`, to the few per cent that one shape of all of them leaves out.
#[test]
fn it_is_a_beam() {
    let wing = goland(8);
    let mut flex = Flex::new(&wing, Spar { damping: 0.3, heavy: 0.33, ..GOLAND }, Meters::new(0.0));
    let [bend, twist] = flex.rings().map(|f| 2.0 * PI * f.value());
    println!("{bend:.2} and {twist:.2} rad/s");
    assert!((bend - 49.49).abs() < 0.2 && (twist - 87.1).abs() < 0.3);
    // Thrown down at 20 m/s² it bends up.
    for _ in 0..40_000 {
        flex.step(&wing, KilogramsPerCubicMeter::new(0.0), Root::held([-20.0, 0.0]), Seconds::new(1e-3));
    }
    let hand = 35.71 * 20.0 * 6.096_f64.powi(4) / (8.0 * 9.77e6);
    let rise = flex.rises()[0].value();
    println!("{rise} m, by hand {hand}");
    assert!((rise / hand - 1.0).abs() < 0.03);
}

/// Free in space with nothing between its halves, it swings as a free beam twice as long does: 1.591 times a clamped half's rate, `(2.365 / 1.875)²`, both tips
/// up at once. One shape finds that to 2 %. On a body three times its roll inertia the halves swing against one another faster than clamped, too.
#[test]
fn a_free_wing_swings_as_a_free_beam() {
    let wing = Wing::rectangular(Meters::new(2.0 * 6.096), Meters::new(1.8288), 16, Section::thin(0.0));
    let rate = |second: f64, mass: f64, rolls: f64| {
        let mut flex = Flex::new(&wing, Spar { heavy: 0.33, ..GOLAND }, Meters::new(0.0));
        (flex.halves[0].at, flex.halves[1].at) = ([1e-3, 0.0], [second * 1e-3, 0.0]);
        let root = Root { lifted: [0.0; 2], mass: Kilograms::new(mass), rolls };
        let (mut was, mut turns) = (1e-3, 0.0);
        for _ in 0..2_400 {
            flex.step(&wing, KilogramsPerCubicMeter::new(0.0), root, Seconds::new(1.0 / 240.0));
            let at = flex.halves[0].at[0];
            turns += if at * was < 0.0 { 0.05 } else { 0.0 };
            was = at;
        }
        2.0 * PI * turns / 49.49
    };
    let own = 2.0 * 35.71 * 6.096;
    let inertia = own * 6.096 * 6.096 / 3.0;
    let (free, rolling) = (rate(1.0, own, 1e12), rate(-1.0, 1e12, 3.0 * inertia));
    println!("free {free:.3}, rolling {rolling:.3} of the clamped rate");
    assert!((free / 1.591 - 1.0).abs() < 0.02 && (1.1..1.3).contains(&rolling));
}
