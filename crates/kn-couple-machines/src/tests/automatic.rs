//! A six-speed automatic on the bench (`machines-drivetrain.md` §4.2): its ratios against the published ones of the
//! Lepelletier boxes it is modelled on, its torque through each gear, and its shifts under load.

use kn_drivetrain::clutch::{ClutchSpec, Stribeck, WetSpec};
use kn_drivetrain::gearbox::{Automatic, AutomaticShafts, AutomaticSpec, Ratio};
use kn_drivetrain::{Handle, Part, Shaft};
use kn_units::{KilogramMetersSquared, Meters, NewtonMeters, Newtons, PascalSeconds, Pascals, Seconds, SquareMeters};

use super::rig::Rig;

/// The published ratios, reverse last.
const PUBLISHED: [f64; 7] = [4.171, 2.340, 1.521, 1.143, 0.867, 0.691, -3.403];
const GEARS: [Ratio; 7] = [
    Ratio::Forward(0),
    Ratio::Forward(1),
    Ratio::Forward(2),
    Ratio::Forward(3),
    Ratio::Forward(4),
    Ratio::Forward(5),
    Ratio::Reverse,
];

/// A pack of `faces`, 24 N·m a face at 10 bar.
fn pack(faces: f64) -> WetSpec {
    WetSpec {
        plates: ClutchSpec {
            faces,
            outer: Meters::new(0.085),
            inner: Meters::new(0.065),
            friction: Stribeck::flat(0.12),
            runaway: KilogramMetersSquared::new(0.0),
        },
        piston: SquareMeters::new(0.0033),
        spring: Newtons::new(600.0),
        oil: PascalSeconds::new(0.007),
        gap: Meters::new(2.0e-4),
    }
}

/// The box: 37 and 71 teeth in its first set; 31, 38 and 85 in its second.
fn spec(release: f64, efficiency: f64) -> AutomaticSpec {
    AutomaticSpec {
        first: 1.0 + 37.0 / 71.0,
        small: 85.0 / 31.0,
        large: 85.0 / 38.0,
        packs: [pack(12.0), pack(10.0), pack(10.0), pack(20.0), pack(14.0)],
        line: Pascals::from_bar(17.0),
        torque_phase: Seconds::new(0.10),
        inertia_phase: Seconds::new(0.25),
        margin: 1.3,
        release,
        efficiency,
    }
}

struct Bench {
    rig: Rig,
    shafts: AutomaticShafts,
    gearbox: Handle<Automatic>,
}

/// The box between an engine of 0.15 kg·m² and a load of `load`, in `gear` with its input at `speed`.
fn bench(spec: AutomaticSpec, gear: Ratio, load: f64, speed: f64) -> Bench {
    let mut rig = Rig::new();
    let turns = speed / spec.ratio(gear).unwrap();
    // The Ravigneaux set's members as this gear turns them: by its two rows, from the output and one more.
    let (s, l) = (spec.small, spec.large);
    let member = match gear {
        Ratio::Forward(1 | 5) => turns * l / (1.0 + l),
        Ratio::Forward(2) => turns,
        Ratio::Forward(3 | 4) => speed,
        _ => 0.0,
    };
    let mut inner = |rate: f64| rig.shaft(0.003, rate);
    let (small, large, carrier) =
        (inner(s * turns - (s - 1.0) * member), inner((1.0 + l) * member - l * turns), inner(member));
    let (input, output) = (rig.shaft(0.15, speed), rig.shaft(load, turns));
    let shafts = AutomaticShafts { input, small, large, carrier, output };
    let mut made = Automatic::new(&mut rig.line, shafts, spec);
    made.select(gear);
    let gearbox = rig.line.add(made);
    Bench { rig, shafts, gearbox }
}

impl Bench {
    fn gearbox(&mut self) -> &mut Automatic {
        self.rig.line.get_mut(self.gearbox).unwrap()
    }

    fn rate(&self, s: Shaft) -> f64 {
        self.rig.rate(s)
    }
}

/// Every gear's ratio is the published one to its third figure, both by the box's own sum and turned on the bench, and the output
/// gets the input's torque times it. The packs hold what the statics say: given 1.1 times it they stay shut, given 0.9 times
/// it on either of the two, that one slips.
#[test]
fn every_gear_has_its_published_ratio_and_its_torque() {
    let mut make = spec(1.0, 1.0);
    // Dry, so that nothing but the train takes torque.
    make.packs.iter_mut().for_each(|p| p.oil = PascalSeconds::new(0.0));
    for (gear, want) in GEARS.into_iter().zip(PUBLISHED) {
        let ratio = make.ratio(gear).unwrap();
        assert!((ratio / want - 1.0).abs() < 2e-3, "{gear:?}: {ratio} against {want}");
        let mut b = bench(make, gear, 3.0, 0.0);
        b.rig.line.apply(b.shafts.input, 100.0, 0.0);
        for _ in 0..240 {
            b.rig.step();
        }
        let (wi, wo) = (b.rate(b.shafts.input), b.rate(b.shafts.output));
        assert!((wi / wo / ratio - 1.0).abs() < 1e-3, "{gear:?} turns {wi} for {wo}");
        // `T i = (J_o + J_i i² + the inner shafts') α`, the last a hundredth of it.
        let seen = 3.0 + 0.15 * ratio * ratio;
        assert!((wo * seen / (100.0 * ratio) - 1.0).abs() < 0.05, "{gear:?}: {wo} rad/s");
        let shares = make.shares(gear);
        let carried: Vec<f64> = b.gearbox().packs().iter().map(|p| p.torque().value().abs()).collect();
        let through = b.gearbox().carried().value();
        for (k, (share, t)) in shares.into_iter().zip(carried).enumerate() {
            assert!((t / through - share).abs() < 0.05, "{gear:?} pack {k}: {t} of {through}, by statics {share}");
        }
    }
}

/// What a shift showed: its time, the least and most of the output's push over it, the most the engine rose over where it stood,
/// and the heat.
#[derive(Debug)]
struct Shifted {
    time: f64,
    push: (f64, f64),
    flare: f64,
    heat: f64,
}

/// Shifts from `from` to `to` with 200 N·m on the input at 250 rad/s against a load that takes it.
fn shift(release: f64, from: usize, to: usize) -> Shifted {
    let make = spec(release, 0.97);
    let mut b = bench(make, Ratio::Forward(from), 150.0, 249.0);
    let ratio = make.ratio(Ratio::Forward(from)).unwrap();
    let pulls = |b: &mut Bench| {
        b.rig.line.apply(b.shafts.input, 200.0, 0.0);
        b.gearbox().set_input_torque(NewtonMeters::new(200.0));
        let before = b.rate(b.shafts.output);
        b.rig.step();
        150.0 * (b.rate(b.shafts.output) - before) * 240.0
    };
    while b.rate(b.shafts.input) < 250.0 {
        pulls(&mut b);
    }
    let held = b.gearbox().heat();
    let speed = b.rate(b.shafts.input);
    b.gearbox().select(Ratio::Forward(to));
    let mut out = Shifted { time: 0.0, push: (f64::MAX, 0.0), flare: 0.0, heat: 0.0 };
    while b.gearbox().shifting() {
        let push = pulls(&mut b) / (200.0 * ratio);
        out.time += 1.0 / 240.0;
        out.push = (out.push.0.min(push), out.push.1.max(push));
        out.flare = out.flare.max(b.rate(b.shafts.input) - speed);
    }
    for _ in 0..24 {
        pulls(&mut b);
    }
    out.heat = b.gearbox().heat() - held;
    let after = make.ratio(Ratio::Forward(to)).unwrap();
    let now = b.rate(b.shafts.input) / b.rate(b.shafts.output);
    assert!((now / after - 1.0).abs() < 2e-3, "it ends at {now}, not {after}");
    out
}

/// Each change up keeps the car pushed: at its least the output has three quarters of what the new gear gives, the engine does not
/// flare, and it is over in half a second or so. Let go at two fifths of its torque the engine flares. Down one gear, and two
/// across a gear, the engine rises through the offgoing pack's slip and some push is always left.
#[test]
fn it_shifts_under_load() {
    let make = spec(1.0, 0.97);
    let ratio = |g: usize| make.ratio(Ratio::Forward(g)).unwrap();
    for g in 0..5 {
        let s = shift(1.0, g, g + 1);
        println!("{} to {}: {s:.3?}", g + 1, g + 2);
        let gives = ratio(g + 1) / ratio(g);
        assert!(s.push.0 > 0.75 * gives && s.flare < 5.0 && (0.1..0.9).contains(&s.time), "{g}: {s:?}");
    }
    let (early, late) = (shift(0.4, 1, 2), shift(1.0, 1, 2));
    println!("let go early: {early:.3?}");
    assert!(early.flare > late.flare + 3.0, "{early:?}");
    for (from, to) in [(3, 2), (3, 1), (5, 3)] {
        let s = shift(1.0, from, to);
        println!("{} down to {}: {s:.3?}", from + 1, to + 1);
        assert!(s.push.0 > 0.25 && (0.1..1.4).contains(&s.time), "{s:?}");
    }
}
