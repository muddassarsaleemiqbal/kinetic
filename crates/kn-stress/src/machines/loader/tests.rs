use kn_math::DVec3;
use kn_physics::{ExternalKind, Pose, RowSide, Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_world::{CellPos, GRAVITY, MacroMap, Strata};
use kn_units::Seconds;

use super::build::{FOLD, PIVOT};
use super::geometry::lift_ram;
use super::*;
use crate::terrain::Site;
use crate::terrain::benches::loading::bench;

const H: f64 = 1.0 / 240.0;

/// The loader on bare rock.
struct Yard {
    world: World,
    terrain: Terrain,
    loader: Loader,
}

impl Yard {
    fn new(arm: f64) -> Self {
        let terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
        let mut world = World::new(Settings::default());
        let loader = Loader::new(&mut world, (1, Pose::default()), arm).unwrap();
        Self { world, terrain, loader }
    }

    /// The load at the bucket's middle whose moment about the front tyres is that of every body of the machine as it stands, kg.
    fn moments(&self) -> f64 {
        let b = self.loader.frame.bodies;
        let ahead = self.world.pose(b.front).unwrap().rotation * DVec3::X;
        let [.., left, right] = b.wheels.map(|w| self.world.pose(w).unwrap().position);
        let axle = 0.5 * (left + right);
        let whole: f64 = self
            .world
            .bodies()
            .map(|b| {
                self.world.mass(b).unwrap().mass.value() * (axle - self.world.pose(b).unwrap().position).dot(ahead)
            })
            .sum();
        whole / (self.world.pose(b.bucket).unwrap().position - axle).dot(ahead)
    }

    fn run(&mut self, hands: Hands, seconds: f64) -> Reading {
        let mut left = seconds;
        while left > 0.5 * H {
            left -= H;
            self.loader.take(hands);
            self.loader.prepare(&mut self.world, self.terrain.world());
            self.world.step();
            let mut out = Vec::new();
            self.loader.commits(&mut self.world, self.terrain.world(), &mut out);
            let _ = self.terrain.step(out, &Weather::default(), Seconds::new(H));
        }
        self.loader.read(&self.world)
    }
}

/// Loaded at the bucket's middle with its arms level (ISO 14397-1's place, on tyres), it tips when the load's moment about the front axle is
/// all that its own weight has: 26,600 kg·m straight, 19 % less folded all the way as the rear frame's weight comes round. Straight it tips 3 % sooner,
/// for it leans out over its front tyres as they squash.
#[test]
fn it_tips_at_its_moments() {
    let tip = |fold: f64| {
        let mut y = Yard::new(0.0);
        y.run(Hands { speed: Some(0.6), fold, ..Hands::default() }, 6.0);
        let still = Hands { fold, ..Hands::default() };
        y.run(still, 3.0);
        let bucket = y.loader.frame.bodies.bucket;
        let side = |w: &World| {
            let point = w.pose(bucket).unwrap().position;
            [RowSide::Body { body: bucket, force: DVec3::NEG_Y, point, moment: DVec3::ZERO }]
        };
        let sides = side(&y.world);
        let kind = |cap: f64| ExternalKind::Bounded { cap, slope: 0.0, rate: 10.0 };
        let row = y.world.add_external_row(&sides, kind(0.0)).unwrap();
        // What the rear tyres have left under each of two loads, let on over a second and a half and left to settle; it falls straight to none.
        let (mut load, mut left) = (0.0, [(0.0, 0.0); 2]);
        for (to, left) in [50e3, 80e3].into_iter().zip(&mut left) {
            let from = load;
            for k in 1..=60 {
                load = from + (to - from) * f64::from(k) / 60.0;
                let sides = side(&y.world);
                assert!(y.world.set_external_row_sides(row, &sides) && y.world.set_external_row(row, kind(load)));
                y.run(still, 0.025);
            }
            y.run(still, 2.0);
            let mean = (0..20).map(|_| y.run(still, 0.05).tyres).map(|t| t[0] + t[1]).sum::<f64>() / 20.0;
            *left = (load, mean);
        }
        let [(a, p), (b, q)] = left;
        ((a + p * (b - a) / (p - q)) / GRAVITY, y.moments())
    };
    let (straight, by_hand) = tip(0.0);
    let (folded, folded_by_hand) = tip(FOLD);
    println!("straight {straight:.0} kg (by moments {by_hand:.0}), folded {folded:.0} kg ({folded_by_hand:.0})");
    assert!((straight / by_hand - 1.0).abs() < 0.04 && (folded / folded_by_hand - 1.0).abs() < 0.02);
}

/// Folded all the way its axles both run round a circle whose radius is `PIVOT / tan(φ / 2)`, 4.26 m at 40°, as the pin between the frames is
/// half-way between them.
#[test]
fn it_turns_on_its_circle() {
    let mut y = Yard::new(-0.5);
    let round = Hands { speed: Some(1.0), fold: FOLD, levers: [0.0; 2], ..Hands::default() };
    y.run(round, 7.0);
    let axle = |y: &Yard| {
        let [.., left, right] = y.loader.frame.bodies.wheels.map(|w| y.world.pose(w).unwrap().position);
        0.5 * (left + right)
    };
    let mut at = Vec::new();
    for _ in 0..3 {
        at.push(axle(&y));
        y.run(round, 2.0);
    }
    // The circle through three places: the product of the triangle's sides over four times its area.
    let [a, b, c] = [at[1] - at[0], at[2] - at[1], at[0] - at[2]];
    let radius = a.length() * b.length() * c.length() / (2.0 * a.cross(b).length());
    let fold = y.loader.read(&y.world).fold;
    let by_hand = PIVOT / libm::tan(0.5 * fold);
    println!("{radius:.3} m folded {fold:.3}, by hand {by_hand:.3}");
    assert!(fold > 0.97 * FOLD && (radius / by_hand - 1.0).abs() < 0.03);
}

/// On ride control the arms hang on the accumulator's gas: 5 kN more at the bucket lets them down until the gas is as much smaller as
/// `p (V₀ − V)^1.4` has it, and the oil that left the rams is what went to it. With 5 t in the bucket that is a spring of about 1 Hz.
#[test]
fn ride_control_hangs_the_arms_on_gas() {
    let mut y = Yard::new(0.0);
    y.run(Hands::default(), 2.0);
    let bucket = y.loader.frame.bodies.bucket;
    let down = |w: &World, load: f64| {
        let point = w.pose(bucket).unwrap().position;
        (
            [RowSide::Body { body: bucket, force: DVec3::NEG_Y, point, moment: DVec3::ZERO }],
            ExternalKind::Bounded { cap: load, slope: 0.0, rate: 10.0 },
        )
    };
    let (sides, kind) = down(&y.world, 0.0);
    let row = y.world.add_external_row(&sides, kind).unwrap();
    let mut hang = |load: f64, hands: Hands, tenths: u32| {
        for _ in 0..tenths {
            let (sides, kind) = down(&y.world, load);
            assert!(y.world.set_external_row_sides(row, &sides) && y.world.set_external_row(row, kind));
            y.run(hands, 0.1);
        }
        let arms = y.loader.read(&y.world).arms;
        let (pressure, oil) = y.loader.oil().hung();
        (arms, pressure + 101_325.0, oil)
    };
    // Lifted under the load, they let the gas have its pressure; then they come to hang on it.
    hang(45e3, Hands { levers: [0.6, 0.0], revs: 0.8, ..Hands::default() }, 25);
    let ride = Hands { ride: true, ..Hands::default() };
    let (high, p, oil) = hang(45e3, ride, 30);
    let (low, q, more) = hang(50e3, ride, 30);
    let gas = |oil: f64| 7.6e-3 - oil;
    let by_hand = p * (gas(oil) / gas(more)).powf(1.4);
    // The rams' caps' oil, less what is left of it, went to the gas.
    let left = 2.0 * core::f64::consts::PI / 4.0 * 0.115 * 0.115 * (lift_ram(high) - lift_ram(low));
    // Its spring at the bucket, and five tonnes on it.
    let reach = 2.7 * (libm::sin(high) - libm::sin(low));
    let hertz = libm::sqrt(5e3 / reach / 5e3) / core::f64::consts::TAU;
    println!(
        "{:.1} to {:.1} bar ({:.1} by hand), {:.3} L to the gas, {:.3} L from the rams, {hertz:.2} Hz",
        p / 1e5,
        q / 1e5,
        by_hand / 1e5,
        1e3 * (more - oil),
        1e3 * left
    );
    assert!((q / by_hand - 1.0).abs() < 0.02 && (left / (more - oil) - 1.0).abs() < 0.1);
    assert!((0.7..1.6).contains(&hertz), "{hertz}");
}

/// Standing with its arms' lever over, its engine in neutral at its working speed, its pump gives all it has, 100 cm³ a turn, and the lift rams go
/// out by that but for what fills ride control's gas: 1 m in six seconds or so, as its class goes up. A person's hands do it, and with the lever let
/// go the arms stay.
#[test]
fn a_person_lifts_its_arms() {
    let (mut site, cabs) = bench();
    let hold = |site: &mut Site, grip, frames: u32| {
        cabs.take(0, Some(grip));
        for _ in 0..frames {
            let _ = site.frame();
        }
        cabs.readings()[0]
    };
    hold(&mut site, Grip::default(), 90);
    // The engine runs up, and ride control's gas fills.
    let from = hold(&mut site, Grip { arms: 1.0, ..Grip::default() }, 180);
    let up = hold(&mut site, Grip { arms: 1.0, ..Grip::default() }, 90);
    let still = hold(&mut site, Grip::default(), 60);
    println!("{from:.3?}\n{up:.3?}\n{still:.3?}");
    let rate = 100e-6 * up.rpm / 60.0 / (2.0 * core::f64::consts::PI / 4.0 * 0.115 * 0.115);
    let gone = lift_ram(up.arms) - lift_ram(from.arms);
    assert!(
        up.rpm > 1_600.0 && (0.75..1.0).contains(&(gone / (1.5 * rate))),
        "{gone} m of ram for {} by hand",
        1.5 * rate
    );
    assert!((still.arms - up.arms).abs() < 0.03 && still.speed.abs() < 0.05);
}

/// Its driver fills it at the pile. Three field tests of a 15 t loader with a 3 m³ bucket in crushed rock came out with 2.1, 2.7 and 3.5 t (Aoshima and
/// Servin, arXiv:2310.05765); this one of 16 t, in rounder gravel, comes out with 3.5 to 5. All that left the pile is in it or on the ground; and a save in the middle of it goes on as the bench does.
#[test]
fn its_driver_fills_it_and_a_save_goes_on() {
    let (mut site, cabs) = bench();
    let frames = |site: &mut Site, n: u32| {
        (0..n).for_each(|_| {
            let _ = site.frame();
        })
    };
    frames(&mut site, 390);
    let bytes = site.save().unwrap();
    let (mut other, _) = bench();
    other.load(&bytes).unwrap();
    frames(&mut site, 20);
    frames(&mut other, 20);
    assert_eq!(site.hash(), other.hash());
    frames(&mut site, 330);
    let r = cabs.readings()[0];
    println!("{r:.2?}\n{:?}", site.describe());
    assert!(r.load > 3_500.0 && r.load < 5_000.0 && r.tilt > 0.5, "{r:?}");
}

/// He takes it over to the tip, tips it there and comes back to the pile for more. This is a whole round.
#[test]
fn its_driver_loads_round_after_round() {
    let (mut site, cabs) = bench();
    let mut done = false;
    let mut most = 0.0_f64;
    for _ in 0..70 {
        for _ in 0..60 {
            let _ = site.frame();
        }
        let r = cabs.readings()[0];
        most = most.max(r.load);
        done |= site.describe()[0].contains("leg Fill, 1 bucketfuls");
        if done {
            break;
        }
    }
    println!("{:?}", site.describe());
    // What he tipped stands in a heap at the tip.
    let ground = site.terrain().world();
    let heap = (-8..=8)
        .flat_map(|x| (-96..-60).map(move |z| CellPos::new(-28 + x, z)))
        .map(|c| ground.surface(c))
        .fold(0.0, f64::max);
    assert!(done && most > 3_500.0 && heap > 0.5, "{most} kg, a heap of {heap} m");
}

/// Its brakes with the engine dead. The gauges fall as the gas's law has it: each press takes both pistons of an axle through their clearance and
/// squeezes the pack, 24 cm³ and 1.8 cm³ at the 42 bar that he asks, out of half a litre of gas at 55 bar. ISO 3450's five full
/// stops leave more than its secondary brake asks for, and when the oil is gone the parking brake's springs hold a pull of 1.92 N a kilogram,
/// the standard's own stand-in for a 20 % slope.
#[test]
fn it_stops_with_its_engine_dead() {
    let mut y = Yard::new(-0.6);
    let stands = Hands::default();
    let r = y.run(Hands { revs: 0.6, ..stands }, 5.0);
    let [low, high] = [r.brakes.stored[0].min(r.brakes.stored[1]), r.brakes.stored[0].max(r.brakes.stored[1])];
    println!("charged to {low:.0} and {high:.0} bar at {:.0} rpm", r.rpm);
    assert!(low > 112.0 && high < 152.0 && !r.brakes.warns && r.brakes.parks < 1.0, "{:?}", r.brakes);
    // Its key off, and it stands on nothing but what is stored.
    let dead = Hands { speed: Some(0.0), off: true, ..stands };
    let r = y.run(dead, 3.0);
    assert!(r.rpm < 5.0 && r.brakes.parks < 1.0, "{} rpm", r.rpm);
    let gas = |bar: f64| 0.5e-3 * (1.0 - 56.013 / (bar + 1.013));
    let mut held = r.brakes.stored.map(gas);
    for k in 1..=5 {
        let on = y.run(Hands { speed: None, ..dead }, 0.4);
        let off = y.run(dead, 0.4);
        println!(
            "{k}: {:.1} bar on, {:.1} left, torque {:.0} N m",
            on.brakes.pressed[0], off.brakes.stored[0], on.brakes.torque[0]
        );
        for (held, bar) in held.iter_mut().zip(off.brakes.stored) {
            let now = gas(bar);
            let taken = 1e6 * (*held - now);
            assert!((20.0..32.0).contains(&taken), "press {k} took {taken} cm³");
            *held = now;
        }
    }
    let r = y.loader.read(&y.world);
    assert!(!r.brakes.warns || r.brakes.stored[0] > 65.0, "{:?}", r.brakes);
    // He presses on until it is gone: the springs come on by themselves.
    let mut presses = 5;
    while y.loader.read(&y.world).brakes.parks < 3_000.0 && presses < 40 {
        y.run(Hands { speed: None, ..dead }, 0.3);
        y.run(dead, 0.3);
        let b = y.loader.read(&y.world).brakes;
        println!("{presses}: {:.1?} bar stored, parks {:.0}", b.stored, b.parks);
        presses += 1;
    }
    println!("parked after {presses} presses");
    assert!((8..20).contains(&presses), "{presses}");
    let from = y.world.pose(y.loader.frame.bodies.rear).unwrap().position;
    let pulled = |y: &mut Yard, seconds: f64| {
        let mut left = seconds;
        while left > 0.5 * H {
            left -= H;
            let rear = y.loader.frame.bodies.rear;
            let at = y.world.pose(rear).unwrap().position;
            y.world.apply_force(rear, DVec3::X * 1.92 * MASS, at);
            y.run(dead, H);
        }
        y.world.pose(y.loader.frame.bodies.rear).unwrap().position.x - from.x
    };
    let went = pulled(&mut y, 3.0);
    println!("pulled as by a 20 % slope it goes {:.0} mm", 1e3 * went);
    assert!(went.abs() < 0.05, "{went} m");
}
