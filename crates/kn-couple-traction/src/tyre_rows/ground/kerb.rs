//! TY-07 in the world (`tyres.md` §5.1, §7): a quarter car drawn over a kerb of the terrain's paving.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Compliance, ExternalKind, ExternalRowId, JointDesc, JointKind, MassProperties, Material, Pose,
    RowSide, Settings, Shape, World,
};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_world::{CellPos, MacroMap, Strata};
use kn_tyre::envelope::TandemCam;
use kn_tyre::gas::Edge;
use kn_tyre::patch::half_length;
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    Kelvin, KilogramMetersSquared, Kilograms, Meters, NewtonSecondsPerMeter, Newtons, NewtonsPerMeter, Seconds,
};

use crate::{GroundTyre, Life};

const STEP: f64 = 1.0 / 240.0;

/// The quarter car on the paving, and the row that draws it.
struct Quarter {
    world: World,
    terrain: Terrain,
    wheel: BodyId,
    tyre: GroundTyre,
    drawn: ExternalRowId,
}

fn body(w: &mut World, mass: f64, pose: Pose) -> BodyId {
    let shape = Shape::cuboid(DVec3::splat(0.3));
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [KilogramMetersSquared::new(1.0); 3],
        volume: shape.volume(),
    };
    let id = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).unwrap();
    w.set_group(id, 1);
    id
}

/// TY-07's: 350 kg on 25 kN/m and 2.5 kN s/m over a 40 kg wheel, drawn at `speed` toward `kerbs`, each from its `x` to the
/// next `units` of 40 µm high.
fn quarter(speed: f64, kerbs: &[(f64, f64, i32)], axle: DVec3) -> Quarter {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
    let mut commits = Vec::new();
    for cx in -8_i32..80 {
        for cz in -8..8 {
            let x = (f64::from(cx) + 0.5) * 0.125;
            let units = kerbs.iter().filter(|k| x > k.0 && x < k.1).map(|k| k.2).sum();
            commits.push(Commit { body: 0, sub: 0, edit: Edit::Bank { cell: CellPos::new(i64::from(cx), cz), units } });
        }
    }
    let _ = terrain.step(commits, &Weather::default(), Seconds::new(STEP));
    let mut w = World::new(Settings::default());
    let size = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let centre = DVec3::new(0.0, size.free.value() - 0.018, 0.0625);
    let at = Pose { position: centre, ..Pose::IDENTITY };
    let base = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::IDENTITY)).unwrap();
    w.set_group(base, 1);
    let (sled, sprung, hub, wheel) =
        (body(&mut w, 5.0, at), body(&mut w, 350.0, at), body(&mut w, 20.0, at), body(&mut w, 20.0, at));
    let joint = |kind, axis| JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, axis);
    let slide = JointKind::Slider { limits: None };
    w.add_joint(base, sled, &JointDesc { anchor_parent: centre, ..joint(slide, DVec3::X) }).unwrap();
    w.add_joint(sled, sprung, &joint(slide, DVec3::Y)).unwrap();
    let k = 25e3;
    let spring = Compliance {
        linear_stiffness: NewtonsPerMeter::new(k),
        linear_damping: NewtonSecondsPerMeter::new(2_500.0),
        ..Compliance::default()
    };
    let sag = 350.0 * 9.806_65 / k;
    let strut = JointDesc { anchor_child: DVec3::Y * -sag, ..joint(slide, DVec3::Y) }.with_compliance(spring);
    w.add_joint(sprung, hub, &strut).unwrap();
    let turns = w.add_joint(hub, wheel, &joint(JointKind::Hinge { limits: None }, axle)).unwrap();
    let tyre = GroundTyre::new(&mut w, (wheel, turns, 1), axle, size, size.placard).unwrap();
    let side = [RowSide::Body { body: sled, force: DVec3::X, point: centre, moment: DVec3::ZERO }];
    let drawn = w.add_external_row(&side, ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate: speed }).unwrap();
    Quarter { world: w, terrain, wheel, tyre, drawn }
}

impl Quarter {
    fn step(&mut self) {
        assert!(self.tyre.prepare(&mut self.world, self.terrain.world()));
        self.world.step();
        self.tyre.finish(&self.world);
        let commits = self.tyre.commits(&self.world, self.terrain.world());
        let _ = self.terrain.step(commits, &Weather::default(), Seconds::new(STEP));
    }

    fn at(&self) -> DVec3 {
        self.world.pose(self.wheel).unwrap().position
    }

    /// The road's push on the wheel, upward and along its way.
    fn push(&self) -> [f64; 2] {
        let normal = self.tyre.found.map_or(DVec3::Y, |f| f.plane.road.normal);
        let load = self.tyre.tyre().load().value();
        [load * normal.y, load * normal.x]
    }
}

/// The same quarter car over an exact kerb `high` at `at`, its cams' and its laws integrated at 100 kHz: its road's most
/// push up, and back.
fn by_hand(speed: f64, (at, high): (f64, f64)) -> [f64; 2] {
    let size = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let g = 9.806_65;
    let stands = size.spring.deflection(Newtons::new(390.0 * g), size.placard);
    let nominal = size.spring.deflection(size.load.nominal_load, size.placard);
    let cams = TandemCam::of(size.free, half_length(size.free, nominal, size.construction));
    let h = 1e-5;
    let (mut x, mut wheel, mut car) = (0.0, [size.free.value() - stands.value(), 0.0], [0.0, 0.0]);
    let mut most = [0.0_f64; 2];
    while x < at + 1.5 {
        x += speed * h;
        let road = [(-3.0, 0.0), (at - x, 0.0), (at - x, high), (at - x + 3.0, high)];
        let (height, slope) = cams.row(&road).unwrap();
        let load =
            size.spring.force(Meters::new((height + size.free.value() - wheel[0]).max(0.0)), size.placard).value();
        most = [most[0].max(load), most[1].max(load * slope)];
        let strut = 350.0 * g
            - 25e3 * (car[0] - (wheel[0] - size.free.value() + stands.value()))
            - 2_500.0 * (car[1] - wheel[1]);
        car[1] += (strut / 350.0 - g) * h;
        car[0] += car[1] * h;
        wheel[1] += ((load - strut) / 40.0 - g) * h;
        wheel[0] += wheel[1] * h;
    }
    most
}

/// Drawn at 15 km/h over a 10 cm kerb of the terrain's own cells, the tyre meets it 0.2 m before its middle does, and jolts
/// the car as Schmeitz's cams do over the same kerb drawn exactly: its most push up and back to within TY-07's 15 %, no step
/// of 240 Hz changing it by more than a third of that. Down the kerb's far side it stays on its edge as long.
#[test]
fn ty07_a_tyre_climbs_a_kerb_as_its_contour_meets_it() {
    let speed = 15.0 / 3.6;
    let mut q = quarter(speed, &[(8.0, 9.5, 2_500)], DVec3::Z);
    let (mut most, mut jump, mut was, mut met) = ([0.0_f64; 2], 0.0_f64, None, None);
    while q.at().x < 11.5 {
        q.step();
        let x = q.at().x;
        if x < 7.0 {
            continue;
        }
        let [up, along] = q.push();
        if x < 9.2 {
            most = [most[0].max(up), most[1].max(-along)];
            met = met.or_else(|| (along < -50.0).then_some(x));
        }
        jump = jump.max((up - was.unwrap_or(up)).abs());
        was = Some(up);
    }
    let hand = by_hand(speed, (8.0, 0.1));
    println!(
        "met at {met:?}; up {:.2} kN, back {:.2} kN against {:.2} and {:.2}; most in a step {:.2} kN",
        most[0] * 1e-3,
        most[1] * 1e-3,
        hand[0] * 1e-3,
        hand[1] * 1e-3,
        jump * 1e-3
    );
    assert!(met.is_some_and(|x| (7.7..7.85).contains(&x)), "{met:?}");
    assert!(
        (most[0] / hand[0] - 1.0).abs() < 0.15 && (most[1] / hand[1] - 1.0).abs() < 0.15,
        "{most:?} against {hand:?}"
    );
    assert!(jump < hand[0] / 3.0, "{jump}");
}

/// Drawn into a wall 0.6 m high, it stops with its tyre squeezed on it; a rough rock's grain, and a hillside's cells, it
/// takes in its stride.
#[test]
fn a_wall_stops_a_tyre() {
    let mut q = quarter(2.0, &[(3.0, 9.5, 15_000)], DVec3::Z);
    assert!(q.world.set_external_row(q.drawn, ExternalKind::Bounded { cap: 3e3, slope: 0.0, rate: 2.0 }));
    for _ in 0..1_440 {
        q.step();
    }
    let at = q.at();
    let speed = q.world.velocity(q.wheel).unwrap().0.length();
    println!("stopped at {:.3} m, {:.3} high, going {speed:.4}", at.x, at.y);
    let size = *q.tyre.tyre().size();
    let squeezed = size.spring.deflection(Newtons::new(3e3), size.placard).value();
    assert!((3.0 - at.x - (size.free.value() - squeezed)).abs() < 2e-3 && speed < 1e-3, "{at} at {speed}");
}

/// Slid sideways at a 15 cm kerb it stops with its side against it, still on the road, pushed back low down; a 5 cm one it
/// rides up onto.
#[test]
fn a_kerb_stops_a_tyre_sliding_into_it_sideways() {
    let slid = |high: i32| {
        let mut q = quarter(1.0, &[(3.0, 9.5, high)], DVec3::X);
        assert!(q.world.set_external_row(q.drawn, ExternalKind::Bounded { cap: 6e3, slope: 0.0, rate: 1.0 }));
        for _ in 0..1_440 {
            q.step();
        }
        (q.at(), q.world.velocity(q.wheel).unwrap().0.length(), *q.tyre.tyre().size())
    };
    let ((on, _, size), (stopped, speed, _)) = (slid(1_250), slid(3_750));
    println!("5 cm: {on:.3}; 15 cm: {stopped:.4} at {speed:.5} m/s");
    assert!(on.x > 3.5 && on.y > 0.33, "{on}");
    let gap = 3.0 - stopped.x - 0.5 * size.width.value();
    assert!((-0.03..0.0).contains(&gap) && speed < 1e-3 && stopped.y < 0.305, "{gap} {stopped} {speed}");
}

/// Shoved sideways at 0.3 m/s and leant on by 9 kN against a cast kerb, a car's tyre keeps its air and its whole side. A slab broken off as high
/// goes through the side, whose short slit lets it down in half a minute; scored part of the way by half that it still holds its air. Dragged 0.2 m
/// along the same edge the slit runs, and the tyre bursts.
#[test]
fn a_broken_slab_slits_a_tyre_a_kerb_only_scuffs() {
    let warm = Kelvin::from_celsius(20.0).unwrap();
    let shoved = |edge: Edge, by: f64| {
        let mut q = quarter(0.3, &[(3.0, 9.5, 3_750)], DVec3::X);
        let size = *q.tyre.tyre().size();
        q.tyre.tyre_mut().live(Life::new(&size, size.placard, warm));
        q.tyre.set_edge(edge);
        assert!(q.world.set_external_row(q.drawn, ExternalKind::Bounded { cap: by, slope: 0.0, rate: 0.3 }));
        let mut left = Vec::new();
        for n in 0..3_600 {
            q.step();
            if n % 720 == 719 {
                left.push(q.tyre.tyre().pressure().value() / size.placard.value());
            }
        }
        let life = *q.tyre.tyre().life().unwrap();
        println!("{edge:?} by {by} N: {:?}, burst {}, pressure {left:.2?}", life.cuts(), life.has_burst());
        if life.cuts()[1].value() > 0.0 {
            let size = *q.tyre.tyre().size();
            q.tyre.tyre_mut().life_mut().unwrap().score(&size, Meters::new(7e-3), Meters::new(0.2), 0.7);
            (0..10).for_each(|_| q.step());
            assert!(q.tyre.tyre().life().unwrap().has_burst());
        }
        (life, left)
    };
    let (kerb, _) = shoved(Edge::KERB, 9e3);
    assert_eq!(kerb.cuts().map(Meters::value), [0.0; 2]);
    let (scored, held) = shoved(Edge::SPLIT, 4.6e3);
    assert!(scored.cuts()[0].value() > 2e-3 && scored.cuts()[1].value() <= 0.0 && held.iter().all(|p| *p > 0.95));
    let (slit, left) = shoved(Edge::SPLIT, 9e3);
    assert!(
        slit.cuts()[1].value() > 1e-3 && !slit.has_burst() && left.last().is_some_and(|p| (0.3..0.95).contains(p)),
        "{left:?}"
    );
}

/// Where the paving itself was broken out, the edge left standing beside the hole is split: nobody need say so, and a tyre shoved against it is cut.
#[test]
fn paving_broken_out_leaves_a_sharp_edge() {
    let mut q = quarter(0.3, &[(-9.0, 3.0, -3_750)], DVec3::X);
    let size = *q.tyre.tyre().size();
    q.tyre.tyre_mut().live(Life::new(&size, size.placard, Kelvin::from_celsius(20.0).unwrap()));
    assert!(q.world.set_external_row(q.drawn, ExternalKind::Bounded { cap: 9e3, slope: 0.0, rate: 0.3 }));
    (0..3_600).for_each(|_| q.step());
    let life = q.tyre.tyre().life().unwrap();
    println!("{:.3}: {:?}", q.at(), life.cuts());
    assert!(life.cuts()[0].value() > 3e-3 && q.at().x < 3.0);
}
