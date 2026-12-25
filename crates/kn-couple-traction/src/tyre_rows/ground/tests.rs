//! TY-06 (`tyres.md` §7): a light-truck tyre rolling on loam, at its placard pressure and aired down, against Wong's
//! rigid and elastic modes (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.5.2).

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Compliance, ExternalKind, JointDesc, JointKind, MassProperties, Material, Pose, RowSide,
    Settings, Shape, World,
};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Bekker, SoilKind, TICK, packed_sinkage, wetted};
use kn_terrain_world::{CellPos, MacroMap, Strata};
use kn_tyre::patch::half_length;
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, NewtonSecondsPerMeter, Pascals, Seconds,
};

use super::GroundTyre;

/// The load the tyre carries, newtons: a quarter of its rated load.
pub(super) const LOAD: f64 = 3800.0;
/// The speed it is drawn at, m/s.
const SPEED: f64 = 1.0;
/// The fork's and the wheel's masses, kg.
const FORK: f64 = 20.0;
const WHEEL: f64 = 20.0;

fn body(w: &mut World, mass: f64, pose: Pose) -> BodyId {
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [KilogramMetersSquared::new(0.6 * mass / 20.0); 3],
        volume: shape.volume(),
    };
    let id = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).unwrap();
    w.set_group(id, 1);
    id
}

/// The tyre of size `LT265/75R16 123S` at `bar` gauge on a wheel hinged to a fork that slides up and down a sled, which
/// slides along `x` on a fixed base, drawn at [`SPEED`] by a row as stiff as an ideal drive, over flat loam. The load
/// is ramped onto the fork by a half cosine over the first second, so the tyre comes to its depth without the overshoot
/// a sudden load would press into rigid-plastic soil. Returns the tyre's mean sinkage, from its centre's height and its
/// carcass's deflection under its load, and its compaction resistance's mean force, over the last quarter second.
fn rolled(bar: f64, steps: u32) -> (f64, f64, GroundTyre) {
    let (sunk, drag, tyre, _) = rolled_on(bar, steps, Vec::new());
    (sunk, drag, tyre)
}

/// [`rolled`] over the loam with `edits` made to it first, and the most load the tyre carried once its load was on.
fn rolled_on(bar: f64, steps: u32, edits: Vec<Commit>) -> (f64, f64, GroundTyre, f64) {
    let (sunk, drag, tyre, most, _) = rolled_out(bar, steps, edits);
    (sunk, drag, tyre, most)
}

/// [`rolled_on`], and the ticks of soil left lying loose.
fn rolled_out(bar: f64, steps: u32, edits: Vec<Commit>) -> (f64, f64, GroundTyre, f64, u64) {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    laid_over(bar, steps, (&mut terrain, edits))
}

/// [`rolled_out`] over `terrain` with `edits` made to it first.
fn laid_over(bar: f64, steps: u32, (terrain, edits): (&mut Terrain, Vec<Commit>)) -> (f64, f64, GroundTyre, f64, u64) {
    let step = Settings::default().step.value();
    let _ = terrain.step(edits, &Weather::default(), Seconds::new(step));
    rolled_over(bar, steps, terrain)
}

/// [`rolled_out`] over `terrain`, flat at height 0.
pub(super) fn rolled_over(bar: f64, steps: u32, terrain: &mut Terrain) -> (f64, f64, GroundTyre, f64, u64) {
    drawn(bar, (SPEED, None, false), steps, terrain)
}

/// [`rolled_over`], drawn at `speed`, its wheel turned by an engine at `turning` rad/s forward from when its load is on, and read
/// from afar (`super::far`) where `far`.
pub(super) fn drawn(
    bar: f64,
    how: (f64, Option<f64>, bool),
    steps: u32,
    terrain: &mut Terrain,
) -> (f64, f64, GroundTyre, f64, u64) {
    leaning(bar, how, 0.0, steps, terrain)
}

/// [`drawn`], leaning by `lean` rad toward `-z`.
fn leaning(
    bar: f64,
    how: (f64, Option<f64>, bool),
    lean: f64,
    steps: u32,
    terrain: &mut Terrain,
) -> (f64, f64, GroundTyre, f64, u64) {
    let step = |_: &World, _: &GroundTyre, terrain: &mut Terrain, commits| {
        let _ = terrain.step(commits, &Weather::default(), Settings::default().step);
    };
    stepped(bar, how, (lean, steps), terrain, step)
}

/// [`leaning`], the ground's step made by `each` from the world, the tyre and its commits.
pub(super) fn stepped(
    bar: f64,
    (speed, turning, far): (f64, Option<f64>, bool),
    (lean, steps): (f64, u32),
    terrain: &mut Terrain,
    mut each: impl FnMut(&World, &GroundTyre, &mut Terrain, Vec<Commit>),
) -> (f64, f64, GroundTyre, f64, u64) {
    let mut w = World::new(Settings::default());
    let size = Generated::from(&Designation::parse("LT265/75R16 123S").unwrap(), None).unwrap();
    let pressure = Pascals::from_bar(bar);
    let free = size.free.value();
    let centre = DVec3::new(0.0, free, 0.5);
    let at = Pose { position: centre, ..Pose::IDENTITY };
    let base = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::IDENTITY)).unwrap();
    w.set_group(base, 1);
    let (sled, fork, wheel) = (body(&mut w, 10.0, at), body(&mut w, FORK, at), body(&mut w, WHEEL, at));
    let joint = |kind, axis| JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, axis);
    let slide = JointKind::Slider { limits: None };
    w.add_joint(base, sled, &JointDesc { anchor_parent: centre, ..joint(slide, DVec3::X) }).unwrap();
    // A damper on the fork's slide, 0.3 of critical on the tyre's spring (a suspension's, Gillespie, *Fundamentals of
    // Vehicle Dynamics*, 1992, ch. 5), so the load settles: the tyre itself has no radial damping.
    let mass = LOAD / 9.806_65;
    let k = size.spring.stiffness(pressure);
    let damper = Compliance {
        linear_damping: NewtonSecondsPerMeter::new(2.0 * 0.3 * libm::sqrt(k * mass)),
        ..Compliance::default()
    };
    w.add_joint(sled, fork, &joint(slide, DVec3::Y).with_compliance(damper)).unwrap();
    let axle = DQuat::from_rotation_x(-lean) * DVec3::Z;
    let hub = w.add_joint(fork, wheel, &joint(JointKind::Hinge { limits: None }, axle)).unwrap();
    let mut tyre = GroundTyre::new(&mut w, (wheel, hub, 1), axle, size, pressure).unwrap();
    let side = [RowSide::Body { body: sled, force: DVec3::X, point: centre, moment: DVec3::ZERO }];
    w.add_external_row(&side, ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate: speed }).unwrap();
    let idle = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
    let engine = w.add_external_row(&[RowSide::Joint { joint: hub, j: DVec3::X }], idle).unwrap();
    let weight = (FORK + WHEEL) * -w.settings().gravity.y;
    let (mut sunk, mut drag, mut n, mut most) = (0.0, 0.0, 0.0, 0.0_f64);
    for k in 0..steps {
        let ramp = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (f64::from(k) / 240.0).min(1.0));
        let on = w.pose(fork).unwrap().position;
        w.apply_force(fork, DVec3::Y * -(ramp * LOAD - weight).max(0.0), on);
        if let Some(rate) = turning.filter(|_| k == 240) {
            assert!(w.set_external_row(engine, ExternalKind::Bounded { cap: 1e5, slope: 0.0, rate: -rate }));
        }
        let stands =
            if far { tyre.prepare_far(&mut w, terrain.world()) } else { tyre.prepare(&mut w, terrain.world()) };
        assert!(stands);
        w.step();
        tyre.finish(&w);
        let commits = tyre.commits(&w, terrain.world());
        if k >= 240 {
            most = most.max(tyre.tyre().load().value());
        }
        if k >= steps - 60 {
            let load = tyre.tyre().load();
            let carcass = size.spring.deflection(load, pressure).value();
            sunk += free - carcass - w.pose(wheel).unwrap().position.y;
            drag += tyre.compaction(&w).unwrap().value().abs();
            n += 1.0;
        }
        each(&w, &tyre, terrain, commits);
    }
    let cells = (-8..=48).flat_map(|x| (-8..=16).map(move |z| CellPos::new(x, z)));
    let loose = cells.map(|c| terrain.world().loose_ticks(c).iter().map(|&n| u64::from(n)).sum::<u64>()).sum();
    (sunk / n, drag / n, tyre, most, loose)
}

/// Bekker's compaction resistance of the tread `b` at sinkage `z` in dry loam: `b k z^(n+1) / (n + 1)` (Bekker 1956;
/// Wong 2008, eq. 2.49).
fn compaction(b: f64, z: f64) -> f64 {
    let law = wetted(SoilKind::Loam, 0.0);
    b * law.modulus(Meters::new(b)) * libm::pow(z, law.n + 1.0) / (law.n + 1.0)
}

/// What the lugs of `tyre` add to that in fresh dry loam, pressing it at `pressure`: [`kn_tyre::soft::Lugs`], which its own test holds to a hand sum.
fn dents(tyre: &GroundTyre, pressure: Pascals) -> f64 {
    let lugs = tyre.lugs().unwrap();
    lugs.tread.value() * lugs.work(&wetted(SoilKind::Loam, 0.0), Meters::new(0.0), pressure)
}

/// At its 3.5 bar placard pressure the tyre is stiffer than the loam (`p_g` 387 kPa past the loam's pressure at its
/// sinkage) and sinks round, as Bekker's rigid wheel of its free radius: to `z = (3 W / ((3 − n) b k √(2 r₀)))^(2 / (2n
/// + 1))` (Wong 2008, eq. 2.54), within TY-06's 3 %, and meets the compaction resistance at that depth and its lugs' dents, within 2 %.
#[test]
fn ty06_at_its_placard_pressure_a_tyre_sinks_in_loam_as_a_rigid_wheel() {
    let (sunk, drag, tyre) = rolled(3.5, 720);
    let size = tyre.tyre().size();
    let (r, b) = (size.free.value(), size.tread.value());
    let law = wetted(SoilKind::Loam, 0.0);
    let k = law.modulus(Meters::new(b));
    let load = tyre.tyre().load().value();
    let want = libm::pow(3.0 * load / ((3.0 - law.n) * b * k * libm::sqrt(2.0 * r)), 2.0 / (2.0 * law.n + 1.0));
    assert!((load - LOAD).abs() < 0.02 * LOAD, "carries {load}");
    let pressure = law.pressure(Meters::new(b), Meters::new(want)).value();
    assert!(pressure < 3.5e5, "not in the rigid mode: {pressure} Pa at {want} m");
    assert!((sunk - want).abs() < 0.03 * want, "sank {sunk} against {want}");
    let resist = compaction(b, sunk) + dents(&tyre, law.pressure(Meters::new(b), Meters::new(sunk)));
    assert!((drag - resist).abs() < 0.02 * resist, "compaction {drag} against {resist}");
    // The ground ahead of it stands over its rut's floor by as much, which its tread wraps.
    let climb = tyre.found.unwrap().plane.road.soil.unwrap().climb.value();
    assert!((climb - sunk).abs() < 0.03 * sunk, "climbs {climb}, sunk {sunk}");
}

/// Aired down to 0.8 bar the tyre is softer than the loam: it flattens on it at its ground pressure `p_g` and sinks to
/// `z₀ = (p_g / k)^(1 / n)` whatever its load (Wong 2008, §2.5.2, the elastic mode), within TY-06's 3 %, shallower
/// than at its placard pressure, and its compaction resistance at that depth falls with it, within 2 % (airing down
/// rescues a vehicle from soft ground, `tyres.md` §5.2 item 1).
#[test]
fn ty06_aired_down_a_tyre_flattens_on_loam_and_sinks_less() {
    let (sunk, drag, tyre) = rolled(0.8, 720);
    let size = tyre.tyre().size();
    let b = size.tread.value();
    let law = wetted(SoilKind::Loam, 0.0);
    let ground = super::support::soft(size, Pascals::from_bar(0.8)).ground.value();
    let want = libm::pow(ground / law.modulus(Meters::new(b)), 1.0 / law.n);
    assert!((sunk - want).abs() < 0.03 * want, "sank {sunk} against {want}");
    let resist = compaction(b, sunk) + dents(&tyre, Pascals::new(ground));
    assert!((drag - resist).abs() < 0.02 * resist, "compaction {drag} against {resist}");
    let (placard, _, _) = rolled(3.5, 720);
    assert!(sunk < 0.9 * placard, "aired down it sank {sunk}, at its placard {placard}");
}

/// Bekker's rigid wheel of radius `r` and width `b` under `load` sinks in dry loam to `z = (3 W / ((3 − n) b k √(2
/// r)))^(2 / (2n + 1))` (Wong 2008, eq. 2.54).
fn rigid(load: f64, b: f64, r: f64) -> f64 {
    rigid_in(&wetted(SoilKind::Loam, 0.0), load, b, r)
}

/// [`rigid`] in ground of `law`.
fn rigid_in(law: &Bekker, load: f64, b: f64, r: f64) -> f64 {
    let k = law.modulus(Meters::new(b));
    libm::pow(3.0 * load / ((3.0 - law.n) * b * k * libm::sqrt(2.0 * r)), 2.0 / (2.0 * law.n + 1.0))
}

/// A tyre rolling along the edge of a furrow 0.11 m deep, half its tread over it (as a tractor's wheel runs beside the
/// last furrow), rides on the ground beside it: it sinks into that ground at least as deep as a rigid wheel of its
/// whole tread would and no deeper than one of half its tread, which is all the ground left under it (Wong 2008, eq.
/// 2.54, within TY-06's 3 %), and its load stays its own. A floor read at the furrow's bottom across the whole tread
/// dropped it in and pressed the ground beside the furrow down with it: in scene C4 a tractor's front tyre so dug a
/// pit 0.47 m deep and took a 2 MN blow.
#[test]
fn a_tyre_half_over_a_furrow_rides_on_the_ground_beside_it() {
    // Cells of 0.125 m: x from −0.25 m to 5.125 m, ahead of all its travel, and z from 0.5 m, its centre line, to
    // 1 m, past its tread's edge.
    let furrow: Vec<Commit> = (-2..=40)
        .flat_map(|x| (4..=7).map(move |z| CellPos::new(x, z)))
        .zip(0u32..)
        .map(|(cell, sub)| Commit { body: 9, sub, edit: Edit::Bank { cell, units: -2750 } })
        .collect();
    let (sunk, _, tyre, most) = rolled_on(3.5, 720, furrow);
    let size = tyre.tyre().size();
    let (r, b) = (size.free.value(), size.tread.value());
    let load = tyre.tyre().load().value();
    let (whole, half) = (rigid(load, b, r), rigid(load, 0.5 * b, r));
    eprintln!("sank {sunk} m: {whole} m on its whole tread, {half} m on half; carried {load} N, at most {most} N");
    assert!(sunk > 0.97 * whole && sunk < 1.03 * half, "sank {sunk} m: {whole} m on its whole tread, {half} on half");
    assert!(most < 1.5 * LOAD, "carried {most} N");
}

/// A tyre on ploughed land, loam broken 0.25 m deep and tilled (`kn_terrain::Edit::Till`), stands on the soil the plough
/// turned (`terrain.md` §3.7; issue #146): it sinks into it as Bekker's rigid wheel, no deeper than into loam as loose as that lay, a quarter as
/// stiff as its bank (Terzaghi 1955), and no less than into loam as dense as it leaves, a third to two thirds as stiff: three
/// times as deep as in fresh loam. It carries its load all the way, and pushes out of its rut what the lift does not take up by
/// packing under it. Lying in
/// the loose ledger, that soil carried nothing and the tyre fell to the furrow's floor.
#[test]
fn a_tyre_on_ploughed_land_stands_on_the_soil_the_plough_turned() {
    let mut field = moist_loam();
    let (sunk, _, tyre, most, pushed) = laid_over(3.5, 720, (&mut field, turned(true)));
    let size = tyre.tyre().size();
    let load = tyre.tyre().load().value();
    let ground = field.world();
    let left = ground.fill(CellPos::new(12, 4)).last().map(|l| l.density().value()).unwrap();
    let into = |density: f64| {
        let law = packed_sinkage(SoilKind::Loam, KilogramsPerCubicMeter::new(density), wetted(SoilKind::Loam, 0.0));
        rigid_in(&law, load, size.tread.value(), size.free.value())
    };
    eprintln!(
        "sank {sunk} m, {} in loam as loose as it lay, {} as dense as it leaves, {left} kg/m³",
        into(1_400.0),
        into(left)
    );
    assert!((load - LOAD).abs() < 0.1 * LOAD && most < 1.5 * LOAD, "carries {load}, at most {most}");
    assert!(sunk < 1.03 * into(1_400.0) && sunk > into(left), "sank {sunk}");
    // The rut's soil at its loose density, over the 3 m it rolled.
    let rut = sunk * size.tread.value() * 3.0 * 1_400.0 / TICK.value();
    let share = f64::from(u32::try_from(pushed).unwrap()) / rut;
    // What the lift does not take up by lying denser goes out to the sides.
    let out = 1.0 - 0.25 * (1.0 - 1_400.0 / left) / sunk;
    assert!((share - out).abs() < 0.15, "pushed {share} of the rut's soil out of it for {out}");
}

/// Moist loam, 0.35 of its pores full: near Proctor's optimum.
fn moist_loam() -> Terrain {
    Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])).with_moisture(89))
}

/// The edits that dig 0.25 m of loam from all the ground a tyre rolls over and lay as thick a lift of it back loose,
/// tilled after where `till`.
fn turned(till: bool) -> Vec<Commit> {
    let (dug, loam) = (6_250u32, SoilKind::Loam);
    let loose = 1_400;
    assert!((loam.params().loose_density.value() - f64::from(loose)).abs() < 1e-9);
    let each = |cell: CellPos| {
        let laid = [
            Edit::Bank { cell, units: -i32::try_from(dug).unwrap() },
            Edit::Deposit { cell, kind: loam, ticks: dug * loose },
        ];
        laid.into_iter().chain(till.then_some(Edit::Till { cell }))
    };
    (-8..=44)
        .flat_map(|x| (-4..=11).flat_map(move |z| each(CellPos::new(x, z)).collect::<Vec<_>>()))
        .zip(0u32..)
        .map(|(edit, sub)| Commit { body: 9, sub, edit })
        .collect()
}

/// A tyre driven onto a lift of loose moist loam 0.25 m thick, spread and not tilled, stands on it as on ploughed land
/// (`terrain.md` §3.7): what it comes onto is ground from then on, denser where it has rolled than beside its track, and
/// it carries its load to the end. It used to fall through to the ground under the lift.
#[test]
fn a_tyre_packs_the_loose_lift_it_drives_onto() {
    let mut site = moist_loam();
    let (sunk, _, tyre, most, _) = laid_over(3.5, 720, (&mut site, turned(false)));
    let load = tyre.tyre().load().value();
    let world = site.world();
    let density = |z: i64| world.fill(CellPos::new(8, z)).last().map(|l| l.density().value());
    eprintln!("sank {sunk} m, at most {most} N; under it {:?}, beside it {:?}", density(4), density(8));
    assert!((load - LOAD).abs() < 0.1 * LOAD && most < 1.6 * LOAD, "carries {load}, at most {most}");
    assert!(sunk > 0.02 && sunk < 0.08, "sank {sunk}");
    assert!(density(4).unwrap() > 1.08 * 1_400.0, "{:?}", density(4));
    assert_eq!(density(8), None);
}

/// A slow tyre rolling through sticky clay, 0.75 of its pores full, packs its tread as it turns, `1 − e^(−n / 4)` in `n`
/// turns, and one in loam as wet stays clean (`tyres.md` §5.2 item 2).
#[test]
fn a_slow_tyre_in_sticky_clay_packs_its_tread() {
    let rolled = |kind: SoilKind| {
        let ground = MacroMap::flat(0, Strata::new(&[(kind, 125_000)])).with_moisture(191);
        let (_, _, tyre, ..) = laid_over(3.5, 720, (&mut Terrain::new(ground), Vec::new()));
        (tyre.tyre().mud().packed(), tyre.tyre().size().free.value())
    };
    let (packed, free) = rolled(SoilKind::Clay);
    // Some 3 m at 1 m/s, less what its first second took to come down and turn.
    let turns = -4.0 * libm::log(1.0 - packed);
    let whole = 3.0 / (core::f64::consts::TAU * free);
    eprintln!("packed {packed} in {turns} turns of {whole}");
    assert!(turns > 0.7 * whole && turns < 1.1 * whole, "{turns} of {whole}");
    assert_eq!(rolled(SoilKind::Loam).0, 0.0);
}

/// A light truck's tyre crosses a bog on its root mat, and where the mat is gone, a trench 0.25 m deep cut through it, it
/// goes down into the peat below (`terrain.md` §3.2).
#[test]
fn a_tyre_goes_through_a_torn_peat_mat() {
    let over = |cut: i32| {
        let ground = MacroMap::flat(0, Strata::new(&[(SoilKind::Peat, 50_000), (SoilKind::Clay, 75_000)]));
        let mut site = Terrain::new(ground.with_moisture(255));
        let cells = (-8..=44).flat_map(|x| (-4..=11).map(move |z| CellPos::new(x, z)));
        let bare = |(cell, sub)| Commit { body: 9, sub, edit: Edit::Bank { cell, units: -cut } };
        let (sunk, _, tyre, most, _) = laid_over(0.8, 720, (&mut site, cells.zip(0u32..).map(bare).collect()));
        eprintln!("cut {cut}: sank {sunk} m, carries {} N, at most {most}", tyre.tyre().load().value());
        sunk
    };
    let (mat, torn) = (over(0), over(6_250) - 0.25);
    assert!(mat > 0.0 && mat < 0.2 && torn > mat + 0.1, "{mat} on the mat, {torn} without it");
}

/// Held on the spot and turned at 2 m/s of tread, the tyre digs itself in: all the slip it has lowers it by 2.78
/// times what its load alone sinks it to (Baek et al. 2020, `terrain.md` §3.3), and no faster than 0.115 of its
/// tread's speed. Pulling at 1 m/s with a slip of 0.2 it goes a tenth of that depth deeper at most, for the ground under
/// it is new.
#[test]
fn a_spinning_tyre_digs_itself_in() {
    let loam = || Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    let radius = 0.4;
    let (stands, ..) = drawn(3.5, (0.0, None, false), 480, &mut loam());
    let (soon, ..) = drawn(3.5, (0.0, Some(2.0 / radius), false), 240 + 60, &mut loam());
    let (deep, _, tyre, ..) = drawn(3.5, (0.0, Some(2.0 / radius), false), 1_680, &mut loam());
    let size = *tyre.tyre().size();
    let hand = 3.78 * rigid(tyre.tyre().load().value(), size.tread.value(), size.free.value());
    let (rolls, ..) = drawn(3.5, (1.0, None, false), 720, &mut loam());
    let (pulls, ..) = drawn(3.5, (1.0, Some(1.25 / radius), false), 720, &mut loam());
    println!("stands {stands:.4} m deep, spinning {soon:.4} and then {deep:.4}; rolls {rolls:.4}, pulling {pulls:.4}");
    assert!((deep / hand - 1.0).abs() < 0.07, "{deep} m for {hand}");
    assert!(soon - stands < 0.115 * 2.0 * 0.25 && soon > 1.1 * stands, "{soon}");
    assert!(pulls > rolls && pulls < 1.12 * rolls, "{pulls} for {rolls}");
}

/// A rut pressed by a plane that stands on end, as beside a pit, has no cell lower than the wheel's own round reaches: a wheel of radius `r`
/// whose hub is `h` up comes down to `h − √(r² − x²)` over a cell `x` ahead of it (decisions §1053).
#[test]
fn a_wheel_presses_no_cell_lower_than_its_round() {
    let mut w = World::new(Settings::default());
    let size = Generated::from(&Designation::parse("LT265/75R16 123S").unwrap(), None).unwrap();
    let round = size.free.value();
    let hub = DVec3::new(0.0, round - 0.05, 0.5);
    let base = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let wheel = body(&mut w, WHEEL, Pose::at(hub));
    let joint = JointDesc::new(JointKind::Hinge { limits: None }, hub, DVec3::ZERO, DVec3::Z);
    let joint = w.add_joint(base, wheel, &joint).unwrap();
    let tyre = GroundTyre::new(&mut w, (wheel, joint, 1), DVec3::Z, size, Pascals::from_bar(3.5)).unwrap();
    // A wall five high for each along, falling away ahead.
    let cell = |x| CellPos::new(x, 4);
    let wall = |x: i32| -125_000 * x / 8;
    let press = |x: i32| Edit::Press {
        cell: cell(i64::from(x)),
        floor: i64::from(wall(x)),
        pressure: Pascals::new(2e5),
        berms: [cell(0); 2],
        right: 0,
    };
    for (x, edit) in (-1..=2).zip(tyre.under_it(&w, [1.0, 0.0, 0.0], (-1..=2).map(press).collect())) {
        let Edit::Press { floor, .. } = edit else { panic!("{edit:?}") };
        let off = 0.125 * (f64::from(x) + 0.5);
        let by_hand = (hub.y - libm::sqrt(round * round - off * off)).max(f64::from(wall(x)) * 4e-5);
        assert!(
            (f64::from(i32::try_from(floor).unwrap()) * 4e-5 - by_hand).abs() < 5e-5,
            "{floor} at {x}: {by_hand} m"
        );
    }
}

/// A wheel leaning 10° leaves a rut whose floor leans with it, by hand as far as two springs in a line share the lean: the
/// carcass's, `W / δ_c`, against the loam's at the depth pressed, `n k z^(n − 1) b l`. One that stands upright leaves it level.
#[test]
fn a_leaning_wheel_leaves_a_leaning_rut() {
    let floor = |lean: f64| {
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
        let (sunk, _, tyre, ..) = leaning(0.8, (SPEED, None, false), lean, 720, &mut terrain);
        // The cells under the tread's middle half metre back: 0.125 m apart across it, about the wheel's line z = 0.5.
        let height = |z| terrain.world().surface(CellPos::new(8, z));
        ((height(4) - height(3)) / 0.125, sunk, tyre)
    };
    let (level, ..) = floor(0.0);
    let (leans, sunk, tyre) = floor(10.0_f64.to_radians());
    let (size, law, load) = (tyre.tyre().size(), wetted(SoilKind::Loam, 0.0), tyre.tyre().load());
    let (b, carcass) = (size.tread, size.spring.deflection(load, Pascals::from_bar(0.8)));
    let length = 2.0 * half_length(size.free, carcass, size.construction).value();
    let soil = law.n * law.modulus(b) * libm::pow(sunk, law.n - 1.0) * b.value() * length;
    let hand = 10.0_f64.to_radians() * load.value() / carcass.value();
    let hand = hand / (load.value() / carcass.value() + soil);
    println!("{level} level, {leans} leaning against {hand} by hand, {sunk} m deep");
    assert!(level.abs() < 1e-3, "{level}");
    assert!((leans.abs() / hand - 1.0).abs() < 0.15, "{leans} against {hand}");
}

/// A tyre drawn off moist loam onto the lip of a lift of the same loam laid on it, rolled to near its greatest density, a
/// face that stands up to 14 cm over the ground beside it. It climbs the lip as it does a kerb: it digs no deeper before it
/// than its rut in the open, crumbles the lip no further than the ground beside it, leaves less than half that rut on the
/// lift, bears less than three times its load and ends with its load. It took the lip
/// for a slope of 30°, pressed the lift out from under itself, dug up to 26 cm down and bore eight times its load
/// (`docs/decisions.md` §943).
#[test]
fn a_tyre_climbs_the_lip_of_a_packed_lift() {
    // 5 and 15 cm of loam at 1,900 kg/m³ on a cell.
    for ticks in [2_375_000, 7_125_000] {
        let mut site = moist_loam();
        let cells: Vec<_> = (12..=44).flat_map(|x| (-8..=16).map(move |z| CellPos::new(x, z))).collect();
        let mut run = |edits: Vec<Edit>| {
            let laid = (0u32..).zip(edits).map(|(sub, edit)| Commit { body: 9, sub, edit }).collect();
            let _ = site.step(laid, &Weather::default(), Seconds::new(1.0 / 240.0));
        };
        let lay = |&cell: &CellPos| [Edit::Deposit { cell, kind: SoilKind::Loam, ticks }, Edit::Till { cell }];
        run(cells.iter().flat_map(lay).collect());
        for _ in 0..480 {
            let (pressure, sides) = (Pascals::new(600e3), [Meters::new(1.0); 2]);
            run(cells.iter().map(|&cell| Edit::Knead { cell, pressure, sides }).collect());
        }
        let height = |t: &Terrain, x| t.world().surface(CellPos::new(x, 4));
        let lip = height(&site, 20);
        let (_, _, tyre, most, _) = rolled_over(3.5, 960, &mut site);
        let lowest = |from: i64, to: i64| (from..to).map(|x| height(&site, x)).fold(f64::INFINITY, f64::min);
        let (open, before, edge, on) = (lowest(4, 9), lowest(9, 12), lowest(12, 16), lowest(16, 40));
        eprintln!(
            "lip {lip} m: at most {most} N, rut {open} m in the open, {before} m before it, {edge} m at it, {on} m on"
        );
        assert!(before > 1.1 * open && edge > 0.0, "{open} m, {before} m before the lip, {edge} m at it");
        assert!(on > lip + 0.5 * open, "{on} m on a lift {lip} m high");
        assert!(most < 3.0 * LOAD, "{most} N");
        let ends = tyre.tyre().load().value();
        assert!((ends - LOAD).abs() < 0.01 * LOAD, "ends with {ends} N");
    }
}

/// Makes `edits` to `site` in a step of its own.
fn run(site: &mut Terrain, edits: Vec<Edit>) {
    let laid = (0u32..).zip(edits).map(|(sub, edit)| Commit { body: 9, sub, edit }).collect();
    let _ = site.step(laid, &Weather::default(), Seconds::new(1.0 / 240.0));
}

/// Loam rolled as hard as a shaken drum presses, 1.8 MPa, holds back a tyre that comes to a step of 2 to 5 cm in it by less than a tenth of its load: it climbs
/// the step. Asked to press the step flat before it reached it, it was held back by more than its load (`docs/decisions.md` §1579).
#[test]
fn a_step_in_packed_soil_is_climbed_and_not_pressed_flat() {
    for units in [500, 875, 1250] {
        let mut site = moist_loam();
        let cells: Vec<_> = (-8..=44).flat_map(|x| (-8..=16).map(move |z| CellPos::new(x, z))).collect();
        let bank = cells.iter().filter(|c| c.x >= 12).map(|&cell| Edit::Bank { cell, units });
        run(&mut site, bank.collect());
        let press = |&cell: &CellPos| {
            let floor = site.world().solid_units(cell);
            Edit::Press { cell, floor, pressure: Pascals::new(1.8e6), berms: [cell; 2], right: 0 }
        };
        let pressed = cells.iter().map(press).collect();
        run(&mut site, pressed);
        let step = site.world().surface(CellPos::new(20, 4)) - site.world().surface(CellPos::new(8, 4));
        let mut held = 0.0_f64;
        let each = |world: &World, tyre: &GroundTyre, terrain: &mut Terrain, commits| {
            held = held.max(tyre.compaction(world).unwrap().value().abs());
            let _ = terrain.step(commits, &Weather::default(), Settings::default().step);
        };
        let (_, _, _, most, _) = stepped(0.4, (SPEED, None, false), (0.0, 960), &mut site, each);
        eprintln!("a step of {step} m: at most {most} N, held back by {held} N");
        assert!(held < 0.1 * LOAD, "held back by {held} N at {step} m");
    }
}
