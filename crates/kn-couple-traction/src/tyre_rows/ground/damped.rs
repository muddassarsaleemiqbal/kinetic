//! A tractor's drive tyre rolling on loam with nothing but its own carcass to damp it (`kn_tyre::size::Class::
//! radial_damping_ratio`, Wong 2008, Table 1.9): it settles where Wong's modes put it and leaves the rut that depth
//! makes, however it bounced on the way.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, ExternalKind, JointDesc, JointKind, MassProperties, Material, Pose, RowSide};
use kn_physics::{Settings, Shape, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_contact::slip_sinkage;
use kn_terrain_soil::{SoilKind, wetted};
use kn_terrain_world::{CellPos, MacroMap, Strata, UNIT};
use kn_tyre::size::{Designation, Generated};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, Pascals, Seconds};

use super::GroundTyre;

/// The load on the tyre, newtons: a tractor's rear tyre's share of its weight (about 30 kN on each 650/65R38 of a
/// 10 t tractor), as a mass hung on the wheel's fork.
const LOAD: f64 = 30_000.0;
/// The wheel's mass, kg: its rim, centre and tyre, and its liquid ballast.
const WHEEL: f64 = 950.0;
/// The speed it is drawn at, m/s: a plough's.
const SPEED: f64 = 2.5;
/// Let down over `x = 0` and drawn at [`SPEED`].
const DRAWN: (f64, f64) = (0.0, SPEED);

fn body(w: &mut World, mass: f64, pose: Pose) -> BodyId {
    let shape = Shape::cuboid(DVec3::new(1.8, 1.8, 0.6));
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [KilogramMetersSquared::new(0.3 * mass); 3],
        volume: shape.volume(),
    };
    let id = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).unwrap();
    w.set_group(id, 1);
    id
}

/// The tyre of size `650/65R38 157D` at its placard pressure under [`LOAD`], its fork sliding up and down a sled drawn
/// along `x` at [`SPEED`] over flat loam with no damper of its own, let down by a hand easing off over the first
/// second. Returns the tyre and its sinkage, from its centre's height and its carcass's deflection under the load, at
/// each step.
fn rolled(steps: u32) -> (GroundTyre, Vec<f64>) {
    let (tyre, sunk, _) = rolled_over("650/65R38 157D", LOAD, steps, Vec::new());
    (tyre, sunk)
}

/// [`rolled`] for the tyre `name` under `load`, over the loam with `edits` made to it first; and its load at each step.
fn rolled_over(name: &str, load: f64, steps: u32, edits: Vec<Commit>) -> (GroundTyre, Vec<f64>, Vec<f64>) {
    let (tyre, sunk, loads, _) = rolled_on((&[(SoilKind::Loam, 125_000)], WHEEL, DRAWN), name, load, steps, edits);
    (tyre, sunk, loads)
}

/// [`rolled_on`]'s tyre and the ground it leaves.
fn drawn_over(
    on: (&[(SoilKind, i64)], f64, (f64, f64)),
    name: &str,
    load: f64,
    steps: u32,
    edits: Vec<Commit>,
) -> (GroundTyre, Terrain) {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(on.0)));
    let _ = terrain.step(edits, &Weather::default(), Seconds::new(Settings::default().step.value()));
    let (tyre, ..) = drawn((&mut terrain, on.1, on.2), name, load, steps);
    (tyre, terrain)
}

/// [`rolled_over`] on `soil`, its layers from the top each so many 40 µm units thick, its wheel of `wheel` kg, let down
/// at `from` m along `x` and drawn at `speed`; and its compaction resistance at each step.
fn rolled_on(
    (soil, wheel, (from, speed)): (&[(SoilKind, i64)], f64, (f64, f64)),
    name: &str,
    load: f64,
    steps: u32,
    edits: Vec<Commit>,
) -> (GroundTyre, Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(soil)));
    let _ = terrain.step(edits, &Weather::default(), Seconds::new(Settings::default().step.value()));
    drawn((&mut terrain, wheel, (from, speed)), name, load, steps)
}

/// [`rolled_on`] on `terrain` as it lies.
fn drawn(
    (terrain, wheel, (from, speed)): (&mut Terrain, f64, (f64, f64)),
    name: &str,
    load: f64,
    steps: u32,
) -> (GroundTyre, Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut w = World::new(Settings::default());
    let size = Generated::from(&Designation::parse(name).unwrap(), None).unwrap();
    let pressure = size.placard;
    let free = size.free.value();
    let centre = DVec3::new(from, free, 0.5);
    let at = Pose { position: centre, ..Pose::IDENTITY };
    let base = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::IDENTITY)).unwrap();
    w.set_group(base, 1);
    let g = -w.settings().gravity.y;
    let fork_mass = load / g - wheel;
    let (sled, fork, wheel) = (body(&mut w, 10.0, at), body(&mut w, fork_mass, at), body(&mut w, wheel, at));
    let joint = |kind, axis| JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, axis);
    let slide = JointKind::Slider { limits: None };
    w.add_joint(base, sled, &JointDesc { anchor_parent: centre, ..joint(slide, DVec3::X) }).unwrap();
    w.add_joint(sled, fork, &joint(slide, DVec3::Y)).unwrap();
    let hub = w.add_joint(fork, wheel, &joint(JointKind::Hinge { limits: None }, DVec3::Z)).unwrap();
    let mut tyre = GroundTyre::new(&mut w, (wheel, hub, 1), DVec3::Z, size, pressure).unwrap();
    let side = [RowSide::Body { body: sled, force: DVec3::X, point: centre, moment: DVec3::ZERO }];
    w.add_external_row(&side, ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate: speed }).unwrap();
    let (mut sunk, mut loads, mut drags) = (Vec::new(), Vec::new(), Vec::new());
    for k in 0..steps {
        let ramp = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (f64::from(k) / 240.0).min(1.0));
        let on = w.pose(fork).unwrap().position;
        w.apply_force(fork, DVec3::Y * (1.0 - ramp) * load, on);
        assert!(tyre.prepare(&mut w, terrain.world()));
        w.step();
        tyre.finish(&w);
        let commits = tyre.commits(&w, terrain.world());
        let carcass = size.spring.deflection(tyre.tyre().load(), pressure);
        sunk.push(free - carcass.value() - w.pose(wheel).unwrap().position.y);
        loads.push(tyre.tyre().load().value());
        drags.push(tyre.compaction(&w).unwrap().value().abs());
        let _ = terrain.step(commits, &Weather::default(), Seconds::new(w.settings().step.value()));
    }
    (tyre, sunk, loads, drags)
}

/// Rolling on its own damping, the tyre sinks to the depth Wong's modes give for its load (Wong 2008, §2.5.2: the
/// rigid wheel's `z = (3 W / ((3 − n) b k √(2 r₀)))^(2 / (2n + 1))`, eq. 2.54, where the loam carries less than its
/// ground pressure `p_g` there, else the elastic mode's `z₀ = (p_g / k)^(1 / n)`), within TY-06's 3 %, and once there
/// digs no deeper: its sinkage over its fourth second within 0.1 mm (two and a half of the ground's 40 µm units) of its
/// third's.
#[test]
fn a_damped_tractor_tyre_settles_at_wongs_sinkage_and_digs_no_deeper() {
    let (tyre, sunk) = rolled(960);
    let mean = |from: usize, to: usize| sunk.get(from..to).unwrap().iter().sum::<f64>() / 240.0;
    let (third, fourth) = (mean(480, 720), mean(720, 960));
    let size = tyre.tyre().size();
    let (r, b) = (size.free.value(), size.tread.value());
    let law = wetted(SoilKind::Loam, 0.0);
    let k = law.modulus(Meters::new(b));
    let rigid = libm::pow(3.0 * LOAD / ((3.0 - law.n) * b * k * libm::sqrt(2.0 * r)), 2.0 / (2.0 * law.n + 1.0));
    let ground = super::support::soft(size, size.placard).ground.value();
    let want = if law.pressure(Meters::new(b), Meters::new(rigid)).value() < ground {
        rigid
    } else {
        libm::pow(ground / k, 1.0 / law.n)
    };
    assert!((fourth - want).abs() < 0.03 * want, "sank {fourth} against {want}");
    assert!((fourth - third).abs() < 1e-4, "sank {third} in its third second and {fourth} in its fourth");
}

/// A tractor's front tyre, a 540/65R28 under 17 kN, rolls at a plough's speed onto ground a plough has cut: from x = 4
/// m the outer half of its tread runs over a furrow 0.1 m deep. It rides on the ground beside it as it did before,
/// carrying its own load and sinking no deeper than on its half tread, Bekker's rigid wheel of half its width (Wong
/// 2008, eq. 2.54) or its elastic mode's depth, the deeper. Scene C4's front tyre dug itself in and the tractor reared
/// (#141).
#[test]
fn a_front_tyre_rolls_on_beside_a_furrow_it_meets() {
    let edits: Vec<Commit> = (32..=72)
        .flat_map(|x| (4..=7).map(move |z| CellPos::new(x, z)))
        .zip(0u32..)
        .map(|(cell, sub)| Commit { body: 9, sub, edit: Edit::Bank { cell, units: -2500 } })
        .collect();
    let load = 17_000.0;
    let (tyre, sunk, loads) = rolled_over("540/65R28 142D", load, 960, edits);
    let most = loads.get(240..).unwrap().iter().copied().fold(0.0, f64::max);
    let deepest = sunk.iter().copied().fold(0.0, f64::max);
    let size = tyre.tyre().size();
    let (r, b) = (size.free.value(), size.tread.value());
    let law = wetted(SoilKind::Loam, 0.0);
    let half = 0.5 * b;
    let rigid = libm::pow(
        3.0 * load / ((3.0 - law.n) * half * law.modulus(Meters::new(half)) * libm::sqrt(2.0 * r)),
        2.0 / (2.0 * law.n + 1.0),
    );
    let ground = super::support::soft(size, size.placard).ground.value();
    let elastic = libm::pow(ground / law.modulus(Meters::new(b)), 1.0 / law.n);
    eprintln!("deepest {deepest} m (half tread {rigid}, elastic {elastic}); most load {most} N");
    assert!(most < 2.0 * load, "carried {most} N");
    assert!(deepest < 1.03 * rigid.max(elastic), "sank {deepest} m");
}

/// A light truck's tyre, an LT265/75R16 under a quarter of a 2.2 t pickup's weight, rolled at a plough's speed over dry
/// sand, sinks to the depth Wong's modes give for its load, as the tractor's tyre does on loam (Wong 2008, eq. 2.54, or
/// its elastic mode's depth where the sand carries its ground pressure first) and as deep again as its skid digs it, for
/// the sand drags on it (Lyasko 2010, `terrain.md` §3.3), within 3 %, and carries its load there.
/// It fell 7 m through the sand, carrying nothing: its tread's outer lanes read ground its rut never reached, the sand's
/// capacity was read at the surface however deep it stood, and its rut's memory stopped at that capacity, so the
/// ground's virgin datum followed it down (C1, `docs/decisions.md` §484).
#[test]
fn a_light_truck_tyre_settles_in_sand_at_wongs_sinkage() {
    let load = 5_400.0;
    let (tyre, sunk, loads, _) =
        rolled_on((&[(SoilKind::Sand, 125_000)], 45.0, DRAWN), "LT265/75R16 123S", load, 960, Vec::new());
    let mean = |v: &[f64]| v.get(720..960).unwrap().iter().sum::<f64>() / 240.0;
    let (fourth, carried) = (mean(&sunk), mean(&loads));
    let size = tyre.tyre().size();
    let (r, b) = (size.free.value(), size.tread.value());
    let law = wetted(SoilKind::Sand, 0.0);
    let k = law.modulus(Meters::new(b));
    let rigid = libm::pow(3.0 * load / ((3.0 - law.n) * b * k * libm::sqrt(2.0 * r)), 2.0 / (2.0 * law.n + 1.0));
    let ground = super::support::soft(size, size.placard).ground.value();
    let want = if law.pressure(Meters::new(b), Meters::new(rigid)).value() < ground {
        rigid
    } else {
        libm::pow(ground / k, 1.0 / law.n)
    };
    let skid = tyre.tyre().slip_speed().value() / SPEED;
    let want = want + slip_sinkage(Meters::new(want), skid, 0.4, Meters::new(r)).value();
    eprintln!("skids {skid}, sank {fourth} m against {want} m, carrying {carried} N");
    assert!((carried - load).abs() < 0.03 * load, "carried {carried} N");
    assert!((fourth - want).abs() < 0.03 * want, "sank {fourth} against {want}");
}

/// The same light truck's tyre rolled over 15 cm of snow lying on loam presses the snow out from under it and stands
/// in the loam at the depth where the two layers carry its load: each bears on the arc of the rim that lies in it,
/// Bekker's rigid wheel (Wong 2008, eq. 2.54) laid over the layers, the loam met from its own top (Wong 2008, §2.4),
/// within 3 %; and it pays the work of pressing each layer (Bekker 1956; Wong 2008, eq. 2.49) and of its lugs' dents, within 5 %. Read
/// through the loam's law from the snow's surface, the ground ahead held C1's pickups back as a wall of loam
/// (`docs/decisions.md` §518).
#[test]
fn a_light_truck_tyre_rolls_through_snow_onto_the_loam_under_it() {
    let (load, snow) = (5_400.0, 0.15);
    let layers = [(SoilKind::Snow, 3_750), (SoilKind::Loam, 125_000)];
    let (tyre, sunk, loads, drags) = rolled_on((&layers, 45.0, DRAWN), "LT265/75R16 123S", load, 960, Vec::new());
    let mean = |v: &[f64]| v.get(720..960).unwrap().iter().sum::<f64>() / 240.0;
    let (fourth, carried, drag) = (mean(&sunk), mean(&loads), mean(&drags));
    let size = tyre.tyre().size();
    let (r, b) = (size.free.value(), size.tread.value());
    let (top, under) = (wetted(SoilKind::Snow, 0.0), wetted(SoilKind::Loam, 0.0));
    let (k1, k2) = (top.modulus(Meters::new(b)), under.modulus(Meters::new(b)));
    let carries = |z: f64| {
        let (whole, inner) = (libm::sqrt(2.0 * r * z), libm::sqrt(2.0 * r * (z - snow)));
        let snowy = (whole - inner) * (3.0 - top.n) / 3.0 * k1 * libm::pow(snow, top.n);
        b * (snowy + inner * (3.0 - under.n) / 3.0 * k2 * libm::pow(z - snow, under.n))
    };
    let (mut lo, mut hi) = (snow, snow + 0.2);
    for _ in 0..60 {
        let z = 0.5 * (lo + hi);
        if carries(z) < load { lo = z } else { hi = z }
    }
    let work = |k: f64, n: f64, z: f64| b * k * libm::pow(z, n + 1.0) / (n + 1.0);
    let bears = under.pressure(Meters::new(b), Meters::new(lo - snow));
    let dents = b * tyre.lugs().unwrap().work(&under, Meters::new(0.0), bears);
    let resist = work(k1, top.n, snow) + work(k2, under.n, lo - snow) + dents;
    eprintln!("sank {fourth} m against {lo} m, carrying {carried} N, drag {drag} N against {resist} N");
    assert!((carried - load).abs() < 0.03 * load, "carried {carried} N");
    assert!((fourth - lo).abs() < 0.03 * lo, "sank {fourth} against {lo}");
    assert!((drag - resist).abs() < 0.05 * resist, "drag {drag} N against {resist} N");
}

/// Let down on dense gravel and left standing, its middle in the front half of a cell so that the ground a quarter of
/// its short patch behind is the next cell's, the light truck's tyre rests where the gravel under it carries its load
/// as Bekker's rigid wheel (Wong 2008, eq. 2.54), no more than a tenth deeper: standing, it keeps the deepest its ride
/// on the way down pressed. It read its floor off the cell behind, which its patch
/// never pressed, carried nothing and fell through 30 cm of gravel (`docs/decisions.md` §518).
#[test]
fn a_light_truck_tyre_let_down_on_gravel_stands_on_it() {
    let load = 5_400.0;
    let gravel = [(SoilKind::Gravel, 7_500), (SoilKind::Loam, 125_000)];
    let (tyre, sunk, loads, _) = rolled_on((&gravel, 45.0, (0.01, 0.0)), "LT265/75R16 123S", load, 720, Vec::new());
    let mean = |v: &[f64]| v.get(480..720).unwrap().iter().sum::<f64>() / 240.0;
    let (depth, carried) = (mean(&sunk), mean(&loads));
    let size = tyre.tyre().size();
    let (r, b) = (size.free.value(), size.tread.value());
    let law = wetted(SoilKind::Gravel, 0.0);
    let k = law.modulus(Meters::new(b));
    let rigid = libm::pow(3.0 * load / ((3.0 - law.n) * b * k * libm::sqrt(2.0 * r)), 2.0 / (2.0 * law.n + 1.0));
    eprintln!("stands {depth} m deep against {rigid} m, carrying {carried} N");
    assert!((carried - load).abs() < 0.03 * load, "carried {carried} N");
    assert!(depth > 0.97 * rigid && depth < 1.1 * rigid, "stands {depth} m deep against {rigid}");
}

/// Drawn at 1 m/s from loose gravel onto the same gravel rolled at 700 kPa, its surface as high, the light truck's tyre
/// climbs out of its rut onto it. The gravel before the edge is pressed no deeper than its rut in the open, Bekker's rigid
/// wheel (Wong 2008, eq. 2.54), by more than a tenth; the rolled gravel crumbles less than that at its edge, and a metre
/// on, having carried more than the tyre's own ground pressure, it takes no more than a tenth of that rut. The tyre took the step in the
/// ground's memory for a slope of 26° and pressed the edge 26 cm down (`docs/decisions.md` §661).
#[test]
fn a_light_truck_tyre_rolls_from_loose_gravel_onto_rolled() {
    let (load, edge, rolled) = (5_400.0, 24, Pascals::new(700e3));
    let gravel = [(SoilKind::Gravel, 12_500), (SoilKind::Clay, 25_000)];
    let press = |(sub, cell): (u32, CellPos)| {
        let edit = Edit::Press { cell, floor: 0, pressure: rolled, berms: [cell; 2], right: 0 };
        Commit { body: 9, sub, edit }
    };
    let cells = (edge..edge + 32).flat_map(|x| (-2..10).map(move |z| CellPos::new(x, z)));
    let edits: Vec<Commit> = (0u32..).zip(cells).map(press).collect();
    let (tyre, terrain) = drawn_over((&gravel, 45.0, (0.5, 1.0)), "LT265/75R16 123S", load, 1200, edits);
    let size = tyre.tyre().size();
    let (r, b) = (size.free.value(), size.tread.value());
    let law = wetted(SoilKind::Gravel, 0.0);
    let k = law.modulus(Meters::new(b));
    let rigid = libm::pow(3.0 * load / ((3.0 - law.n) * b * k * libm::sqrt(2.0 * r)), 2.0 / (2.0 * law.n + 1.0));
    let deepest = |from: i64, to: i64| {
        let units = |x: i64| -i32::try_from(terrain.world().solid_units(CellPos::new(x, 4))).unwrap();
        (from..to).map(units).max().map_or(0.0, f64::from) * UNIT.value()
    };
    let (open, before) = (deepest(14, 20), deepest(20, edge));
    let (first, on) = (deepest(edge, edge + 1), deepest(edge + 8, edge + 14));
    eprintln!("ruts {open} m in the open against {rigid} m, {before} m before the edge, {first} m at it, {on} m on");
    assert!((open - rigid).abs() < 0.1 * rigid, "{open} m against {rigid}");
    assert!(before < 1.1 * rigid && first < rigid, "{before} m before the edge, {first} m at it");
    assert!(on < 0.1 * rigid, "{on} m a metre on");
}
