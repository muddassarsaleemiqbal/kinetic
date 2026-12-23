//! A bucket driven through a bank cuts the volume its lip sweeps, carries all of it to the tick, and pours it back.
//!
//! A 1 m lip, its face at 60°, is driven at 0.5 m/s along +x for 2 m at 0.4 m under flat clay, held level and
//! square by rows (an ideal drive, as the plan's rigs before the machines of 1e have). By hand: it sweeps 16 × 8 cells
//! of 0.125 m, each 0.4 m (10,000 units of 40 µm) deep, and a unit of bank of whole density `ρ` weighs `ρ` ticks
//! (`terrain.md` §2.4), so it cuts `128 × 10,000 × ρ` ticks, less at most a unit a cell for the floating sum of a
//! cell's swept area.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, MassProperties, Material, Pose, RowSide, Settings, Shape, World,
};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Footing, Ledger, SoilKind, capacity};
use kn_terrain_tool::{Tool, cut, tip};
use kn_terrain_world::{CellPos, MacroMap, Strata};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, Meters, MetersPerSecond, Newtons, Pascals, PascalsPerMeter, Radians,
    Seconds, SquareMeters,
};
use kn_wear::Edge;

use super::Bucket;
use crate::{Teeth, Tooth};

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// Steps `terrain` with `commits` and gives `bucket` what it cut.
fn commit(terrain: &mut Terrain, w: &mut World, bucket: &mut Bucket, commits: Vec<kn_terrain::Commit>) {
    let _ = terrain.step(commits, &Weather::default(), DT);
    for (id, mut soil) in terrain.take_cut() {
        assert_eq!(id, bucket.id());
        assert!(bucket.fill(w, &mut soil));
        assert_eq!(soil.total(), 0);
    }
}

/// The bank, the world, the lip's body and its bucket, and the row that drives it at 0.5 m/s.
struct Rig {
    terrain: Terrain,
    world: World,
    body: BodyId,
    bucket: Bucket,
    drive: ExternalRowId,
    /// The row that holds it at its height.
    up: ExternalRowId,
}

fn rig() -> Rig {
    // 0.4 m less half a unit under the surface.
    rig_at(-0.4 + 20e-6)
}

/// The same with its lip `high`, m.
fn rig_at(high: f64) -> Rig {
    let terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 50_000)])));
    let mut w = World::new(Settings::default());
    // The lip at the front face's middle height, from z = 0 to z = 1.
    let start = DVec3::new(-0.25, high, 0.5);
    let shape = Shape::cuboid(DVec3::new(0.5, 0.5, 1.0));
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).unwrap();
    let ends = [DVec3::new(0.25, 0.0, -0.5), DVec3::new(0.25, 0.0, 0.5)];
    let floor = (DVec3::new(0.0, -0.25, 0.0), Meters::new(0.5), Meters::new(1.0));
    let bucket = Bucket::new(&mut w, (body, 9), ends, Radians::new(60f64.to_radians()), floor).unwrap();
    let row = |w: &mut World, force: DVec3, moment: DVec3, rate: f64| {
        let side = [RowSide::Body { body, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }).unwrap()
    };
    let drive = row(&mut w, DVec3::X, DVec3::ZERO, 0.5);
    let up = row(&mut w, DVec3::Y, DVec3::ZERO, 0.0);
    let _ = row(&mut w, DVec3::Z, DVec3::ZERO, 0.0);
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        let _ = row(&mut w, DVec3::ZERO, axis, 0.0);
    }
    Rig { terrain, world: w, body, bucket, drive, up }
}

impl Rig {
    /// Drives it `steps` steps on, and gives the most the bank resisted it with.
    fn drive(&mut self, steps: usize) -> f64 {
        let mut most = 0.0_f64;
        for _ in 0..steps {
            assert!(self.bucket.prepare(&mut self.world, self.terrain.world()));
            self.world.step();
            most = most.max(self.bucket.cutter().draft(&self.world).value());
            let commits = self.bucket.commits(&mut self.world, self.terrain.world());
            commit(&mut self.terrain, &mut self.world, &mut self.bucket, commits);
        }
        most
    }
}

#[test]
fn a_bucket_cuts_what_its_lip_sweeps_carries_it_to_the_tick_and_pours_it_back() {
    let mut rig = rig();
    let most = rig.drive(960);
    let Rig { mut terrain, world: mut w, body, mut bucket, drive, .. } = rig;
    assert!(w.set_external_row(drive, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 }));
    let lip = w.pose(body).unwrap().position.x + 0.25;
    assert!((lip - 2.0).abs() < 1e-9, "the lip stopped at {lip} m");
    assert!(most > 0.0, "the bank never resisted the lip");
    let carried = *bucket.load().soil();
    assert_eq!(Some(carried), terrain.world().dug(), "the load is not what the bank lost");
    // A unit of clay's bank, in ticks: its whole density.
    let rho = Strata::new(&[(SoilKind::Clay, 1)]).ticks(0, 1).unwrap()[SoilKind::Clay.index()];
    let swept = 128 * 10_000 * rho;
    assert!(carried.ticks(SoilKind::Clay) <= swept && carried.ticks(SoilKind::Clay) + 128 * rho >= swept);
    assert_eq!(carried.total(), carried.ticks(SoilKind::Clay));
    // Poured, every tick lands back on the ground.
    let pour = bucket.pour(&mut w, u64::MAX);
    assert_eq!(bucket.load().soil().total(), 0);
    commit(&mut terrain, &mut w, &mut bucket, pour);
    for _ in 0..240 {
        commit(&mut terrain, &mut w, &mut bucket, Vec::new());
    }
    assert!(terrain.world().parcels().is_empty());
    assert_eq!(terrain.world().total(), carried);
}

/// Teeth worn to 20 mm of radius over half its lip make the same bucket pull as much harder as the clay bears on them
/// ([`kn_terrain_tool::tip`]), and what the bank held it with over the way it went wears them by Rabinowicz's law:
/// `dh = K f F s / (A H)`.
#[test]
fn a_blunt_bucket_pulls_harder_and_blunts_on() {
    let edge = |sharp: f64| {
        Edge::new(SquareMeters::new(2e-3), Edge::brinell(500.0), 2e-3, (Meters::new(sharp), Meters::new(25e-3)))
    };
    let pulled = |teeth: Option<Teeth>| {
        let mut rig = rig();
        rig.bucket.set_teeth(teeth);
        rig.drive(240);
        let (mut work, mut at) = (0.0, rig.world.pose(rig.body).unwrap().position.x);
        let worn = |rig: &Rig| rig.bucket.teeth().map_or(0.0, |t| t.edge.worn().value());
        let before = worn(&rig);
        for _ in 0..480 {
            rig.drive(1);
            let now = rig.world.pose(rig.body).unwrap().position.x;
            work += rig.bucket.cutter().draft(&rig.world).value() * (now - at);
            at = now;
        }
        (work, worn(&rig) - before)
    };
    let (plain, none) = pulled(None);
    let (blunt, worn) = pulled(Some(Teeth::new(edge(20e-3), Meters::new(0.5))));
    let clay = SoilKind::Clay.params();
    let cut_at = Tool {
        rake: Radians::new(60f64.to_radians()),
        depth: Meters::new(0.4),
        slope: Radians::new(0.0),
        width: Meters::new(1.0),
        crescents: false,
        unit_weight: PascalsPerMeter::new(clay.bank_density.value() * 9.806_65),
        cohesion: clay.cohesion,
        friction: clay.friction,
        tool_friction: clay.steel_friction,
        adhesion: clay.adhesion,
        surcharge: Pascals::new(0.0),
        // Between half a metre and one and a half it has 0.4 m² a metre in it, on the mean at a metre.
        heaped: Newtons::new(0.4 * clay.bank_density.value() * 9.806_65),
        density: clay.bank_density,
        speed: MetersPerSecond::new(0.5),
    };
    // Its two sides, triangles 0.4 m deep and `0.4 / tan 60°` long, rub by the clay's adhesion; it stands by itself 3 m down.
    let sides = clay.adhesion.value() * 0.4 * 0.4 / 60f64.to_radians().tan();
    let own = cut(&cut_at).unwrap().draft.value() + sides;
    let more = tip(&cut_at, Meters::new(20e-3), Meters::new(0.5))[0].value() / own;
    // Over the metre it goes, the bank holds it with the whole of Reece's draft, not with a sawtooth's half.
    assert!((plain / own - 1.0).abs() < 2e-3, "{plain} J over a metre against {own} N");
    assert!((blunt / plain - 1.0 - more).abs() < 3e-3 * more, "{} against {more}", blunt / plain - 1.0);
    let hand = 2e-3 * 0.05 * blunt / (2e-3 * 500.0 * 9.806_65e6);
    assert!((worn - hand).abs() < 1e-3 * hand && none == 0.0, "{worn} m against {hand}");
}

/// A tonne of each soil in a bucket 1 m across and 1 m deep, 4 m² inside, turned over its lip at 20° a second. By hand: dry
/// sand starts out at its angle of repose and leaves nothing; clay at its stickiest (0.15 of 6 kPa) is held to the tilt `θ` at
/// which `ρ h g (sin θ − cos θ tan 35°)` passes it, and upside down keeps a coat of `τ A / g`; shaken up and down at 3 g and
/// more, it is left with less than half of that.
#[test]
fn sand_runs_out_at_its_repose_and_sticky_clay_has_to_be_shaken_out() {
    let g = 9.806_65;
    for (kind, wet, cling) in [(SoilKind::Sand, 0.0, 0.0), (SoilKind::Clay, 0.75, 0.15 * 6e3)] {
        let mut w = World::new(Settings::default());
        let body = w
            .add_body(&BodyDesc::dynamic(
                Shape::cuboid(DVec3::new(1.0, 0.6, 1.0)),
                Material::STEEL,
                Pose::at(DVec3::ZERO),
            ))
            .unwrap();
        let ends = [DVec3::new(0.5, -0.3, -0.5), DVec3::new(0.5, -0.3, 0.5)];
        let floor = (DVec3::Y * -0.3, Meters::new(1.0), Meters::new(1.0));
        let mut bucket = Bucket::new(&mut w, (body, 9), ends, Radians::new(1.0), floor).unwrap();
        bucket.open(SquareMeters::new(4.0));
        let mut soil = Ledger::new();
        assert!(soil.add(kind, 1_600_000_000) && bucket.lade(&mut w, &mut soil, wet));
        let rows: Vec<_> = DVec3::AXES
            .into_iter()
            .flat_map(|a| [(a, DVec3::ZERO), (DVec3::ZERO, a)])
            .map(|(force, moment)| {
                let side = [RowSide::Body { body, force, point: DVec3::ZERO, moment }];
                w.add_external_row(&side, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 }).unwrap()
            })
            .collect();
        let params = kind.params();
        let (mut starts, mut coat) = (None, 0.0);
        for k in 0..12 * 240 {
            let t = f64::from(k) / 240.0;
            // Over to upside down in nine seconds, a second still, then two shaken, 5 cm at 4 Hz.
            let turn = if t < 9.0 { -20f64.to_radians() } else { 0.0 };
            let beat = 8.0 * core::f64::consts::PI;
            let lift = if t > 10.0 { 0.05 * beat * (beat * (t - 10.0)).cos() } else { 0.0 };
            for (row, rate) in [(rows[5], turn), (rows[2], lift)] {
                assert!(w.set_external_row(row, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }));
            }
            w.step();
            if !bucket.discharge(&mut w).is_empty() && starts.is_none() {
                starts = Some(20f64.to_radians() * t);
            }
            if k == 10 * 240 {
                coat = bucket.load().soil().mass().value();
            }
        }
        let deep = 1000.0 / params.loose_density.value();
        let holds = |tilt: f64| {
            cling - params.loose_density.value() * deep * g * (tilt.sin() - tilt.cos() * params.repose.value().tan())
        };
        let by_hand = (0..1800).map(|k| f64::from(k).to_radians() * 0.1).find(|&a| holds(a) < 0.0).unwrap();
        let starts = starts.unwrap();
        assert!((starts - by_hand).abs() < 0.03, "{kind:?} starts at {starts}, by hand {by_hand}");
        let film = cling * 4.0 / g;
        // The jolt of its stopping takes a little off.
        assert!((coat - film).abs() < 0.03 * film + 1.0, "{kind:?} keeps {coat} kg against {film}");
        let left = bucket.load().soil().mass().value();
        assert!(left <= 0.5 * film, "{kind:?} shaken keeps {left} kg of {film}");
    }
}

/// A two-tonne bucket's lip brought down on a rock under its third tooth: set down on it, or let go from a hand's breadth, its five
/// teeth stand (233 kN each, `1.6 GPa · 70 mm · 50² mm² / 6 · 200 mm`); dropped at 6 m/s, the one that meets the rock snaps, and that fifth
/// of its lip digs on the adapter's nose.
#[test]
fn a_blow_on_rock_snaps_the_tooth_that_meets_it() {
    assert!((Tooth::TWENTY_TONNES.breaks_at().value() / 233.3e3 - 1.0).abs() < 1e-3);
    let lost = |speed: f64| {
        let mut w = World::new(Settings::default());
        let shape = Shape::cuboid(DVec3::new(0.5, 0.4, 1.0));
        let volume = shape.volume();
        let mass = MassProperties {
            mass: Kilograms::new(2_000.0),
            inertia: [300.0, 300.0, 100.0].map(KilogramMetersSquared::new),
            volume,
        };
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y * 0.201)).with_mass(mass);
        desc.velocity = DVec3::NEG_Y * speed;
        let body = w.add_body(&desc).unwrap();
        let rock = Shape::cuboid(DVec3::splat(0.1));
        w.add_body(&BodyDesc::fixed(rock, Material::CONCRETE, Pose::at(DVec3::new(0.2, -0.05, 0.0)))).unwrap();
        let ends = [DVec3::new(0.25, -0.2, -0.5), DVec3::new(0.25, -0.2, 0.5)];
        let floor = (DVec3::ZERO, Meters::new(0.5), Meters::new(1.0));
        let mut bucket = Bucket::new(&mut w, (body, 9), ends, Radians::new(1.0), floor).unwrap();
        let steel = Edge::brinell(500.0);
        let edge = Edge::new(SquareMeters::new(2e-3), steel, 2e-3, (Meters::new(2e-3), Meters::new(25e-3)));
        let teeth = Teeth::new(edge, Meters::new(0.35)).that_snap(5, Tooth::TWENTY_TONNES);
        bucket.set_teeth(Some(teeth));
        let mut lost = 0;
        for _ in 0..60 {
            w.step();
            lost += bucket.strike(&w);
        }
        assert_eq!(bucket.teeth().unwrap().gone(), lost);
        lost
    };
    let all = [0.0, 0.5, 6.0].map(lost);
    println!("{all:?}");
    assert_eq!(all, [0, 0, 1]);
}

/// A bucket whose floor is level, its lip driven along over clay at the height `over`, m, through 0.32 m of loose sand.
fn through_sand(over: f64) -> Rig {
    let mut rig = rig_at(over);
    // 8,000 units of 40 µm, a tick a unit of density.
    let ticks = whole_ticks(SoilKind::Sand.params().loose_density.value() * 8_000.0);
    let bed = (-4..40).flat_map(|x| (-8..16).map(move |z| CellPos::new(x, z)));
    let lay = |cell| Commit { body: 0, sub: 0, edit: Edit::Deposit { cell, kind: SoilKind::Sand, ticks } };
    let _ = rig.terrain.step(bed.map(lay).collect(), &Weather::default(), DT);
    rig
}

fn whole_ticks(x: f64) -> u32 {
    (0..32).rev().fold(0, |n: u32, bit| if f64::from(n | 1 << bit) <= x { n | 1 << bit } else { n })
}

/// Driven through a bed of loose sand on clay, half its depth up, a bucket takes the sand over its lip, 0.16 m of it, and leaves the
/// rest and the clay; the sand holds it with the wedge its own weight makes, cohesionless at 31° (its repose), and what it has in it.
#[test]
fn a_bucket_takes_the_loose_soil_its_lip_goes_through() {
    let mut rig = through_sand(0.16);
    let sand = SoilKind::Sand.params();
    for _ in 0..5 {
        let h = rig.drive(1);
        eprintln!("{h} {}", rig.bucket.load().soil().mass().value());
    }
    let held = rig.drive(24);
    let by_hand = |carries: f64| {
        cut(&Tool {
            rake: Radians::new(60f64.to_radians()),
            depth: Meters::new(0.16),
            slope: Radians::new(0.0),
            width: Meters::new(1.0),
            crescents: false,
            unit_weight: PascalsPerMeter::new(sand.loose_density.value() * 9.806_65),
            cohesion: Pascals::new(0.0),
            friction: sand.repose,
            tool_friction: sand.steel_friction,
            adhesion: Pascals::new(0.0),
            surcharge: Pascals::new(0.0),
            heaped: Newtons::new(carries),
            density: sand.loose_density,
            speed: MetersPerSecond::new(0.5),
        })
        .unwrap()
        .draft
        .value()
    };
    println!("{held} N against {}", by_hand(0.0));
    assert!((held / by_hand(rig.bucket.load().soil().mass().value() * 9.806_65) - 1.0).abs() < 0.05, "{held}");
    rig.drive(936);
    let soil = *rig.bucket.load().soil();
    assert!(soil.ticks(SoilKind::Clay) == 0 && rig.terrain.world().dug().unwrap().total() == 0);
    let taken = soil.mass().value() / (2.0 * 0.16 * sand.loose_density.value());
    println!("{taken} of what lay over its lip");
    assert!((0.95..1.25).contains(&taken), "{taken}");
}

/// A bucket that holds 0.2 m³ level and a heap over its half square metre, `0.5² (3 − 0.5) / 12` = 0.052, runs over once it is that full, onto the ground ahead
/// where it takes it up again: it carries not a quarter more, and the soil it dug is all there, in it, in the air and on the ground.
#[test]
fn a_full_bucket_runs_over() {
    let mut rig = rig();
    rig.bucket = rig.bucket.clone().of(Meters::ZERO, CubicMeters::new(0.2));
    rig.drive(720);
    let full = rig.bucket.full().unwrap();
    assert!((0.98..=1.25).contains(&full), "{full}");
    assert!((rig.bucket.load().volume() - 0.252 * full).abs() < 1e-3);
    let mut there = rig.terrain.world().total();
    assert!(there.absorb(&mut rig.bucket.load().soil().clone()));
    assert_eq!(Some(there), rig.terrain.world().dug());
}

/// Its weight on a lip 30 mm thick pressed into clay: 28 kPa at 24° bears 0.5 MPa and more at 0.4 m (Terzaghi, on a strip), 16 kN over the
/// metre, so a quarter of that hardly sinks it and twice it goes down.
#[test]
fn a_lip_pressed_down_stands_on_its_edge() {
    let sinks = |push: f64| {
        let mut rig = rig();
        rig.bucket = rig.bucket.clone().of(Meters::new(0.03), CubicMeters::new(1.0));
        let free = [RowSide::Body { body: rig.body, force: DVec3::X, point: DVec3::ZERO, moment: DVec3::ZERO }];
        let _ = rig.world.set_external_row_sides(rig.drive, &free);
        assert!(rig.world.set_external_row(rig.drive, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 }));
        assert!(rig.world.set_external_row(rig.up, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }));
        let from = rig.world.pose(rig.body).unwrap().position.y;
        let own = rig.world.mass(rig.body).unwrap().mass.value() * 9.806_65;
        for _ in 0..48 {
            let at = rig.world.pose(rig.body).unwrap().position;
            rig.world.apply_force(rig.body, DVec3::Y * (own - push), at);
            rig.drive(1);
        }
        from - rig.world.pose(rig.body).unwrap().position.y
    };
    let holds = {
        let clay = SoilKind::Clay.params();
        let weight = PascalsPerMeter::new(clay.bank_density.value() * 9.806_65);
        let strip = Footing::new(Meters::new(0.03), Meters::new(1.0));
        0.03 * capacity(&strip, Meters::new(0.4), clay.cohesion, clay.friction, weight).value()
    };
    println!("{holds} N, {} m, {} m", sinks(0.25 * holds), sinks(2.0 * holds));
    assert!((10e3..40e3).contains(&holds) && sinks(0.25 * holds) < 1e-4 && sinks(2.0 * holds) > 0.02);
}
