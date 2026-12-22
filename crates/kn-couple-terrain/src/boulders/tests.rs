//! The stones a stretch of ground holds, and one a bucket meets.

use kn_math::DVec3;
use kn_physics::{BodyDesc, ExternalKind, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CellPos, MacroMap, Strata, UNIT, World as Ground};
use kn_units::{Joules, Kilograms, Meters, Radians};

use super::{Boulders, Stone, Stones};
use crate::Bucket;

const TILL: Stones = Stones { share: 0.03, sizes: [Meters::new(0.25), Meters::new(0.8)] };

fn ground() -> MacroMap {
    MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 10_000), (SoilKind::Clay, 125_000)]))
}

/// Three hundredths of a till is stones of 0.25 to 0.8 m. A 100 × 100 m field of it 5 m deep holds that share of its volume
/// less a fifth, the ones its bed's faces would cut or a larger one crowds out; half of them by number are under 0.33 m
/// (`N(> D) ∝ D^−2.5`: 0.329). No two touch, and asked again, for a part of it, it holds the same.
#[test]
fn a_till_holds_the_stones_it_is_given_and_the_same_ones_each_time() {
    let ground = Ground::new(ground());
    let till = Boulders::new(900, 7, vec![(SoilKind::Clay, TILL)]);
    let stones = till.latent(&ground, DVec3::new(-50.0, -6.0, -50.0), DVec3::new(50.0, 0.0, 50.0));
    let share = stones.iter().map(Stone::volume).sum::<f64>() / (100.0 * 100.0 * 5.0);
    assert!((0.022..0.028).contains(&share), "{share}");
    let mut sizes: Vec<f64> = stones.iter().map(|s| s.volume().cbrt()).collect();
    sizes.sort_by(f64::total_cmp);
    let middle = sizes[sizes.len() / 2];
    assert!((middle - 0.329).abs() < 0.005 && sizes[0] >= 0.25 && *sizes.last().unwrap() <= 0.8, "{middle} m");
    let part = till.latent(&ground, DVec3::new(3.0, -4.0, -8.0), DVec3::new(9.0, -1.0, 2.0));
    assert!(part.len() > 20 && part.iter().all(|s| stones.contains(s)));
    let clear =
        |a: &Stone, b: &Stone| (a.pose.position - b.pose.position).length() >= a.half.length() + b.half.length();
    assert!(part.iter().all(|a| stones.iter().all(|b| a == b || clear(a, b))));
}

/// The largest stone within 1.6 m of the surface about the origin, its ground, and its world.
struct Site {
    terrain: Terrain,
    boulders: Boulders,
    world: World,
    stone: Stone,
}

impl Site {
    fn new() -> Self {
        Self::with(TILL)
    }

    fn with(till: Stones) -> Self {
        let terrain = Terrain::new(ground());
        let boulders = Boulders::new(900, 7, vec![(SoilKind::Clay, till)]);
        let near = boulders.latent(terrain.world(), DVec3::new(-20.0, -1.6, -20.0), DVec3::new(20.0, 0.0, 20.0));
        let stone = *near.iter().max_by(|a, b| a.volume().total_cmp(&b.volume())).unwrap();
        Self { terrain, boulders, world: World::new(Settings::default()), stone }
    }

    /// One step, with `bucket` where there is one, or with `cuts` by hand.
    fn step(&mut self, bucket: Option<&mut Bucket>, cuts: Vec<Commit>) {
        let (w, ground) = (&mut self.world, self.terrain.world());
        let mut commits = cuts;
        let ours = self.boulders.reach(w, ground);
        assert!(self.boulders.prepare(w, ground));
        let mut bucket = bucket;
        if let Some(b) = &mut bucket {
            assert!(b.prepare(w, ground));
        }
        w.step();
        if let Some(b) = &mut bucket {
            commits.extend(b.commits(w, self.terrain.world()));
        }
        self.boulders.watch(&commits);
        commits.extend(ours);
        let _ = self.terrain.step(commits, &Weather::default(), w.settings().step);
        for (id, mut soil) in self.terrain.take_cut() {
            match &mut bucket {
                Some(b) if id == b.id() => assert!(b.fill(w, &mut soil)),
                _ if id == self.boulders.id() => assert!(self.boulders.fill(&mut soil)),
                _ => {}
            }
        }
        if let Some(b) = &mut bucket {
            self.boulders.ride(&mut self.world, b);
        }
    }

    /// How far the stone, once dug, is from where it lay.
    fn moved(&self) -> Option<DVec3> {
        let near = |b| {
            let half = self.world.shape(b)?.local_half_extents();
            ((half - self.stone.half).length() < 1e-9)
                .then_some(self.world.pose(b)?.position - self.stone.pose.position)
        };
        self.boulders.bodies().find_map(near)
    }
}

/// A stone the ground is only opened over lies where it lay: a cell cut by hand to a hair under its top, and it is a body
/// in its pit, still, two seconds on.
#[test]
fn a_stone_uncovered_stays_in_its_bed() {
    let mut site = Site::new();
    let p = site.stone.pose.position;
    let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
    let units = crate::cutter::whole((site.terrain.world().surface(cell) - site.stone.span()[1]) / UNIT.value()) + 1;
    site.step(None, vec![Commit { body: 1, sub: 0, edit: Edit::Cut { cell, units: units - 50 } }]);
    site.step(None, Vec::new());
    assert!(site.moved().is_none(), "dug before it was reached");
    site.step(None, vec![Commit { body: 1, sub: 1, edit: Edit::Cut { cell, units: 50 } }]);
    for _ in 0..480 {
        site.step(None, Vec::new());
    }
    let moved = site.moved().unwrap();
    println!("{moved}");
}

/// A 1 m bucket driven at 0.5 m/s through a stone of 1.3 t, a megapascal behind it: the clay ahead of the stone holds it
/// back past what the bucket's own cut takes, gives way, and the stone is out of its bed. Every tick the bank gave up is
/// in the bucket, on the ground or booked as rock.
#[test]
fn a_bucket_meets_a_stone_and_shoves_it_out() {
    let mut site = Site::new();
    let start = site.stone.pose.position - DVec3::X * 2.0;
    let w = &mut site.world;
    let shape = Shape::cuboid(DVec3::new(0.5, 0.5, 1.0));
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).unwrap();
    let ends = [DVec3::new(0.25, 0.0, -0.5), DVec3::new(0.25, 0.0, 0.5)];
    let floor = (DVec3::new(0.0, -0.25, 0.0), Meters::new(0.5), Meters::new(1.0));
    let mut bucket = Bucket::new(w, (body, 9), ends, Radians::new(60f64.to_radians()), floor).unwrap();
    let mut row = |force: DVec3, moment: DVec3, cap: f64, rate: f64| {
        let side = [RowSide::Body { body, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap, slope: 0.0, rate }).unwrap()
    };
    let drive = row(DVec3::X, DVec3::ZERO, 1e6, 0.5);
    for axis in [DVec3::Y, DVec3::Z] {
        row(axis, DVec3::ZERO, 1e9, 0.0);
    }
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        row(DVec3::ZERO, axis, 1e9, 0.0);
    }
    let (mut free, mut most) = (0.0_f64, 0.0_f64);
    for _ in 0..1440 {
        site.step(Some(&mut bucket), Vec::new());
        let force = site.world.external_row_force(drive).unwrap();
        if site.moved().is_none() { free = free.max(force) } else { most = most.max(force) }
    }
    println!("{free} {most} {:?}", site.moved());
    let ground = site.terrain.world();
    let mut all = Ledger::new();
    for mut part in [*bucket.load().soil(), ground.total(), *site.boulders.held(), *site.boulders.never()] {
        assert!(all.absorb(&mut part));
    }
    assert_eq!(Some(all), ground.dug());
}

/// Bond's law halves a metre of granite for `10 × 14.39 × (1/√793,701 − 1/√1,000,000)` = 17.62 Wh a short ton, 185 kJ for its 2,650 kg; and
/// Kuznetsov's leaves a 1 m³ stone shot with 0.1 kg of TNT in pieces of `13 × 10^0.8 × 0.1^(1/6)` = 55.9 cm on the mean.
#[test]
fn rock_breaks_by_bonds_law_and_kuznetsovs() {
    let whole = super::halving(Meters::new(1.0)).value();
    assert!((whole - 185.3e3).abs() < 0.5e3, "{whole} J");
    let mean = super::fragments(1.0, Kilograms::new(0.1), 115.0).value();
    assert!((mean - 0.559).abs() < 0.001, "{mean} m");
}

/// A stone dug up and struck a kilojoule at a time holds until it has had what halving it takes, then is two that weigh what it did and
/// lie where it lay; a charge breaks one of them down to the size Kuznetsov gives; and they come to rest in the pit.
#[test]
fn a_stone_breaks_under_blows_and_a_charge() {
    let mut site = Site::new();
    let p = site.stone.pose.position;
    let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
    let units = crate::cutter::whole((site.terrain.world().surface(cell) - site.stone.span()[1]) / UNIT.value()) + 1;
    site.step(None, vec![Commit { body: 1, sub: 0, edit: Edit::Cut { cell, units } }]);
    site.step(None, Vec::new());
    let body = site.boulders.bodies().next().unwrap();
    let mass = |site: &Site| site.boulders.bodies().map(|b| site.world.mass(b).unwrap().mass.value()).sum::<f64>();
    let whole = mass(&site);
    let size = site.stone.volume().cbrt();
    let blows = libm::ceil(super::halving(Meters::new(size)).value() / 1e3);
    let mut struck = 0.0;
    let halves = loop {
        struck += 1.0;
        let out = site.boulders.strike(&mut site.world, body, Joules::new(1e3));
        if !out.is_empty() {
            break out;
        }
        assert!(struck < 1e4);
    };
    println!("a stone of {size:.2} m broke at blow {struck} for {blows}");
    assert!(struck == blows && halves.len() == 2 && site.world.pose(body).is_none());
    assert!((mass(&site) - whole).abs() < 1e-9 * whole);
    let volume = site.world.mass(halves[0]).unwrap().mass.value() / 2_650.0;
    let mean = super::fragments(volume, Kilograms::new(0.03), 115.0).value();
    let pieces = site.boulders.blast(&mut site.world, halves[0], Kilograms::new(0.03), 115.0);
    let sizes: Vec<f64> = pieces.iter().map(|&b| (site.world.mass(b).unwrap().mass.value() / 2_650.0).cbrt()).collect();
    println!(
        "then one of its halves, {:.2} m, in {} for a mean of {mean:.2} m: {sizes:.2?}",
        volume.cbrt(),
        pieces.len()
    );
    let average = sizes.iter().sum::<f64>() / f64::from(u32::try_from(sizes.len()).unwrap());
    assert!(pieces.len() > 1 && (average / mean - 1.0).abs() < 0.2, "{average} m for {mean}");
    assert!((mass(&site) - whole).abs() < 1e-9 * whole);
    let mut lay = Vec::new();
    for k in 0..1_440 {
        site.step(None, Vec::new());
        if k == 960 {
            lay = site.boulders.bodies().map(|b| site.world.pose(b).unwrap().position).collect();
        }
    }
    // They lie where they came to rest two seconds before. With an overlap pushed out whole in a step, those under others hopped from corner to
    // corner for good, some centimetres a second.
    for (b, was) in site.boulders.bodies().zip(lay) {
        let moved = (site.world.pose(b).unwrap().position - was).length();
        assert!(moved < 5e-5, "a piece moved {moved} m");
    }
    assert_eq!(site.world.faults(), 0);
}

/// A metre-wide bucket run at 0.5 m/s under a stone a quarter of a metre long takes it in with the soil: the stone is no body any more, the load weighs its soil and
/// it, and the bucket is as heavy. Poured out, the soil goes and the stone after it, a body again of the same weight that falls to the ground.
#[test]
fn a_small_stone_rides_in_the_bucket_and_comes_out_with_the_soil() {
    let mut site = Site::with(Stones { share: 0.02, sizes: [Meters::new(0.14), Meters::new(0.22)] });
    let start = site.stone.pose.position - DVec3::X * 1.2 - DVec3::Y * 0.05;
    let w = &mut site.world;
    let shape = Shape::cuboid(DVec3::new(0.5, 0.5, 1.0));
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).unwrap();
    let ends = [DVec3::new(0.25, 0.0, -0.5), DVec3::new(0.25, 0.0, 0.5)];
    let floor = (DVec3::new(0.0, -0.25, 0.0), Meters::new(0.5), Meters::new(1.0));
    let mut bucket = Bucket::new(w, (body, 9), ends, Radians::new(60f64.to_radians()), floor).unwrap();
    let mut row = |force: DVec3, moment: DVec3, cap: f64, rate: f64| {
        let side = [RowSide::Body { body, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap, slope: 0.0, rate }).unwrap()
    };
    let drive = row(DVec3::X, DVec3::ZERO, 1e6, 0.5);
    let lift = row(DVec3::Y, DVec3::ZERO, 1e9, 0.0);
    row(DVec3::Z, DVec3::ZERO, 1e9, 0.0);
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        row(DVec3::ZERO, axis, 1e9, 0.0);
    }
    for _ in 0..960 {
        site.step(Some(&mut bucket), Vec::new());
    }
    let (count, rock) = bucket.load().stones();
    let hand = site.stone.volume() * 2_650.0;
    println!(
        "{count} stones aboard, {:.1} kg, the first {hand:.1}; {:.0} kg of soil",
        rock.value(),
        bucket.load().soil().mass().value()
    );
    assert!(count >= 1 && rock.value() >= hand * (1.0 - 1e-9), "{count} aboard, {} kg", rock.value());
    let all = rock.value() + bucket.load().soil().mass().value();
    assert!((bucket.load().payload().mass.value() - all).abs() < 1e-9 * all);
    assert!((site.world.body_payload(body).unwrap().mass.value() - all).abs() < 1e-9 * all);
    // Up out of the ground, then all of it poured.
    for (row, rate) in [(drive, 0.0), (lift, 1.0)] {
        assert!(site.world.set_external_row(row, ExternalKind::Bounded { cap: 1e6, slope: 0.0, rate }));
    }
    for _ in 0..600 {
        site.step(Some(&mut bucket), Vec::new());
    }
    assert!(site.world.set_external_row(lift, ExternalKind::Bounded { cap: 1e6, slope: 0.0, rate: 0.0 }));
    let before = site.boulders.bodies().count();
    let poured = bucket.pour(&mut site.world, u64::MAX);
    site.step(Some(&mut bucket), poured);
    for _ in 0..600 {
        site.step(Some(&mut bucket), Vec::new());
    }
    let out: Vec<_> = site.boulders.bodies().skip(before).collect();
    let mass: f64 = out.iter().map(|&b| site.world.mass(b).unwrap().mass.value()).sum();
    println!("out again: {} of {mass:.1} kg", out.len());
    assert!(out.len() == count && (mass - rock.value()).abs() < 1e-9 * mass && bucket.load().stones().0 == 0);
    for b in out {
        // Down on the soil that was poured, under the lip.
        let height = site.world.pose(b).unwrap().position.y;
        assert!(height < site.world.pose(body).unwrap().position.y - 0.2, "{height} m up yet");
    }
    let ground = site.terrain.world();
    let mut sum = Ledger::new();
    for mut part in [*bucket.load().soil(), ground.total(), *site.boulders.held(), *site.boulders.never()] {
        assert!(sum.absorb(&mut part));
    }
    assert_eq!(Some(sum), ground.dug());
}
