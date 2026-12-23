//! A share that wears (`docs/catalogue/farm.md`, Plough bodies; `docs/decisions.md` §909): how fast, and what it does to a light plough.

use kn_math::DVec3;
use kn_physics::{BodyDesc, ExternalKind, MassProperties, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::{SoilKind, grit};
use kn_terrain_world::{CELL, MacroMap, Strata};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, Radians, Seconds, SquareMeters};
use kn_wear::Edge;

use super::{Throw, Tine};
use crate::{Shoe, Teeth};

const DT: Seconds = Seconds::new(1.0 / 240.0);
/// How deep it starts, m.
const DEEP: f64 = 0.15;
/// How wide its share is, and how thick the share's edge, m; the abrasion of its steel and its hardness, HBW.
const EDGE: [f64; 2] = [0.35, 0.01];
const ABRASION: f64 = 2.0e-3;
const HARD: f64 = 500.0;
/// What a hand on the handles steadies it with, N·s/m, and how far its heel's bottom stands over a new share's edge, how far behind it, and how long and wide it is, m.
const HAND: f64 = 1.0e4;
const HEEL: [f64; 4] = [0.0024, 0.35, 0.5, 0.1];
/// The share's rake, rad.
const RAKE: f64 = 25.0 * core::f64::consts::PI / 180.0;

/// A plough of 80 kg with one body, its share worn by `worn`, is drawn through 3 m of `kind` at 1 m/s, held upright, and free to rise and to sink against a hand on
/// its handles. How far it has sunk, m; its share's mean draft, N; what bore down on its heel on the mean, N; and what the share has worn on the way, m.
fn drawn(kind: SoilKind, worn: f64) -> [f64; 4] {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(kind, 50_000)])));
    let mut w = World::new(Settings::default());
    let shape = Shape::cuboid(DVec3::splat(0.4));
    let mass = MassProperties {
        mass: Kilograms::new(80.0),
        inertia: [KilogramMetersSquared::new(5.0); 3],
        volume: shape.volume(),
    };
    let start = DVec3::new(0.0, 0.2 - DEEP, 8.5 * CELL.value());
    let mut body = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start)).with_mass(mass);
    body.velocity = DVec3::X;
    let body = w.add_body(&body).unwrap();
    let [wide, thick] = EDGE;
    let half = DVec3::Z * (0.5 * wide);
    let lip = DVec3::new(0.2, -0.2, 0.0);
    let turn = Radians::new(40f64.to_radians());
    let throw = Throw::Turned { turn, side: Meters::new(wide), board: Meters::new(0.7) };
    let ends = [lip - half, lip + half];
    let mut tine = Tine::new(&mut w, (body, 5), ends, Radians::new(RAKE), throw).unwrap();
    let mut edge = Edge::new(
        SquareMeters::new(wide * thick),
        Edge::brinell(HARD),
        ABRASION,
        (Meters::new(1.0e-3), Meters::new(5.0e-3)),
    );
    edge.lose(Meters::new(worn));
    tine.set_teeth(Some(Teeth::new(edge, Meters::new(wide))));
    let [over, behind, long, across] = HEEL;
    let heel = lip + DVec3::new(-behind, over, -0.125);
    let mut heel = Shoe::new(&mut w, (body, 6), heel, [long, across].map(Meters::new)).unwrap();
    let held = [
        (DVec3::X, DVec3::ZERO, 1.0),
        (DVec3::Z, DVec3::ZERO, 0.0),
        (DVec3::ZERO, DVec3::X, 0.0),
        (DVec3::ZERO, DVec3::Y, 0.0),
        (DVec3::ZERO, DVec3::Z, 0.0),
    ];
    for (force, moment, rate) in held {
        let side = [RowSide::Body { body, force, point: start, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }).unwrap();
    }
    let steady = ExternalKind::Compliant { stiffness: 0.0, damping: HAND, position: 0.0, least: -1e9, most: 1e9 };
    let side = [RowSide::Body { body, force: DVec3::Y, point: start, moment: DVec3::ZERO }];
    w.add_external_row(&side, steady).unwrap();
    let (mut draft, mut down) = (0.0, 80.0 * w.settings().gravity.length());
    for _ in 0..720 {
        let floor = heel.place(&w).and_then(|p| tine.floor(p.position));
        heel.follow(floor);
        assert!(tine.prepare(&mut w, terrain.world()) && heel.prepare(&mut w, terrain.world()));
        w.step();
        let pull = tine.draft(&w).value() / 720.0;
        (draft, down) = (draft + pull, down + pull * tine.cutter().lift());
        let mut commits = tine.commits(&w, terrain.world());
        commits.extend(heel.commits(&w, terrain.world()));
        let _ = terrain.step(commits, &Weather::default(), DT);
        for (_, mut soil) in terrain.take_cut() {
            assert!(tine.fill(&mut soil));
        }
    }
    [start.y - w.pose(body).unwrap().position.y, draft, down, tine.teeth().unwrap().edge.worn().value() - worn]
}

/// The heel stands `h` over the lip, `h = 2.4 mm` with a new share and `2.4 − 20 sin 25° = −6.1 mm` with one worn 20 mm back along its face, and `l` behind it. A plough
/// that goes down by `r` for each metre finds the floor under its heel `r l` higher than its lip is now, so its heel is `z = r l − h` deep in it. New, it goes down as
/// fast as that depth bears it, `z = z₀` for what bears down on it by Bekker's law: its suction draws it in. Worn, its heel is deeper than it need be and rides up on
/// the ground it comes to, by the share of its length that it slides, `r = −(z − z₀) / L`, so `r = −(−h − z₀) / (L + l)`: the plough comes up out of its furrow.
///
/// What a share wears is Rabinowicz's `K f F s / (A H)`. A ploughshare lost 128 g a hectare in dry sandy loam (P. Hrab and M. Müller, *Res. Agr. Eng.* 59:147, 2013),
/// 28.6 km of a 0.35 m furrow, which is 0.16 mm/km off an edge 0.35 m by 10 mm. That share's hardness is not
/// given, and its soil lies between this loam and this sand, so within four times is all that can be asked.
#[test]
fn a_worn_share_loses_its_suction_and_the_plough_rides_out() {
    let [over, behind, long, across] = HEEL;
    let law = SoilKind::Loam.params().sinkage;
    let bears = |force: f64| {
        let deep = |z: f64| law.pressure(Meters::new(across), Meters::new(z)).value() * long * across < force;
        (0..60).fold([0.0, 0.1], |[a, b], _| if deep(0.5 * (a + b)) { [0.5 * (a + b), b] } else { [a, 0.5 * (a + b)] })
            [0]
    };
    let [new, _, down, _] = drawn(SoilKind::Loam, 0.0);
    let by_hand = (over + bears(down - HAND * new / 3.0)) / behind;
    println!("new, it sinks {:.1} mm a metre, {:.1} by hand", 1e3 * new / 3.0, 1e3 * by_hand);
    assert!((new / 3.0 / by_hand - 1.0).abs() < 0.1);
    let [old, _, down, _] = drawn(SoilKind::Loam, 0.02);
    let under = 0.02 * libm::sin(RAKE) - over;
    let by_hand = -(under - bears(down - HAND * old / 3.0)) / (long + behind);
    println!("worn, it sinks {:.1} mm a metre, {:.1} by hand", 1e3 * old / 3.0, 1e3 * by_hand);
    assert!(old < 0.0 && (old / 3.0 / by_hand - 1.0).abs() < 0.1);
    let measured = 0.128 / 28.6 / 7_850.0 / (EDGE[0] * EDGE[1]);
    let [loam, sand] = [SoilKind::Loam, SoilKind::Sand].map(|kind| {
        let [_, draft, _, worn] = drawn(kind, 0.0);
        let by_hand = ABRASION * grit(kind) * draft * 3.0 / (EDGE[0] * EDGE[1] * Edge::brinell(HARD).value());
        println!("{kind:?}: {:.3} mm/km at {draft:.0} N, measured {:.2}", 1e6 * worn / 3.0, 1e3 * measured);
        assert!((worn / by_hand - 1.0).abs() < 0.02, "{worn} m for {by_hand}");
        1e3 * worn / 3.0
    });
    assert!([loam, sand].iter().all(|rate| (0.25..4.0).contains(&(rate / measured))));
}
