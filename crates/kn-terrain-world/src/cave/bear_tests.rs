//! A load beside a trench, with and without shoring.

use kn_terrain_soil::SoilKind;
use kn_units::{Meters, Newtons};

use super::bear::{REACH, near_falls};
use super::shore::Shore;
use super::tests::{PER_METER, settle, trench};
use super::{Bearing, bear_pass, cave_pass};
use crate::coord::{CellPos, DIRS};
use crate::macro_tile::MacroMap;
use crate::relax::relax_pass;
use crate::strata::Strata;
use crate::world::World;

/// `load` newtons on 0.3 m square, `back` cells behind the edge of the trench whose face is the line x = 0.
fn beside(load: f64, back: i64) -> Bearing {
    Bearing { cell: CellPos::new(-1 - back, 0), load: Newtons::new(load), breadth: Meters::new(0.3) }
}

/// The least load that breaks the face of a trench `depth` metres deep in `kind`, `back` cells from its edge, N.
fn breaks(kind: SoilKind, depth: i64, back: i64) -> f64 {
    let mut world = trench(kind, depth);
    let _ = settle(&mut world);
    let (mut low, mut high) = (0.0, 5e6);
    for _ in 0..24 {
        let mid = 0.5 * (low + high);
        if bear_pass(&mut world.clone(), &[beside(mid, back)]) > 0 { high = mid } else { low = mid }
    }
    high
}

/// By hand: a wheel at the edge of a vertical clay face `H` high brings down the wedge of run `x` under it when
/// `(W + Q)(sin θ − cos θ tan φ) = c H / sin θ`, `tan θ = H / x`, `W` the wedge's weight and `Q` the load over `b + H` of
/// face, at the least such load of the planes that come up behind it (a cell past its edge, half a metre from the face,
/// to a metre further). The pass finds that load, less what a bowed slip saves on so steep a face: under a tenth.
#[test]
fn a_wheel_breaks_a_clay_face_at_its_wedges_load() {
    let p = SoilKind::Clay.params();
    let (c, tan) = (p.cohesion.value(), libm::tan(p.friction.value()));
    let gamma = p.bank_density.value() * super::GRAVITY;
    for depth in [2, 3, 4] {
        let h = f64::from(i32::try_from(depth).unwrap());
        let plane = |run: f64| {
            let theta = libm::atan2(h, run);
            let (sin, cos) = (libm::sin(theta), libm::cos(theta));
            c * h / sin / (sin - cos * tan) - 0.5 * gamma * h * run
        };
        let line = (4..=11).map(|n| plane(0.125 * f64::from(n))).fold(f64::MAX, f64::min);
        let hand = line * (0.3 + h);
        let found = breaks(SoilKind::Clay, depth, 1);
        eprintln!("{depth} m: breaks at {:.1} kN against {:.1} by hand", found / 1e3, hand / 1e3);
        assert!(found < 1.01 * hand && found > 0.9 * hand, "{found} against {hand}");
    }
}

/// The further back a load stands the more the face bears, and far back enough all of it.
#[test]
fn a_load_further_back_is_safer() {
    let at = |back: i64| breaks(SoilKind::Clay, 2, back);
    let (edge, half, metre) = (at(1), at(4), at(8));
    eprintln!(
        "clay, 2 m: {:.1} kN at the edge, {:.1} at half a metre, {:.1} at a metre",
        edge / 1e3,
        half / 1e3,
        metre / 1e3
    );
    assert!(edge < half && half < metre);
    let mut world = trench(SoilKind::Clay, 1);
    let _ = settle(&mut world);
    assert_eq!(bear_pass(&mut world, &[beside(20e3, 28)]), 0);
}

/// Broken, the face's soil is loose, to the tick, the ground under the load has gone down, and once it has run out
/// nothing more falls under what the load left.
#[test]
fn a_broken_face_goes_down_with_what_stood_on_it() {
    let mut world = trench(SoilKind::Clay, 2);
    let _ = settle(&mut world);
    let total = world.total().total();
    let load = beside(3.0 * breaks(SoilKind::Clay, 2, 1), 1);
    let before = world.surface(load.cell);
    let fallen = bear_pass(&mut world, &[load]);
    assert!(fallen > 0);
    assert_eq!(world.total().total(), total + fallen);
    for _ in 0..600 {
        let _ = cave_pass(&mut world);
        let _ = bear_pass(&mut world, &[load]);
        let _ = relax_pass(&mut world);
    }
    let after = world.surface(load.cell);
    eprintln!("the ground under the load went from {before:.3} m to {after:.3}");
    assert!(after < before - 0.3, "{after} from {before}");
}

/// Two axles' wheels side by side share the block and break it at less each than one alone.
#[test]
fn loads_on_one_block_add_up() {
    let mut world = trench(SoilKind::Clay, 2);
    let _ = settle(&mut world);
    let one = 0.7 * breaks(SoilKind::Clay, 2, 1);
    let (a, mut b) = (beside(one, 1), beside(one, 1));
    b.cell.z += 6;
    assert_eq!(bear_pass(&mut world.clone(), &[a]), 0);
    assert!(bear_pass(&mut world.clone(), &[a, b]) > 0);
}

/// The other axle, two metres and a half behind the wheel at the edge, stands on ground that does not go with the block: the face bears what it bears
/// alone.
#[test]
fn a_load_behind_the_block_adds_nothing() {
    let mut world = trench(SoilKind::Clay, 2);
    let _ = settle(&mut world);
    let one = breaks(SoilKind::Clay, 2, 1);
    let both = |share: f64| bear_pass(&mut world.clone(), &[beside(share * one, 1), beside(one, 21)]);
    assert_eq!(both(0.99), 0);
    assert!(both(1.01) > 0);
}

/// Sheet piles down the face hold a sand trench that caves without them, and one with a wheel beside it; gone, both go.
/// A plate whose foot hangs a metre over the floor holds nothing.
#[test]
fn shoring_holds_a_face_until_it_is_pulled() {
    let floor = trench(SoilKind::Sand, 2).solid_units(CellPos::new(4, 0));
    let foot = Meters::new(f64::from(i32::try_from(floor).unwrap()) / f64::from(i32::try_from(PER_METER).unwrap()));
    let plate = |x: f64, foot: f64| Shore {
        ends: [[Meters::new(x), Meters::new(-4.0)], [Meters::new(x), Meters::new(4.0)]],
        foot: Meters::new(foot),
        top: Meters::new(0.05),
    };
    let caves = |foot: f64| {
        let mut world = trench(SoilKind::Sand, 2);
        world.set_shores(vec![plate(0.0, foot), plate(1.0, foot)]);
        let _ = cave_pass(&mut world);
        // The trench's middle, away from its open ends.
        let middle = world.solid_units(CellPos::new(-1, 0));
        (middle, world)
    };
    let (held, mut world) = caves(foot.value());
    assert_eq!(held, 0, "the sheeted face caved");
    let wheel = beside(40e3, 1);
    let _ = bear_pass(&mut world, &[wheel]);
    assert_eq!(world.solid_units(CellPos::new(-1, 0)), 0, "the sheeted face broke");
    assert!(caves(foot.value() + 1.0).0 < 0, "a plate a metre up held");
    world.set_shores(Vec::new());
    assert!(cave_pass(&mut world) > 0);
    assert!(world.solid_units(CellPos::new(-1, 0)) < 0);
}

/// Among pits 10 to 40 cm deep, dug where some of the ground is made and some not, no load that has ground 25 cm under it on one of its eight lines is told
/// that it has none, and some of the others are.
#[test]
fn no_load_near_a_face_is_told_it_has_none() {
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    for n in 0..9 {
        w.set_bank(CellPos::new(n * 61 % 200, n * 83 % 200), i32::try_from(-PER_METER * (1 + n % 4) / 10).unwrap());
    }
    let loads: Vec<Bearing> = (0..400)
        .map(|n| Bearing { cell: CellPos::new(n * 37 % 260 - 30, n * 53 % 260 - 30), ..beside(1e4, 0) })
        .collect();
    let falls = near_falls(&w, &loads);
    let low = |b: &Bearing| {
        let under = |c: CellPos| w.solid_units(b.cell) - w.solid_units(c) >= PER_METER / 4;
        DIRS.iter().any(|d| (1..=REACH).any(|n| under(CellPos::new(b.cell.x + d.dx * n, b.cell.z + d.dz * n))))
    };
    for (b, &falls) in loads.iter().zip(&falls) {
        assert!(falls || !low(b), "{b:?}");
    }
    let near = loads.iter().filter(|b| low(b)).count();
    let told = falls.iter().filter(|&&falls| !falls).count();
    assert!(near > 0 && told > 100, "{near} {told}");
}
