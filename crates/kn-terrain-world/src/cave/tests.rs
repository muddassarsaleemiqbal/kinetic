use kn_terrain_soil::{
    Condition, SoilKind, buoyant_density, culmann_height, flooded_crack, saturated_density, wet_strength,
};
use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

use crate::cave::pass::{by_moisture, sure, surest};
use crate::cave::{GRAVITY, cave_pass, stable_height};
use crate::coord::{CELL, CellPos};
use crate::macro_tile::MacroMap;
use crate::patch::Depths;
use crate::relax::{floor_u64, relax_pass};
use crate::strata::Strata;
use crate::world::World;

/// Units in a metre: 1 m / 40 µm.
pub(super) const PER_METER: i64 = 25_000;

fn gamma(kind: SoilKind) -> PascalsPerMeter {
    PascalsPerMeter::new(kind.params().bank_density.value() * GRAVITY)
}

#[test]
fn a_face_in_cohesionless_soil_holds_its_friction_angle_exactly() {
    let phi = Radians::new(33f64.to_radians());
    for run in [0.125, 0.5, 1.0] {
        let h = stable_height(Pascals::new(0.0), phi, PascalsPerMeter::new(18_000.0), Meters::new(run));
        assert!((h.value() - run * libm::tan(phi.value())).abs() < 1e-12);
    }
}

#[test]
fn a_cohesive_face_stands_at_culmanns_height_for_its_own_slope() {
    let p = SoilKind::Clay.params();
    let g = gamma(SoilKind::Clay);
    for run in [0.125, 0.5, 1.0] {
        let h = stable_height(p.cohesion, p.friction, g, Meters::new(run)).value();
        let hc = culmann_height(p.cohesion, p.friction, g, Radians::new(libm::atan2(h, run))).unwrap().value();
        assert!((h - hc).abs() < 1e-9 * hc, "run {run}: {h} vs {hc}");
    }
    // Over a run near zero the face is vertical: (4c/γ) tan(45° + φ/2) (Das 2010), 8.79 m for this clay.
    let vertical =
        4.0 * p.cohesion.value() / g.value() * libm::tan(core::f64::consts::FRAC_PI_4 + 0.5 * p.friction.value());
    let h = stable_height(p.cohesion, p.friction, g, Meters::new(1e-9)).value();
    assert!((h - vertical).abs() < 1e-6, "{h} vs {vertical}");
}

/// Ground of `kind` 5 m deep with a trench `depth` metres deep, 1 m wide, 5 m long, dug by a tool.
pub(super) fn trench(kind: SoilKind, depth: i64) -> World {
    dug(MacroMap::flat(0, Strata::new(&[(kind, 5 * PER_METER)])), depth)
}

/// [`trench`] in `ground`.
fn dug(ground: MacroMap, depth: i64) -> World {
    let mut w = World::new(ground);
    for z in -20..20 {
        for x in 0..8 {
            let c = CellPos::new(x, z);
            w.set_bank(c, i32::try_from(w.solid_units(c) - depth * PER_METER).unwrap());
        }
    }
    w
}

/// Caves and settles until quiet; returns the ticks caved.
pub(super) fn settle(w: &mut World) -> u64 {
    let mut caved = 0;
    for _ in 0..3000 {
        let c = cave_pass(w);
        let r = relax_pass(w);
        caved += c;
        if c == 0 && r == 0 && w.unstable_count() == 0 {
            return caved;
        }
    }
    panic!("never settled");
}

#[test]
fn a_trench_in_sand_caves_and_every_caved_tick_is_loose_soil() {
    let mut w = trench(SoilKind::Sand, 1);
    let caved = settle(&mut w);
    assert!(caved > 0, "a vertical 1 m face in sand stood");
    assert_eq!(w.total().total(), caved, "loose soil is not exactly the bank that failed");
    // The bank lost exactly the caved mass: units below the macro ground outside the trench, times 1900 ticks.
    let mut units = 0i64;
    for z in -40..40 {
        for x in -24..32 {
            let c = CellPos::new(x, z);
            if !((0..8).contains(&x) && (-20..20).contains(&z)) {
                units += w.original_units(c) - w.solid_units(c);
            }
        }
    }
    assert_eq!(u64::try_from(units).unwrap() * 1900, caved);
}

#[test]
fn a_one_metre_trench_in_firm_clay_stands_and_a_ten_metre_cut_caves() {
    let mut w = trench(SoilKind::Clay, 1);
    assert_eq!(settle(&mut w), 0, "firm clay (c = 28 kPa) holds a 1 m vertical face");
    let mut deep = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 20 * PER_METER)])));
    for z in -4..4 {
        for x in 0..8 {
            let c = CellPos::new(x, z);
            deep.set_bank(c, i32::try_from(deep.solid_units(c) - 10 * PER_METER).unwrap());
        }
    }
    assert!(cave_pass(&mut deep) > 0, "a 10 m vertical face stood past Culmann's 8.8 m");
}

#[test]
fn caving_gives_the_same_ground_on_one_thread_and_on_ten() {
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut w = trench(SoilKind::Loam, 2);
            for _ in 0..40 {
                cave_pass(&mut w);
                relax_pass(&mut w);
            }
            w
        })
    };
    assert_eq!(run(1), run(10));
}

/// A metre of loam stands by its own 5 kPa and 28°, `(4c/γ) tan(45° + φ/2)` of which is 1.94 m, and wet through, at Wong's 1.38 kPa and 38°, by 0.66 m: it
/// comes down. A shower's 0.3 m of wet over dry loam leaves it 3.9 kPa on the mean, 1.5 m, and it stands,
/// until rain that no longer soaks in runs into the cracks behind its edge: full of water they leave it 0.42 of that, 0.65 m.
#[test]
fn a_loam_trench_stands_a_shower_and_falls_in_a_downpour() {
    let loam = || MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 5 * PER_METER)]));
    let wet = 166;
    assert_eq!(settle(&mut dug(loam(), 1)), 0);
    let mut showered = dug(loam(), 1);
    for (x, z) in (-24..32).flat_map(|x| (-44..44).map(move |z| (x, z))) {
        showered.set_ground(CellPos::new(x, z), wet, Depths::default());
    }
    assert!(showered.unstable_count() > 0);
    assert_eq!(settle(&mut showered), 0);
    for (x, z) in (-24..32).flat_map(|x| (-44..44).map(move |z| (x, z))) {
        showered.set_ground(CellPos::new(x, z), 255, Depths::default());
    }
    assert!(settle(&mut showered) > 0);
    assert!(settle(&mut dug(loam().with_moisture(wet), 1)) > 0);
}

/// Frost to its floor holds up a face in damp sand that sand alone cannot, and the thaw brings it down.
#[test]
fn a_frozen_sand_face_stands_until_it_thaws() {
    let mut w = dug(MacroMap::flat(0, Strata::new(&[(SoilKind::Sand, 5 * PER_METER)])), 1);
    let ground = |w: &mut World, depths: Depths| {
        for (x, z) in (-24..32).flat_map(|x| (-44..44).map(move |z| (x, z))) {
            w.set_ground(CellPos::new(x, z), 100, depths);
        }
    };
    ground(&mut w, Depths { frozen: 1_500_000_000, ..Depths::default() });
    assert_eq!(settle(&mut w), 0);
    ground(&mut w, Depths { frozen: 1_500_000_000, thawed: 1_200_000_000, ..Depths::default() });
    assert!(settle(&mut w) > 0);
}

/// A loam bank 2.4 m high, higher than the 1.94 m it stands by itself, stands while loose soil fills the trench before it to 1.5 m, and caves when that is
/// lifted out: nothing of the bank itself has changed then.
#[test]
fn a_bank_caves_when_the_soil_it_leant_on_is_taken() {
    let cells = || (-20..20).flat_map(|z| (0..8).map(move |x| CellPos::new(x, z)));
    let mut w = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 5 * PER_METER)])));
    // A unit of loose soil at a whole density ρ is ρ ticks.
    let heaped = u32::try_from(floor_u64(37_500.0 * SoilKind::Loam.params().loose_density.value()).unwrap()).unwrap();
    for c in cells() {
        w.set_bank(c, i32::try_from(-12 * PER_METER / 5).unwrap());
        assert!(w.deposit(c, SoilKind::Loam, heaped));
    }
    assert_eq!(cave_pass(&mut w), 0);
    assert_eq!((cave_pass(&mut w), w.unstable_count()), (0, 0));
    for c in cells() {
        let _ = w.lift_loose(c);
    }
    assert!(cave_pass(&mut w) > 0);
}

/// Whatever is dug, dropped, lifted, wetted or slides, the pass that looks only at the crests that see a change leaves none that a look at every crest
/// would bring down.
#[test]
fn a_look_near_what_changed_misses_no_face() {
    let mut w =
        World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, PER_METER), (SoilKind::Sand, 4 * PER_METER)])));
    let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
    let mut next = |below: i64| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        i64::try_from(seed >> 33).unwrap() % below
    };
    let mut caved = 0;
    for round in 0..60 {
        for _ in 0..25 {
            // The same few places over and over: soil is lifted where it was dropped, before banks that were dug.
            let at = CellPos::new(3 * next(12) - 18, 3 * next(12) - 18);
            let near = |x: i64, z: i64| CellPos::new(at.x + x, at.z + z);
            let (what, by) = (next(5), next(PER_METER / 2));
            for c in (0..4).flat_map(|z| (0..3).map(move |x| near(x, z))) {
                match what {
                    0 | 1 => w.set_bank(c, i32::try_from((w.solid_units(c) - by).max(-3 * PER_METER)).unwrap()),
                    2 => w.deposit_wide(c, SoilKind::Loam, u64::try_from(by).unwrap() * 1_300),
                    3 => {
                        let _ = w.lift_loose(c);
                    }
                    _ => w.set_ground(c, [60, 150, 240][usize::try_from(by % 3).unwrap()], Depths::default()),
                }
            }
        }
        for _ in 0..=round % 3 {
            caved += cave_pass(&mut w);
            relax_pass(&mut w);
        }
        // Until only what slides on its own is left, and nothing of that has moved since the last look.
        while w.unstable_count() > 0 {
            caved += cave_pass(&mut w);
        }
        for key in w.patch_keys() {
            w.unsettle(key);
        }
        assert_eq!(cave_pass(&mut w), 0, "round {round}");
    }
    assert!(caved > 0);
}

/// Loam's least cohesion is Wong's 1.38 kPa of its wet row: `4 c / γ` is 0.268 m at the 2,102 kg/m³ it weighs full, 0.265 with a hundredth off. And no
/// kind's face, by any water in it, as heavy or as buoyant as it gets and over any run, holds less than what it is said to hold for sure.
#[test]
fn a_low_face_holds_whatever_its_water() {
    let full = saturated_density(SoilKind::Loam).value() * GRAVITY;
    let [dry, _] = sure(SoilKind::Loam).map(|units| units / 25_000.0);
    assert!((dry - 0.99 * 4.0 * 1_380.0 / full).abs() < 1e-4, "{dry} {full}");
    for kind in SoilKind::ALL {
        let sure = sure(kind).map(|units| units / 25_000.0);
        let weights = [saturated_density(kind), kind.params().bank_density, buoyant_density(kind)];
        for byte in (0..=u8::MAX).step_by(15) {
            let (cohesion, friction) = wet_strength(kind, f64::from(byte) / 255.0);
            for (weight, run) in weights.iter().flat_map(|w| [0.125, 0.5, 1.414].map(|run| (w, run))) {
                let gamma = PascalsPerMeter::new(weight.value() * GRAVITY);
                let cracked = Pascals::new(cohesion.value() * flooded_crack(friction, gamma));
                for (c, sure) in [cohesion, cracked].into_iter().zip(sure) {
                    let holds = stable_height(c, friction, gamma, Meters::new(run)).value();
                    assert!(holds >= sure, "{kind:?} at {byte}: {holds} {sure}");
                }
            }
        }
    }
}

/// The bound a crest is passed over by is never less than the vertical face's, and still no face of any kind, by any
/// water in it, as heavy or as buoyant as it gets and over any run the march looks along, holds less than it.
#[test]
fn the_shortest_run_a_crest_looks_along_holds_more_than_a_vertical_face() {
    for kind in SoilKind::ALL {
        let (bounds, vertical) = (surest(kind), sure(kind));
        assert!(bounds[0] >= vertical[0] && bounds[1] >= vertical[1], "{kind:?}: {bounds:?} {vertical:?}");
        let weights = [saturated_density(kind), kind.params().bank_density, buoyant_density(kind)];
        for byte in (0..=u8::MAX).step_by(15) {
            let (cohesion, friction) = wet_strength(kind, f64::from(byte) / 255.0);
            for (weight, cells) in weights.iter().flat_map(|w| [1.0, 4.0, 8.0].map(|cells| (w, cells))) {
                let gamma = PascalsPerMeter::new(weight.value() * GRAVITY);
                let cracked = Pascals::new(cohesion.value() * flooded_crack(friction, gamma));
                // The face rubs nothing where water seeps out of it, so no friction at all is the weakest it is.
                for rubs in [friction, Radians::new(0.0)] {
                    for (c, bound) in [cohesion, cracked].into_iter().zip(bounds) {
                        let run = Meters::new(cells * CELL.value());
                        let holds = stable_height(c, rubs, gamma, run).value();
                        assert!(holds >= bound / 25_000.0 - 1e-9, "{kind:?} at {byte} over {cells}: {holds} {bound}");
                    }
                }
            }
        }
    }
}

/// No face of any kind, by any water in its topsoil and any other's under it and at any run and way the march looks, holds less than what its crest
/// is passed over by; and where it is of one moisture, that is within 3 % of what it holds for most.
#[test]
fn a_face_passed_over_for_its_run_holds() {
    for kind in SoilKind::ALL {
        let (bounds, gamma) = (by_moisture(kind), gamma(kind));
        let at = |byte: u8| {
            let soil = Condition::wet(f64::from(byte) / 255.0).soil(kind, Meters::new(1.0));
            (soil.cohesion.value(), libm::tan(soil.friction.value()))
        };
        let (mut near, mut looked) = (0, 0);
        for (over, under) in (3..=u8::MAX).step_by(12).flat_map(|a| [a, 0, 100, 255].map(|b| (a, b))) {
            let ((c0, t0), (c1, t1)) = (at(over), at(under));
            let (c, friction) = (0.5 * (c0 + c1), Radians::new(libm::atan(0.5 * (t0 + t1))));
            let bounds = [over, under].map(|byte| &bounds[usize::from(byte / 8)]);
            for (n, c) in [c, c * flooded_crack(friction, gamma)].into_iter().enumerate() {
                for (diagonal, cells) in [(0, 0_u8), (0, 3), (0, 7), (1, 0), (1, 7)] {
                    let step = [1.0, core::f64::consts::SQRT_2][diagonal] * CELL.value();
                    let run = Meters::new((f64::from(cells) + 1.0) * step);
                    let holds = stable_height(Pascals::new(c), friction, gamma, run).value() * 25_000.0;
                    let bound =
                        bounds.map(|b| b[n][diagonal][usize::from(cells)]).into_iter().fold(f64::INFINITY, f64::min);
                    assert!(holds + 25.0 >= bound, "{kind:?} {over} {under} over {cells}: {holds} {bound}");
                    if over == under && n == 0 {
                        looked += 1;
                        near += u32::from(bound >= 0.97 * holds);
                    }
                }
            }
        }
        assert!(2 * near >= looked, "{kind:?}: {near} of {looked}");
    }
}
