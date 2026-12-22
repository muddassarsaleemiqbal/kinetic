//! The water standing and running on the ground (`air-water-hydro.md` §2.4, the rain bench): over the ground's own points,
//! at the ground plus the water's depth there, brown where soil hangs in it and clear where none does.
//!
//! What clods and grains hold back, a millimetre, is wet soil and not drawn ([`FILM`]); water just over that is all but
//! clear, so what comes and goes at that depth is not seen to flash. Where the water ends, its edge goes under the ground beside it instead of standing over
//! it.

use bevy::prelude::*;
use kn_couple_terrain::Drainage;
use kn_math::DVec3;
use kn_shell::draw::f32_of;
use kn_shell::land::{Land, Look, Point, Window};
use kn_terrain_soil::TICK;
use kn_terrain_world::{CELL, CellPos, PATCH_CELLS, PatchKey, World as Ground};
use kn_units::Meters;

#[cfg(test)]
mod tests;

/// The thinnest water drawn, m, a little over what does not run (`kn_water_surface::runoff::FILM`), and the depth it is fully
/// seen at.
const FILM: f64 = 1.1e-3;
const SEEN: f64 = 8e-3;
/// The depth a patch's water is brought up to date every beat over, m; shallower, it is in its turn.
const RUNS: f64 = 3e-3;
/// The steps its height is drawn in, m: a film gains less from the rain in a beat.
const STEP: f64 = 1e-4;
/// How far under the ground the water's edge goes, m.
const UNDER: f64 = 5e-3;
/// The soil in the water at which it is as brown as it gets, kg/m³: a few hundredths of its volume.
const MUDDY: f64 = 60.0;
/// The depth at which clear water is as dark as it gets, m.
const DARK: f64 = 0.4;
/// Clear water over soil, deep water, and mud, sRGB.
const CLEAR: [f32; 3] = [0.36, 0.52, 0.58];
const DEEP: [f32; 3] = [0.12, 0.26, 0.36];
const MUD: [f32; 3] = [0.5, 0.37, 0.23];
/// The number the water goes by among the lab's drawn grounds.
const NUMBER: usize = 1;

/// The ground and the water at a point: the ground's height and the water's depth, m, and the soil in it, kg/m³.
#[derive(Clone, Copy, Debug, Default)]
struct Spot {
    ground: f64,
    deep: f64,
    soil: f64,
}

impl Spot {
    /// What is at `cell`.
    fn at(ground: &Ground, run: &Drainage, cell: CellPos) -> Self {
        let deep = depth(ground, cell);
        let ticks: f64 = run.load(cell).iter().map(|&t| f64::from(t)).sum();
        let volume = deep * CELL.value() * CELL.value();
        let soil = if deep > FILM { ticks * TICK.value() / volume } else { 0.0 };
        Self { ground: ground.surface(cell), deep, soil }
    }

    fn wet(self) -> bool {
        self.deep > FILM
    }

    /// The water's top.
    const fn top(self) -> f64 {
        self.ground + self.deep
    }

    /// Its colour, sRGB, and how much of the ground it hides.
    fn colour(self) -> ([f32; 3], f32) {
        let brown = f32_of((self.soil / MUDDY).min(1.0));
        let dark = f32_of((self.deep / DARK).min(1.0));
        let seen = f32_of(((self.deep - FILM) / (SEEN - FILM)).clamp(0.0, 1.0));
        let mut rgb = [0.0; 3];
        for (((out, clear), deep), mud) in rgb.iter_mut().zip(CLEAR).zip(DEEP).zip(MUD) {
            let water = clear + (deep - clear) * dark;
            *out = water + (mud - water) * brown;
        }
        (rgb, seen * (0.55 + 0.35 * brown.max(dark)))
    }
}

/// The water standing on `cell`, m.
fn depth(ground: &Ground, cell: CellPos) -> f64 {
    let nm = ground.patch(PatchKey::of(cell)).and_then(|p| p.puddle_nm(cell)).unwrap_or(0);
    f64::from(nm) * 1e-9
}

/// Brings the water on `ground` up to date over `window`, with the ground under it.
pub(crate) fn show(land: &mut Land, ground: &Ground, run: &Drainage, window: Window, look: Look) {
    // Half a patch's diagonal, and the points beside it.
    let reach = 0.75 * metres(PATCH_CELLS);
    let near: Vec<([f64; 2], f64)> = ground
        .patch_keys()
        .into_iter()
        .filter(|&key| ground.patch(key).is_some_and(|p| p.puddles().iter().any(|&nm| f64::from(nm) * 1e-9 > RUNS)))
        .map(|key| {
            let o = key.origin();
            ([metres(o.x) + 0.5 * metres(PATCH_CELLS), metres(o.z) + 0.5 * metres(PATCH_CELLS)], reach)
        })
        .collect();
    let spot = |x: f64, z: f64| Spot::at(ground, run, CellPos::under(Meters::new(x), Meters::new(z)));
    land.flood(NUMBER, (window, DVec3::ZERO), &near, look, |x, z| {
        let here = spot(x, z);
        if here.wet() {
            return point(here, None);
        }
        let q = window.quad;
        let dry = |dx: f64, dz: f64| {
            let cell = CellPos::under(Meters::new(x + dx), Meters::new(z + dz));
            depth(ground, cell) <= FILM
        };
        if [-q, 0.0, q].into_iter().all(|dz| [-q, 0.0, q].into_iter().all(|dx| dry(dx, dz))) {
            return point(here, None);
        }
        let beside = [-q, 0.0, q].into_iter().flat_map(|dz| [-q, 0.0, q].map(|dx| spot(x + dx, z + dz)));
        // The lowest: water stands level against a wall, and must not show over the ground at its foot.
        point(here, beside.filter(|s| s.wet()).min_by(|a, b| a.top().total_cmp(&b.top())))
    });
}

/// The water at a point: its own top and colour where it is `here`; where it is not, under the ground, and level with the
/// lowest water `beside` it where that is lower still, in that water's colour.
fn point(here: Spot, beside: Option<Spot>) -> Point {
    let edge = here.ground - UNDER;
    let (high, of) = match beside {
        _ if here.wet() => (here.top(), here.colour()),
        // Still water keeps its colour up to the wall it stands against; running water thins out to its edge.
        Some(s) if s.top() < edge => (s.top(), s.colour()),
        Some(s) => (edge, (s.colour().0, 0.0)),
        None => (edge, (CLEAR, 0.0)),
    };
    let ([r, g, b], hides) = of;
    let high = STEP * libm::round(high / STEP);
    Point { high, colour: Color::srgba(r, g, b, hides).to_linear().to_f32_array() }
}

/// `cells` cells, m: exact, a cell being 2⁻³ m.
fn metres(cells: i64) -> f64 {
    i32::try_from(cells).map_or(0.0, |c| f64::from(c) * CELL.value())
}
