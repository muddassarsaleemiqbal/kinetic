//! Drawn ground that machines work (`docs/design/look-stability.md`, MS-11): tiles on a lattice that never moves, each made
//! again in the very beat its ground changed, and only then.
//!
//! Made whole every half second, the ground was drawn up to half a second behind the solver's, so a rut came a machine's
//! length at a time and shoes sank into soil that had already given way (#157); and as its square followed the machines,
//! every point of it was read from another place.

use bevy::asset::RenderAssetUsages;
use bevy::ecs::system::SystemParam;
use bevy::platform::collections::{HashMap, HashSet};
use bevy::prelude::*;
use kn_math::DVec3;

use crate::draw::f32_of;
use crate::stage::Placed;

/// Quads along a tile's side.
const SIDE: i32 = 16;
/// Tiles nothing is near are looked at in turn, each once in this many beats: soil slides and rain falls there too.
const TURN: u32 = 30;

/// A point of the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// Its height, m.
    pub high: f64,
    /// Its colour, linear.
    pub colour: [f32; 4],
}

/// The part of a ground to draw: a square of `side` metres round `middle` (x and z), in quads of `quad` metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Window {
    /// Its middle.
    pub middle: [f64; 2],
    /// Its side, m.
    pub side: f64,
    /// A quad's side, m.
    pub quad: f64,
}

impl Window {
    /// A tile's side, m.
    fn tile(&self) -> f64 {
        self.quad * f64::from(SIDE)
    }

    /// The tile `at` lies in, counted from the lab's origin.
    fn over(&self, at: [f64; 2]) -> [i32; 2] {
        at.map(|x| whole((x / self.tile()).floor()))
    }

    /// The tiles that come within `reach` of `at`.
    fn round(&self, at: [f64; 2], reach: f64) -> impl Iterator<Item = [i32; 2]> + use<> {
        let [x0, z0] = self.over(at.map(|x| x - reach));
        let [x1, z1] = self.over(at.map(|x| x + reach));
        (x0..=x1).flat_map(move |x| (z0..=z1).map(move |z| [x, z]))
    }

    /// The tiles of the square.
    fn tiles(&self) -> impl Iterator<Item = [i32; 2]> + use<> {
        self.round(self.middle, 0.5 * self.side)
    }

    /// Whether a tile drawn before stays: as far again as the square reaches. One taken away at its very edge would come
    /// and go as a machine turns.
    fn keeps(&self, tile: [i32; 2]) -> bool {
        let off = |(t, m): (i32, f64)| ((f64::from(t) + 0.5) * self.tile() - m).abs();
        tile.into_iter().zip(self.middle).map(off).all(|far| far <= self.side + self.tile())
    }
}

/// `v`, a whole number, as one. A tile 2³¹ tiles out is past any ground.
#[expect(clippy::as_conversions, reason = "a whole number, and the cast saturates")]
fn whole(v: f64) -> i32 {
    v as i32
}

/// How the drawn grounds are brought up to date.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Look {
    /// Tiles not drawn yet are made: the window moved.
    Missing,
    /// After a beat: also what lies near something that works the ground, and some of the rest in turn.
    Beat,
    /// All of it: it is coloured another way.
    All,
}

/// What a drawn ground is of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Skin {
    /// Soil, rock or a road: each triangle flat, and dull.
    Ground,
    /// Water over one of them: level to the light, a little shiny, and seen through as far as its points' colours say.
    Water,
}

/// A tile as it is drawn.
struct Tile {
    entity: Entity,
    mesh: Handle<Mesh>,
    points: Vec<Point>,
}

/// What is drawn at a point's x and z, m.
type At<'a> = &'a dyn Fn(f64, f64) -> Point;

/// A tile's ground, by its number, what of it the tile is of, and its place.
type Key = (usize, Skin, [i32; 2]);

/// The tiles drawn.
#[derive(Resource, Default)]
pub struct Lands {
    on: HashMap<Key, Tile>,
    quads: HashMap<usize, f64>,
    /// The tiles something was near in the last beat: what fell there is no longer near anything.
    worked: HashMap<usize, Vec<[i32; 2]>>,
    paints: HashMap<Skin, Handle<StandardMaterial>>,
    /// How many beats each ground has been drawn after: one count for all would have a ground of two looked at in every
    /// other turn only, and half of it never.
    beats: HashMap<usize, u32>,
}

/// The grounds a lab draws.
#[derive(SystemParam)]
pub struct Land<'w, 's> {
    commands: Commands<'w, 's>,
    lands: ResMut<'w, Lands>,
    meshes: ResMut<'w, Assets<Mesh>>,
    materials: ResMut<'w, Assets<StandardMaterial>>,
}

impl Land<'_, '_> {
    /// Draws `window` of the lab's `n`th ground, whose own origin lies at `aside`, from what it is `at` a point's x and z
    /// now. What works it is at `near`: where, and how far it reaches round it, m.
    pub fn show(
        &mut self,
        n: usize,
        place: (Window, DVec3),
        near: &[([f64; 2], f64)],
        look: Look,
        at: impl Fn(f64, f64) -> Point,
    ) {
        self.lay(n, place, near, look, &[(Skin::Ground, &at)]);
    }

    /// The same with the water standing or running on it. A tile of the ground and the water over it are brought up to
    /// date together: water drawn over the ground of some beats ago lies in one plane with it here and there, where the
    /// ground has gone up or down by as much as the water is deep.
    pub fn show_wet(
        &mut self,
        n: usize,
        place: (Window, DVec3),
        near: &[([f64; 2], f64)],
        look: Look,
        (at, water): (impl Fn(f64, f64) -> Point, impl Fn(f64, f64) -> Point),
    ) {
        self.lay(n, place, near, look, &[(Skin::Ground, &at), (Skin::Water, &water)]);
    }

    fn lay(
        &mut self,
        n: usize,
        (window, aside): (Window, DVec3),
        near: &[([f64; 2], f64)],
        look: Look,
        skins: &[(Skin, At)],
    ) {
        if self.lands.quads.insert(n, window.quad).is_some_and(|q| q.to_bits() != window.quad.to_bits()) {
            self.take(|(k, _, _), _| *k == n);
            self.lands.worked.remove(&n);
        }
        self.take(|(k, _, tile), _| *k == n && !window.keeps(*tile));
        let wanted: HashSet<[i32; 2]> = window.tiles().collect();
        let on = |lands: &Lands, t: [i32; 2]| skins.iter().all(|&(skin, _)| lands.on.contains_key(&(n, skin, t)));
        let mut due: Vec<[i32; 2]> = wanted.iter().copied().filter(|&t| !on(&self.lands, t)).collect();
        if look == Look::Beat {
            let beats = self.lands.beats.entry(n).or_default();
            *beats = beats.wrapping_add(1);
            let now: Vec<[i32; 2]> = near.iter().flat_map(|&(p, reach)| window.round(p, reach)).collect();
            due.extend(&now);
            due.extend(self.lands.worked.insert(n, now).unwrap_or_default());
        }
        if look != Look::Missing {
            let turn = self.lands.beats.get(&n).map_or(0, |b| b % TURN);
            let drawn =
                self.lands.on.keys().filter(|(k, skin, _)| *k == n && *skin == Skin::Ground).map(|(_, _, t)| *t);
            due.extend(drawn.filter(|t| look == Look::All || turned(*t) == turn));
        }
        let mut seen: HashSet<[i32; 2]> = HashSet::default();
        while let Some(tile) = due.pop() {
            let within = wanted.contains(&tile) || on(&self.lands, tile);
            if !within || !seen.insert(tile) {
                continue;
            }
            let mut changed = false;
            for &(skin, at) in skins {
                changed |= self.tile((n, skin, tile), (&window, aside), at);
            }
            if changed {
                // Its edges are its neighbours' too: brought up to date alone, it would gape at them.
                let [x, z] = tile;
                due.extend((-1..=1).flat_map(|i| (-1..=1).map(move |j| [x + i, z + j])));
            }
        }
    }

    /// Brings a tile up to date; whether one already drawn had changed.
    fn tile(&mut self, key: Key, (window, aside): (&Window, DVec3), at: &dyn Fn(f64, f64) -> Point) -> bool {
        let (_, skin, place) = key;
        let [west, north] = place.map(|t| f64::from(t) * window.tile());
        let side = 0..=SIDE;
        let points: Vec<Point> = side
            .clone()
            .flat_map(|i| side.clone().map(move |j| [i, j].map(f64::from)))
            .map(|[i, j]| at(west + j * window.quad, north + i * window.quad))
            .collect();
        if let Some(tile) = self.lands.on.get_mut(&key) {
            if tile.points == points {
                return false;
            }
            // The handle is held here, so its place in the store is still there.
            let _ = self.meshes.insert(&tile.mesh, mesh(&points, window.quad, skin));
            self.commands.entity(tile.entity).insert(seen(&points, skin));
            tile.points = points;
            return true;
        }
        let paint = self.lands.paints.entry(skin).or_insert_with(|| self.materials.add(paint(skin)));
        let made = self.meshes.add(mesh(&points, window.quad, skin));
        let place = Placed::at(aside + DVec3::new(west, 0.0, north));
        let entity =
            self.commands.spawn((Mesh3d(made.clone()), MeshMaterial3d(paint.clone()), place, seen(&points, skin))).id();
        self.lands.on.insert(key, Tile { entity, mesh: made, points });
        false
    }

    /// Takes away the tiles `gone` says.
    fn take(&mut self, gone: impl Fn(&Key, &Tile) -> bool) {
        let commands = &mut self.commands;
        self.lands.on.retain(|key, tile| {
            let goes = gone(key, tile);
            if goes {
                commands.entity(tile.entity).despawn();
            }
            !goes
        });
    }
}

/// Takes every ground away, where another bench comes on: run before it is drawn.
pub fn clear(mut commands: Commands, mut lands: ResMut<Lands>) {
    for (_, tile) in lands.on.drain() {
        commands.entity(tile.entity).despawn();
    }
    lands.quads.clear();
    lands.worked.clear();
    lands.beats.clear();
}

/// The beat of [`TURN`] a tile is looked at in, when nothing is near it.
fn turned([x, z]: [i32; 2]) -> u32 {
    x.wrapping_mul(7).wrapping_add(z.wrapping_mul(13)).unsigned_abs() % TURN
}

/// A skin's paint; its colours are its points'.
fn paint(skin: Skin) -> StandardMaterial {
    let (perceptual_roughness, alpha_mode) = match skin {
        Skin::Ground => (0.95, AlphaMode::Opaque),
        Skin::Water => (0.25, AlphaMode::Blend),
    };
    StandardMaterial { base_color: Color::WHITE, perceptual_roughness, alpha_mode, ..default() }
}

/// Whether there is anything to see of a tile: of water, a point that is not clear.
fn seen(points: &[Point], skin: Skin) -> Visibility {
    let clear = |p: &Point| p.colour[3] <= 0.0;
    if skin == Skin::Water && points.iter().all(clear) { Visibility::Hidden } else { Visibility::Inherited }
}

/// A tile's mesh, from its north-west corner: each triangle of its own colours, and flat. Water's is level to the light
/// whatever it runs over: its ripples are finer than a quad, and facets would glint as it runs.
fn mesh(points: &[Point], quad: f64, skin: Skin) -> Mesh {
    use bevy::mesh::PrimitiveTopology;
    let (mut positions, mut colours) = (Vec::new(), Vec::new());
    let n = SIDE + 1;
    let quads = (0..SIDE).flat_map(|i| (0..SIDE).map(move |j| (i, j)));
    let corners = quads.flat_map(|(i, j)| {
        let [a, b, c, d] = [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)];
        [a, b, c, c, b, d]
    });
    for (i, j) in corners {
        let Some(p) = usize::try_from(i * n + j).ok().and_then(|k| points.get(k)) else { continue };
        positions.push([f64::from(j) * quad, p.high, f64::from(i) * quad].map(f32_of));
        colours.push(p.colour);
    }
    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours);
    match skin {
        Skin::Ground => mesh.compute_flat_normals(),
        Skin::Water => {
            let level = vec![[0.0, 1.0, 0.0]; mesh.count_vertices()];
            mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, level);
        }
    }
    mesh
}

#[cfg(test)]
mod tests;
