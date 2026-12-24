//! Bodies whose surface wheels and tracks run on (`tyres-tracks-rail.md` §9 Q5): a ferry's deck, a low-loader's bed, a
//! ramp, a turntable. A tyre or a track on one stands on it by the same rows as on the ground, and every force it gets it
//! gives back to the body, at the place it got it: a car braking on a trailer pushes the trailer on.
//!
//! The surface is asked of the body's own shape, straight down from over the wheel or the shoe, so a ramp's slope is its
//! own and a wheel runs off an edge where its middle passes it. The grip is that of the tread's material on the body's
//! ([`kn_physics::friction`]), over the same tread's on concrete, with whatever lies on the body ([`kn_physics::Film`]).

use kn_math::DVec3;
use kn_physics::{BodyId, Face, Film, Material, RowSide, World, friction};
use kn_terrain_world::{CellPos, UNIT, World as Ground};
use kn_tyre::brush::Savkoor;
use kn_units::Meters;

use crate::{Road, RoadPoint};

/// How far over a point its surface is looked for, and how far under it, m: over a shoe's plate and what it has sunk by,
/// and under the middle of the largest wheel.
const OVER: f64 = 0.3;
const UNDER: f64 = 2.5;
/// The least a surface looks up to be stood on, its normal's height: 60° of slope.
const LEVEL: f64 = 0.5;

/// The decks of a world, by body.
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Decks {
    bodies: Vec<BodyId>,
}

/// One deck's surface as it stands.
#[derive(Clone)]
struct Surface {
    body: BodyId,
    face: Face,
    material: Material,
    film: Film,
}

/// The decks as a step starts ([`Decks::look`]).
#[derive(Clone, Default)]
pub struct Laid {
    surfaces: Vec<Surface>,
}

/// What a contact's tread is made of: a tyre's rubber or a track's steel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tread {
    /// Rubber.
    Rubber,
    /// Steel.
    Steel,
}

/// The decks over a road: whichever lies higher under a point.
#[derive(Clone, Copy)]
pub struct Over<'a, R> {
    laid: &'a Laid,
    road: R,
    tread: Tread,
}

impl Decks {
    /// Lets wheels and tracks run on `body`.
    pub fn add(&mut self, body: BodyId) {
        if !self.bodies.contains(&body) {
            self.bodies.push(body);
        }
    }

    /// Takes `body` off the list: what stands on it from the next step on stands on whatever else is there.
    pub fn remove(&mut self, body: BodyId) {
        self.bodies.retain(|&b| b != body);
    }

    /// The bodies.
    #[must_use]
    pub fn bodies(&self) -> &[BodyId] {
        &self.bodies
    }

    /// Renumbers its bodies, its world taken into another ([`World::absorb`]).
    pub fn renumber(&mut self, ids: &kn_physics::Absorbed) {
        for b in &mut self.bodies {
            *b = ids.body(*b);
        }
    }

    /// Where each stands now, for the wheels and tracks of one step.
    #[must_use]
    pub fn look(&self, world: &World) -> Laid {
        let surface = |&body: &BodyId| {
            let (face, material, film) = (world.face(body)?, world.material(body)?, world.film(body)?);
            Some(Surface { body, face, material, film })
        };
        Laid { surfaces: self.bodies.iter().filter_map(surface).collect() }
    }
}

impl Laid {
    /// Whether there is none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.surfaces.is_empty()
    }

    /// Has the solid shape of `wheel` leave every deck alone: its tyre stands on them for it. (A world draws and collides a wheel as whatever shape it was given, often a box whose
    /// corners stand out past the tread.)
    pub fn clear(&self, world: &mut World, wheel: BodyId) {
        for s in &self.surfaces {
            world.ignore_contacts(wheel, s.body);
        }
    }

    /// The highest deck under `at`, a wheel's middle or a shoe's bottom, as `tread` meets it.
    #[must_use]
    pub fn under(&self, at: DVec3, tread: Tread) -> Option<RoadPoint> {
        let (from, to) = (at + DVec3::Y * OVER, at - DVec3::Y * UNDER);
        let mut best: Option<(&Surface, DVec3, DVec3)> = None;
        for s in &self.surfaces {
            if let Some((point, normal)) = s.face.met(from, to)
                && normal.y >= LEVEL
                && best.is_none_or(|(_, p, _)| point.y > p.y)
            {
                best = Some((s, point, normal));
            }
        }
        let (s, point, normal) = best?;
        let tread = match tread {
            Tread::Rubber => Material::RUBBER,
            Tread::Steel => Material::STEEL,
        };
        let reference = friction((&tread, &Film::DRY), (&Material::CONCRETE, &Film::DRY));
        Some(RoadPoint {
            point,
            normal,
            grip: friction((&tread, &Film::DRY), (&s.material, &s.film)) / reference,
            sliding: Savkoor::DRY,
            young: s.material.youngs_modulus,
            poisson: s.material.poissons_ratio,
            soil: None,
            on: Some(s.body),
        })
    }

    /// [`Self::under`], where it lies no lower than the terrain's `ground` there.
    #[must_use]
    pub fn above(&self, ground: &Ground, at: DVec3, tread: Tread) -> Option<RoadPoint> {
        self.under(at, tread).filter(|d| {
            let cell = CellPos::under(Meters::new(d.point.x), Meters::new(d.point.z));
            d.point.y >= i32::try_from(ground.solid_units(cell)).map_or(0.0, f64::from) * UNIT.value()
        })
    }

    /// The decks over `road`, for tyres (`Tread::Rubber`) or tracks.
    #[must_use]
    pub fn over<R: Road>(&self, road: R, tread: Tread) -> Over<'_, R> {
        Over { laid: self, road, tread }
    }
}

impl<R: Road> Road for Over<'_, R> {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        let (deck, road) = (self.laid.under(at, self.tread), self.road.under(at));
        match (deck, road) {
            // Each read straight under the point: a road's own answer is the nearest point of its plane.
            (Some(d), Some(r)) => {
                let height =
                    r.point.y + (r.normal.x * (r.point.x - at.x) + r.normal.z * (r.point.z - at.z)) / r.normal.y;
                Some(if d.point.y >= height || height.is_nan() { d } else { r })
            }
            (d, r) => d.or(r),
        }
    }
}

/// A row's sides: its own bodies' and, on a deck, the deck's, which gets back what they get.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sides {
    list: [RowSide; 3],
    count: usize,
}

impl Sides {
    /// The side `own`, a second of the row's own if it has one, and on deck `on` the force `force` through `point` and the
    /// moment `moment` it gives them, turned about.
    pub(crate) fn new(
        (own, second): (RowSide, Option<RowSide>),
        on: Option<BodyId>,
        (force, point, moment): (DVec3, DVec3, DVec3),
    ) -> Self {
        let deck = on.map(|body| RowSide::Body { body, force: -force, point, moment: -moment });
        let (mut list, mut count) = ([own; 3], 1);
        for (slot, side) in list.iter_mut().skip(1).zip(second.into_iter().chain(deck)) {
            *slot = side;
            count += 1;
        }
        Self { list, count }
    }

    /// The sides as a world takes them.
    pub(crate) fn all(&self) -> &[RowSide] {
        self.list.get(..self.count).unwrap_or(&self.list)
    }
}
