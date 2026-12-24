//! What a machine moves that is no body of its world's, for a drawing: wheels that are a tyre's or a rigid rim's rows on the ground alone,
//! and tracks. Each is read from the angle or the way the physics itself keeps, so that nothing a player sees at work stands still
//! (`PLAN.md` §14.2).

pub use kn_corrosion::Looks;
use kn_couple_dust::Dirt;
use kn_couple_terrain::Shoe;
use kn_couple_tree::Look;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, Shape, World};
use kn_terrain_soil::SoilKind;
use kn_units::Meters;

/// The drawn sprocket's pitch radius under a crawler whose tracks are shoes on ideal drives, and its shoes' pitch, m: the
/// excavators' (`crate::traction::excavator`), for a machine with neither.
const SPROCKET: f64 = 0.35;
const PITCH: f64 = 0.19;
/// Between a hull and its tracks, m.
const GAP: f64 = 0.05;
/// The road wheels drawn a metre of such a track.
const WHEELS: f64 = 2.5;

/// A wheel turning on its axle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Roll {
    /// Its radius and width, m.
    pub size: [f64; 2],
    /// Its middle, its own `x` along the axle to its left, turned as far as it has rolled.
    pub place: Pose,
    /// How it turns, world axes, rad/s.
    pub spin: DVec3,
}

impl Roll {
    /// A wheel of `size` at `at`, whose own `x` it rolls ahead along, turned `turned` rad and turning at `rate` rad/s the way it rolls ahead.
    #[must_use]
    pub fn new(size: [f64; 2], at: Pose, (turned, rate): (f64, f64)) -> Self {
        // Its axle to the left, `-z`: rolling ahead turns it about that way.
        let axle = at.rotation * DQuat::from_rotation_arc(DVec3::X, DVec3::NEG_Z);
        let turned = turned.rem_euclid(core::f64::consts::TAU);
        let place = Pose::new(at.position, axle * DQuat::from_rotation_x(turned));
        Self { size, place, spin: axle * DVec3::X * rate }
    }

    /// The rigid wheel `shoe`, rolled as far as it has gone.
    #[must_use]
    pub fn of(world: &World, shoe: &Shoe) -> Option<Self> {
        let [radius, width] = shoe.size().map(kn_units::Meters::value);
        let turning = (shoe.ran().value() / radius, shoe.pace(world).value() / radius);
        Some(Self::new([radius, width], shoe.place(world)?, turning))
    }
}

/// A crawler's two tracks, as `kn_shell::crawler` draws them: their measures in the hull's frame, `x` ahead, the sprockets at the rear.
#[derive(Clone, Debug, PartialEq)]
pub struct Crawling {
    /// The hull they are under.
    pub hull: BodyId,
    /// The sprockets that are bodies of their own.
    pub sprockets: Vec<BodyId>,
    /// How far each track's sprocket has turned about the hull's `z`, rad, the left (−z) one's first.
    pub turned: [f64; 2],
    /// The length on the ground, m.
    pub run: f64,
    /// The sprocket's pitch radius, m.
    pub radius: f64,
    /// The tracks' middles either side of the hull's, m.
    pub gauge: f64,
    /// The shoes' width and pitch, m.
    pub shoe: [f64; 2],
    /// The shoes' underside, from the hull's middle, m.
    pub bottom: f64,
    /// Road wheels a track.
    pub wheels: u32,
}

impl Crawling {
    /// How wide the hull is between the tracks, m: a solver's hull stands over them as the whole machine does, and would hide them.
    #[must_use]
    pub fn between(&self) -> f64 {
        2.0 * (self.gauge - GAP) - self.shoe[0]
    }

    /// The tracks of `hull` that are flat `shoes` pressed on the ground, the left's then the right's, each rear to front, driven ideally:
    /// they go round as far as their shoes have gone over the ground.
    #[must_use]
    pub fn of(hull: BodyId, shoes: &[Shoe]) -> Option<Self> {
        let (left, right) = shoes.split_at_checked(shoes.len() / 2)?;
        let (first, last) = (left.first()?, left.last()?);
        let [long, wide] = first.size().map(kn_units::Meters::value);
        let run = last.local().x - first.local().x + long;
        let turned = |side: &[Shoe]| side.first().map_or(0.0, |s| -s.ran().value() / SPROCKET);
        let wheels = (1..32u32).take_while(|n| f64::from(*n) < WHEELS * run).last().unwrap_or(1);
        Some(Self {
            hull,
            sprockets: Vec::new(),
            turned: [turned(left), turned(right)],
            run,
            radius: SPROCKET,
            gauge: first.local().z.abs(),
            shoe: [wide, PITCH],
            bottom: first.local().y,
            wheels,
        })
    }
}

/// What a straight round thing is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rod {
    /// A tree's root.
    Root,
    /// A taut line.
    Line,
}

/// What a part of a machine is that the solver has only the ends of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Piece {
    /// A block in the machine's paint.
    Painted,
    /// A block of bare steel.
    Steel,
    /// A pane.
    Glass,
    /// A ram's barrel, round about its `x`.
    Barrel,
    /// Its plunger, round about its `x`.
    Plunger,
    /// Soil that lies in it, a block that grows less as it goes.
    Soil(SoilKind),
}

/// What machines move that is no body.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Moving {
    /// Their wheels.
    pub wheels: Vec<Roll>,
    /// Their tracks.
    pub tracks: Vec<Crawling>,
    /// Soil that runs down a hill, in slabs along its face: which slab of which slide each is, where it lies and its size, m.
    pub flows: Vec<([usize; 2], Pose, DVec3)>,
    /// Straight round things: what each is, its two ends and its width midway, m.
    pub rods: Vec<(Rod, [DVec3; 2], f64)>,
    /// The parts of trees that are no bodies.
    pub trees: Vec<Vec<(Look, Shape, Pose)>>,
    /// Flat panels: each one's size, m, where it is, and what hides its paint.
    pub panels: Vec<(DVec3, Pose, Looks)>,
    /// The parts of a machine whose solver has only what they join: what each is, its size, m, and where it is.
    pub pieces: Vec<(Piece, DVec3, Pose)>,
    /// The bodies whose [`Self::pieces`] show them whole: the solver's box for one is not drawn.
    pub clad: Vec<BodyId>,
}

impl Moving {
    /// Adds a ram of several plungers from its foot to its eye, `shut` long when none is out: its barrel, and the plungers one in the
    /// other with their diameters and the travel of `each`, the widest out first, as the oil sends them.
    pub(crate) fn telescopic(&mut self, [foot, eye]: [DVec3; 2], shut: f64, (plungers, each): ([f64; 4], f64)) {
        let way = (eye - foot).normalize_or(DVec3::Y);
        let turn = DQuat::from_rotation_arc(DVec3::X, way);
        let mut out = (eye - foot).length() - shut;
        let barrel = 0.94 * shut;
        let widest = plungers.iter().copied().fold(0.0, f64::max) + 0.024;
        let size = DVec3::new(barrel, widest, widest);
        self.pieces.push((Piece::Barrel, size, Pose::new(foot + way * (0.5 * barrel), turn)));
        let mut end = barrel;
        for (k, wide) in (1_u32..).zip(plungers) {
            let more = out.clamp(0.0, each);
            out -= more;
            // Shut, each still stands a finger out of the one round it.
            end += more + 0.012;
            let long = barrel - 0.02 * f64::from(k);
            let at = Pose::new(foot + way * (end - 0.5 * long), turn);
            self.pieces.push((Piece::Plunger, DVec3::new(long, wide, wide), at));
        }
    }

    /// Adds a machine's panels as dirty as they are, its body at `body`.
    pub fn guarded(&mut self, body: &Pose, dirt: &Dirt) {
        self.panels.extend(dirt.panels.iter().map(|p| {
            let [x, z] = p.size.map(Meters::value);
            (DVec3::new(x, 0.02, z), body.compose(&p.at), p.grime.looks())
        }));
    }

    /// Adds the rigid wheels among `shoes`.
    pub fn roll(&mut self, world: &World, shoes: &[Shoe]) {
        self.wheels.extend(shoes.iter().filter_map(|s| Roll::of(world, s)));
    }
}

pub(crate) mod build;
#[cfg(test)]
pub(crate) mod tests;
