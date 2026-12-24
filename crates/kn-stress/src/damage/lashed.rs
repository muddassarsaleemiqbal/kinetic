//! One of the testing machine's stations (`damage-wear.md` §8.2, bench 1): a lorry's deck that tips, with three crates of a tonne on
//! it, planed wood on wood ([`kn_couple_rigging::Lashing`]).
//!
//! The first lies there on its friction, 0.45, and goes at 24°. The second has a strap over it that a hand has drawn tight, 500 N: it goes hardly later. The third's was
//! ratcheted to 5 kN, half of which reaches its far side: pressed down by 7.5 kN beside its own 9.8, it stays to 42°.

use kn_couple_rigging::{Edge, Lashing, Web};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons};

use super::rams::ram;

/// The crates' size, m, their mass, kg, and wood's friction on wood (EN 12195-1, planed wood on a wooden floor).
const CRATE: DVec3 = DVec3::new(1.2, 0.7, 1.2);
const HEAVY: f64 = 1000.0;
const RUB: f64 = 0.45;
/// The deck's length, thickness and width, m, its hinge's height, how fast it tips, rad/s, and how far.
const DECK: DVec3 = DVec3::new(3.0, 0.15, 5.6);
const HIGH: f64 = 0.6;
const TIPS: f64 = 0.035;
const MOST: f64 = 0.87;
/// What holds the deck to its pace, N·m·s/rad: a tenth of a percent of it under the three.
const HOLDS: f64 = 1e9;
/// What each strap is drawn to, N.
const DRAWN: [Option<f64>; 3] = [None, Some(500.0), Some(5_000.0)];
/// The steps the crates have to settle in.
const SETTLES: usize = 60;
/// How far a crate has gone when it is said to slide, m.
const GONE: f64 = 0.005;

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tipped {
    /// The deck's slope, rad.
    pub slope: f64,
    /// The slope each crate went at, rad, once it has.
    pub went_at: [Option<f64>; 3],
    /// The hardest pull in each one's strap, N.
    pub pulls: [f64; 3],
}

/// The deck and its crates.
pub struct Lashed {
    world: World,
    deck: BodyId,
    hinge: JointId,
    crates: Vec<(BodyId, Option<Lashing>)>,
    shown: Tipped,
}

impl Lashed {
    /// The deck level, the crates on it and their straps drawn; `None` if the world refused one.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let ground = Shape::cuboid(DVec3::new(14.0, 0.2, 9.0));
        let ground = BodyDesc::fixed(ground, Material::CONCRETE, Pose::at(DVec3::new(-3.0, -0.1, 0.0)));
        let ground = world.add_body(&ground).ok()?;
        let wood = Material { friction: RUB, ..Material::WOOD };
        let middle = DVec3::new(0.0, HIGH, 0.0);
        let deck = world.add_body(&BodyDesc::dynamic(Shape::cuboid(DECK), wood, Pose::at(middle))).ok()?;
        world.ignore_contacts(ground, deck);
        let edge = DVec3::new(-0.5 * DECK.x, HIGH, 0.0);
        let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
        let on_ground = edge - DVec3::new(-3.0, -0.1, 0.0);
        let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, on_ground, edge - middle, DVec3::X);
        (hinge.frame_parent, hinge.frame_child) = (turn, turn);
        let hinge = world.add_joint(ground, deck, &hinge).ok()?;
        let volume = CubicMeters::new(CRATE.x * CRATE.y * CRATE.z);
        let packed = Material { density: Kilograms::new(HEAVY) / volume, ..wood };
        let mut crates = Vec::new();
        let top = 0.5 * DECK.y;
        for (z, drawn) in [-1.8, 0.0, 1.8].into_iter().zip(DRAWN) {
            let at = middle + DVec3::new(0.3, top + 0.5 * CRATE.y, z);
            let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(CRATE), packed, Pose::at(at))).ok()?;
            let sides = [0.5 * CRATE.z, -0.5 * CRATE.z];
            let corners = sides.map(|s| Edge { at: DVec3::new(0.0, 0.5 * CRATE.y, s), radius: Meters::new(0.03) });
            let anchors = sides.map(|s| DVec3::new(0.3, top, z + s));
            let web = Web::polyester(Newtons::new(25e3));
            let strap = match drawn {
                Some(pull) => {
                    let mut strap = Lashing::new(&world, [deck, body], anchors, corners.to_vec(), web)?;
                    strap.ratchet(&world, Newtons::new(pull));
                    Some(strap)
                }
                None => None,
            };
            crates.push((body, strap));
        }
        let mut made = Self { world, deck, hinge, crates, shown: Tipped::default() };
        // The crates settle under their straps, and the driver pulls them up again.
        for _ in 0..SETTLES {
            made.step(0.0);
        }
        for ((_, strap), drawn) in made.crates.iter_mut().zip(DRAWN) {
            if let (Some(strap), Some(pull)) = (strap, drawn) {
                strap.ratchet(&made.world, Newtons::new(pull));
            }
        }
        Some(made)
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// A step with the deck tipping at `pace`, rad/s.
    fn step(&mut self, pace: f64) {
        let (torque, damping) = (NewtonMeters::new(HOLDS * pace), NewtonMeterSecondsPerRadian::new(HOLDS));
        self.world.set_joint_drive(self.hinge, Drive::Torque { torque, damping });
        for strap in self.crates.iter_mut().filter_map(|(_, strap)| strap.as_mut()) {
            // Between a crate and a deck that both move: the world takes its rows.
            let _ = strap.step(&mut self.world);
        }
        self.world.step();
    }

    /// One frame: the deck a little steeper.
    pub fn frame(&mut self) {
        for _ in 0..4 {
            self.step(if self.shown.slope < MOST { TIPS } else { 0.0 });
        }
        let Some(deck) = self.world.pose(self.deck) else { return };
        let along = deck.rotation * DVec3::X;
        self.shown.slope = det::atan2(along.y, along.x);
        for (((body, strap), at), pull) in self.crates.iter().zip(&mut self.shown.went_at).zip(&mut self.shown.pulls) {
            // Its foot, so that it does not count when it only leans.
            let foot = |p: Pose| p.transform_point(DVec3::Y * (-0.5 * CRATE.y));
            let lies = self.world.pose(*body).map(|p| deck.inverse().transform_point(foot(p)).x);
            if at.is_none() && lies.is_some_and(|x| (x - 0.3).abs() > GONE) {
                *at = Some(self.shown.slope);
            }
            *pull = strap.iter().flat_map(Lashing::pulls).map(Newtons::value).fold(0.0, f64::max);
        }
    }

    /// The ram under the deck: foot and eye.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        let eye = self.world.pose(self.deck).map(|p| p.transform_point(DVec3::new(0.3, -0.5 * DECK.y - 0.025, 0.0)));
        vec![ram(DVec3::new(0.3, 0.06, 0.0), eye, DVec3::Y)]
    }

    /// What they show.
    #[must_use]
    pub const fn standing(&self) -> Tipped {
        self.shown
    }

    /// What no body shows, as boxes: the straps, 50 mm wide.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        let Some(deck) = self.world.pose(self.deck) else { return out };
        let ahead = deck.rotation * DVec3::X;
        for strap in self.crates.iter().filter_map(|(_, strap)| strap.as_ref()).filter(|s| !s.worn().1) {
            let points = strap.points(&self.world).unwrap_or_default();
            for (a, b) in points.iter().zip(points.iter().skip(1)) {
                let run = *b - *a;
                let z = run.normalize_or_zero();
                let y = z.cross(ahead).normalize_or_zero();
                let turn = DQuat::from_mat3(&kn_math::DMat3::from_cols(y.cross(z), y, z)).normalize();
                // Just proud of the wood, and a little past its corners, so that no end lies in the face of what it goes round.
                out.push((DVec3::new(0.05, 0.01, run.length() + 0.006), Pose::new((*a + *b) * 0.5, turn)));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::Lashed;

    /// Each goes where `tan θ = μ (1 + F / (m g cos θ))` has it: at 24.2°, at 25.5° with 750 N down on it, and at 42.3° with 7.5 kN.
    #[test]
    fn a_strap_drawn_tight_holds_a_crate_that_would_slide() {
        let mut s = Lashed::new().unwrap();
        for _ in 0..60 * 25 {
            s.frame();
        }
        let shown = s.standing();
        println!("{shown:?}");
        for (at, by_hand) in shown.went_at.iter().zip([24.2_f64, 25.5, 42.3]) {
            assert!((at.unwrap().to_degrees() - by_hand).abs() < 1.5, "{shown:?}");
        }
    }
}
