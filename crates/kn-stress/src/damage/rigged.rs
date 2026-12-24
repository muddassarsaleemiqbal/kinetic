//! One of the testing machine's stations (`damage-wear.md` §8.2, bench 1): lifting gear for a tonne, each piece pulled harder and harder until it
//! gives ([`kn_couple_rigging::gear`]).
//!
//! From a beam overhead hang three shackles, pulled straight down, at 45° and square to the side, a hook, two slings of 13 mm wire rope, one round a
//! 100 mm drum and one over the edge of a plate 10 mm thick, and a 6 mm chain, which is a fifth longer when it goes at 45 kN. The shackle breaks at 59 kN in its line and at half that across it; the hook opens before it breaks at
//! 39 kN, and its latch lets go at 33.

use kn_couple_rigging::Chain;
use kn_couple_rigging::gear::{LATCH, hook_opens, shackle, wire_over};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{Kilograms, Meters, Newtons, Radians};

use super::rams::ram;

/// A frame, s, and how fast the pulls grow, N/s.
const FRAME: f64 = 1.0 / 60.0;
const GROWS: f64 = 3e3;
/// What they start at, N: enough that the links lie along their pulls and do not swing down first.
const FIRST: f64 = 5e3;
/// What the jacks' oil holds back a link's swing with, N·s/m.
const OIL: f64 = 500.0;
/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// The gear's working load limit, kg, and what a grade 8 hook breaks at over it (EN 1677-1).
const LIMIT: f64 = 1000.0;
const HOOK: f64 = 4.0;
/// The slings' rope, m, what it breaks at straight, N (a 13 mm 6 × 19 rope of 1770 N/mm², EN 12385-4: some 100 kN), its share in one leg of a sling's
/// limit being a fifth, and the two bends, m.
const ROPE: (f64, f64) = (0.013, 50e3);
const BENDS: [f64; 2] = [0.100, 0.010];
/// The chain's bar, m.
const BAR: f64 = 0.006;
/// A pulled link's length and thickness, m, how high the beam stands, and how far apart they hang.
const LINK: (f64, f64) = (0.6, 0.08);
const HIGH: f64 = 2.4;
const APART: f64 = 0.8;
/// How many hang there.
pub const HUNG: usize = 7;

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pulled {
    /// The pull on each, N.
    pub pull: f64,
    /// The pull each gave at, N, once it has: three shackles, straight, at 45° and square across; the hook; the rope round the drum and over the edge; the chain.
    pub gave_at: [Option<f64>; HUNG],
    /// How much wider the hook's throat stands, as a share.
    pub opened: f64,
    /// How much longer the chain stays, as a share.
    pub stretched: f64,
}

/// A piece of gear.
#[derive(Clone, Copy)]
enum Piece {
    /// A shackle pulled this far off its line, rad.
    Shackle(f64),
    Hook,
    /// A wire rope round this, m.
    Wire(f64),
    Chain,
}

/// The gear on its beam.
pub struct Rigged {
    world: World,
    hung: Vec<(BodyId, JointId, Piece)>,
    chain: Chain,
    shown: Pulled,
}

impl Rigged {
    /// The gear on its beam; `None` if the world refused some.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let floor = Shape::cuboid(DVec3::new(8.0, 0.2, 5.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).ok()?;
        let beam = Shape::cuboid(DVec3::new(0.2, 0.2, 6.0));
        let beam = world.add_body(&BodyDesc::fixed(beam, Material::STEEL, Pose::at(DVec3::Y * HIGH))).ok()?;
        let quarter = core::f64::consts::FRAC_PI_2;
        let [drum, edge] = BENDS;
        let all = [
            Piece::Shackle(0.0),
            Piece::Shackle(0.5 * quarter),
            Piece::Shackle(quarter),
            Piece::Hook,
            Piece::Wire(drum),
            Piece::Wire(edge),
            Piece::Chain,
        ];
        let mut hung = Vec::new();
        let (long, thick) = LINK;
        for (piece, k) in all.into_iter().zip(0_u8..) {
            let eye = DVec3::new(0.0, -0.15, (f64::from(k) - 3.0) * APART);
            let turn = DQuat::from_rotation_z(aside(piece));
            let shape = Shape::cuboid(DVec3::new(thick, long, thick));
            let pose = Pose::new(DVec3::Y * HIGH + eye + turn * DVec3::Y * (-0.5 * long), turn);
            let body = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose)).ok()?;
            world.ignore_contacts(beam, body);
            let ball = JointDesc::new(JointKind::Ball, eye, DVec3::Y * (0.5 * long), DVec3::X);
            hung.push((body, world.add_joint(beam, body, &ball).ok()?, piece));
            // The barrel of the ram under it, which it falls on: a little slimmer than the one that is seen.
            let up = eye.with_y(HIGH + eye.y) - stands(piece, k);
            let barrel = Shape::Cylinder { half_length: Meters::new(0.24), radius: Meters::new(0.05) };
            let at = Pose::new(
                stands(piece, k) + up.normalize_or(DVec3::Y) * 0.25,
                DQuat::from_rotation_arc(DVec3::X, up.normalize_or(DVec3::Y)),
            );
            world.add_body(&BodyDesc::fixed(barrel, Material::STEEL, at)).ok()?;
        }
        let chain = Chain::new(Meters::new(BAR));
        Some(Self { world, hung, chain, shown: Pulled { pull: FIRST, ..Pulled::default() } })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One frame: each pulled a little harder along its way.
    pub fn frame(&mut self) {
        for _ in 0..4 {
            self.shown.pull += GROWS * FRAME / 4.0;
            let pull = self.shown.pull;
            for ((body, _, piece), gave) in self.hung.iter().zip(self.shown.gave_at) {
                if gave.is_none()
                    && let Some(pose) = self.world.pose(*body)
                {
                    let (sin, cos) = det::sin_cos(aside(*piece));
                    let arm = pose.rotation * (DVec3::Y * (-0.5 * LINK.0));
                    // Its jack's oil stills it.
                    let swings = self.world.velocity(*body).map_or(DVec3::ZERO, |(v, w)| v + w.cross(arm));
                    let drawn = DVec3::new(sin, -cos, 0.0) * pull - swings * OIL;
                    self.world.apply_force(*body, drawn, pose.position + arm);
                }
            }
            self.world.step();
            for ((_, joint, piece), gave) in self.hung.iter().zip(&mut self.shown.gave_at) {
                let (None, Some(load), Some(frame)) =
                    (*gave, self.world.joint_load(*joint), self.world.joint_frame(*joint))
                else {
                    continue;
                };
                let force = frame.rotation * load.force;
                let felt = Newtons::new(force.length());
                let limit = Kilograms::new(LIMIT);
                let bears = match *piece {
                    // Either way along its line is its line.
                    Piece::Shackle(_) => {
                        shackle(limit, Radians::new(det::atan2(det::hypot(force.x, force.z), force.y.abs())))
                    }
                    Piece::Hook => {
                        self.shown.opened = self.shown.opened.max(hook_opens(felt, Newtons::new(G * LIMIT)));
                        Newtons::new(if self.shown.opened > LATCH { 0.0 } else { HOOK * G * LIMIT })
                    }
                    Piece::Chain => {
                        self.chain.pull(felt);
                        self.shown.stretched = self.chain.stretched;
                        self.chain.bears()
                    }
                    Piece::Wire(bend) => Newtons::new(ROPE.1 * wire_over(Meters::new(bend), Meters::new(ROPE.0))),
                };
                if felt.value() > bears.value() {
                    *gave = Some(pull);
                    self.world.break_joint_now(*joint);
                }
            }
        }
    }

    /// The rams that pull the links: foot and eye.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        let hung = self.hung.iter().zip(self.shown.gave_at).zip(0_u8..);
        hung.map(|(((body, _, piece), gave), k)| {
            let end = DVec3::Y * (0.02 - 0.5 * LINK.0);
            let eye = self.world.pose(*body).filter(|_| gave.is_none()).map(|p| p.transform_point(end));
            let foot = stands(*piece, k);
            ram(foot, eye, (DVec3::new(0.0, HIGH - 0.15, foot.z) - foot).normalize_or(DVec3::Y))
        })
        .collect()
    }

    /// What they show.
    #[must_use]
    pub const fn standing(&self) -> Pulled {
        self.shown
    }

    /// What no body shows, as boxes: each piece in its eye, and what the ropes go round.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let held = self.hung.iter().zip(0_u8..).map(|((_, _, piece), k)| {
            let at = DVec3::new(0.0, HIGH - 0.13, (f64::from(k) - 3.0) * APART);
            let size = match *piece {
                Piece::Shackle(_) => DVec3::new(0.09, 0.08, 0.05),
                Piece::Hook => DVec3::new(0.12, 0.14, 0.03),
                Piece::Wire(bend) => DVec3::new(bend, 0.1, 0.12),
                Piece::Chain => DVec3::new(0.02, 0.18, 0.02),
            };
            (size, Pose::at(at))
        });
        held.collect()
    }
}

/// Where the ram stands that pulls the `k`th piece: 2.1 m from its eye along its pull.
fn stands(piece: Piece, k: u8) -> DVec3 {
    let (sin, cos) = det::sin_cos(aside(piece));
    DVec3::new(0.0, HIGH - 0.15, (f64::from(k) - 3.0) * APART) + DVec3::new(sin, -cos, 0.0) * (LINK.0 + 1.55)
}

/// How far off its line a piece is pulled, rad.
const fn aside(piece: Piece) -> f64 {
    match piece {
        Piece::Shackle(aside) => aside,
        Piece::Hook | Piece::Wire(_) | Piece::Chain => 0.0,
    }
}

#[cfg(test)]
mod tests {
    use super::Rigged;

    /// By hand: six times a tonne straight, 0.7 and 0.5 of it aside; a hook 10 % open at `2.5 (10)^(1/6.85)` = 3.5 tonnes; 50 kN of rope by `1 − 0.5 / √(D / d)`, 0.82
    /// and 0.43; two bars of 6 mm at 800 N/mm².
    #[test]
    fn gear_gives_by_how_it_is_pulled() {
        let mut s = Rigged::new().unwrap();
        for _ in 0..60 * 19 {
            s.frame();
        }
        let shown = s.standing();
        println!("{shown:?}");
        assert!((shown.stretched - 0.2).abs() < 0.005);
        for (gave, by_hand) in shown.gave_at.iter().zip([58.8, 41.2, 29.4, 34.3, 41.0, 21.5, 45.2]) {
            assert!((gave.unwrap() / 1e3 / by_hand - 1.0).abs() < 0.02, "{by_hand}: {shown:?}");
        }
    }
}
