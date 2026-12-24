//! Two of the testing machine's stations (`damage-wear.md` §8.2, bench 1): what a beam loses where nothing holds it
//! sideways, and what aluminium loses where it is welded (`damage-wear-structure.md` §3.2 item 2, §4.2 item 2).
//!
//! - **Tip:** two 6 m IPE 200 beams in S355 pushed down at their middles alike, 1 kN a second. The one held sideways
//!   every metre stands; the other bows out sideways and rolls over at `χ_LT` of its plastic moment
//!   ([`kn_structure::Unbraced`], curve a, `C₁` 1.35), a third of what it is made of. Rolling, its middle leans `φ` and
//!   stands aside by `φ M_cr / N_cr,z`, the two together being the shape it buckles in, and no body shows it: it is
//!   drawn.
//! - **Alloy:** three 1 m tubes, 80 × 5 mm, out from a wall, a load at each one's end growing 400 N a second: 6082-T6
//!   clamped, the same welded all round, and 5083 welded ([`kn_structure::Tempered`]). In the world, on their own
//!   plastic hinges: the welded 6082 gives at half the clamped one's load, no later than the plain ship alloy, and tears
//!   off first.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Member, Pose, Section, Settings, Shape, World,
};
use kn_structure::{Curve, Ductility, Profile, Tempered, Unbraced};
use kn_units::{Meters, NewtonMeters, Pascals, Radians};

use super::rams::ram;

/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;
/// The steel beams' length, m, and between the held one's braces.
const SPAN: f64 = 6.0;
const HELD: f64 = 1.0;
/// The IPE 200: depth, width, web, flange, root, m.
const IPE: [f64; 5] = [0.2, 0.1, 0.0056, 0.0085, 0.012];
/// How fast the push on them rises, N/s, how fast the one that tips rolls on, rad/s, and as far as it goes, rad.
const PUSH: f64 = 1e3;
const ROLL: (f64, f64) = (0.25, 1.2);
/// Young's and the shear modulus of steel, and S355, Pa.
const STEEL: [f64; 3] = [210e9, 81e9, 355e6];
/// How high the beams lie, m, and how far apart.
const HIGH: f64 = 1.5;
const APART: f64 = 1.6;
/// Pieces a beam is drawn in along it.
const PIECES: u32 = 12;

/// The tubes: length, diameter and wall, m, and how fast the load at each one's end grows, N/s.
const TUBE: [f64; 3] = [1.0, 0.08, 0.005];
const GROWS: f64 = 400.0;
/// 5083-O's least elongation in the heat of its weld, and 6082's there (EN 1999-1-1 table 3.2b's `A` less by half, an
/// estimate).
const STRETCH: [f64; 3] = [0.10, 0.06, 0.16];

/// How the beam that nothing holds stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tipping {
    /// The push at each beam's middle, N, and the most the held one could take.
    pub push: f64,
    /// What the held one could take, N.
    pub held_takes: f64,
    /// What the other can, N.
    pub free_takes: f64,
    /// How far it has rolled over, rad.
    pub roll: f64,
}

/// The two beams under their rams.
#[derive(Clone, Copy, Debug)]
pub struct Tip {
    free: Unbraced,
    held: Unbraced,
    push: f64,
    /// The moment it carries, once it has tipped, and its roll.
    tipped: Option<(f64, f64)>,
}

impl Tip {
    /// The beams at the start of their push.
    #[must_use]
    pub fn new() -> Self {
        let [depth, width, web, flange, root] = IPE.map(Meters::new);
        let [modulus, shear_modulus, yield_strength] = STEEL.map(Pascals::new);
        let section = Profile::I { depth, width, web, flange, root }.properties();
        // A push at the middle, and between close braces a moment near even.
        let beam = |length: f64, shape: f64| Unbraced {
            section,
            modulus,
            shear_modulus,
            yield_strength,
            length: Meters::new(length),
            shape,
        };
        Self { free: beam(SPAN, 1.35), held: beam(HELD, 1.0), push: 0.0, tipped: None }
    }

    /// One frame: the push raised until it tips, then the roll.
    pub fn frame(&mut self) {
        let most = self.free.resistance(Curve::A);
        match &mut self.tipped {
            None => {
                self.push += PUSH * FRAME;
                if self.push * SPAN / 4.0 >= most.value() {
                    self.tipped = Some((most.value(), 0.0));
                }
            }
            Some((moment, roll)) => {
                *roll = (*roll + ROLL.0 * FRAME).min(ROLL.1);
                *moment = self.free.after_tipping(Radians::new(*roll), most).value();
                // The same rams push on both: the one that has tipped sets what they can.
                self.push = *moment * 4.0 / SPAN;
            }
        }
    }

    /// How it stands.
    #[must_use]
    pub fn standing(&self) -> Tipping {
        let push = |m: NewtonMeters| 4.0 * m.value() / SPAN;
        Tipping {
            push: self.push,
            held_takes: push(self.held.resistance(Curve::A)),
            free_takes: push(self.free.resistance(Curve::A)),
            roll: self.tipped.map_or(0.0, |(_, roll)| roll),
        }
    }

    /// How far the beams sag at their middles, and how far aside the free one goes there for each radian it rolls, m.
    fn sways(&self) -> [f64; 2] {
        let [modulus, _, _] = STEEL;
        let section = &self.free.section;
        let sag = self.push * SPAN.powi(3) / (48.0 * modulus * section.major.second_moment.value());
        // The buckled shape.
        let pi = core::f64::consts::PI;
        let sideways = pi * pi * modulus * section.minor.second_moment.value() / (SPAN * SPAN);
        [sag, self.free.critical().value() / sideways]
    }

    /// The rams on their middles: foot and eye.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        let [sag, aside] = self.sways();
        let beam = |(z, roll): (f64, f64)| {
            let foot = DVec3::new(0.0, HIGH + 1.0, z);
            let up = DQuat::from_rotation_x(roll) * (DVec3::Y * (0.5 * IPE[0] + 0.02));
            ram(foot, Some(DVec3::new(0.0, HIGH - sag, z + aside * roll) + up), DVec3::NEG_Y)
        };
        [(-0.5 * APART, 0.0), (0.5 * APART, self.standing().roll)].map(beam).to_vec()
    }

    /// Both beams as boxes: size, m, and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let [sag, aside] = self.sways();
        let pi = core::f64::consts::PI;
        let [depth, width, web, flange, _] = IPE;
        let mut out = Vec::new();
        for (z, roll) in [(-0.5 * APART, 0.0), (0.5 * APART, self.standing().roll)] {
            let line = |k: u32| {
                let x = SPAN * f64::from(k) / f64::from(PIECES);
                let bow = libm::sin(pi * x / SPAN);
                (DVec3::new(x - 0.5 * SPAN, HIGH - sag * bow, z + aside * roll * bow), roll * bow)
            };
            for k in 0..PIECES {
                let ((a, from), (b, to)) = (line(k), line(k + 1));
                let turn = DQuat::from_rotation_arc(DVec3::X, (b - a).normalize_or(DVec3::X))
                    * DQuat::from_rotation_x(0.5 * (from + to));
                let middle = (a + b) * 0.5;
                let long = (b - a).length();
                out.push((DVec3::new(long, depth - 2.0 * flange, web), Pose::new(middle, turn)));
                for side in [-0.5, 0.5] {
                    let at = middle + turn * (DVec3::Y * (side * (depth - flange)));
                    out.push((DVec3::new(long, flange, width), Pose::new(at, turn)));
                }
            }
            // The held one's braces.
            if z < 0.0 {
                for k in 1..PIECES / 2 {
                    let (at, _) = line(2 * k);
                    out.push((DVec3::new(0.05, 0.05, 0.6), Pose::at(at + DVec3::new(0.0, 0.5 * depth, -0.3))));
                }
            }
        }
        out
    }
}

/// What the three tubes' station shows, the clamped 6082 first, then it welded, then the 5083 welded.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tubes {
    /// The load at each one's end, N: none once it is off.
    pub load: f64,
    /// The load each bent at, N, once it has.
    pub bent_at: [Option<f64>; 3],
    /// Whether each has torn off.
    pub off: [bool; 3],
}

/// The three tubes in their world.
pub struct Alloys {
    world: World,
    tubes: Vec<(BodyId, JointId)>,
    shown: Tubes,
}

impl Alloys {
    /// The tubes on their wall; `None` if the world refused one.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let floor = Shape::cuboid(DVec3::new(6.0, 0.2, 5.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).ok()?;
        let size = DVec3::new(0.4, 2.0, 3.0);
        let wall = BodyDesc::fixed(Shape::cuboid(size), Material::CONCRETE, Pose::at(DVec3::Y));
        let wall = world.add_body(&wall).ok()?;
        let [long, across, thick] = TUBE;
        let section = Section::Tube { outer_diameter: Meters::new(across), wall: Meters::new(thick) };
        let metals = [(Tempered::AL_6082_T6, 0.0), (Tempered::AL_6082_T6, 1.0), (Tempered::AL_5083_O, 1.0)];
        let bore = across - 2.0 * thick;
        let hollow = 1.0 - bore * bore / (across * across);
        let mut tubes = Vec::new();
        for (((alloy, share), rupture), z) in metals.into_iter().zip(STRETCH).zip([-0.8, 0.0, 0.8]) {
            let shape = Shape::Cylinder { half_length: Meters::new(0.5 * long), radius: Meters::new(0.5 * across) };
            let root = DVec3::new(0.5 * size.x, 1.5, z);
            let pose = Pose::at(root + DVec3::X * (0.5 * long + 0.01));
            // Its shape is solid: thinned to the tube's own weight.
            let metal = Material { density: Material::ALUMINIUM.density * hollow, ..Material::ALUMINIUM };
            let tube = world.add_body(&BodyDesc::dynamic(shape, metal, pose)).ok()?;
            let end = DVec3::X * -(0.5 * long + 0.01);
            let weld = JointDesc::new(JointKind::Fixed, root - DVec3::Y, end, DVec3::X);
            let weld = weld.with_member(Member { section, material: alloy.of(Material::ALUMINIUM, share) });
            let weld = world.add_joint(wall, tube, &weld).ok()?;
            if !world.set_joint_ductility(weld, Some(Ductility { rupture })) {
                return None;
            }
            tubes.push((tube, weld));
        }
        Some(Self { world, tubes, shown: Tubes::default() })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One frame: each load a little more.
    pub fn frame(&mut self) {
        for _ in 0..4 {
            self.shown.load += GROWS * FRAME / 4.0;
            for (&(tube, _), off) in self.tubes.iter().zip(self.shown.off) {
                if !off && let Some(pose) = self.world.pose(tube) {
                    let end = pose.position + pose.rotation * (DVec3::X * (0.5 * TUBE[0]));
                    self.world.apply_force(tube, DVec3::NEG_Y * self.shown.load, end);
                }
            }
            self.world.step();
            for ((&(tube, weld), bent), off) in self.tubes.iter().zip(&mut self.shown.bent_at).zip(&mut self.shown.off)
            {
                let Some(pose) = self.world.pose(tube) else { continue };
                let down = -(pose.rotation * DVec3::X).y;
                if bent.is_none() && down > 1e-3 {
                    *bent = Some(self.shown.load);
                }
                *off |= self.world.is_broken(weld);
            }
        }
    }

    /// The rams on their ends: foot and eye.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        let tubes = self.tubes.iter().zip(self.shown.off).zip([-0.8, 0.0, 0.8]);
        tubes
            .map(|((&(tube, _), off), z)| {
                let end = DVec3::new(0.5 * TUBE[0] - 0.03, 0.5 * TUBE[1] + 0.02, 0.0);
                let eye = self.world.pose(tube).filter(|_| !off).map(|p| p.transform_point(end));
                ram(DVec3::new(0.18 + TUBE[0], 2.5, z), eye, DVec3::NEG_Y)
            })
            .collect()
    }

    /// What they show.
    #[must_use]
    pub const fn standing(&self) -> Tubes {
        self.shown
    }
}

#[cfg(test)]
mod tests {
    use super::{Alloys, SPAN, TUBE, Tip};

    /// The unheld beam goes at a third of its plastic moment, by hand `M_cr` 30.9 kN·m, `λ̄` 1.59 and `χ_LT` 0.336: 17.6 kN at
    /// its middle, where the held one could take 48; rolled over, it carries less.
    #[test]
    fn the_beam_nothing_holds_rolls_over() {
        let mut tip = Tip::new();
        for _ in 0..60 * 25 {
            tip.frame();
        }
        let s = tip.standing();
        println!("{s:?}");
        assert!((s.free_takes / 17.57e3 - 1.0).abs() < 0.01 && s.held_takes > 2.7 * s.free_takes, "{s:?}");
        assert!(s.roll > 1.0 && s.push < 0.75 * s.free_takes, "{s:?}");
        let middle = tip.parts().iter().map(|(_, p)| p.position.z).fold(0.0, f64::max);
        assert!(middle > 0.8 + 0.3 && tip.parts().iter().all(|(size, _)| size.x < SPAN), "{middle}");
    }

    /// The tubes bend at their plastic moments over their arm: 7.33 kN·m clamped, 3.52 welded in either alloy, the
    /// tubes' own weight beside it small; the welded 6082 tears off first.
    #[test]
    fn a_welded_tube_of_strong_alloy_is_no_stronger_than_a_plain_one() {
        let mut alloys = Alloys::new().unwrap();
        let mut order = Vec::new();
        for _ in 0..60 * 30 {
            alloys.frame();
            for (n, off) in alloys.standing().off.into_iter().enumerate() {
                if off && !order.contains(&n) {
                    order.push(n);
                }
            }
        }
        let s = alloys.standing();
        println!("{s:?} {order:?}");
        let [clamped, welded, plain] = s.bent_at.map(Option::unwrap);
        let [long, d, t] = TUBE;
        let bore = d - 2.0 * t;
        let by_hand = (d.powi(3) - bore.powi(3)) / 6.0 * 125e6 / long;
        for (bent, hand) in [(clamped, by_hand * 260.0 / 125.0), (welded, by_hand), (plain, by_hand)] {
            assert!((bent / hand - 1.0).abs() < 0.03, "{bent} against {hand}");
        }
        assert_eq!(order, [1, 2, 0]);
    }
}
