//! The testing machine's last station (`damage-wear.md` §8.2, bench 1): STR-10's twelve-bay lattice jib, held at its root
//! and pulled down at its head until its laces buckle one after another ([`kn_structure::Struts`]) and it folds.
//!
//! While it stands, its frame is solved each frame of the ram and its members drawn where the solve has their ends,
//! ten times as far as they move, a buckled one kinked by its own bow. Once the frame cannot hold the load, the bay
//! whose lace has bowed most is the one that folds: the jib beyond it, its own steel and the load's mass at its head,
//! hangs from that bay's top chords, in tension, as a rigid body on a hinge and swings down.

use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World};
use kn_structure::{Curve, Frame, Lattice, Load, Scratch, Struts, Tube};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, Newtons};

/// The jib's bays.
const BAYS: usize = 12;
/// Where the pull starts and how fast it rises, N and N/s.
const PULL: (f64, f64) = (30_000.0, 2_500.0);
/// The root ring's centre, m.
const ROOT: DVec3 = DVec3::new(-6.0, 5.0, 0.0);
/// How many times too far the standing jib's sway is drawn.
const DRAWN: f64 = 10.0;
/// Standard gravity, m/s².
const GRAVITY: f64 = 9.806_65;

/// How the jib stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Standing {
    /// The pull at its head, N.
    pub pull: f64,
    /// How far its head has sunk, m.
    pub sunk: f64,
    /// Laces and chords buckled.
    pub buckled: usize,
    /// The most any of them is bowed, m.
    pub bow: f64,
    /// Whether it has come down.
    pub down: bool,
}

/// The jib past its folding bay, hanging from the rest.
#[derive(Clone, Copy, Debug)]
struct Fallen {
    body: BodyId,
    /// The body's centre before it fell, world.
    from: DVec3,
    /// The last ring that stands.
    ring: usize,
}

/// The jib on the machine.
pub struct JibPull {
    world: World,
    lattice: Lattice,
    frame: Frame,
    struts: Struts,
    pull: f64,
    /// Each node's displacement at the last solve, m.
    moved: Vec<DVec3>,
    fallen: Option<Fallen>,
}

/// A steel cube of `mass` kg: its side on every axis, m.
fn weight(mass: f64) -> DVec3 {
    DVec3::splat(det::pow(mass / Material::STEEL.density.value(), 1.0 / 3.0))
}

impl JibPull {
    /// The jib at the start of its pull; `None` only if its frame could not be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let tube = |diameter: f64, wall: f64| Tube { diameter: Meters::new(diameter), wall: Meters::new(wall) };
        let lattice = Lattice {
            bays: BAYS,
            bay: Meters::new(1.0),
            width: Meters::new(1.0),
            chord: tube(0.0761, 0.005),
            lace: tube(0.0337, 0.0032),
            material: Material::STEEL,
            curve: Curve::C,
        };
        let (frame, struts) = lattice.build().ok()?;
        let mut world = World::new(Settings::default());
        let post = Shape::cuboid(DVec3::new(0.4, 6.0, 1.2));
        let at = Pose::at(ROOT + DVec3::new(-0.2, -2.0, 0.0));
        let _ = world.add_body(&BodyDesc::fixed(post, Material::CONCRETE, at));
        let floor = Shape::cuboid(DVec3::new(18.0, 0.2, 6.0));
        let _ = world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1)));
        Some(Self { world, lattice, frame, struts, pull: PULL.0, moved: Vec::new(), fallen: None })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The load at its head.
    fn loads(&self) -> Vec<Load> {
        self.lattice.pressed(Newtons::new(0.0), Newtons::new(self.pull))
    }

    /// One 60 fps frame: the pull raised and the frame settled, or the fallen end swinging.
    pub fn frame(&mut self) {
        if self.fallen.is_some() {
            for _ in 0..4 {
                self.world.step();
            }
            return;
        }
        self.pull += PULL.1 / 60.0;
        let (loads, mut scratch) = (self.loads(), Scratch::default());
        if self.struts.settle(&self.frame, &loads, &mut scratch).is_some() {
            self.moved = self.struts.shape(&self.frame, &loads, &mut scratch).map_or_else(Vec::new, |u| self.held(&u));
        } else {
            self.fold();
        }
    }

    /// The nodes' displacements `u` as they are with the root ring held: less the ring's own shift and turn, least
    /// squares over its four corners.
    fn held(&self, u: &[DVec3]) -> Vec<DVec3> {
        let half = 0.5 * self.lattice.width.value();
        let shift = u.iter().take(4).sum::<DVec3>() / 4.0;
        // A square ring's corners: `Σ y² = Σ z² = 4 half²`.
        let turn = u.iter().take(4).enumerate().fold(DVec3::ZERO, |turn, (n, &u)| {
            turn + self.frame.node_at(n).cross(u) / (4.0 * half * half) * DVec3::new(0.5, 1.0, 1.0)
        });
        let own = |n: usize| shift + turn.cross(self.frame.node_at(n));
        u.iter().enumerate().map(|(n, &u)| u - own(n)).collect()
    }

    /// The ring of beam `beam`'s end nearer the root.
    fn ring(&self, beam: usize) -> usize {
        self.frame.beam(beam).map_or(0, |b| b.a.min(b.b) / 4)
    }

    /// Lets the jib go past the bay whose strut has bowed most.
    fn fold(&mut self) {
        let worst =
            self.struts.bows().fold(
                (0, 0.0),
                |(at, most), (strut, bow)| {
                    if bow.value() > most { (strut, bow.value()) } else { (at, most) }
                },
            );
        let ring = self.struts.beam(worst.0).map_or(0, |beam| self.ring(beam)).min(BAYS - 2);
        let place = |i: usize| ROOT + DVec3::X * (self.lattice.bay.value() * f64::from(u32::try_from(i).unwrap_or(0)));
        // The bays past the folding one, their steel spread evenly along them, and the load's own mass at the head.
        let (inner, head) = (place(ring + 1), place(BAYS));
        let steel: f64 = (0..self.frame.beam_count())
            .filter(|&b| self.ring(b) > ring)
            .filter_map(|b| {
                let beam = self.frame.beam(b)?;
                let length = (self.frame.node_at(beam.a) - self.frame.node_at(beam.b)).length();
                Some(beam.member.section.area().value() * length * Material::STEEL.density.value())
            })
            .sum();
        let hung = self.pull / GRAVITY;
        let mass = steel + hung;
        let centre = ((inner + head) * 0.5 * steel + head * hung) / mass;
        let span = head.x - inner.x;
        let about = steel * (span * span / 12.0 + ((inner.x + head.x) * 0.5 - centre.x).powi(2))
            + hung * (head.x - centre.x).powi(2);
        let properties = MassProperties {
            mass: Kilograms::new(mass),
            inertia: [0.25 * mass, about, about].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(steel / Material::STEEL.density.value()),
        };
        // Its collider is the weight at its head; the members are only drawn.
        let shape = Shape::cuboid(weight(mass));
        let desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(centre)).with_mass(properties);
        let hinge = place(ring) + DVec3::Y * (0.5 * self.lattice.width.value());
        let post = Shape::cuboid(DVec3::splat(0.02));
        let held = self.world.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(hinge)));
        let (Ok(body), Ok(held)) = (self.world.add_body(&desc), held) else { return };
        let joint = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, hinge - centre, DVec3::Z);
        let _ = self.world.add_joint(held, body, &joint);
        self.fallen = Some(Fallen { body, from: centre, ring });
    }

    /// How it stands.
    #[must_use]
    pub fn standing(&self) -> Standing {
        let (mut buckled, mut bow) = (0, 0.0);
        for (_, b) in self.struts.bows() {
            buckled += 1;
            bow = det::max(bow, b.value());
        }
        let sunk = self.moved.iter().rev().take(4).map(|u| -u.y / 4.0).sum();
        Standing { pull: self.pull, sunk, buckled, bow, down: self.fallen.is_some() }
    }

    /// Every member as one box, or as two where it has buckled: size, m, and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let swung = self.fallen.and_then(|f| Some((f, self.world.pose(f.body)?)));
        let node = |n: usize| {
            let rest = ROOT + self.frame.node_at(n);
            match swung {
                Some((fallen, pose)) if n / 4 > fallen.ring => pose.position + pose.rotation * (rest - fallen.from),
                _ => rest + self.moved.get(n).copied().unwrap_or(DVec3::ZERO) * DRAWN,
            }
        };
        let mut out = Vec::new();
        for i in 0..self.frame.beam_count() {
            let Some(beam) = self.frame.beam(i) else { continue };
            let (a, b) = (node(beam.a), node(beam.b));
            let tube = if i % 3 == 1 && i < 12 * BAYS { self.lattice.chord } else { self.lattice.lace };
            let bow = self.struts.bows().find(|&(s, _)| self.struts.beam(s) == Some(i)).map(|(_, bow)| bow.value());
            let mut add = |a: DVec3, b: DVec3| {
                let along = b - a;
                let turn = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::X));
                let d = tube.diameter.value();
                out.push((DVec3::new(along.length(), d, d), Pose::new((a + b) * 0.5, turn)));
            };
            // Past the fold a chord whose ends came together is bowed by what it lost.
            let length = (self.frame.node_at(beam.a) - self.frame.node_at(beam.b)).length();
            let lost = 0.5 * det::sqrt(det::max(length * length - (b - a).length_squared(), 0.0));
            let bow = if swung.is_some() && lost > 0.02 * length { Some(lost) } else { bow };
            if let Some(bow) = bow {
                // Out of its face, away from the jib's middle line.
                let middle = (a + b) * 0.5;
                let axis = ROOT + DVec3::X * (middle.x - ROOT.x);
                let kink = middle + (middle - axis).normalize_or(DVec3::Y) * bow;
                add(a, kink);
                add(kink, b);
            } else {
                add(a, b);
            }
        }
        // Once it has fallen, its weight is a body.
        if swung.is_none() {
            let head = ROOT + DVec3::X * self.lattice.length().value() - DVec3::Y * self.standing().sunk * DRAWN;
            out.push((weight(self.pull / GRAVITY), Pose::at(head)));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use kn_physics::Material;
    use kn_structure::Curve;
    use kn_units::Meters;

    use super::JibPull;

    /// The jib stands with a dozen laces buckled until its lower chords at the root reach their own resistance: 12 m of
    /// pull over two chords 1 m deep, so at `N_b / 6`, `N_b` 1 m of 76.1 × 5 tube on curve c. Then it folds there and
    /// hangs from the chords above.
    #[test]
    fn the_jib_sheds_its_laces_and_swings_down() {
        let mut jib = JibPull::new().unwrap();
        for _ in 0..60 * 30 {
            jib.frame();
            if jib.standing().down {
                break;
            }
        }
        let folded = jib.standing();
        let by_hand = jib.lattice.chord.column(Meters::new(1.0), &Material::STEEL).resistance(Curve::C).value() / 6.0;
        assert!((folded.pull / by_hand - 1.0).abs() < 0.02, "{folded:?} against {by_hand}");
        assert!(folded.down && folded.buckled > 4 && jib.fallen.is_some_and(|f| f.ring == 0), "{folded:?}");
        assert!((0.005..0.5).contains(&folded.sunk), "{folded:?}");
        let head = |jib: &JibPull| jib.parts().iter().map(|(_, p)| p.position.y).fold(f64::INFINITY, f64::min);
        let before = head(&jib);
        for _ in 0..60 * 2 {
            jib.frame();
        }
        assert!(head(&jib) < before - 2.0, "{before} to {}", head(&jib));
        assert!(jib.parts().iter().all(|(size, pose)| size.is_finite() && pose.position.is_finite()));
    }
}
