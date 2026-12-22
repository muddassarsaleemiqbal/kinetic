//! The testing machine's door skin (`damage-wear.md` §8.2; `damage-wear-impacts.md` §4, IMP-03 and its collider): a 0.7
//! mm steel panel over a 0.2 m deep frame, struck every two seconds by a 7 kg ball with twice the energy of the last, 25
//! J first. Each lies in the dent it made ([`kn_couple_impact::Fascia`]) until the sheet tears and one drops through.

use kn_couple_impact::{Before, Fascia};
use kn_impact::{Character, Panel};
use kn_math::{DVec3, det};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{Joules, Meters, Pascals};

/// The ball's radius, m.
const BALL: f64 = 0.06;
/// The panel: across, the frame's depth, and along, m.
const SIZE: DVec3 = DVec3::new(1.2, 0.2, 1.0);
/// How high it stands: its face, m.
const FACE: f64 = 1.0;
/// Frames between balls.
const EVERY: u32 = 120;

/// How the door skin stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Skinned {
    /// The energy the last ball struck with, J.
    pub blow: f64,
    /// The plastic work the sheet has taken in all, J.
    pub work: f64,
    /// Its deepest dent, m.
    pub dent: f64,
    /// Its hole, m².
    pub hole: f64,
}

/// The door skin and the ball on it.
pub struct DoorSkin {
    world: World,
    fascia: Fascia,
    before: Before,
    ball: Option<BodyId>,
    frames: u32,
    blow: f64,
}

/// The ball's mass, kg.
fn mass() -> f64 {
    Material::STEEL.density.value() * Shape::Sphere { radius: Meters::new(BALL) }.volume().value()
}

impl DoorSkin {
    /// The whole skin; `None` only if the world would not take its frame.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let floor =
            BodyDesc::fixed(Shape::cuboid(DVec3::new(4.0, 0.2, 4.0)), Material::CONCRETE, Pose::at(-0.1 * DVec3::Y));
        world.add_body(&floor).ok()?;
        let at = Pose::at(DVec3::Y * (FACE - 0.5 * SIZE.y));
        let frame = world.add_body(&BodyDesc::fixed(Shape::cuboid(SIZE), Material::STEEL, at)).ok()?;
        // IMP-03's sheet; its dents reach 10 cm, a door's skin between its beads.
        let panel = Panel {
            thickness: Meters::new(0.0007),
            yield_strength: Pascals::new(210e6),
            ultimate: Pascals::new(330e6),
            ductility: 0.25,
            crease: 0.0,
            reach: Meters::new(0.1),
            character: Character::Ductile,
        };
        let law = (panel, Joules::new(0.2));
        let fascia = Fascia::on(&world, (frame, DVec3::Y), law, (24, 20), Meters::new(0.18))?;
        Some(Self { world, fascia, before: Before::default(), ball: None, frames: 0, blow: 12.5 })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 60 fps frame, a new ball every [`EVERY`] until the sheet has torn.
    pub fn frame(&mut self) {
        if self.frames.is_multiple_of(EVERY) && self.fascia.cage.hole().value() <= 0.0 {
            self.drop_ball();
        }
        self.frames += 1;
        for _ in 0..4 {
            self.before.read(&self.world);
            self.world.step();
            self.fascia.struck(&mut self.world, &self.before);
        }
    }

    /// Takes the last ball away and throws the next at twice its energy.
    fn drop_ball(&mut self) {
        if let Some(ball) = self.ball.take() {
            self.world.remove_body(ball);
        }
        self.blow *= 2.0;
        let shape = Shape::Sphere { radius: Meters::new(BALL) };
        let above = 0.4;
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y * (FACE + BALL + above)));
        // What its fall to the face does not give it, it is thrown with.
        let thrown = 2.0 * self.blow / mass() - 2.0 * 9.806_65 * above;
        desc.velocity = DVec3::Y * -det::sqrt(det::max(thrown, 0.0));
        self.ball = self.world.add_body(&desc).ok();
    }

    /// How it stands.
    #[must_use]
    pub fn standing(&self) -> Skinned {
        let cage = &self.fascia.cage;
        let dent = cage.depths().iter().copied().fold(0.0, det::max);
        Skinned { blow: self.blow, work: self.fascia.work, dent, hole: cage.hole().value() }
    }
}

#[cfg(test)]
mod tests {
    use super::DoorSkin;

    /// Struck harder each time, the skin takes each ball's energy in dents that only deepen, until one tears it.
    #[test]
    fn the_skin_dents_deeper_until_it_tears() {
        let mut door = DoorSkin::new().unwrap();
        let (mut last, mut blows) = (0.0, 0);
        while door.standing().hole <= 0.0 {
            for _ in 0..super::EVERY {
                door.frame();
            }
            let now = door.standing();
            assert!(now.dent > last, "{now:?} after {last}");
            last = now.dent;
            blows += 1;
            assert!(blows < 10, "{now:?}");
        }
        // It tears past √(2 · 0.25) of its reach: 71 mm.
        assert!(last > 0.0707 && blows > 2, "{last} m after {blows}");
        for _ in 0..60 {
            door.frame();
        }
        let ball = door.ball.and_then(|b| door.world.pose(b)).unwrap().position;
        assert!(ball.y < 0.5, "the ball is at {ball}");
    }
}
