use kn_impact::{Character, Panel};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{Joules, Meters, Pascals, Seconds};

use super::{Before, Fascia};

/// The ball's radius, m.
const R: f64 = 0.06;

/// IMP-03's 0.7 mm steel skin, its dents reaching `reach` m.
fn sheet(reach: f64) -> Panel {
    Panel {
        thickness: Meters::new(0.0007),
        yield_strength: Pascals::new(210e6),
        ultimate: Pascals::new(330e6),
        ductility: 0.25,
        crease: 0.0,
        reach: Meters::new(reach),
        character: Character::Ductile,
    }
}

/// A steel ball falling at `speed` onto the middle of a skin 1.2 × 1.0 m on a fixed block 0.2 m deep.
struct Drop {
    world: World,
    ball: BodyId,
    fascia: Fascia,
    before: Before,
}

impl Drop {
    fn new(speed: f64, reach: f64, hz: f64) -> Self {
        let mut world = World::new(Settings { step: Seconds::new(1.0 / hz), ..Settings::default() });
        let block = Shape::cuboid(DVec3::new(1.2, 0.2, 1.0));
        let door = world.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::at(DVec3::Y * -0.1))).unwrap();
        let ball = Shape::Sphere { radius: Meters::new(R) };
        let mut desc = BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::Y * (R + 0.01)));
        desc.velocity = DVec3::Y * -speed;
        let ball = world.add_body(&desc).unwrap();
        let law = (sheet(reach), Joules::new(0.2));
        let fascia = Fascia::on(&world, (door, DVec3::Y), law, (12, 10), Meters::new(0.18)).unwrap();
        Self { world, ball, fascia, before: Before::default() }
    }

    fn run(&mut self, seconds: f64) {
        let steps = seconds / self.world.settings().step.value();
        let mut done = 0.0;
        while done < steps {
            self.before.read(&self.world);
            self.world.step();
            self.fascia.struck(&mut self.world, &self.before);
            done += 1.0;
        }
    }
}

/// IMP-03 in the world: a 7 kg ball lands on the skin with 100 J, rolls about the dent it made and lies still in it. All it brought and all
/// it fell further has gone into the sheet, by its law: 25 mm, and a little for the fall into it; and it lies on the
/// dent's floor, not at the level the face had. The same at 240 and 960 Hz.
#[test]
fn a_ball_lies_in_the_dent_it_made() {
    for hz in [240.0, 960.0] {
        let mass = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * R * R * R;
        let speed = (2.0 * 100.0 / mass).sqrt();
        let mut drop = Drop::new(speed, 0.3, hz);
        drop.run(3.0);
        let deepest = drop.fascia.cage.depths().iter().copied().fold(0.0, f64::max);
        let brought = 100.0 + mass * 9.806_65 * (0.01 + deepest);
        let taken = sheet(0.3).energy(Meters::new(deepest)).value();
        assert!((taken / brought - 1.0).abs() < 0.02, "{hz} Hz: {deepest} m took {taken} J of {brought}");
        let low = drop.world.pose(drop.ball).unwrap().position.y - R;
        assert!((low + deepest).abs() < 0.001, "{hz} Hz: lies at {low}, the dent {deepest} deep");
        assert!(drop.world.velocity(drop.ball).unwrap().0.length() < 1e-3);
    }
}

/// Struck past its ductility the sheet tears, and the ball drops through the hole and out below: what collides has the
/// hole that shows. A world saved with the hole and read back goes on bit for bit.
#[test]
fn a_torn_panel_lets_the_ball_through() {
    let mut drop = Drop::new(20.0, 0.1, 240.0);
    drop.run(0.05);
    assert!(drop.fascia.cage.hole().value() > 0.0);
    let mut read = World::restore(&drop.world.save().unwrap()).unwrap();
    drop.run(0.45);
    for _ in 0..108 {
        read.step();
    }
    let y = drop.world.pose(drop.ball).unwrap().position.y;
    assert!(y < -0.3, "the ball is at {y}");
    assert_eq!(read.pose(drop.ball), drop.world.pose(drop.ball));
}
