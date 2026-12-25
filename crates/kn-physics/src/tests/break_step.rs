//! A break's cost to whatever broke it, measured at two step rates (the quality gate's row R7).
//!
//! A weld is checked at the end of the step, and was removed for the next one (§105, §109), so whatever broke it was held
//! by it for the whole of the step it broke in: the ram below lost 2.3378 m/s at 240 Hz and 0.6814 at 960 (decision
//! §1451). The step is taken again without the weld now, which keeps its breaking energy (`world/struck.rs`, §1446).

use kn_math::DVec3;
use kn_units::{Meters, Seconds};

use crate::{BodyDesc, JointDesc, JointKind, Material, Member, Pose, Section, Settings, Shape, World};

/// The weld's side, m.
const SIDE: f64 = 0.02;

/// A 27 kg ram at 5 m/s, in no gravity, meeting the free end of a 0.1 m steel bar that a 20 mm square weld holds to a
/// wall, or nothing if not `welded`, stepped at `hertz` until it is through. Returns what speed the ram has lost, m/s, and
/// what energy the two have, J.
fn ram_through(hertz: f64, steps: usize, welded: bool) -> [f64; 2] {
    let mut w = World::new(Settings {
        gravity: DVec3::ZERO,
        step: Seconds::new(1.0 / hertz),
        substeps: 1,
        ..Settings::default()
    });
    let wall = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.4)), Material::CONCRETE, Pose::at(DVec3::ZERO));
    let wall = w.add_body(&wall).unwrap();
    let bar = Shape::cuboid(DVec3::new(0.1, 0.025, 0.025));
    let bar = w.add_body(&BodyDesc::dynamic(bar, Material::STEEL, Pose::at(DVec3::new(0.5, 0.0, 0.0)))).unwrap();
    let weld = welded.then(|| {
        let member = Member {
            section: Section::Rectangle { y: Meters::new(SIDE), z: Meters::new(SIDE) },
            material: Material::STEEL,
        };
        let weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.4, 0.0, 0.0), DVec3::new(-0.1, 0.0, 0.0), DVec3::X);
        w.add_joint(wall, bar, &weld.with_member(member)).unwrap()
    });
    let start = Pose::at(DVec3::new(0.62, 0.3, 0.0));
    let ram = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.15)), Material::STEEL, start)).unwrap();
    w.launch(ram, start, (DVec3::new(0.0, -5.0, 0.0), DVec3::ZERO), &[]).unwrap();
    let energy = |w: &World| w.trees.iter().map(kn_articulation::Tree::kinetic_energy).sum::<f64>();
    let before = energy(&w);
    for _ in 0..steps {
        w.step();
    }
    assert!(weld.is_none_or(|weld| w.is_broken(weld)), "the weld still holds at {hertz} Hz");
    [5.0 - w.velocity(ram).unwrap().0.length(), before - energy(&w)]
}

/// The ram loses the same speed at either rate; and the weld takes from the two what it can hold before it breaks, `σ² / 2E`
/// in each cubic metre of a length as long as it is deep, on top of what the bar alone costs. All within the gate's 5 %.
#[test]
fn a_break_costs_the_ram_the_same_at_either_rate() {
    let steel = Material::STEEL;
    let strength = steel.ultimate_strength.value();
    let breaking = strength * strength / (2.0 * steel.youngs_modulus.value()) * SIDE.powi(3);
    let mut lost = Vec::new();
    for (hertz, steps) in [(240.0, 24), (960.0, 96)] {
        let ([speed, with], [_, without]) = (ram_through(hertz, steps, true), ram_through(hertz, steps, false));
        let took = with - without;
        assert!((took / breaking - 1.0).abs() < 0.05, "the weld took {took:.3} J at {hertz} Hz, {breaking:.3} by hand");
        lost.push(speed);
    }
    let off = (lost[0] / lost[1] - 1.0).abs();
    assert!(
        off <= 0.05,
        "the ram loses {:.4} m/s at 240 Hz and {:.4} at 960, {:.1} % apart",
        lost[0],
        lost[1],
        100.0 * off
    );
}
