//! A boom's weld tired by the loads the world puts on it.

use kn_fatigue::{Curve, Detail, Mean};
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, BodyLoad, JointDesc, JointKind, MassProperties, Material, Member, Pose, Section, Settings, Shape,
    World,
};
use kn_structure::{Beam, Node, Toe};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, Pascals, Seconds};

use super::close;
use crate::{Hold, Port, WeldFatigue, WeldedFrame};

/// The boom's length and its nodes' spacing, m.
const LENGTH: f64 = 4.0;
const PITCH: f64 = 0.2;
/// Its tube's diameter and wall, m.
const TUBE: (f64, f64) = (0.2, 0.01);

/// The tube's area and second moment of area by hand, m² and m⁴.
fn tube() -> (f64, f64) {
    let (d, inner) = (TUBE.0, TUBE.0 - 2.0 * TUBE.1);
    let pi = core::f64::consts::PI;
    (pi / 4.0 * (d * d - inner * inner), pi / 64.0 * (d.powi(4) - inner.powi(4)))
}

/// A boom of steel tube bolted to a post by its foot at x = −2 m, its hook at x = 2 m, and the weld at its foot watched.
struct Boom {
    world: World,
    body: BodyId,
    welded: WeldedFrame,
    fatigue: WeldFatigue,
}

impl Boom {
    fn new(hold: Hold, hz: f64) -> Self {
        let mut world = World::new(Settings { step: Seconds::new(1.0 / hz), ..Settings::default() });
        let mass = tube().0 * PITCH * 7850.0;
        let own = KilogramMetersSquared::new(mass * PITCH * PITCH / 6.0);
        let at = |k: u32| DVec3::X * (PITCH * (f64::from(k) + 0.5) - LENGTH / 2.0);
        let nodes: Vec<Node> =
            (0..20).map(|k| Node { at: at(k), mass: Kilograms::new(mass), inertia: [own; 3] }).collect();
        let section = Section::Tube { outer_diameter: Meters::new(TUBE.0), wall: Meters::new(TUBE.1) };
        let member = Member { section, material: Material::STEEL };
        let beams: Vec<Beam> = (1..20).map(|k| Beam { a: k - 1, b: k, member }).collect();
        let across = nodes.iter().map(|n| mass * n.at.x * n.at.x).sum::<f64>() + 20.0 * own.value();
        let properties = MassProperties {
            mass: Kilograms::new(20.0 * mass),
            inertia: [20.0 * own.value(), across, across].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(20.0 * mass / 7850.0),
        };
        let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.4)), Material::STEEL, Pose::at(DVec3::X * -2.2));
        let post = world.add_body(&post).unwrap();
        let shape = Shape::cuboid(DVec3::new(LENGTH, TUBE.0, TUBE.0));
        let boom = BodyDesc::dynamic(shape, Material::STEEL, Pose::IDENTITY).with_mass(properties);
        let body = world.add_body(&boom).unwrap();
        let foot = DVec3::X * -LENGTH / 2.0;
        let bolted = JointDesc::new(JointKind::Fixed, DVec3::X * 0.2, foot, DVec3::X);
        world.add_joint(post, body, &bolted).unwrap();
        let ports = [Port { at: foot, hold }, Port { at: -foot, hold: Hold::Loose }];
        let welded = WeldedFrame::new(nodes, &beams, &ports).unwrap();
        // Its upper face, 0.1 m from the foot, where the first beam starts.
        let toe =
            Toe { beam: 0, along: Meters::new(-PITCH / 2.0), fibre: [Meters::new(TUBE.0 / 2.0), Meters::new(0.0)] };
        let detail = Detail { curve: Curve::steel(Pascals::new(71e6)), mean: Mean::Welded };
        let fatigue = WeldFatigue::new(body, &welded, &[(toe, detail)]).unwrap();
        Self { world, body, welded, fatigue }
    }

    /// A step with the hook pulled down by `pull`: the weld's stress after it, Pa.
    fn step(&mut self, pull: f64) -> f64 {
        let hook = BodyLoad { at: DVec3::X * LENGTH / 2.0, force: DVec3::Y * -pull, moment: DVec3::ZERO };
        self.world.apply_force(self.body, hook.force, hook.at);
        self.world.step();
        self.fatigue.sample(&self.world, &self.welded, &[hook]).first().unwrap().value()
    }
}

/// Twenty lifts of 25 kN, two seconds each, tire the foot's weld as Miner's sum by hand has them: `M = F (L − 0.1)`, on
/// its upper face `M c / I`, and `20 / N` on category 71's curve, within 2 %. The boom's own weight only shifts the mean.
#[test]
fn a_booms_lifts_tire_its_foot_as_by_hand() {
    let mut boom = Boom::new(Hold::Firm, 240.0);
    for k in 0..20 * 480 {
        let turn = core::f64::consts::TAU * f64::from(k) / 480.0;
        boom.step(12_500.0 * (1.0 - libm::cos(turn)));
    }
    let range = 25_000.0 * (LENGTH - 0.1) * (TUBE.0 / 2.0) / tube().1;
    let by_hand = 20.0 * Curve::steel(Pascals::new(71e6)).damage(Pascals::new(range));
    let spot = &boom.fatigue.spots[0];
    assert!(close(spot.damage_with_residue(), by_hand, 0.02), "{} against {by_hand}", spot.damage_with_residue());
}

/// The bolted boom rings at a cantilever's first frequency, `1.875² √(E I / (μ L⁴))` (Blevins, *Formulas for Natural
/// Frequency and Mode Shape*, 1979, table 8-1), within 6 %, its last node being half a cell short of the hook; and a
/// load put on its hook at once swings its foot's stress as the cantilever's modes sum to, `Σ s (1 − e^(−ζωt) cos ωt)` with
/// `s = ±4 / (βL)²` each mode's share of the foot's moment (their shapes' `φ(L) = ±2` and `φ''(0) = 2β²`; the shares sum to
/// 1), past twice what it settles at: its peak within 3 %.
#[test]
fn a_load_put_on_at_once_swings_the_foot_to_twice_its_stress() {
    let mut boom = Boom::new(Hold::Firm, 960.0);
    let (area, second) = tube();
    let by_hand = 1.875_1_f64.powi(2) * (210e9 * second / (area * 7850.0 * LENGTH.powi(4))).sqrt();
    let first = boom.welded.frequencies().next().unwrap().value();
    assert!(close(first, by_hand, 0.06), "{first} rad/s against {by_hand}");
    let still = boom.step(0.0);
    let swing: Vec<f64> = (0..960).map(|_| boom.step(10_000.0) - still).collect();
    let peak = swing.iter().copied().fold(0.0, f64::max);
    let settles = 10_000.0 * (LENGTH - 0.1) * (TUBE.0 / 2.0) / second;
    let series = |t: f64| -> f64 {
        [1.875_1_f64, 4.694_1, 7.854_8, 10.995_5, 14.137_2]
            .iter()
            .zip([1.0, -1.0, 1.0, -1.0, 1.0])
            .map(|(beta, sign)| {
                let w = first * (beta / 1.875_1).powi(2);
                sign * 4.0 / (beta * beta) * (1.0 - (-0.02 * w * t).exp() * (w * t).cos())
            })
            .sum()
    };
    let most = (1..960).map(|k| series(f64::from(k) / 960.0)).fold(0.0, f64::max);
    assert!(most > 2.0 && close(peak / settles, most, 0.03), "{peak} Pa of {settles}, {most} times by the series");
    let mean = swing[480..].iter().sum::<f64>() / 480.0;
    assert!(close(mean, settles, 0.02), "{mean} Pa of {settles}");
}
