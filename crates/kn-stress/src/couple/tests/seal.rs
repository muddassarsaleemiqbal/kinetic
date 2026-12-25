//! A worn piston seal under a load it holds up (`kn_couple_damage::WornSeals`).

use kn_couple_damage::WornSeals;
use kn_math::{DQuat, DVec3};
use kn_net::fluid::{Cylinder, HYDRAULIC_OIL, Orifice};
use kn_net::{Domain, Handle, Network, Node};
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Settings, World};
use kn_units::{Meters, Pascals, Seconds, SquareMeters};
use kn_wear::Seal;

use crate::rig::{Rig, cuboid};
use crate::{Coupled, DT_COUPLED, Stage};

/// Two tonnes on a 100/56 mm ram standing 0.5 m out, its piston's seal worn `gap` past its squeeze and its rod end's
/// port shut or open to tank.
struct Ram {
    stage: Stage,
    cylinder: Handle<Cylinder>,
    seals: WornSeals,
    weight: f64,
}

/// The cap's area and the rod's own, m².
const CAP: f64 = core::f64::consts::PI * 0.05 * 0.05;
const ROD: f64 = core::f64::consts::PI * 0.028 * 0.028;

/// A polyurethane seal's wear on a clean rod, m²/N, and its preload.
const WEAR: f64 = 1e-15;
const PRELOAD: f64 = 2e6;

fn ram(gap: f64, drained: bool) -> Ram {
    let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() });
    let mut rig = Rig::new(&mut world, 1);
    let base = BodyDesc::fixed(cuboid(0.4, 0.2, 0.4), Material::STEEL, Pose::at(DVec3::Y * 0.1));
    let base = rig.world.add_body(&base).unwrap();
    let side = (2_000.0 / Material::STEEL.density.value()).cbrt();
    let load = rig.part(cuboid(side, side, side), Material::STEEL, DVec3::Y * 1.5, DQuat::IDENTITY).unwrap();
    let limits = Some([Meters::new(0.0), Meters::new(1.0)]);
    // The rod's foot 0.2 m up and its eye 0.7: half a metre out.
    let rod = JointDesc::new(JointKind::Slider { limits }, DVec3::Y * 0.1, DVec3::Y * -0.8, DVec3::Y);
    let slider = world.add_joint(base, load, &rod).unwrap();
    let mut c = Coupled::new(Network::<f64>::default());
    let ends = [(); 2].map(|()| c.net.node(Domain::Hydraulic));
    let [cap, annulus] = ends;
    let size = [0.1, 0.056, 1.0].map(Meters::new);
    // Drained, it starts with its load on its oil; shut, with none of its oil pressed.
    let bears = Pascals::new(if drained { 2_000.0 * 9.806_65 / CAP } else { 0.0 });
    let cylinder = Cylinder::new(cap, annulus, size[0], size[1], size[2], HYDRAULIC_OIL);
    let cylinder = c.net.add(cylinder.charged([bears, Pascals::ZERO]));
    c.net.set_potential(cap, bears.value());
    c.link(slider, cylinder);
    if drained {
        c.net.add(Orifice::new(annulus, Node::REFERENCE, SquareMeters::new(2e-4), HYDRAULIC_OIL));
    }
    let new = |on: f64| Seal::new(Meters::new(on), Meters::new(3e-4), Pascals::new(PRELOAD), WEAR);
    let mut piston = new(0.1);
    piston.slide(Pascals::new(0.0), Meters::new((3e-4 + gap) / (WEAR * PRELOAD)));
    let seals = WornSeals::new(&mut c.net, (cylinder, ends), piston, new(0.056), HYDRAULIC_OIL);
    let mut stage = Stage::new(world);
    stage.nets.push(c);
    Ram { stage, cylinder, seals, weight: 2_000.0 * 9.806_65 }
}

impl Ram {
    /// Runs it `seconds`, and gives how far it sank, m, and the pressures it ended at, Pa.
    fn run(&mut self, seconds: f64) -> (f64, [f64; 2]) {
        let travel = |s: &Stage, h| s.nets[0].net.get::<Cylinder>(h).unwrap().travel().value();
        let from = travel(&self.stage, self.cylinder);
        let mut t = 0.0;
        while t < seconds {
            self.stage.step();
            self.seals.sample(&mut self.stage.nets[0].net);
            t += DT_COUPLED;
        }
        assert_eq!(self.stage.solve_faults(), (0, 0));
        let cylinder = self.stage.nets[0].net.get(self.cylinder).unwrap();
        (from - travel(&self.stage, self.cylinder), cylinder.pressures().map(Pascals::value))
    }
}

/// Its rod end open to tank, the oil that passes the piston leaves, and two tonnes on a 100 mm bore, 25.0 bar, sink at
/// `C_d A √(2 p / ρ) / A_cap` for the 6.28 mm² that a gap of 20 µm is all round: 37 mm/s. Its ports both shut, they sink
/// 24 mm, while the oil of the cap end fills the rod end and both rise to 79.6 bar, the weight on the rod's own 24.6 cm²,
/// and there they stand. Sound, the ram holds in either.
#[test]
fn a_worn_piston_lets_a_load_sink_where_its_rod_end_drains() {
    let mut sound = ram(-1e-4, true);
    sound.run(0.5);
    let crept = sound.run(1.0).0;
    assert!(crept.abs() < 1e-4, "{crept} m, its oil ringing");

    let mut drained = ram(2e-5, true);
    drained.run(0.5);
    let worn = drained.seals.piston.worn().value();
    let (sank, [cap, _]) = drained.run(2.0);
    let hand = 0.61 * core::f64::consts::PI * 0.1 * 2e-5 * (2.0 * drained.weight / CAP / 870.0).sqrt() / CAP;
    assert!((sank / 2.0 / hand - 1.0).abs() < 5e-3, "{} m/s against {hand}", sank / 2.0);
    // And its going wears it on, by Archard's law.
    let more = drained.seals.piston.worn().value() - worn;
    let archard = WEAR * (cap + PRELOAD) * sank;
    assert!((more / archard - 1.0).abs() < 1e-2, "{more} m against {archard}");

    let mut shut = ram(2e-5, false);
    // Dropped on its oil it rings, until what leaks past has taken it.
    shut.run(8.0);
    let cylinder = shut.stage.nets[0].net.get(shut.cylinder).unwrap();
    // The oil both chambers hold is the oil they were built with, 0.5 m out at no pressure: what the rod took of their
    // room is what 79.6 bar squeezed it by.
    let sank = 0.5 - cylinder.travel().value();
    let room = 2.0 * (0.05 * CAP + 2e-5) + 0.5 * CAP + 0.5 * (CAP - ROD);
    let squeezed = shut.weight / ROD / HYDRAULIC_OIL.bulk_modulus.value();
    let hand = room * squeezed / (1.0 + squeezed) / ROD;
    assert!((sank / hand - 1.0).abs() < 1e-2, "{sank} m against {hand}");
    let (sank, pressures) = shut.run(2.0);
    assert!(sank.abs() < 1e-5, "{sank} m on");
    assert!(pressures.iter().all(|p| (p / (shut.weight / ROD) - 1.0).abs() < 1e-3), "{pressures:?}");
}
