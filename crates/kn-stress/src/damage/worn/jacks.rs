//! The worn yard's two jacks: 100 mm bores that lift two tonnes each on the oil of one gas bottle ([`Accumulator`]) let
//! through a throttle each. The first has the 56 mm rod it was built with. The second had a new rod turned up from
//! 28 mm bar: it lifts as well, until its rod is far enough out to buckle under what it carries ([`RodColumn`]).

use kn_couple_damage::RodColumn;
use kn_math::{DQuat, DVec3};
use kn_net::fluid::{Accumulator, Cylinder, HYDRAULIC_OIL, Orifice};
use kn_net::{Domain, Network, Node};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointId, JointKind, JointMotion, Material, Pose, Shape, World};
use kn_structure::Stepped;
use kn_units::{CubicMeters, Meters, Pascals, SquareMeters};

use super::{LOAD, cube, fixed};
use crate::Coupled;

/// Their bore, their barrels' outside, their stroke and how far out they start, m.
const JACK: [f64; 4] = [0.1, 0.115, 1.4, 0.7];
/// From their foot to their gland, m, and their rods, m: the sound one's and the second's.
const BARREL: f64 = 1.7;
const RODS: [f64; 2] = [0.056, 0.028];
/// Their rods' yield strength, Pa.
const YIELD: f64 = 500e6;
/// The bottle: its gas, m³, that gas's pressure with no oil in, and what it is pumped up to, bar.
const BOTTLE: [f64; 3] = [0.06, 30.0, 60.0];
/// Each throttle's bore, m².
const THROTTLE: f64 = 5.5e-6;
/// How far apart the two stand, m.
const APART: f64 = 1.3;

/// One jack and what it lifts.
struct Jack {
    load: BodyId,
    slider: JointId,
    column: RodColumn,
    rod: f64,
    foot: DVec3,
    /// How far out it stood when its rod folded, m.
    folded: Option<f64>,
}

/// The two jacks, the sound one first.
pub(super) struct Jacks([Jack; 2]);

/// A jack standing at `x` with a rod of `rod`, m, fed from `bottle`.
fn jack(world: &mut World, c: &mut Coupled<f64>, x: f64, rod: f64, bottle: Node) -> Option<Jack> {
    let base = fixed(world, DVec3::new(0.5, 0.2, 0.5), DVec3::new(x, 0.1, 0.0))?;
    let foot = DVec3::new(x, 0.2, 0.0);
    let [bore, outside, stroke, out] = JACK;
    let side = cube(LOAD);
    let above = BARREL + 0.5 * side;
    let at = Pose::at(foot + DVec3::Y * (above + out));
    let load = world.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, at)).ok()?;
    let limits = Some([Meters::new(0.0), Meters::new(stroke)]);
    let slider = JointDesc::new(JointKind::Slider { limits }, DVec3::Y * 0.1, DVec3::Y * -above, DVec3::Y);
    let slider = world.add_joint(base, load, &slider).ok()?;
    let [cap, annulus] = [(); 2].map(|()| c.net.node(Domain::Hydraulic));
    let size = [bore, rod, stroke].map(Meters::new);
    // It carries its load as it starts.
    let bears = Pascals::new(LOAD * super::GRAVITY / (0.25 * core::f64::consts::PI * bore * bore));
    let cylinder = Cylinder::new(cap, annulus, size[0], size[1], size[2], HYDRAULIC_OIL);
    let cylinder = c.net.add(cylinder.charged([bears, Pascals::ZERO]));
    c.net.set_potential(cap, bears.value());
    c.link(slider, cylinder);
    c.net.add(Orifice::new(bottle, cap, SquareMeters::new(THROTTLE), HYDRAULIC_OIL));
    c.net.add(Orifice::new(annulus, Node::REFERENCE, SquareMeters::new(2e-4), HYDRAULIC_OIL));
    let shut = Stepped {
        barrel: [bore, outside].map(Meters::new),
        rod: Meters::new(rod),
        lengths: [BARREL, 0.0].map(Meters::new),
        modulus: Pascals::new(210e9),
        yield_strength: Pascals::new(YIELD),
    };
    Some(Jack { load, slider, column: RodColumn::new(shut, slider, cylinder), rod, foot, folded: None })
}

impl Jack {
    /// How far out it stands, m.
    fn out(&self, world: &World) -> f64 {
        match world.joint_motion(self.slider) {
            Some(JointMotion::Sliding { travel, .. }) => travel.value(),
            _ => 0.0,
        }
    }

    /// Its barrel and its rod, as boxes: a folded rod in two halves, bowed out as far as what it has shortened by takes.
    fn parts(&self, world: &World, out: &mut Vec<(DVec3, Pose)>) {
        let [_, outside, _, _] = JACK;
        out.push((DVec3::new(outside, BARREL, outside), Pose::at(self.foot + DVec3::Y * 0.5 * BARREL)));
        let gland = self.foot + DVec3::Y * (BARREL - 0.1);
        let Some(load) = world.pose(self.load) else { return };
        let eye = load.position - DVec3::Y * (0.5 * cube(LOAD));
        let long = 0.1 + self.folded.unwrap_or(0.0).max((eye - gland).y - 0.1);
        let [half, up] = [0.5 * long, 0.5 * (eye - gland).y];
        let bow = DVec3::Z * (half * half - up * up).max(0.0).sqrt();
        let middle = gland + DVec3::Y * up + bow;
        let mut stick = |from: DVec3, to: DVec3| {
            let way = (to - from).normalize_or(DVec3::Y);
            let turn = DQuat::from_rotation_arc(DVec3::Y, way);
            out.push((DVec3::new(self.rod, (to - from).length(), self.rod), Pose::new(0.5 * (from + to), turn)));
        };
        if self.folded.is_none() {
            stick(gland, eye);
        } else {
            stick(gland, middle);
            stick(middle, eye);
        }
    }
}

impl Jacks {
    /// The pair, the first at `x`; the second with its thin rod where `worn`.
    pub(super) fn new(world: &mut World, c: &mut Coupled<f64>, x: f64, worn: bool) -> Option<Self> {
        let bottle = c.net.node(Domain::Hydraulic);
        let [gas, precharge, pumped] = BOTTLE;
        let full = Pascals::from_bar(pumped);
        c.net.add(
            Accumulator::new(bottle, CubicMeters::new(gas), Pascals::from_bar(precharge)).isothermal().charged(full),
        );
        c.net.set_potential(bottle, full.value());
        let [sound, thin] = RODS;
        let second = if worn { thin } else { sound };
        Some(Self([jack(world, c, x, sound, bottle)?, jack(world, c, x + APART, second, bottle)?]))
    }

    /// After a step of the world and its oil: whether either rod stands what it carries.
    pub(super) fn step(&mut self, net: &mut Network<f64>, world: &mut World) {
        for jack in &mut self.0 {
            if jack.column.step(net, world) {
                jack.folded = Some(jack.out(world));
            }
        }
    }

    /// How far out each stands, mm, and whether its rod has folded.
    pub(super) fn reading(&self, world: &World) -> [(f64, bool); 2] {
        self.0.each_ref().map(|j| (1e3 * j.out(world), j.column.is_buckled()))
    }

    /// Their barrels and rods, as boxes.
    pub(super) fn parts(&self, world: &World) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        for jack in &self.0 {
            jack.parts(world, &mut out);
        }
        out
    }
}
