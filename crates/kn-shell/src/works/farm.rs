//! A farm's machines as they are seen: a tractor on its four wheels, the inside of a round baler, and a lattice boom.

use kn_body::Pose;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3, det};
use kn_units::Meters;

use super::{Held, IRON, Pulley, RUBBER, STEEL, Spin, VEIL, Works, across, rod};
use crate::Paint;

/// A tractor's paint, a baler's and its glass.
const GREEN: Paint = Paint { rgb: [58, 122, 62], metal: false };
const RED: Paint = Paint { rgb: [186, 52, 40], metal: false };
const GLASS: Paint = Paint { rgb: [150, 178, 190], metal: true };
const NET: Paint = Paint { rgb: [236, 236, 228], metal: false };
/// Its wheels: radius, width, how far along from its middle and how far out, m.
const WHEELS: [[f64; 4]; 2] = [[0.88, 0.56, -0.95, 0.98], [0.66, 0.44, 1.65, 0.9]];
/// How high its middle stands over its wheels' feet, m, and its rims' paint.
const STANDS: f64 = 1.4;
const RIM: Paint = Paint { rgb: [226, 196, 52], metal: false };
/// How many rollers stand round a baler's chamber, their radius, m, and how many of them, counted from the front, stand on the gate.
const ROLLERS: u32 = 16;
const ROLLER: f64 = 0.11;
/// The pick-up's reel: its tines' reach, m, its bars and the tines on each.
const REACH: f64 = 0.24;
const BARS: u32 = 4;
const TINES: u32 = 9;

/// What a round baler's works are drawn from.
#[derive(Clone, Copy, Debug)]
pub struct RoundBaler {
    /// It without its gate, and its gate.
    pub on: [Held; 2],
    /// The chamber's axis on the one and on the other, m.
    pub axis: [DVec3; 2],
    /// The chamber's radius to its rollers' faces and its width, m.
    pub chamber: [f64; 2],
    /// The pick-up's axle and the gearbox's shaft on it, m.
    pub picks: DVec3,
    /// The gearbox.
    pub gearbox: DVec3,
    /// How far its rollers' faces have gone, m, and go, m/s.
    pub rolled: [f64; 2],
    /// How many times as fast its pick-up's tines go.
    pub tines: f64,
    /// Whether its net is being wound on.
    pub nets: bool,
}

/// `at` its place in the world, turned there by `spin` about the axle that lies along `z` of it.
fn wheel(on: &Held, p: DVec3, spin: Spin) -> Held {
    let pose = on.pose.compose(&Pose::new(p, DQuat::from_rotation_z(-spin.angle)));
    Held { pose, whirl: on.pose.rotation * DVec3::NEG_Z * spin.rate }
}

impl Works {
    /// A tractor whose middle stands `stands` over the ground, its wheels turned by the `[along, goes]` m and m/s it has gone, its drawbar's pin at `pin`.
    pub fn tractor(&mut self, on: &Held, stands: f64, pin: DVec3, [along, goes]: [f64; 2]) {
        self.hull(on, pin);
        for [radius, wide, x, z] in WHEELS {
            let spin = Spin { angle: along / radius, rate: goes / radius };
            self.put(rod(2.0 * z, 0.09), IRON, on.at(DVec3::new(x, radius - stands, 0.0), across()));
            for side in [-1.0, 1.0] {
                let at = wheel(on, DVec3::new(x, radius - stands, side * z), spin);
                self.lugged(&at, [radius, wide], RIM);
            }
        }
    }

    /// A tractor on wheels that are bodies of their own, the rear ones first, each with its tyre's radius and width, m; it has the rest where they have its rear axle.
    pub fn tractor_on(&mut self, frame: &Held, wheels: &[(Held, [f64; 2])]) {
        let [(left, _), (right, _), ..] = wheels else { return };
        let axle = frame.pose.inverse().transform_point(0.5 * (left.pose.position + right.pose.position));
        let [[radius, _, x, _], [_, _, front, z]] = WHEELS;
        let on = frame.pose.compose(&Pose::new(axle - DVec3::new(x, radius - STANDS, 0.0), DQuat::IDENTITY));
        let on = Held { pose: on, ..*frame };
        self.hull(&on, DVec3::new(x - 0.75, -0.72, 0.0));
        for (x, y) in [(x, radius - STANDS), (front, 0.66 - STANDS)] {
            self.put(rod(2.0 * z, 0.09), IRON, on.at(DVec3::new(x, y, 0.0), across()));
        }
        for (at, size) in wheels {
            self.lugged(at, *size, RIM);
        }
    }

    /// A tractor without its wheels, its rear axle and its front one where [`WHEELS`] has them.
    fn hull(&mut self, on: &Held, pin: DVec3) {
        // The gearbox and the engine under its hood are one piece from axle to axle, as such a tractor's are.
        self.block(on, [3.3, 0.5, 0.46], [0.3, -0.42, 0.0], IRON);
        self.block(on, [1.75, 0.72, 0.78], [1.05, 0.14, 0.0], GREEN);
        self.block(on, [0.05, 0.6, 0.66], [1.94, 0.12, 0.0], VEIL);
        // Its front bolster, and the bracket on that which weights hang on.
        self.block(on, [0.5, 0.42, 0.7], [2.2, -0.42, 0.0], IRON);
        self.block(on, [0.1, 0.62, 0.5], [2.4, 0.02, 0.0], IRON);
        self.put(
            rod(0.9, 0.05),
            VEIL,
            on.at(DVec3::new(0.62, 0.9, 0.3), DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)),
        );
        // The cab: its floor, seat, posts, roof and the glass behind the hood.
        self.block(on, [1.35, 0.09, 1.3], [-0.6, -0.12, 0.0], IRON);
        self.block(on, [0.45, 0.12, 0.5], [-0.75, 0.22, 0.0], VEIL);
        self.block(on, [0.1, 0.55, 0.48], [-0.99, 0.5, 0.0], VEIL);
        for (x, z) in [(-1.2, -0.6), (-1.2, 0.6), (0.0, -0.6), (0.0, 0.6)] {
            self.block(on, [0.06, 1.42, 0.06], [x, 0.6, z], VEIL);
        }
        self.block(on, [1.5, 0.08, 1.42], [-0.6, 1.33, 0.0], GREEN);
        self.block(on, [0.02, 0.5, 1.12], [0.0, 0.98, 0.0], GLASS);
        for side in [-1.0, 1.0] {
            self.block(on, [1.3, 0.05, 0.5], [-0.95, 0.44, side * 0.9], GREEN);
        }
        // The drawbar from under its rear axle down to its pin.
        let bar = DVec3::new(-1.1, -0.62, 0.0);
        let way = pin - bar;
        let turn = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
        self.put(Shape::cuboid(DVec3::new(way.length() + 0.1, 0.07, 0.11)), IRON, on.at(0.5 * (bar + pin), turn));
    }

    /// A round baler's works: its two sides, open so that its bale is seen, the rollers that turn it, half of them on the gate, its pick-up's reel, the rotor behind that, and
    /// the chain that drives them from its gearbox.
    pub fn baler(&mut self, b: &RoundBaler) {
        let ([front, gate], [reach, wide]) = (&b.on, b.chamber);
        let ring = reach + ROLLER;
        let step = core::f64::consts::TAU / f64::from(ROLLERS);
        let half = 0.5 * wide + 0.04;
        let spin = Spin { angle: b.rolled[0] / ROLLER, rate: b.rolled[1] / ROLLER };
        for k in 0..ROLLERS {
            let angle = step * (f64::from(k) + 0.5);
            let out = DVec3::new(det::cos(angle), det::sin(angle), 0.0);
            // What is behind the hinge goes up with the gate.
            let (on, axis) = if out.x < -0.28 { (gate, b.axis[1]) } else { (front, b.axis[0]) };
            let arc = 2.0 * (ring + 0.06) * det::tan(0.5 * step);
            for side in [-1.0, 1.0] {
                let p = axis + out * (ring + 0.06) + DVec3::Z * (side * half);
                let turn = DQuat::from_rotation_z(angle);
                // Every second one a little thicker, so that no two that overlap lie in one plane.
                let thick = if k % 2 == 0 { 0.05 } else { 0.044 };
                self.put(Shape::cuboid(DVec3::new(0.26, arc + 0.02, thick)), RED, on.at(p, turn));
            }
            // The crop comes in between the two low in front.
            if out.x > 0.5 && out.y < 0.0 && out.y > -0.75 {
                continue;
            }
            self.shaft((wide + 0.02, ROLLER), STEEL, &on.at(axis + out * ring, across()), spin);
        }
        self.reel(front, b);
        // The rotor that takes the crop from it into the chamber.
        let rotor = b.picks + DVec3::new(-0.36, 0.2, 0.0);
        let turns = Spin { angle: b.rolled[0] / 0.2, rate: b.rolled[1] / 0.2 };
        self.bladed(&front.at(rotor, across()), (0.07, 0.2, 0.9 * wide), 4, IRON, turns);
        // The gearbox, its shaft out to the side, and the chain from there round the rotor's sprocket and a roller's.
        self.block(front, [0.34, 0.34, 0.3], [b.gearbox.x - 0.1, b.gearbox.y, 0.0], IRON);
        let side = half + 0.1;
        let shaft = DVec3::new(b.gearbox.x - 0.1, b.gearbox.y, 0.0);
        self.shaft((2.0 * side, 0.03), STEEL, &front.at(shaft, across()), turns);
        let top = b.axis[0] + DVec3::new(0.38, 0.6, 0.0);
        let round = [(shaft, 0.09), (top, 0.11), (rotor, 0.14)].map(|(p, r)| Pulley::new((p.x, p.y), r));
        self.belt(&round, &front.along(0.0, 0.0, side), (b.rolled[0], b.rolled[1]), 0.03);
        // The net's roll over the front, turning while it is drawn off.
        let net = if b.nets { Spin { angle: b.rolled[0] / 0.12, rate: b.rolled[1] / 0.12 } } else { Spin::default() };
        self.shaft((wide, 0.12), NET, &front.at(b.axis[0] + DVec3::new(0.72, 0.72, 0.0), across()), net);
        // The drawbar, and the axle under it.
        let pin = b.gearbox + DVec3::new(0.6, -0.12, 0.0);
        self.block(front, [1.9, 0.14, 0.2], [pin.x - 0.95, pin.y, 0.0], RED);
        self.put(rod(1.9, 0.05), IRON, front.at(b.axis[0] + DVec3::new(0.15, -0.5 - ring + 0.4, 0.0), across()));
    }

    /// The pick-up's reel: its bars going round with the tines on them.
    fn reel(&mut self, on: &Held, b: &RoundBaler) {
        let wide = 1.9;
        let spin = Spin { angle: b.rolled[0] * b.tines / REACH, rate: b.rolled[1] * b.tines / REACH };
        let hub = on.pose.transform_point(b.picks);
        let whirl = on.pose.rotation * DVec3::NEG_Z * spin.rate;
        self.put(rod(wide, 0.05), IRON, on.at(b.picks, across()));
        for k in 0..BARS {
            // It takes the crop up at its front and over.
            let turn = DQuat::from_rotation_z(spin.angle + core::f64::consts::FRAC_PI_2 * f64::from(k));
            let at = b.picks + turn * (DVec3::X * 0.12);
            self.put(rod(wide, 0.018), STEEL, on.at(at, turn * across()).whirling_about(whirl, hub));
            for n in 0..TINES {
                let z = wide * ((f64::from(n) + 0.5) / f64::from(TINES) - 0.5);
                let tine = Shape::cuboid(DVec3::new(REACH - 0.12, 0.012, 0.012));
                let p = b.picks + turn * (DVec3::X * (0.5 * (REACH + 0.12))) + DVec3::Z * z;
                self.put(tine, STEEL, on.at(p, turn).whirling_about(whirl, hub));
            }
        }
        for z in [-0.5 * wide, 0.5 * wide] {
            self.put(
                Shape::Cylinder { half_length: Meters::new(0.02), radius: Meters::new(0.15) },
                RED,
                on.at(b.picks + DVec3::Z * z, across()),
            );
        }
    }

    /// A truss `size` along its `z`: a chord at each corner and its lacing.
    pub fn truss(&mut self, on: &Held, size: DVec3) {
        let (x, y) = (0.5 * size.x - 0.02, 0.5 * size.y - 0.02);
        for (a, b) in [(-x, -y), (-x, y), (x, -y), (x, y)] {
            self.block(on, [0.04, 0.04, size.z - 0.01], [a, b, 0.0], STEEL);
        }
        let bays = 4_u32;
        let bay = size.z / f64::from(bays);
        for k in 0..bays {
            let z = bay * (f64::from(k) + 0.5) - 0.5 * size.z;
            let way = if k % 2 == 0 { 1.0 } else { -1.0 };
            let lace = DVec3::new(0.0, 2.0 * y * way, bay);
            let turn = DQuat::from_rotation_arc(DVec3::Z, lace.normalize_or(DVec3::Z));
            for a in [-x, x] {
                self.put(
                    Shape::cuboid(DVec3::new(0.02, 0.02, lace.length())),
                    RUBBER,
                    on.at(DVec3::new(a, 0.0, z), turn),
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Placed;
    use crate::works::Bit;

    const HERE: Held = Held { pose: Pose::IDENTITY, whirl: DVec3::ZERO };

    /// A tractor's wheels roll without slipping: a quarter turn of the rear one is a quarter of its way round, and its top goes forward.
    #[test]
    fn a_tractors_wheels_roll_as_it_goes() {
        let bits = |along: f64| {
            let mut works = Works::new(1.0);
            works.tractor(&HERE, 1.4, DVec3::new(-2.6, -0.9, 0.0), [along, 2.0]);
            works.bits
        };
        let quarter = 0.88 * core::f64::consts::FRAC_PI_2;
        let (a, b) = (bits(0.0), bits(quarter));
        assert!(a.len() == b.len() && a.iter().zip(&b).all(|(a, b)| a.shape == b.shape));
        // The first lug of the first rear wheel stands on its top.
        let hub = DVec3::new(-0.95, 0.88 - 1.4, -0.98);
        let top = |b: &Bit| b.paint == RUBBER && b.at.position.y > hub.y + 0.8 && b.at.position.x < 0.0;
        let k = a.iter().position(|b| top(b) && (b.at.position.x - hub.x).abs() < 1e-9).unwrap();
        let after = b.get(k).unwrap().at.position;
        assert!((after - hub).x > 0.8 && (after - hub).y.abs() < 1e-9, "{after}");
        assert!(b.get(k).unwrap().at.whirl.rate.z < 0.0);
    }

    /// The baler's rollers stand round its chamber with their faces on it, and half of them go up with its gate.
    #[test]
    fn a_balers_rollers_lie_round_its_bale() {
        let baler = |up: f64, rolled: f64| {
            let gate = Pose::new(DVec3::Y * up, DQuat::IDENTITY);
            let mut works = Works::new(1.0);
            works.baler(&RoundBaler {
                on: [HERE, Held { pose: gate, ..HERE }],
                axis: [DVec3::ZERO; 2],
                chamber: [0.6, 1.2],
                picks: DVec3::new(0.95, -0.78, 0.0),
                gearbox: DVec3::new(2.3, -0.33, 0.0),
                rolled: [rolled, 1.0],
                tines: 1.0,
                nets: false,
            });
            works.bits
        };
        let rollers = |bits: &[Bit]| -> Vec<Placed> {
            let on = |b: &&Bit| b.paint == STEEL && b.shape == rod(1.22, ROLLER);
            bits.iter().filter(on).map(|b| b.at).collect()
        };
        let (down, up) = (rollers(&baler(0.0, 0.0)), rollers(&baler(1.0, 0.0)));
        assert!(down.len() >= 13, "{}", down.len());
        assert!(down.iter().all(|p| (p.position.length() - 0.6 - ROLLER).abs() < 1e-9));
        let went = down.iter().zip(&up).filter(|(a, b)| (b.position.y - a.position.y - 1.0).abs() < 1e-9).count();
        assert!((5..=8).contains(&went), "{went}");
        let on = rollers(&baler(0.0, ROLLER));
        // A radius of its face gone is a radian turned.
        assert!(down.iter().zip(&on).all(|(a, b)| (a.rotation.angle_between(b.rotation) - 1.0).abs() < 1e-9));
    }
}
