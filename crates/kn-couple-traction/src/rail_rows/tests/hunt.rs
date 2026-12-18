//! A lone wheelset on its axle boxes, free to shift and yaw, on the 1:20 cone pair (Wickens 2003, ch. 2). RL-03 with a
//! body: on straight track it sways at Klingel's kinematic wavelength `2π √(r₀ s₀ / λ)`, 16.51 m (Klingel 1883). On a
//! curve of radius `R` it sways about the line where its wheels roll the curve's two rails without slip, each wheel
//! touching `r₀ s₀ / (λ R)` outward of its taping line: the centre's shift plus the `r₀ φ` its underside swings as the
//! cones roll it `φ`. At 5 m/s its creep forces hold it to its rolling line, and its inertia barely shows.

use kn_align::{Piece, Plan, Pose as Place};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, JointDesc, JointKind, Pose, Settings, World};
use kn_rail::creep::Railhead;
use kn_rail::table::ContactTable;
use kn_rail_network::{Cursor, Edge, EdgeId, Heading, Network};
use kn_units::{Meters, Radians, RadiansPerMeter};

use super::wagon::{R0, S0, SET, SPIN, START, body, table};
use crate::{Axle, Rails, Wheelset};

/// The axle boxes' mass, riding on the axle: the wheel load's share of a body, carried by the wheelset alone.
const BOXES: f64 = 5_000.0;
const SPEED: f64 = 5.0;
/// The cone's conicity.
const CONE: f64 = 0.05;

struct Lone {
    world: World,
    set: BodyId,
    wheelset: Wheelset,
    network: Network,
    edge: EdgeId,
    table: ContactTable,
}

/// The wheelset at `START` on track of `curvature`, heading straight along it there, `start` to the track's lateral.
fn lone(curvature: f64, start: f64) -> Lone {
    let table = table();
    let mut network = Network::new();
    let pose = Place { x: Meters::new(0.0), z: Meters::new(0.0), heading: Radians::new(-curvature * START) };
    let piece = if curvature == 0.0 {
        Piece::Line { length: Meters::new(2_000.0) }
    } else {
        Piece::Arc { length: Meters::new(2_000.0), curvature: RadiansPerMeter::new(curvature) }
    };
    let plan = Plan::new(pose, &[piece]).unwrap();
    let edge = network.add(Edge::level(plan, Meters::new(0.0), 0.0, Meters::new(1.435)).unwrap());
    let f = network.edge(edge).unwrap().frame(Meters::new(START));
    let (tangent, up, lateral) = (DVec3::from(f.tangent), DVec3::from(f.up), DVec3::from(f.lateral));
    assert!((tangent - DVec3::X).length() < 1e-9 && (lateral - DVec3::Z).length() < 1e-9);
    let lift = table.at(Meters::new(start)).lift.value();
    let origin = DVec3::from(f.position.map(Meters::value)) + lateral * start;
    let v = tangent * SPEED;
    let mut world = World::new(Settings::default());
    let place = Pose { position: origin + up * lift, rotation: DQuat::IDENTITY };
    let size = DVec3::new(0.4, 0.4, 2.0 * S0);
    let boxes = body(&mut world, (BOXES, size), [BOXES * 0.1, BOXES * 0.4, BOXES * 0.4], place, (v, DVec3::ZERO));
    let side = SET * (3.0 * S0 * S0 + R0 * R0) / 3.0;
    let spin = DVec3::Z * (-SPEED / R0);
    let set = body(&mut world, (SET, DVec3::new(2.0 * R0, 2.0 * R0, 2.0 * S0)), [side, side, SPIN], place, (v, spin));
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
    let joint = world.add_joint(boxes, set, &hinge).unwrap();
    let axle = Axle { body: set, hinge: joint, axis: DVec3::Z };
    let cursor = Cursor { edge, station: Meters::new(START), heading: Heading::Up };
    let wheelset = Wheelset::new(&mut world, axle, cursor).unwrap();
    Lone { world, set, wheelset, network, edge, table }
}

impl Lone {
    /// One step; then how far along the track the wheelset's centre stands, and its shift to the track's lateral there.
    fn step(&mut self) -> (f64, f64) {
        let (along, shift, _) = self.rolled();
        (along, shift)
    }

    /// One step; then how far along the track the wheelset's centre stands, its shift to the track's lateral there, and
    /// its roll, positive raising its left wheel.
    fn rolled(&mut self) -> (f64, f64, f64) {
        let rails = Rails {
            network: &self.network,
            table: &self.table,
            head: Railhead::Dry.adhesion(),
            flange: Railhead::FlangeDry.adhesion(),
        };
        assert!(self.wheelset.prepare(&mut self.world, &rails));
        self.world.step();
        self.wheelset.finish(&self.world);
        let station = self.wheelset.cursor().station;
        let f = self.network.edge(self.edge).unwrap().frame(station);
        let pose = self.world.pose(self.set).unwrap();
        let at = pose.position - DVec3::from(f.position.map(Meters::value));
        let roll = libm::asin((pose.rotation * DVec3::Z).dot(DVec3::from(f.up)).clamp(-1.0, 1.0));
        (station.value() + at.dot(DVec3::from(f.tangent)), at.dot(DVec3::from(f.lateral)), roll)
    }
}

/// Klingel's wavelength for the pair.
fn klingel() -> f64 {
    2.0 * core::f64::consts::PI * libm::sqrt(R0 * S0 / CONE)
}

#[test]
fn lone_wheelset_sways_at_klingel() {
    let mut lone = lone(0.0, 0.002);
    // Where the shift crosses zero going the same way, along the track: one wavelength apart.
    let mut crossings = Vec::new();
    let mut last = 0.002;
    while crossings.len() < 4 {
        let (along, shift) = lone.step();
        if last > 0.0 && shift <= 0.0 {
            // Back along the last step to where the shift was zero, the step's travel `v Δt` shared linearly.
            crossings.push(along - shift / (shift - last) * (SPEED / 240.0));
        }
        last = shift;
        assert!(along < 200.0, "no sway: crossings {crossings:?}");
    }
    let waves: Vec<f64> = crossings.windows(2).filter_map(|p| Some(p.get(1)? - p.first()?)).collect();
    eprintln!("wavelengths {waves:?} against {:.3} m", klingel());
    for wave in waves {
        assert!((wave / klingel() - 1.0).abs() < 0.02, "wavelength {wave} against {}", klingel());
    }
}

#[test]
fn lone_wheelset_curves_on_its_rolling_line() {
    let radius = 500.0;
    let mut lone = lone(1.0 / radius, 0.0);
    // Where the wheels touch, the shift and its swing, averaged over the last two of four whole waves: the line the sway
    // is about.
    let (mut sum, mut count, mut along) = (0.0, 0.0, START);
    while along < START + 4.0 * klingel() {
        let (now, shift, roll) = lone.rolled();
        along = now;
        if along > START + 2.0 * klingel() {
            sum += shift + R0 * roll;
            count += 1.0;
        }
    }
    let line = sum / count;
    let hand = -R0 * S0 / (CONE * radius);
    eprintln!("rolling line {:.4} mm against {:.4} mm", line * 1e3, hand * 1e3);
    assert!((line / hand - 1.0).abs() < 0.01, "rolling line {line} against {hand}");
}

/// Each coned tread spins `φ = sin γ / r₀` about its contact's normal as it rolls (`rail.md` §2.1), and Kalker's linear
/// theory gives it the lateral force `G a b √(ab) C₂₃ φ` for it (Kalker 1990; Polach 2005 reduces Kalker's slope by
/// `(k_A + k_S) / 2`), pushing each wheel outward, as a cambered tyre's thrust leans with it (Pacejka 2012, §3.2.4).
/// The two cancel across the axle, and a wheelset rolling centred on straight track keeps to its centre carrying them.
#[test]
fn coned_treads_push_outward_by_their_spin() {
    use kn_rail::creep::{STEEL_SHEAR, kalker};
    use kn_rail::hertz::{contact_modulus, patch};
    use kn_units::Pascals;

    let mut lone = lone(0.0, 0.0);
    let mut shifts = 0.0_f64;
    for _ in 0..60 {
        let (_, shift) = lone.step();
        shifts = shifts.max(shift.abs());
    }
    let contact = lone.table.seat(Meters::new(0.0)).contact;
    let (radius, angle) = (contact.radius.value(), contact.angle.value());
    let steel = (Pascals::new(210.0e9), 0.28);
    let modulus = contact_modulus(steel, steel);
    let head = Railhead::Dry.adhesion();
    let [left, right] = lone.wheelset.forces().map(|[_, across]| across.value());
    let loads = lone.wheelset.loads();
    // The tread's frame runs `s` across it, near the track's right: the left wheel pushed outward reads negative.
    for (outward, load) in [(-left, loads[0]), (right, loads[1])] {
        let p = patch(load, (1.0 / radius, contact.curvature), modulus).unwrap();
        let (a, b) = (p.along.value(), p.across.value());
        let c = kalker(p.along, p.across).unwrap();
        let spin = libm::sin(angle) / R0;
        let hand = 0.5 * (head.stick + head.slip) * STEEL_SHEAR.value() * a * b * libm::sqrt(a * b) * c.c23 * spin;
        eprintln!("spin thrust {outward:.1} N against {hand:.1} N at {:.0} N", load.value());
        assert!((outward / hand - 1.0).abs() < 0.03, "spin thrust {outward} against {hand}");
    }
    assert!(shifts < 1e-4, "the centred wheelset wandered {shifts} m");
}
