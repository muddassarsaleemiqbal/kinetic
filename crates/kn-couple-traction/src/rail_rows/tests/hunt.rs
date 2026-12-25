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
use kn_rail_network::{Cursor, Edge, EdgeId, Heading, Network, Roughness, Side};
use kn_units::{Meters, NewtonMeters, Radians, RadiansPerMeter};

use super::wagon::{R0, S0, SET, SPIN, START, body, profiles, table};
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
    lone_at(curvature, start, SPEED)
}

/// [`lone`], rolling at `speed`.
fn lone_at(curvature: f64, start: f64, speed: f64) -> Lone {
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
    let v = tangent * speed;
    let mut world = World::new(Settings::default());
    let place = Pose { position: origin + up * lift, rotation: DQuat::IDENTITY };
    let size = DVec3::new(0.4, 0.4, 2.0 * S0);
    let boxes = body(&mut world, (BOXES, size), [BOXES * 0.1, BOXES * 0.4, BOXES * 0.4], place, (v, DVec3::ZERO));
    let side = SET * (3.0 * S0 * S0 + R0 * R0) / 3.0;
    let spin = DVec3::Z * (-speed / R0);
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

/// The first three wavelengths the wheelset sways over.
fn waves(lone: &mut Lone) -> Vec<f64> {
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
    crossings.windows(2).filter_map(|p| Some(p.get(1)? - p.first()?)).collect()
}

#[test]
fn lone_wheelset_sways_at_klingel() {
    let mut lone = lone(0.0, 0.002);
    let waves = waves(&mut lone);
    eprintln!("wavelengths {waves:?} against {:.3} m", klingel());
    for wave in waves {
        assert!((wave / klingel() - 1.0).abs() < 0.02, "wavelength {wave} against {}", klingel());
    }
}

/// A wheelset rolling centred, dragging its brakes for 40 m, each metre standing for many, wears by its creep forces'
/// work on its rails, Braghin's `T γ / A` law summed by hand from the forces and slips it gives. Worn, its treads are
/// hollow where they ran and its table steers harder: put 1 mm off, a wheelset on that table is back at its middle
/// sooner. (On this narrow head the groove leans the wheels' loads inward too, `N dγ/dy`, more than Klingel's yaw turns
/// them, so it creeps back and does not sway.) The lathe gives it its cone again.
#[test]
fn wheels_wear_hollow_and_steer_harder() {
    use kn_rail::hertz::{contact_modulus, patch};
    use kn_rail::worn::{STEEL, rolled_off};
    use kn_units::Pascals;

    const TIMES: f64 = 1.0e6;
    const SWAY: f64 = 0.001;
    let steel = (Pascals::new(210.0e9), 0.28);
    let modulus = contact_modulus(steel, steel);
    let mut worn = lone(0.0, 0.0);
    worn.wheelset.set_brake(NewtonMeters::new(200.0));
    let mut hand = 0.0;
    while worn.step().0 < START + 40.0 {
        let l = &mut worn;
        l.wheelset.wear_profile(&l.world, TIMES);
        let speed = l.wheelset.speed().value();
        let (forces, slips) = (l.wheelset.forces(), l.wheelset.slips());
        for ((load, force), slip) in l.wheelset.loads().into_iter().zip(forces).zip(slips) {
            let contact = l.table.seat(Meters::new(0.0)).contact;
            let p = patch(load, (1.0 / R0, contact.curvature), modulus).unwrap();
            let area = core::f64::consts::PI * p.along.value() * p.across.value();
            let work = force.iter().zip(slip).map(|(f, w)| f.value() * w.value()).sum::<f64>().abs() / speed;
            hand += rolled_off(Pascals::new(work / area)) * area * speed / 240.0 * TIMES
                / (STEEL.value() * core::f64::consts::TAU * R0);
        }
    }
    let area: f64 = worn.wheelset.worn().iter().map(|w| w.area().value()).sum();
    let hollow = worn.wheelset.worn().each_ref().map(|w| w.hollow().value() * 1e3);
    let table = worn.wheelset.profile(&profiles()).unwrap();
    let conicity = |t: &ContactTable| t.conicity(Meters::new(SWAY)).unwrap();
    let (new, now) = (conicity(&worn.table), conicity(&table));
    // How far along the track a wheelset set off 1 mm out is back within a tenth of that.
    let back = |table: ContactTable| {
        let mut l = lone(0.0, SWAY);
        l.table = table;
        loop {
            let (along, shift) = l.step();
            if shift < 0.1 * SWAY {
                break along - START;
            }
        }
    };
    let (sooner, later) = (back(table), back(worn.table.clone()));
    eprintln!(
        "worn {:.3} mm² by hand {:.3}, {hollow:.3?} mm hollow; conicity {new:.4} to {now:.4}; back in {later:.2} m, worn {sooner:.2}",
        area * 1e6,
        hand * 1e6
    );
    assert!((area / hand - 1.0).abs() < 0.02, "worn {area} against {hand}");
    assert!(now > 1.3 * new && sooner < 0.9 * later);
    let cut = worn.wheelset.turn_wheels();
    assert!((cut.value() * 1e3 - hollow[0].max(hollow[1])).abs() < 1e-9);
    let turned = conicity(&worn.wheelset.profile(&profiles()).unwrap());
    assert!((turned / new - 1.0).abs() < 0.001, "{turned}");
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

/// On class 6 track the wheelset rides its two rails, down by their mean and rolled by their cross-level over the 1.5 m
/// between them, and steers after the line: where its wheels touch, `c`, follows Klingel's `c″ = −λ / (r₀ s₀) (c − a)`
/// about the rails' own `a`, which the test runs beside it.
#[test]
fn a_wheelset_rides_and_follows_rough_track() {
    let mut l = lone(0.0, 0.0);
    assert!(l.network.roughen(l.edge, Roughness::class(6, 11)));
    let level = l.table.at(Meters::new(0.0)).lift.value();
    let lie = |l: &Lone, side, x| {
        let lie = l.network.lie(l.edge, side, Meters::new(x)).unwrap();
        (lie.down.value(), lie.aside.value())
    };
    let ((mut c, mut yaw), mut last) = ((0.0, 0.0), START);
    let (mut strays, mut rides, mut rolls, mut off, mut line) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    while last < START + 60.0 {
        let (along, shift, roll) = l.rolled();
        let ((left, a), (right, _)) = (lie(&l, Side::Inner, along), lie(&l, Side::Outer, along));
        yaw -= CONE / (R0 * S0) * (c - a) * (along - last);
        c += yaw * (along - last);
        last = along;
        let down = 0.5 * (left + right);
        let height = l.world.pose(l.set).unwrap().position.y;
        line = line.max(c.abs());
        off = off.max((shift + R0 * roll - c).abs());
        // It drops onto the rails as it is set down.
        if along < START + 2.0 {
            continue;
        }
        strays = strays.max(down.abs());
        rides = rides.max((height - level + down).abs());
        // The cones roll it too, by how far off the line it stands.
        rolls = rolls.max((roll - (right - left) / (2.0 * S0) - CONE * (c - a) / S0).abs());
    }
    eprintln!(
        "down {:.2} mm, within {:.3}; roll within {rolls:.6} rad; steers {:.2} mm, within {:.3}",
        strays * 1e3,
        rides * 1e3,
        line * 1e3,
        off * 1e3
    );
    assert!(strays > 0.003 && rides < 0.1 * strays && rolls < 5e-4);
    assert!(line > 0.005 && off < 0.2 * line);
}

/// Derailed at 1.9 m/s, too slow to leave the sleepers, the wheelset rolls off each one's edge and strikes the next's, a
/// rimless wheel: turning about the edge it left, `v = ω r`, it keeps `(cos 2α + κ) / (1 + κ)` of its speed about the edge
/// it meets, `sin α` half the gap over the flange's radius and `κ = I / m r²` of the wheelset's spin (Coleman, *A Study of
/// 3D Passive-Dynamic Walking*, PhD thesis, Cornell, 1998, ch. 2, with the boxes not turning).
#[test]
fn a_derailed_wheelset_drops_between_sleepers() {
    use super::super::derail::{SLEEPER, SPACING};

    let radius = R0 + 0.028;
    let alpha = libm::asin(0.5 * (SPACING - SLEEPER) / radius);
    let kappa = SPIN / ((BOXES + SET) * radius * radius);
    let keeps = (libm::cos(2.0 * alpha) + kappa) / (1.0 + kappa);
    let drop = 2.0 * 9.806_65 * radius * (1.0 - libm::cos(alpha)) / (1.0 + kappa);
    // Its speed at each sleeper's middle, from `v`.
    let speeds = |v: f64| {
        let mut l = lone_at(0.0, 0.0, v);
        l.wheelset.derailed = true;
        let (mut last, mut speeds) = (START, Vec::new());
        for _ in 0..1_200 {
            let (along, _) = l.step();
            if libm::floor(along / SPACING) > libm::floor(last / SPACING) {
                speeds.push(l.world.velocity(l.set).unwrap().0.x);
            }
            last = along;
        }
        speeds
    };
    let mut checked = 0;
    for from in [3.0, 2.8] {
        let slow = speeds(from);
        let next = |v: &f64| libm::sqrt((keeps * keeps * (v * v + drop) - drop).max(0.0));
        let hand: Vec<f64> = slow.iter().map(next).collect();
        eprintln!("keeps {keeps:.3} at an edge; speeds {slow:.3?}, each to be {hand:.3?} next");
        for (next, hand) in slow.iter().skip(1).zip(&hand).filter(|(_, h)| (0.4..1.5).contains(*h)) {
            assert!((next - hand).abs() < 0.07, "{next} m/s for {hand}");
            checked += 1;
        }
    }
    assert!(checked >= 3);
    // Faster, it flies part of each gap. A bogie derailed at full scale onto a slab with humps slowed at 0.97 m/s² from
    // 28 km/h and 1.48 from 55 ("Full-scale train derailment testing and analysis of post-derailment behavior of casting
    // bogie", *Applied Sciences* 10, 2020, 59); the wheelset here is of the same order.
    let slows = |v: f64| {
        let s = speeds(v);
        let (first, last) = (s[0], s[s.len() - 1]);
        (first * first - last * last) / (2.0 * SPACING * f64::from(u32::try_from(s.len()).unwrap() - 1))
    };
    for (v, measured) in [(28.08 / 3.6, 0.97), (55.05 / 3.6, 1.48)] {
        let loses = slows(v);
        eprintln!("slows at {loses:.2} m/s² from {v:.1} m/s, a bogie at {measured}");
        assert!((0.5 * measured..2.0 * measured).contains(&loses), "{loses} from {v}");
    }
}
