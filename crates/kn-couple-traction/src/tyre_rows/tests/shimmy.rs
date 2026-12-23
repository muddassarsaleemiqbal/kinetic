//! A castored wheel, a nosewheel's or a trolley's, that turns freely about a leg ahead of it (`docs/catalogue/aero.md`, `landing_gear`).
//!
//! Nothing in the tyre says that it shimmies. Its side force follows its slip a relaxation length late, and that lag feeds a turn of the leg.
//! For a leg that cannot move sideways, with the wheel's contact a trail `e` behind it, the tyre's `C`, `σ` and pneumatic trail `t`, a yaw
//! inertia `I` and a damper `c` on the leg, small turns `ψ` at a speed `V` go by (Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., 2012, ch. 8,
//! the straight tangent approximation)
//!
//! `I ψ̈ + c ψ̇ + C (e + t) α = 0`, `σ/V α̇ + α = ψ + e ψ̇ / V`,
//!
//! a cubic that Routh's rule has stable while `(I + c σ/V) (c + K e/V) > (I σ/V) K`, `K = C (e + t)`: with no damper, while the trail is
//! longer than the relaxation length, whatever the speed, and no nosewheel's is.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, Drive, ExternalKind, JointDesc, JointId, JointKind, JointMotion, Material, Pose, RowSide, Settings,
    Shape, World,
};
use kn_tyre::size::{Designation, Generated};
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, Pascals, Radians};

use super::life::body;
use crate::{Plane, Tyre};

const FILLED: f64 = 2.2e5;
const LOADED: f64 = 450.0;
/// A passenger tyre's relaxation length across, m (`kn_tyre`'s `size/relax.rs`).
const SIGMA: f64 = 0.425;

struct Castor {
    world: World,
    leg: JointId,
    tyre: Tyre,
}

/// The wheel `trail` m behind a leg drawn along `x` at `speed`, 450 kg on it, with a damper of `damper` N·m·s/rad, given a push of 0.2 rad/s.
fn castor(speed: f64, trail: f64, damper: f64) -> Castor {
    let mut w = World::new(Settings::default());
    let size = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let centre = DVec3::new(0.0, size.free.value() - 0.02, 0.0);
    let at = Pose { position: centre, ..Pose::IDENTITY };
    let base = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::IDENTITY)).unwrap();
    w.set_group(base, 1);
    let behind = Pose { position: centre - DVec3::X * trail, ..Pose::IDENTITY };
    let (sled, fork) = (body(&mut w, 10.0, at), body(&mut w, LOADED - 25.0, at));
    let (arm, wheel) = (body(&mut w, 5.0, at), body(&mut w, 20.0, behind));
    let joint = |kind, axis| JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, axis);
    let slide = JointKind::Slider { limits: None };
    let hinge = JointKind::Hinge { limits: None };
    w.add_joint(base, sled, &JointDesc { anchor_parent: centre, ..joint(slide, DVec3::X) }).unwrap();
    let damped = kn_physics::Compliance {
        linear_damping: kn_units::NewtonSecondsPerMeter::new(6_000.0),
        ..kn_physics::Compliance::default()
    };
    w.add_joint(sled, fork, &joint(slide, DVec3::Y).with_compliance(damped)).unwrap();
    let leg = w.add_joint(fork, arm, &joint(hinge, DVec3::Y)).unwrap();
    let axle = JointDesc { anchor_parent: DVec3::X * -trail, ..joint(hinge, DVec3::Z) };
    let hub = w.add_joint(arm, wheel, &axle).unwrap();
    let tyre = Tyre::new(&mut w, (wheel, hub), DVec3::Z, size, Pascals::new(FILLED)).unwrap();
    let side = [RowSide::Body { body: sled, force: DVec3::X, point: centre, moment: DVec3::ZERO }];
    w.add_external_row(&side, ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate: speed }).unwrap();
    let mut c = Castor { world: w, leg, tyre };
    // Held straight while it comes up to speed.
    c.world.set_joint_drive(
        leg,
        Drive::Torque { torque: NewtonMeters::new(0.0), damping: NewtonMeterSecondsPerRadian::new(1e6) },
    );
    c.turns(1.5);
    let give = Drive::Torque { torque: NewtonMeters::new(20.0), damping: NewtonMeterSecondsPerRadian::new(damper) };
    c.world.set_joint_drive(leg, give);
    c.turns(0.05);
    let free = Drive::Torque { torque: NewtonMeters::new(0.0), damping: NewtonMeterSecondsPerRadian::new(damper) };
    c.world.set_joint_drive(leg, free);
    c
}

impl Castor {
    /// How fast it swings, rad/s, by its turns through straight ahead in `seconds`.
    fn rate(&mut self, seconds: f64) -> f64 {
        let (mut way, mut first, mut last, mut half) = (0.0, None, 0.0, -1.0);
        let mut t = 0.0;
        while t < seconds {
            self.turns(1.0 / 240.0);
            t += 1.0 / 240.0;
            let Some(JointMotion::Turning { angle, .. }) = self.world.joint_motion(self.leg) else { break };
            if angle.value() * way < 0.0 {
                first.get_or_insert(t);
                last = t;
                half += 1.0;
            }
            way = angle.value();
        }
        core::f64::consts::PI * half / (last - first.unwrap_or(last))
    }

    /// The most the leg turns to either side over `seconds`, rad.
    fn turns(&mut self, seconds: f64) -> f64 {
        let road = Plane::slope(Radians::new(0.0));
        let mut most = 0.0_f64;
        let mut t = 0.0;
        while t < seconds {
            assert!(self.tyre.prepare(&mut self.world, &road));
            self.world.step();
            self.tyre.finish(&self.world);
            if let Some(JointMotion::Turning { angle, .. }) = self.world.joint_motion(self.leg) {
                most = most.max(angle.value().abs());
            }
            t += 1.0 / 240.0;
        }
        most
    }
}

/// At 30 m/s, a trail half as long again as its relaxation length keeps it straight; half as long, it shimmies at the cubic's own rate and
/// settles at ten degrees or so to either side, where its tyre slides. A damper of what Routh's rule asks for stops it, and a sixth of that
/// does not. Slow enough it runs straight by itself, by what its tread rubs as it turns.
#[test]
fn a_castored_wheel_shimmies_unless_its_trail_or_a_damper_stops_it() {
    let (speed, trail) = (30.0, 0.2);
    let mut long = castor(speed, 0.6, 0.0);
    let (first, last) = (long.turns(0.5), {
        long.turns(1.0);
        long.turns(0.5)
    });
    assert!(last < 0.02 * first, "{first} to {last} rad");

    let mut short = castor(speed, trail, 0.0);
    let first = short.turns(0.3);
    let rate = short.rate(0.4);
    short.turns(1.5);
    let settled = short.turns(0.5);
    // By hand: the tyre's own C and σ, a pneumatic trail of a third of its patch's half length, the arm's and the wheel's inertia.
    let sigma = SIGMA;
    let c = short.tyre.size().carcass().spring[1] * sigma;
    let k = c * (trail + 0.09 / 3.0);
    let inertia = 1.0 + 1.0 + 20.0 * trail * trail;
    // The cubic over its first term, s³ + p s² + q s + r, its real root by halving; the other two are its swing.
    let (p, q, r) = (speed / sigma, k * trail / (inertia * sigma), k * speed / (inertia * sigma));
    let (mut low, mut high) = (0.0, 1e3);
    for _ in 0..60 {
        let mid = 0.5 * (low + high);
        if ((mid - p) * mid + q) * mid < r { low = mid } else { high = mid }
    }
    let grows = 0.5 * (low - p);
    let hand = libm::sqrt(r / low - grows * grows);
    assert!(grows > 0.0, "by hand it dies away at {grows} /s");
    println!("{first} to {settled} rad at {rate} rad/s against {hand}");
    assert!((rate / hand - 1.0).abs() < 0.1, "{rate} rad/s against {hand}");
    assert!(settled > 2.0 * first && (0.08..0.35).contains(&settled), "{settled} rad");

    // Routh's rule as a quadratic in the damper: (I + c σ/V)(c + K e/V) = (I σ/V) K.
    let lag = sigma / speed;
    let (b, d) = (inertia + lag * k * trail / speed, inertia * k * (trail / speed - lag));
    let asked = (libm::sqrt(b * b - 4.0 * lag * d) - b) / (2.0 * lag);
    let [little, enough] = [asked / 6.0, asked].map(|damper| {
        let mut c = castor(speed, trail, damper);
        let first = c.turns(0.3);
        c.turns(1.5);
        c.turns(0.5) / first
    });
    println!("a damper of {asked} N·m·s/rad leaves {enough}, a sixth {little}");
    assert!(enough < 0.1 && little > 1.5, "{enough} and {little} with {asked}");

    let mut slow = castor(3.0, trail, 0.0);
    let (first, last) = (slow.turns(0.5), slow.turns(1.0));
    assert!(last < 0.5 * first, "{first} to {last} rad");
}
