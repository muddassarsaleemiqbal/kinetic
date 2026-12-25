//! A stranger's machine, for the quality gate's row W5: a hand pump filling a tipping bucket on a
//! hinged arm. It is in no scene, and it is built from this workspace's public functions alone,
//! which is what the row asks: an integration test can reach nothing else.
//!
//! The pump is a 40 mm piston of 200 mm stroke with a check valve each side of it, drawing from a
//! tank and delivering into the bucket, which is a tank of its own. The bucket hangs at the long
//! end of an arm on a hinge, a counterweight at the short end, and the hinge's upper stop holds the
//! arm level until the water beats the counterweight's moment.
//!
//! Every reading is checked against a hand calculation, as [`docs/roadmap/phase-1-gate.md`]'s row
//! W5 asks, within 5 %.

#![expect(
    clippy::expect_used,
    reason = "the workspace allows a panic in a test, but only inside a #[test] function: these are \
              the machine's own builders, and a newcomer meets this the first time they factor one out"
)]

use kn_math::DVec3;
use kn_net_core::{Domain, Network, Node, PortMotion};
use kn_net_fluid::{Check, Cylinder, Fluid, Tank};
use kn_physics::{BodyDesc, JointDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, JoulesPerKilogram, JoulesPerKilogramKelvin, KilogramMetersSquared, Kilograms,
    KilogramsPerCubicMeter, Meters, PascalSeconds, Pascals, Radians, Seconds, SquareMeters,
};

/// Water at room temperature: 998 kg/m³, 1.0 mPa·s, 2.2 GPa (Rogers & Mayhew, *Thermodynamic and
/// Transport Properties of Fluids*, 5th ed., table 8).
const WATER: Fluid = Fluid {
    density: KilogramsPerCubicMeter::new(998.0),
    viscosity: PascalSeconds::new(1.0e-3),
    bulk_modulus: Pascals::new(2.2e9),
    specific_heat: JoulesPerKilogramKelvin::new(4182.0),
    heating_value: JoulesPerKilogram::new(0.0),
};

/// The pump's bore and stroke, m, and how long one down or up stroke takes, s.
const BORE: f64 = 0.040;
const STROKE: f64 = 0.200;
const HALF_STROKE: f64 = 0.5;

/// The arm: the bucket's and the counterweight's distances from the hinge, m, and their masses, kg.
const BUCKET_ARM: f64 = 1.0;
const WEIGHT_ARM: f64 = 0.5;
const BUCKET_MASS: f64 = 0.5;
const WEIGHT_MASS: f64 = 3.25;

/// The world's step, s.
const DT: f64 = 1.0 / 240.0;

/// `kg` of mass with those three principal moments, in kg·m². There is no constructor for these,
/// so a stranger writes the struct out; the volume is only read back by the buoyancy code.
fn weighing(kg: f64, inertia: [f64; 3]) -> MassProperties {
    MassProperties {
        mass: Kilograms::new(kg),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: CubicMeters::new(kg / 1000.0),
    }
}

/// What one stroke sweeps, m³.
fn swept() -> f64 {
    core::f64::consts::FRAC_PI_4 * BORE * BORE * STROKE
}

/// The water, kg, whose moment at the bucket's end beats the counterweight's and the empty
/// bucket's: `m g L_b > M g L_w`, so `m > M L_w / L_b - m_bucket`.
fn tips_at() -> f64 {
    WEIGHT_MASS * WEIGHT_ARM / BUCKET_ARM - BUCKET_MASS
}

/// The pump, its tank and the bucket, with the handles to read them by.
struct Pump {
    net: Network<f64>,
    piston: kn_net_core::Handle<Cylinder>,
    bucket: kn_net_core::Handle<Tank>,
    travel: f64,
}

impl Pump {
    /// A pump drawing from a 20 L tank into an empty 10 L bucket, its piston at the stroke's end.
    fn new() -> Self {
        let mut net = Network::<f64>::default();
        let supply = net.node(Domain::Hydraulic);
        let barrel = net.node(Domain::Hydraulic);
        let spout = net.node(Domain::Hydraulic);
        let big = CubicMetersPerSecond::from_liters_per_minute(60.0);
        let cracking = Pascals::from_bar(0.1);
        net.add(Tank::new(supply, SquareMeters::new(0.1), CubicMeters::new(0.02), CubicMeters::new(0.018), WATER));
        net.add(Check::new(supply, barrel, cracking, big));
        net.add(Check::new(barrel, spout, cracking, big));
        let bucket =
            net.add(Tank::new(spout, SquareMeters::new(0.05), CubicMeters::new(0.01), CubicMeters::ZERO, WATER));
        let piston = net.add(Cylinder::new(
            barrel,
            Node::REFERENCE,
            Meters::new(BORE),
            Meters::new(0.012),
            Meters::new(STROKE),
            WATER,
        ));
        Self { net, piston, bucket, travel: STROKE }
    }

    /// Pushes the piston at `rate` m/s for one step, and solves.
    fn step(&mut self, rate: f64) {
        self.travel = (self.travel + rate * DT).clamp(0.0, STROKE);
        self.net.set_motion(
            self.piston,
            PortMotion::Sliding { travel: Meters::new(self.travel), rate: kn_units::MetersPerSecond::new(rate) },
        );
        let report = self.net.step(Seconds::new(DT)).expect("the pump steps");
        assert!(report.converged, "the pump's network converges");
    }

    /// What the bucket holds, m³.
    fn held(&self) -> f64 {
        self.net.get(self.bucket).map_or(0.0, |t| t.contents().value())
    }
}

/// The arm, its bucket and its counterweight, and the hinge they turn on.
struct Arm {
    world: World,
    bucket: kn_physics::BodyId,
}

impl Arm {
    /// A level arm on a hinge whose upper stop is level and whose lower stop is 50 degrees down.
    fn new() -> Self {
        let mut world = World::new(Settings {
            gravity: DVec3::new(0.0, -9.81, 0.0),
            step: Seconds::new(DT),
            ..Settings::default()
        });
        let post = world
            .add_body(&BodyDesc::fixed(
                Shape::cuboid(DVec3::new(0.1, 2.0, 0.1)),
                Material::STEEL,
                Pose::at(DVec3::new(0.0, 1.0, 0.0)),
            ))
            .expect("the post stands");
        let beam = Shape::cuboid(DVec3::new(2.0, 0.05, 0.05));
        let arm = world
            .add_body(
                &BodyDesc::dynamic(beam, Material::STEEL, Pose::at(DVec3::new(0.0, 2.0, 0.0)))
                    .with_mass(weighing(1.0, [0.1, 0.4, 0.4])),
            )
            .expect("the arm hangs");
        world
            .add_joint(
                post,
                arm,
                &JointDesc::new(
                    JointKind::Hinge { limits: Some([Radians::new(-0.87), Radians::ZERO]) },
                    DVec3::new(0.0, 1.0, 0.0),
                    DVec3::ZERO,
                    DVec3::Z,
                ),
            )
            .expect("the hinge holds");
        let bucket = Self::hung(&mut world, arm, BUCKET_ARM, BUCKET_MASS, 0.12);
        Self::hung(&mut world, arm, -WEIGHT_ARM, WEIGHT_MASS, 0.08);
        Self { world, bucket }
    }

    /// A body of `mass` welded to `arm` at `at` metres along it.
    fn hung(world: &mut World, arm: kn_physics::BodyId, at: f64, mass: f64, size: f64) -> kn_physics::BodyId {
        let shape = Shape::cuboid(DVec3::splat(size));
        let body = world
            .add_body(
                &BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(at, 2.0, 0.0)))
                    .with_mass(weighing(mass, [mass * 0.01; 3])),
            )
            .expect("it hangs");
        world
            .add_joint(arm, body, &JointDesc::new(JointKind::Fixed, DVec3::new(at, 0.0, 0.0), DVec3::ZERO, DVec3::X))
            .expect("it is welded on");
        body
    }

    /// Sets the water in the bucket to `kg` and steps the world once.
    fn step(&mut self, kg: f64) {
        let mass = BUCKET_MASS + kg;
        self.world.set_mass(self.bucket, weighing(mass, [mass * 0.01; 3]));
        self.world.wake(self.bucket);
        self.world.step();
    }

    /// How far the arm has turned from level, radians, downward positive.
    fn tilt(&self) -> f64 {
        self.world.pose(self.bucket).map_or(0.0, |p| -libm::atan2(p.position.y - 2.0, p.position.x))
    }
}

#[test]
fn a_hand_pump_fills_a_tipping_bucket_on_a_hinged_arm() {
    let mut pump = Pump::new();
    let mut arm = Arm::new();
    let speed = STROKE / HALF_STROKE;
    let steps = (HALF_STROKE / DT).round();
    let mut per_stroke = Vec::new();
    let mut tipped = None;
    for stroke in 1..=6_u32 {
        let before = pump.held();
        for half in 0..2 {
            let rate = if half == 0 { -speed } else { speed };
            let mut n = 0.0;
            while n < steps {
                pump.step(rate);
                arm.step(pump.held() * WATER.density.value());
                n += 1.0;
            }
        }
        per_stroke.push(pump.held() - before);
        println!(
            "stroke {stroke} held {:.4} L water {:.4} kg tilt {:.4} rad",
            pump.held() * 1000.0,
            pump.held() * WATER.density.value(),
            arm.tilt()
        );
        if tipped.is_none() && arm.tilt() > 0.05 {
            tipped = Some(stroke);
        }
    }
    let first = per_stroke.first().copied().unwrap_or(0.0);
    assert!(
        (first - swept()).abs() < 0.05 * swept(),
        "a stroke of a {BORE} m bore over {STROKE} m should deliver {} L, not {} L",
        swept() * 1000.0,
        first * 1000.0
    );
    let strokes = libm::ceil(tips_at() / (swept() * WATER.density.value()));
    let whole = (1..=6_u32).find(|n| f64::from(*n) >= strokes);
    assert_eq!(tipped, whole, "the arm should tip on stroke {strokes}, when the water passes {} kg", tips_at());
}
