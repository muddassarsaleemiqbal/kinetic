//! A rotor on a body against hand calculations: the momentum its wrench gives the whole body, a freewheel that drives
//! and then lets go, and AERO-12's one substep a step with a main rotor and a propeller turning.

use kn_aero_rotor::{Blade, Controls, Hub, MEASURED_INDUCED, Rotor, Twist, measured_slope, tip_factor};
use kn_aero_surface::Section;
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Settings, Shape, World,
};
use kn_units::{KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond};
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, PascalSeconds, Radians};

use super::{RotorMount, freewheel};
use crate::{Medium, Wash};

/// The carrier's mass, kg.
const CARRIER: f64 = 400.0;
/// The main rotor's spinning leaf: mass, kg, and polar moment, kg·m² (two blades of 34.7 kg·m² about the hub).
const ROTOR: (f64, f64) = (35.0, 70.0);
/// The engine's flywheel: mass, kg, and polar moment, kg·m².
const ENGINE: (f64, f64) = (55.0, 0.6);
/// The propeller's leaf: mass, kg, and polar moment, kg·m².
const PROPELLER: (f64, f64) = (10.0, 1.0);

fn air() -> Medium {
    Medium {
        wind: DVec3::ZERO,
        density: KilogramsPerCubicMeter::new(1.225),
        viscosity: PascalSeconds::new(1.81e-5),
        sound: MetersPerSecond::new(340.3),
    }
}

fn naca_0012() -> Section {
    Section {
        lift_slope: 5.73,
        zero_lift: Radians::new(0.0),
        lift_max: 1.4,
        lift_min: -1.4,
        drag_min: 0.01,
        drag_lift: 0.0,
        moment: 0.0,
        thickness: 0.12,
        aspect: 1.0e3,
        reynolds: 0.0,
    }
}

/// Two blades of `radius` and `chord` from a root at 0.15 R, twisted by `twist` degrees, on `hub`, of Lock number 8.
fn rotor(radius: f64, chord: f64, twist: f64, hub: Hub) -> Rotor {
    let blade = Blade {
        radius: Meters::new(radius),
        chord: Meters::new(chord),
        count: 2,
        root: 0.15,
        twist: Twist::Linear(Radians::new(twist.to_radians())),
        section: naca_0012(),
        slope: measured_slope(Meters::new(radius), Meters::new(chord)),
        induced: MEASURED_INDUCED,
    };
    let mut out = Rotor {
        blade,
        hub,
        inertia: KilogramMetersSquared::new(1.0),
        hinge: Meters::ZERO,
        spring: NewtonMetersPerRadian::new(0.0),
        precone: Radians::new(0.0),
        pitch_flap: 0.0,
        stop: Radians::new(0.3),
        tip: tip_factor(2, 0.0035),
    };
    out.inertia = KilogramMetersSquared::new(out.lock(KilogramsPerCubicMeter::new(1.225)) / 8.0);
    out
}

/// A body of `shape` at `pose` with `mass` kg and principal moments `inertia` (its local x first), turning at `spin`.
fn body(w: &mut World, shape: Shape, pose: Pose, mass: f64, inertia: [f64; 3], spin: DVec3) -> BodyId {
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose);
    desc.mass = Some(MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    });
    desc.angular_velocity = spin;
    let id = w.add_body(&desc).unwrap();
    w.set_group(id, 1);
    id
}

/// A disc of `size` (its radius and half length) on its own axis `axis` (its local x) at `centre`: `leaf` its mass and
/// polar moment, spinning at `spin`.
fn disc(w: &mut World, centre: DVec3, axis: DVec3, leaf: (f64, f64), size: (f64, f64), spin: f64) -> BodyId {
    let shape = Shape::Cylinder { half_length: Meters::new(size.1), radius: Meters::new(size.0) };
    let pose = Pose::new(centre, DQuat::from_rotation_arc(DVec3::X, axis));
    body(w, shape, pose, leaf.0, [leaf.1, leaf.1 / 2.0, leaf.1 / 2.0], axis * spin)
}

/// A hinge from `parent` to `child` about `axis` through `at`, all world.
fn hinge(w: &mut World, parent: BodyId, child: BodyId, at: DVec3, axis: DVec3) -> JointId {
    let (pp, pc) = (w.pose(parent).unwrap(), w.pose(child).unwrap());
    let frame = DQuat::from_rotation_arc(DVec3::X, axis);
    let mut desc = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = pp.inverse().transform_point(at);
    desc.frame_parent = pp.rotation.inverse() * frame;
    desc.anchor_child = pc.inverse().transform_point(at);
    desc.frame_child = pc.rotation.inverse() * frame;
    w.add_joint(parent, child, &desc).unwrap()
}

/// A light helicopter's drive: a 400 kg box at `at` (y up, its aft +z), its main rotor (R 3.85 m, c 0.18 m, −8°
/// twist, articulated) on a mast 1 m up, and an engine's flywheel on the same axis 0.3 m up, joined to the rotor by a
/// freewheel; both turning at `spin`. Returns the world, the rotor's mount and the engine's shaft.
pub(super) fn helicopter(settings: Settings, at: DVec3, spin: f64) -> (World, RotorMount, JointId) {
    let mut w = World::new(settings);
    let shape = Shape::cuboid(DVec3::new(1.0, 1.0, 2.0));
    let box_i = |a: f64, b: f64| CARRIER * (a * a + b * b) / 12.0;
    let moments = [box_i(1.0, 2.0), box_i(1.0, 2.0), box_i(1.0, 1.0)];
    let carrier = body(&mut w, shape, Pose::at(at), CARRIER, moments, DVec3::ZERO);
    let mast = at + DVec3::Y;
    let leaf = disc(&mut w, mast, DVec3::Y, ROTOR, (2.0, 0.01), spin);
    let shaft = hinge(&mut w, carrier, leaf, mast, DVec3::Y);
    let flywheel = at + DVec3::Y * 0.3;
    let fly = disc(&mut w, flywheel, DVec3::Y, ENGINE, (0.15, 0.1), spin);
    let engine = hinge(&mut w, carrier, fly, flywheel, DVec3::Y);
    freewheel(&mut w, engine, shaft).unwrap();
    // Hub axes: x aft (the carrier's +z), z up the mast (its +y).
    let turn = DQuat::from_mat3(&DMat3::from_cols(DVec3::Z, DVec3::X, DVec3::Y));
    let hub = Pose::new(DVec3::Y, turn);
    let main = rotor(3.85, 0.18, -8.0, Hub::Articulated);
    (w, RotorMount::new(main, carrier, leaf, shaft, hub, Radians::new(0.0)), engine)
}

fn collective(degrees: f64) -> Controls {
    Controls { collective: Radians::new(degrees.to_radians()), ..Controls::default() }
}

fn torque(torque: f64, damping: f64) -> Drive {
    Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(damping) }
}

/// The shaft's rate relative to the carrier, rad/s.
pub(super) fn rate(w: &World, joint: JointId) -> f64 {
    match w.joint_motion(joint) {
        Some(kn_physics::JointMotion::Turning { rate, .. }) => rate.value(),
        _ => f64::NAN,
    }
}

/// The rotor's wrench is the only force on the drive in a world without gravity, so over a step it changes the
/// momentum of carrier, rotor and flywheel together by exactly `F h` (Newton's second law; the hinges and the
/// freewheel only pass momentum between them): a 400 kg box with a rotor at 50 rad/s and 8° collective, the inflow
/// let settle for 0.5 s, within 1e-6 of `F h`, and the thrust is along the mast.
#[test]
fn the_rotors_wrench_moves_the_whole_body() {
    let settings = Settings { gravity: DVec3::ZERO, ..Settings::default() };
    let (mut w, mut mount, engine) = helicopter(settings, DVec3::ZERO, 50.0);
    let fly = w.joint_bodies(engine).unwrap().1;
    let bodies = [(mount.carrier, CARRIER), (mount.leaf, ROTOR.0), (fly, ENGINE.0)];
    let momentum = |w: &World| bodies.iter().map(|&(b, m)| w.velocity(b).unwrap().0 * m).sum::<DVec3>();
    let controls = collective(8.0);
    for _ in 0..120 {
        assert!(mount.load(&mut w, &air(), &controls, None));
        w.step();
    }
    let before = momentum(&w);
    let hub = w.pose(mount.carrier).unwrap().compose(&mount.hub);
    assert!(mount.load(&mut w, &air(), &controls, None));
    let pushed = hub.rotation * mount.last().force * w.settings().step.value();
    w.step();
    let gained = momentum(&w) - before;
    assert!((gained - pushed).length() < 1e-6 * pushed.length(), "gained {gained}, pushed {pushed}");
    assert!(pushed.y > 0.0 && pushed.y > 20.0 * DVec3::new(pushed.x, 0.0, pushed.z).length(), "thrust {pushed}");
}

/// A sprag freewheel: with 2 kN·m on the engine the rotor turns with it, the two rates within 0.1 %; with the engine
/// cut and dragged by 5 N·m per rad/s, the flywheel falls behind and the rotor overruns it, slowed by the air's torque
/// on its shaft alone, `I_s ω̇ = Q` (Euler's equation about an axisymmetric body's axis, the hinge passing no moment
/// about it): its spin over the last step changes by `Q h / I_s` within 1 %.
#[test]
fn a_freewheel_drives_the_rotor_and_lets_it_overrun() {
    let settings = Settings { gravity: DVec3::ZERO, ..Settings::default() };
    let (mut w, mut mount, engine) = helicopter(settings, DVec3::ZERO, 50.0);
    let controls = collective(6.0);
    for _ in 0..120 {
        w.set_joint_drive(engine, torque(2000.0, 0.0));
        assert!(mount.load(&mut w, &air(), &controls, None));
        w.step();
        let (r, e) = (rate(&w, mount.shaft), rate(&w, engine));
        assert!((r - e).abs() <= 1e-3 * r, "driven: rotor {r}, engine {e}");
    }
    for _ in 0..120 {
        w.set_joint_drive(engine, torque(0.0, 5.0));
        assert!(mount.load(&mut w, &air(), &controls, None));
        w.step();
    }
    let (r, e) = (rate(&w, mount.shaft), rate(&w, engine));
    assert!(e < 0.5 * r, "cut: rotor {r}, engine {e}");
    let spin = |w: &World, m: &RotorMount| {
        let axis = w.pose(m.carrier).unwrap().rotation * (m.hub.rotation * DVec3::Z);
        w.velocity(m.leaf).unwrap().1.dot(axis)
    };
    let before = spin(&w, &mount);
    w.set_joint_drive(engine, torque(0.0, 5.0));
    assert!(mount.load(&mut w, &air(), &controls, None));
    w.step();
    let change = spin(&w, &mount) - before;
    let expected = mount.last().moment.z * w.settings().step.value() / ROTOR.1;
    assert!(expected < 0.0 && (change / expected - 1.0).abs() < 0.01, "{change} rad/s, expected {expected}");
}

/// Hinged blades hand the hub no gyroscopic moment, since the flap and teeter hinges carry none, and blades fixed to
/// the hub do. In air too thin to load them (1e-9 kg/m³), a 30 N·m couple about x for half a second on a 400 kg box
/// under a rotor at 50 rad/s: with articulated blades it turns about x alone, at `τ t / I_x` of the two bodies about
/// their common centre within 0.1 %, and across by less than 0.1 % of that; with the same blades rigid the rotor's
/// `N I_b Ω` holds it back, turning at under a tenth of that.
#[test]
fn hinged_blades_pass_no_gyroscopic_moment_to_the_hub() {
    let side = CARRIER / 6.0;
    let turned = |hub: Hub| {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let carrier = body(&mut w, Shape::cuboid(DVec3::ONE), Pose::at(DVec3::ZERO), CARRIER, [side; 3], DVec3::ZERO);
        let leaf = disc(&mut w, DVec3::Y, DVec3::Y, ROTOR, (2.0, 0.01), 50.0);
        let shaft = hinge(&mut w, carrier, leaf, DVec3::Y, DVec3::Y);
        let mut blades = rotor(3.85, 0.18, -8.0, hub);
        blades.inertia = KilogramMetersSquared::new(ROTOR.1 / 2.0);
        let turn = DQuat::from_mat3(&DMat3::from_cols(DVec3::Z, DVec3::X, DVec3::Y));
        let mut mount = RotorMount::new(blades, carrier, leaf, shaft, Pose::new(DVec3::Y, turn), Radians::new(0.0));
        let thin = Medium { density: KilogramsPerCubicMeter::new(1e-9), ..air() };
        for _ in 0..120 {
            let at = w.pose(carrier).unwrap().position;
            w.apply_force(carrier, DVec3::NEG_Z * 15.0, at - DVec3::Y);
            w.apply_force(carrier, DVec3::Z * 15.0, at + DVec3::Y);
            assert!(mount.load(&mut w, &thin, &collective(0.0), None));
            w.step();
        }
        w.velocity(carrier).unwrap().1
    };
    // The two bodies' reduced mass 1 m apart, and each one's own moment about x.
    let inertia = CARRIER * ROTOR.0 / (CARRIER + ROTOR.0) + side + ROTOR.1 / 2.0;
    let expected = 30.0 * 0.5 / inertia;
    let hinged = turned(Hub::Articulated);
    assert!((hinged.x / expected - 1.0).abs() < 1e-3, "turns at {hinged}, by hand {expected}");
    assert!(hinged.z.abs() < 1e-3 * expected, "across at {hinged}");
    let rigid = turned(Hub::Rigid);
    assert!(rigid.length() < 0.1 * expected, "a rigid rotor is a gyroscope: {rigid}");
}

/// AERO-12: a main rotor at 50 rad/s (0.21 rad a step) on its freewheeled engine and a propeller at 250 rad/s (1.04 rad
/// a step) on the same body, both loaded every step and driven, in gravity, keep the world at one substep a step over
/// 2 s at 240 Hz: each is one axisymmetric leaf that nothing reads.
#[test]
fn aero_12_a_rotor_and_a_propeller_keep_one_substep_a_step() {
    let at = DVec3::Y * 100.0;
    let (mut w, mut mount, engine) = helicopter(Settings::default(), at, 50.0);
    let front = at - DVec3::Z * 1.2;
    let leaf = disc(&mut w, front, -DVec3::Z, PROPELLER, (0.3, 0.01), 250.0);
    let shaft = hinge(&mut w, mount.carrier, leaf, front, -DVec3::Z);
    // Hub axes: z forward along the shaft (the carrier's −z), x up.
    let turn = DQuat::from_mat3(&DMat3::from_cols(DVec3::Y, DVec3::X, -DVec3::Z));
    let prop = rotor(0.9, 0.1, -20.0, Hub::Rigid);
    let mut propeller =
        RotorMount::new(prop, mount.carrier, leaf, shaft, Pose::new(-DVec3::Z * 1.2, turn), Radians::new(0.0));
    let (main, pitch) = (collective(6.0), collective(20.0));
    let mut most = 0;
    for _ in 0..480 {
        w.set_joint_drive(engine, torque(1500.0, 0.0));
        w.set_joint_drive(shaft, torque(150.0, 0.0));
        assert!(mount.load(&mut w, &air(), &main, None));
        assert!(propeller.load(&mut w, &air(), &pitch, None));
        w.step();
        most = most.max(w.substeps_last());
    }
    assert_eq!(most, 1, "split to {most} substeps");
    let (r, p) = (rate(&w, mount.shaft), rate(&w, shaft));
    assert!(r > 25.0 && p > 125.0, "rotor {r} rad/s, propeller {p} rad/s");
    assert!(propeller.last().force.z > 0.0, "propeller thrust {}", propeller.last().force.z);
}

/// Its slipstream, by momentum: held at 50 rad/s and 8° for 2 s in still air, it draws the air through its disc at
/// `√(T/2ρA)` and blows it straight down the mast; the wash a radius under the hub is 1.71 times that, `e^{−1/8}` of
/// `1 + 1/√2`'s, and a wind of the same speed sweeps the slipstream 45° aside. 4 m over water it presses a dimple of
/// `½ ρ v²/ρ_w g` in it, a few millimetres.
#[test]
fn its_slipstream_is_the_one_its_thrust_makes() {
    let settings = Settings { gravity: DVec3::ZERO, ..Settings::default() };
    let (mut w, mut mount, engine) = helicopter(settings, DVec3::ZERO, 50.0);
    for _ in 0..480 {
        w.set_joint_drive(engine, torque(2e5 * 50.0, 2e5));
        // The air goes up with it as it climbs away in no gravity: a hover.
        let with = Medium { wind: w.velocity(mount.carrier).unwrap().0, ..air() };
        assert!(mount.load(&mut w, &with, &collective(8.0), None));
        w.step();
    }
    let lift = mount.last().force.z;
    let still = Medium { wind: w.velocity(mount.carrier).unwrap().0, ..air() };
    let blown = mount.slipstream(&w, &still).unwrap();
    let by_hand = (lift / (2.0 * 1.225 * core::f64::consts::PI * 3.85 * 3.85)).sqrt();
    println!("{} against {by_hand}, {}", blown.induced, blown.wake);
    assert!((blown.induced.value() / by_hand - 1.0).abs() < 0.1, "{} against {by_hand}", blown.induced);
    let down = w.pose(mount.carrier).unwrap().rotation * -DVec3::Y;
    assert!(blown.wake.dot(down) > 0.999_9, "{}", blown.wake);
    let v = blown.induced.value();
    let aside = Medium { wind: still.wind + DVec3::X * v, ..still };
    assert!((mount.slipstream(&w, &aside).unwrap().wake.dot(down) - 0.5_f64.sqrt()).abs() < 1e-2);
    let mut wash = Wash::default();
    wash.read(&w, [(&mount, still)]);
    let under = blown.hub + blown.wake * 3.85;
    let along = v * (1.0 + 0.5_f64.sqrt()) * (-0.125_f64).exp();
    let far = Meters::new(-100.0);
    assert!(
        (wash.at(under, far).length() / along - 1.0).abs() < 1e-9 && wash.at_rotor(Some(0), under, far) == DVec3::ZERO
    );
    let level = Meters::new(blown.hub.y - 4.0);
    let water = (KilogramsPerCubicMeter::new(1.225), KilogramsPerCubicMeter::new(1_025.0));
    let dimple = wash.dimple(blown.hub, level, water, 9.806_65).value();
    let speed = blown.axial_speed(Meters::new(4.0)).value();
    println!("{:.1} mm under {speed:.1} m/s", dimple * 1e3);
    assert!((dimple / (0.5 * 1.225 * speed * speed / (1_025.0 * 9.806_65)) - 1.0).abs() < 0.01);
}

/// Ice a blade throws off leaves as fast as the blade was moving there: with the carrier still and the shaft at 50 rad/s,
/// `50 r` m/s square to the blade at `r` from the mast, in the hub's plane 1 m above the carrier's centre.
#[test]
fn ice_leaves_the_blade_at_the_blades_speed() {
    let settings = Settings { gravity: DVec3::ZERO, ..Settings::default() };
    let (w, mut mount, _) = helicopter(settings, DVec3::ZERO, 50.0);
    let cloud = kn_aero_surface::Icing {
        water: KilogramsPerCubicMeter::new(0.5e-3),
        droplet: Meters::new(20e-6),
        temperature: kn_units::Kelvin::new(258.15).unwrap(),
        viscosity: PascalSeconds::new(1.64e-5),
        density: KilogramsPerCubicMeter::new(1.36),
    };
    let mut thrown = Vec::new();
    for _ in 0..600 {
        let dt = kn_units::Seconds::new(1.0);
        thrown.extend(mount.ice(&w, &air(), &cloud, MetersPerSecond::new(0.0), dt));
    }
    assert!(thrown.len() > 2, "{thrown:?}");
    for piece in thrown {
        let arm = piece.at - DVec3::Y;
        assert!(arm.y.abs() < 1e-9 && arm.dot(piece.velocity).abs() < 1e-6 && piece.mass.value() > 0.0, "{piece:?}");
        assert!((piece.velocity - (DVec3::Y * 50.0).cross(arm)).length() < 1e-6, "{piece:?}");
    }
}
