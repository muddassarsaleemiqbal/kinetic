//! The 12 V bench's charging: a car's alternator on a spindle drive, straight across the battery, with a diode of its
//! bridge that can be burnt open or shorted.

use kn_couple::{Line, Port};
use kn_math::DQuat;
use kn_net::dc::{Alternator, DiodeFault, Saturation};
use kn_net::{Handle, Network, Node};
use kn_physics::{JointKind, Material, Pose, World};
use kn_units::{Amps, Henries, Ohms, VoltSecondsPerRadian};

use crate::bench::DT;
use crate::kit::{Kit, Paint, cuboid, cylinder, v};
use crate::scenes::parts::rpm;

/// The spindle's speeds, rpm: stopped, a fast idle, the road, flat out.
const SPEEDS: [f64; 4] = [0.0, 1500.0, 3000.0, 6000.0];
/// How hard the spindle holds its speed, N·m·s/rad.
const HOLDS: f64 = 0.2;
/// The battery's resistance, Ω: the ripple's volts are its current's across it.
const BATTERY_OHMS: f64 = 0.01;
/// The ripple a tester calls a bad diode, V from trough to peak.
const BAD: f64 = 0.2;

/// The alternator and its spindle.
pub(super) struct Charging {
    alternator: Handle<Alternator>,
    port: Port,
    speed: usize,
}

impl Charging {
    /// On the table behind the switch, across `positive` and `negative`: about 50 A flat out.
    pub(super) fn new(
        kit: &mut Kit,
        net: &mut Network<f64>,
        (positive, negative): (Node, Node),
        probe: u16,
    ) -> Option<Self> {
        let ground = kit.world.bodies().next()?;
        let steel = |rgb| Paint::Rgb(rgb, true);
        kit.prop(cuboid(0.16, 0.14, 0.14), v(-1.0, 0.87, -0.25), Paint::Rgb([70, 95, 75], false), Some(probe));
        kit.prop(cylinder(0.062, 0.11), v(-0.7, 0.88, -0.25), steel([165, 168, 172]), Some(probe));
        kit.prop(cuboid(0.07, 0.05, 0.08), v(-0.7, 0.82, -0.25), steel([120, 122, 126]), None);
        let (axis, id) = (v(1.0, 0.0, 0.0), DQuat::IDENTITY);
        let shaft = v(-0.84, 0.88, -0.25);
        let rotor = kit.body(cylinder(0.009, 0.16), Material::STEEL, shaft, id, steel([200, 200, 205]), Some(probe))?;
        let hub = kit.body(cylinder(0.032, 0.03), Material::STEEL, shaft, id, steel([110, 114, 120]), Some(probe))?;
        let mark = Paint::Rgb([250, 250, 250], false);
        kit.rider(hub, cuboid(0.031, 0.012, 0.006), Pose::at(v(0.0, 0.0265, 0.0)), mark);
        let at = kit.at(-0.84, 0.88, -0.25);
        let joint = kit.joint(JointKind::Hinge { limits: None }, ground, rotor, at, axis)?;
        kit.joint(JointKind::Fixed, rotor, hub, at, axis)?;
        let alternator = net.add(Alternator::new(
            (positive, negative),
            VoltSecondsPerRadian::new(0.164),
            (Ohms::new(0.05), Henries::new(2.8e-4), 6),
            (Ohms::new(3.0), Henries::new(0.3), Saturation { saturated: 1.0, knee: Amps::new(3.0), residual: 0.02 }),
        ));
        Some(Self { alternator, port: Port::new(joint), speed: 0 })
    }

    /// The spindle's next speed.
    pub(super) fn next_speed(&mut self) {
        self.speed = (self.speed + 1) % SPEEDS.len();
    }

    /// The next state of its bridge: sound, a diode burnt open, a diode shorted.
    pub(super) fn next_fault(&self, net: &mut Network<f64>) {
        if let Some(a) = net.get_mut(self.alternator) {
            a.set_diode_fault(match a.diode_fault() {
                None => Some(DiodeFault::Open),
                Some(DiodeFault::Open) => Some(DiodeFault::Shorted),
                Some(DiodeFault::Shorted) => None,
            });
        }
    }

    /// Before the network's solve: its shaft's motion.
    pub(super) fn sense(&mut self, world: &World, net: &mut Network<f64>) {
        self.port.sense(world, net, self.alternator);
    }

    /// After it: its drag and the spindle's drive on the shaft.
    pub(super) fn drive(&self, net: &Network<f64>, lines: &mut Vec<Line>) {
        self.port.drive(net, self.alternator, lines);
        let rate = SPEEDS.get(self.speed).map_or(0.0, |s| s * core::f64::consts::PI / 30.0);
        lines.push(Line { joint: self.port.joint, rotary: true, effort: HOLDS * rate, damping: HOLDS });
    }

    /// After the world's step.
    pub(super) fn settle(&self, world: &World, net: &mut Network<f64>) {
        self.port.settle(world, net, self.alternator, DT);
    }

    /// What it reads.
    pub(super) fn read(&self, net: &Network<f64>) -> String {
        let Some(a) = net.get(self.alternator) else { return String::new() };
        let ripple = a.ripple();
        let volts = ripple.swing.value() * BATTERY_OHMS;
        let bridge = match a.diode_fault() {
            None => "bridge sound",
            Some(DiodeFault::Open) => "a diode BURNT OPEN",
            Some(DiodeFault::Shorted) => "a diode SHORTED",
        };
        format!(
            "Alternator: {:.0} rpm, {bridge}\n{:.1} A out, field {:.1} A, {:.2} N·m on the shaft\n\
             ripple {:.0} A at {:.0} Hz: {volts:.2} V across the battery{}",
            rpm(a.speed().value()),
            a.current().value(),
            a.field_current().value(),
            -a.torque().value(),
            ripple.swing.value(),
            ripple.rate.value(),
            if volts > BAD { ", a bad diode" } else { "" }
        )
    }
}

#[cfg(test)]
mod tests {
    use kn_net::Domain;
    use kn_net::dc::Battery;
    use kn_physics::Settings;
    use kn_units::{Coulombs, Seconds};

    use super::*;

    /// On its spindle at 3,000 rpm it charges the battery at over 25 A with a ripple no tester would flag; with a diode
    /// open it charges less and the tester flags it; stopped, only a shorted one takes current back.
    #[test]
    fn a_bad_diode_shows_on_the_tester_and_a_shorted_one_drains_the_battery() {
        let mut world = World::new(Settings { step: Seconds::new(DT), substeps: 1, ..Settings::default() });
        let floor =
            kn_physics::BodyDesc::fixed(cuboid(10.0, 1.0, 10.0), Material::CONCRETE, Pose::at(v(0.0, -0.5, 0.0)));
        world.add_body(&floor).unwrap();
        let mut net = Network::<f64>::default();
        let pos = net.node(Domain::Electric);
        let ohms = Ohms::new(BATTERY_OHMS);
        net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, ohms, Coulombs::from_amp_hours(60.0)));
        let mut kit = Kit::new(&mut world, v(0.0, 0.0, 0.0));
        let mut c = Charging::new(&mut kit, &mut net, (pos, Node::REFERENCE), 0).unwrap();
        let mut run = |c: &mut Charging, net: &mut Network<f64>| {
            for _ in 0..720 {
                let mut lines = Vec::new();
                c.sense(&world, net);
                net.solve(Seconds::new(DT)).unwrap();
                c.drive(net, &mut lines);
                kn_couple::apply(&mut world, &lines);
                world.step();
                c.settle(&world, net);
                net.commit();
            }
            net.get(c.alternator).unwrap().current().value()
        };
        c.next_speed();
        c.next_speed();
        let sound = run(&mut c, &mut net);
        assert!(sound > 25.0 && !c.read(&net).contains("bad diode"), "{}", c.read(&net));
        c.next_fault(&mut net);
        let open = run(&mut c, &mut net);
        assert!(open < 0.95 * sound && c.read(&net).contains("bad diode"), "{}", c.read(&net));
        c.next_fault(&mut net);
        c.next_speed();
        c.next_speed();
        let stopped = run(&mut c, &mut net);
        assert!(stopped < -2.0, "{}", c.read(&net));
    }
}
