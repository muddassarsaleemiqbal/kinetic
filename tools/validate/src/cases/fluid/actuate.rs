//! What compressed air drives, and the water it carries: a cylinder, an aftercooler's drain and a truck's brakes.

use kn_net_core::{Domain, Network, Node, PortDrive, PortMotion};
use kn_net_fluid::{
    AIR, ATMOSPHERE, BrakeChamber, Diaphragm, GasCylinder, Moisture, PilotRelay, Pipe, QuickRelease, Receiver, Relay,
    Supply, Valve, Walls, dew_point, mixing_ratio, saturation,
};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, CubicMetersPerSecondPascal, Kelvin, Kilograms, KilogramsPerSecond, Meters,
    MetersPerSecond, Pascals, Seconds,
};

use crate::case::{Run, beside, near, within};
use crate::rig::{Emf, celsius, change, nodes, read, run, step};

const DT: f64 = 1.0 / 240.0;
/// A pound a square inch, Pa.
const PSI: f64 = 6_894.757;

const fn sonic(c: f64) -> CubicMetersPerSecondPascal {
    CubicMetersPerSecondPascal::new(c)
}

/// The cylinder's supply, gauge, and its areas: 63 and 20 mm.
const FEED: f64 = 6e5;
const CAP: f64 = core::f64::consts::FRAC_PI_4 * 0.063 * 0.063;
const RING: f64 = CAP - core::f64::consts::FRAC_PI_4 * 0.020 * 0.020;
/// What its rod end starts at, gauge: near what it settles to.
const CHARGED: f64 = 4e5;
/// Its meter-out throttle, and what moves: a 2 kg rod and carriage against 800 N, its seals 10 N and 281 N·s/m, which
/// is 50 N at the speed it settles to.
const THROTTLE: f64 = 0.40e-8;
const MOVED: f64 = 2.0;
const LOAD: f64 = 800.0;
const SEALS: (f64, f64) = (10.0, 281.0);

/// A 63/20 mm cylinder on 6 bar stalls at 1,820 N past 50 N of seals. Against 800 N with its rod end throttled, that
/// chamber stands at 3.640 bar and its throttle is choked, so it moves at `ρ₀ C R T / A` = 0.1423 m/s whatever the load.
pub(super) fn cylinder() -> Run {
    let sizes = [Meters::new(0.063), Meters::new(0.020), Meters::new(0.5)];
    let build = |net: &mut Network<f64>| {
        let [cap, rod] = nodes(net, Domain::Pneumatic);
        let ambient = Kelvin::STANDARD_AMBIENT;
        (rod, net.add(GasCylinder::new([cap, rod], sizes, AIR, Walls::Isothermal, ambient)), cap)
    };
    let mut net = Network::<f64>::default();
    let (rod, k, cap) = build(&mut net);
    net.add(Emf::air(cap, FEED));
    net.add(Emf::air(rod, 0.0));
    run(&mut net, DT, 1.0)?;
    let stall = read(&net, k)?.force().value() - 50.0;

    let motion = |x, v| PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) };
    let mut net = Network::<f64>::default();
    let (rod, k, cap) = build(&mut net);
    net.add(Emf::air(cap, FEED));
    let feed = net.add(Emf::air(rod, CHARGED));
    net.set_motion(k, motion(0.1, 0.0));
    run(&mut net, DT, 0.1)?;
    change(&mut net, feed)?.let_go();
    net.add(Valve::new(rod, Node::REFERENCE, sonic(THROTTLE), 0.35));
    let (dt, mut v, mut x) = (1e-3, 0.0, 0.1);
    for _ in 0..1500 {
        net.set_motion(k, motion(x, v));
        net.solve(Seconds::new(dt)).map_err(|e| format!("{e:?}"))?;
        let Some(PortDrive::Force { force, damping }) = net.drive(k) else {
            return Err("a cylinder drives a rod".to_owned());
        };
        v = (MOVED * v + dt * (force.value() - LOAD - SEALS.0)) / (MOVED + dt * (damping.value() + SEALS.1));
        x += v * dt;
        net.set_motion(k, motion(x, v));
        net.commit();
    }
    let [_, behind] = read(&net, k)?.pressures();
    Ok(vec![
        near("stall", stall, 1820.0, 0.01, "N"),
        near("speed", v, 0.1423, 0.03, "m/s"),
        near("rod_end", behind.value() / 1e5, 3.640, 0.03, "bar"),
    ])
}

/// The rod's motion and the two chambers' air, the cap end's held at the supply.
pub(super) fn cylinder_model() -> String {
    format!(
        "\
model PNE04 \"An air cylinder metered out\"
  parameter Real R = 287.05;
  parameter Real T = 293.15;
  parameter Real pa = 101325.0;
  parameter Real cap = {CAP};
  parameter Real ring = {RING};
  parameter Real dead = 0.05 * cap * 0.5 + 1e-6;
  parameter Real b = 0.35;
  Real x(start = 0.1, fixed = true);
  Real v(start = 0.0, fixed = true);
  Real m(start = (101325.0 + {CHARGED}) * (0.05 * {CAP} * 0.5 + 1e-6 + {RING} * 0.4) / (287.05 * 293.15), fixed = true);
  Real p;
  Real ratio;
  Real share;
  Real drop;
  Real speed;
  Real rod_end;
  Real stall;
equation
  p = m * R * T / (dead + ring * (0.5 - x));
  ratio = pa / max(p, pa);
  drop = max((ratio - b) / (1.0 - b), 0.0);
  share = sqrt(max(1.0 - drop ^ 2, 0.0));
  der(m) = -1.185 * {THROTTLE} * p * share;
  der(x) = v;
  der(v) = ({FEED} * cap - (p - pa) * ring - {LOAD} - {} - {} * v) / {MOVED};
  speed = v;
  rod_end = (p - pa) / 1e5;
  stall = {FEED} * cap - 50.0;
  annotation(experiment(StopTime = 1.5));
end PNE04;
",
        SEALS.0, SEALS.1
    )
}

/// 250 L/min of air at 25 °C and 70 % relative humidity squeezed to 8 bar: its vapour, 2,213 Pa of the atmosphere,
/// saturates at 57.1 °C there, and cooled to 20 °C the air holds 1.82 g/kg of the 13.89 it brought, leaving 210 g an hour
/// in the receiver's drain.
pub(super) fn condensate() -> Run {
    let (hot, cool) = (celsius(25.0)?, celsius(20.0)?);
    let vapour = Pascals::new(0.70 * saturation(hot).value());
    let squeezed = 8e5 / ATMOSPHERE.value();
    let point = |p: Pascals| dew_point(p).map(Kelvin::to_celsius).ok_or("no dew point");
    let brought = mixing_ratio(vapour, ATMOSPHERE);
    let mut net = Network::<f64>::default();
    let [node] = nodes(&mut net, Domain::Pneumatic);
    let gauge = 8e5 - ATMOSPHERE.value();
    let tank = Receiver::new(node, CubicMeters::new(0.1), AIR, Walls::Isothermal, cool);
    let tank = net.add(tank.charged(Pascals::new(gauge)));
    // The free air's own dry air: the vapour has its share of the atmosphere.
    let intake = Supply::free_air(node, CubicMetersPerSecond::new(0.25 / 60.0), AIR, (ATMOSPHERE - vapour, hot));
    let flow = intake.flow().value();
    net.add(intake);
    net.add(Supply::new(node, KilogramsPerSecond::new(-flow)));
    let held = read(&net, tank)?.mass();
    let through = Kilograms::new(flow);
    let mut water = Moisture::new(held, mixing_ratio(saturation(cool), Pascals::new(8e5)));
    for _ in 0..3600 {
        step(&mut net, 1.0)?;
        let r = read(&net, tank)?;
        let at = r.pressure() + ATMOSPHERE;
        water.step((through, brought), (through, r.mass()), at, r.temperature().ok_or("no temperature")?);
    }
    Ok(vec![
        beside("dew_point", point(vapour)?, 19.15, 0.3, "°C"),
        beside("pressure_dew_point", point(Pascals::new(vapour.value() * squeezed))?, 57.1, 0.3, "°C"),
        near("brought", brought * 1e3, 13.89, 0.02, "g/kg"),
        near("left", water.vapour().value() / held.value() * 1e3, 1.82, 0.02, "g/kg"),
        near("condensate", water.drain().value() * 1e3, 210.0, 0.02, "g/h"),
    ])
}

/// A line of `length` and `bore` from `from` in `parts`, half of each part's air at either end; its far node.
fn line(net: &mut Network<f64>, from: Node, (bore, length): (f64, f64), parts: u32, at: Pascals) -> Node {
    let part = length / f64::from(parts);
    let half = CubicMeters::new(core::f64::consts::FRAC_PI_8 * bore * bore * part);
    let ambient = Kelvin::STANDARD_AMBIENT;
    let mut near = from;
    for _ in 0..parts {
        let far = net.node(Domain::Pneumatic);
        for end in [near, far] {
            net.add(Receiver::new(end, half, AIR, Walls::Isothermal, ambient).charged(at));
        }
        net.add(Pipe::new(near, far, (Meters::new(bore), Meters::new(part)), AIR, ambient));
        near = far;
    }
    near
}

/// A truck's brakes: when each group of its chambers, and a trailer line's end, pass a pressure.
struct Truck {
    net: Network<f64>,
    foot: [kn_net_core::Handle<Relay>; 2],
    /// A front chamber's node, a rear one's, and the trailer line's test volume.
    watched: [Node; 3],
}

impl Truck {
    /// Two 60 L reservoirs at 100 psi, a circuit each. The front: the foot valve, 3.5 m of 12 mm line, a quick-release
    /// valve, and two type 24 chambers on 1.2 m of 10 mm hose. The rear: 7 m of 8 mm pilot line to a relay beside its
    /// own reservoir and four type 30 chambers on 1.5 m of 10.5 mm hose. The trailer's: 15 m of 10.5 mm control line from
    /// the rear circuit's foot valve to the standard's 50 in³ test reservoir. Valves' conductances are those of heavy
    /// vehicles' own (Bendix's E-6, QR-1 and R-12, by bore), not one vehicle's.
    fn new() -> Self {
        let mut net = Network::<f64>::default();
        let ambient = Kelvin::STANDARD_AMBIENT;
        let [front_tank, rear_tank, front, rear] = nodes(&mut net, Domain::Pneumatic);
        let charge = Pascals::new(100.0 * PSI);
        for tank in [front_tank, rear_tank] {
            net.add(Receiver::new(tank, CubicMeters::new(0.060), AIR, Walls::Insulated, ambient).charged(charge));
        }
        let ports = (sonic(0.95e-7), sonic(2.2e-7));
        let foot =
            [(front_tank, front), (rear_tank, rear)].map(|(tank, line)| net.add(Relay::new(tank, line, ports, 0.35)));

        let split = line(&mut net, front, (0.012, 3.5), 2, Pascals::ZERO);
        let [released, relayed] = nodes(&mut net, Domain::Pneumatic);
        net.add(QuickRelease::new(split, released, (sonic(1.1e-7), sonic(2.0e-7)), 0.35, Pascals::new(1e4)));
        let pilot = line(&mut net, rear, (0.008, 7.0), 4, Pascals::ZERO);
        let crack = Pascals::new(4.0 * PSI);
        net.add(PilotRelay::new([rear_tank, relayed, pilot], (sonic(1.9e-7), sonic(3.6e-7)), 0.35, crack));
        let mut chambers = |from: Node, count: u32, hose: (f64, f64), size: f64| {
            let mut last = from;
            for _ in 0..count {
                last = line(&mut net, from, hose, 1, Pascals::ZERO);
                net.add(BrakeChamber::new(last, Diaphragm::of_type(size), AIR, Walls::Insulated, ambient));
            }
            last
        };
        let steer = chambers(released, 2, (0.010, 1.2), 24.0);
        let drive = chambers(relayed, 4, (0.0105, 1.5), 30.0);
        let coupling = line(&mut net, rear, (0.0105, 15.0), 10, Pascals::ZERO);
        let test = CubicMeters::new(50.0 * 0.0254 * 0.0254 * 0.0254);
        net.add(Receiver::new(coupling, test, AIR, Walls::Isothermal, ambient));
        Self { net, foot, watched: [steer, drive, coupling] }
    }

    /// Moves the treadle to call for `target` over 40 ms from now, then holds it, and gives the time at which each
    /// watched pressure has passed `level`.
    fn pedal(&mut self, (from, target): (f64, f64), level: f64) -> Result<[f64; 3], String> {
        let mut passed = [None; 3];
        let (mut t, mut before) = (0.0, self.pressures());
        while passed.iter().any(Option::is_none) {
            if t > 3.0 {
                return Err(format!("the brakes never passed {level} Pa: {before:?}"));
            }
            t += DT;
            let share = kn_math::det::min(t / 0.040, 1.0);
            for valve in self.foot {
                change(&mut self.net, valve)?.set_target(Pascals::new(from + share * (target - from)));
            }
            step(&mut self.net, DT)?;
            let now = self.pressures();
            for ((when, &p), &p0) in passed.iter_mut().zip(&now).zip(&before) {
                if when.is_none() && (p - level) * (target - from) >= 0.0 {
                    *when = Some(t - DT * (p - level) / (p - p0));
                }
            }
            before = now;
        }
        Ok(passed.map(|t| t.unwrap_or(f64::NAN)))
    }

    fn pressures(&self) -> [f64; 3] {
        self.watched.map(|n| self.net.potential(n))
    }
}

/// FMVSS 121's timed test (49 CFR 571.121, S5.3.3 and S5.3.4): from the treadle's first movement a truck's chambers
/// reach 60 psi within 0.45 s off a reservoir at 100, and fall from 95 to 5 within 0.55; a trailer's 0.60 and 1.20.
pub(super) fn truck_brakes() -> Run {
    let mut truck = Truck::new();
    // Settled first, so its lines hold no transient of their own.
    run(&mut truck.net, DT, 0.2)?;
    let [front, rear, trailer] = truck.pedal((0.0, 100.0 * PSI), 60.0 * PSI)?;
    // Held at 95 psi, as the release is timed from.
    for valve in truck.foot {
        change(&mut truck.net, valve)?.set_target(Pascals::new(95.0 * PSI));
    }
    run(&mut truck.net, DT, 4.0)?;
    let [front_off, rear_off, trailer_off] = truck.pedal((95.0 * PSI, 0.0), 5.0 * PSI)?;
    let mut readings = vec![
        within("front_apply", front, 0.05, 0.45, "s"),
        within("rear_apply", rear, 0.05, 0.45, "s"),
        within("trailer_apply", trailer, 0.044, 0.60, "s"),
        within("front_release", front_off, 0.05, 0.55, "s"),
        within("rear_release", rear_off, 0.05, 0.55, "s"),
        within("trailer_release", trailer_off, 0.044, 1.20, "s"),
    ];
    readings.extend(chamber()?);
    Ok(readings)
}

/// The valve one chamber is filled and emptied through alone.
const PORT: f64 = 1.1e-7;

/// One type 30 chamber filled from 100 psi through a valve for half a second, then opened to the atmosphere: its
/// pressure on the way up and down, bar, to 2 % of the full pressure of its own equations' answer ([`chamber_model`]).
fn chamber() -> Run {
    let mut net = Network::<f64>::default();
    let [supply, node] = nodes(&mut net, Domain::Pneumatic);
    net.add(Emf::air(supply, 100.0 * PSI));
    let ambient = Kelvin::STANDARD_AMBIENT;
    let feed = net.add(Valve::new(supply, node, sonic(PORT), 0.35));
    let vent = net.add(Valve::new(node, Node::REFERENCE, sonic(PORT), 0.35));
    change(&mut net, vent)?.set_opening(0.0);
    let brake = net.add(BrakeChamber::new(node, Diaphragm::of_type(30.0), AIR, Walls::Insulated, ambient));
    let at = |net: &mut Network<f64>, seconds: f64| -> Result<f64, String> {
        run(net, DT, seconds)?;
        Ok(read(net, brake)?.pressure().value() / 1e5)
    };
    let up = [at(&mut net, 0.05)?, at(&mut net, 0.05)?, at(&mut net, 0.4)?];
    let stroke = read(&net, brake)?.stroke().value() * 1e3;
    change(&mut net, feed)?.set_opening(0.0);
    change(&mut net, vent)?.set_opening(1.0);
    let down = [at(&mut net, 0.05)?, at(&mut net, 0.05)?];
    let margin = 0.02 * PSI / 1e3;
    Ok(vec![
        beside("filled_50ms", up[0], 4.944, margin, "bar"),
        beside("filled_100ms", up[1], 6.874, margin, "bar"),
        beside("filled_500ms", up[2], 6.895, margin, "bar"),
        near("stroke", stroke, 41.67, 0.02, "mm"),
        beside("emptied_50ms", down[0], 2.987, margin, "bar"),
        beside("emptied_100ms", down[1], 0.873, margin, "bar"),
    ])
}

/// The chamber's air by the first law, its volume by the balance of its spring, its linings' clearance and its brake.
pub(super) fn chamber_model() -> String {
    format!(
        "\
model PNE06 \"A brake chamber filled and emptied\"
  parameter Real R = 287.05;
  parameter Real T0 = 293.15;
  parameter Real pa = 101325.0;
  parameter Real ps = 101325.0 + 100.0 * {PSI};
  parameter Real A = 30.0 * 0.0254 ^ 2;
  parameter Real b = 0.35;
  parameter Real k = 1.185 * {PORT};
  Real p(start = 101325.0, fixed = true);
  Real m(start = 101325.0 * 0.01 * 30.0 * 0.0254 ^ 2 / (287.05 * 293.15), fixed = true);
  Real filled_50ms(start = 0.0, fixed = true);
  Real filled_100ms(start = 0.0, fixed = true);
  Real filled_500ms(start = 0.0, fixed = true);
  Real emptied_50ms(start = 0.0, fixed = true);
  Real emptied_100ms(start = 0.0, fixed = true);
  Real stroke(start = 0.0, fixed = true);
  Real push;
  Real x;
  Real slope;
  Real V;
  Real filling;
  Real up;
  Real down;
  Real ratio;
  Real share;
  Real flow;
  Real source;
  Real rate;
equation
  push = (p - pa) * A - 300.0;
  x = if push < 0.0 then 0.0 else if push < 325.0 then push / 13e3 else 0.025 + (push - 325.0) / 763e3;
  slope = if push < 0.0 then 0.0 else if push < 325.0 then A / 13e3 else A / 763e3;
  V = A * (0.01 + x);
  filling = if time < 0.5 then 1.0 else 0.0;
  up = filling * ps + (1.0 - filling) * p;
  down = filling * p + (1.0 - filling) * pa;
  ratio = min(down / up, 1.0);
  share = sqrt(max(1.0 - max((ratio - b) / (1.0 - b), 0.0) ^ 2, 0.0));
  flow = (2.0 * filling - 1.0) * k * up * share;
  source = if filling > 0.5 then T0 else p * V / (m * R);
  rate = 3.5 * R * source * flow / (2.5 * V + 3.5 * p * A * slope);
  der(p) = rate;
  der(m) = flow;
  der(filled_50ms) = if time < 0.05 then rate / 1e5 else 0.0;
  der(filled_100ms) = if time < 0.1 then rate / 1e5 else 0.0;
  der(filled_500ms) = if time < 0.5 then rate / 1e5 else 0.0;
  der(stroke) = if time < 0.5 then rate * slope * 1e3 else 0.0;
  der(emptied_50ms) = if time < 0.55 then rate / 1e5 else 0.0;
  der(emptied_100ms) = rate / 1e5;
  annotation(experiment(StopTime = 0.6));
end PNE06;
"
    )
}

/// The same five readings from the published formulas alone: Magnus as Alduchov and Eskridge fitted it, its
/// inverse for a dew point, and the mixing ratio of a vapour pressure against the air it is in.
pub(super) fn condensate_model() -> String {
    "\
model PNE05 \"What squeezed air drops\"
  parameter Real a = 17.625;
  parameter Real b = 243.04;
  parameter Real e0 = 610.94 \"Pa at 0 °C\";
  parameter Real atm = 101325.0;
  parameter Real hot = 25.0 \"the air drawn in, °C\";
  parameter Real cool = 20.0 \"the receiver, °C\";
  parameter Real damp = 0.70 \"its relative humidity\";
  parameter Real line = 8.0e5 \"the line, Pa absolute\";
  parameter Real drawn = 0.25 / 60.0 \"free air, m3/s\";
  parameter Real rair = 287.05;
  parameter Real ratio = 0.621945 \"water over dry air, by molar mass\";
  Real es_hot \"saturation at 25 °C, Pa\";
  Real es_cool \"saturation at 20 °C, Pa\";
  Real vapour \"what it carries in, Pa\";
  Real dry \"the dry air's own pressure, Pa\";
  Real mdot \"dry air, kg/s\";
  Real squeezed \"the vapour once the air is in the line, Pa\";
  Real dew_point;
  Real pressure_dew_point;
  Real brought \"g/kg\";
  Real left \"g/kg\";
  Real condensate \"g/h\";
equation
  es_hot = e0 * exp(a * hot / (b + hot));
  es_cool = e0 * exp(a * cool / (b + cool));
  vapour = damp * es_hot;
  dry = atm - vapour;
  mdot = dry * drawn / (rair * (hot + 273.15));
  squeezed = vapour * line / atm;
  dew_point = b * log(vapour / e0) / (a - log(vapour / e0));
  pressure_dew_point = b * log(squeezed / e0) / (a - log(squeezed / e0));
  brought = 1000.0 * ratio * vapour / dry;
  left = 1000.0 * ratio * es_cool / (line - es_cool);
  condensate = 3600.0 * mdot * (brought - left);
  annotation(experiment(StopTime = 1.0));
end PNE05;
"
    .to_owned()
}
