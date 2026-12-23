//! Bench 10's tippers (`terrain.md` §6.5): two lorry beds 5 m long on a hinge at the tail, each raised at its front by a four-stage ram on a pump
//! that the lorry's engine turns ([`kn_net::fluid::Telescopic`]), with the lorry's frame for a stand.
//!
//! 15 t of dry sand lets go of the steel at 20° and is out before the ram is half way. 27 t of sticky clay go up on a pump whose relief valve is worn: each
//! stage of the ram needs more pressure for them than the one before, and the second more than that valve gives. The bed stands there until its
//! driver lets it down again.

use core::f64::consts::PI;

use kn_couple_terrain::{BedLoad, Floor};
use kn_math::DVec3;
use kn_net::fluid::{Check, HYDRAULIC_OIL, Orifice, Pump, Relief, Telescopic, Volume};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_physics::{
    Assembly, BodyDesc, Drive, JointDesc, JointId, JointKind, JointMotion, Material, Part, Pose, Shape, World,
};
use kn_terrain::Commit;
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_world::World as Ground;
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Kilograms, Meters, MetersPerSecond,
    NewtonMeterSecondsPerRadian, NewtonMeters, Pascals, Radians, RadiansPerSecond, SquareMeters,
};

use super::super::Machine;
use crate::Hasher;
use crate::save::part;

/// What each carries, its soil and how much, kg; and what its relief valve opens at, bar: the second's is worn.
const CARRY: [(&str, SoilKind, f64, f64); 2] = [
    ("15 t of dry sand", SoilKind::Sand, 15_000.0, 150.0),
    ("27 t of sticky clay and a worn relief valve", SoilKind::Clay, 27_000.0, 80.0),
];
/// How many there are.
pub(super) const COUNT: u32 = 2;
/// A bed: its length, its sides' height, its width and its plate, m, and how high its hinge stands.
const BED: [f64; 4] = [5.0, 1.1, 2.4, 6e-3];
const HINGE: f64 = 1.15;
/// The ram's foot on the frame and its eye on the bed's front, from the hinge with the bed down, m: ahead and up.
const FOOT: [f64; 2] = [5.05, -0.35];
const EYE: [f64; 2] = [5.05, 0.9];
/// Its plungers' diameters and the travel of each, m, the usual sizes of a front ram for such a bed.
const PLUNGERS: [f64; 4] = [0.160, 0.137, 0.115, 0.095];
const EACH: f64 = 0.95;
/// The highest it can go before the bed's stay stops it, degrees.
const STAY: f64 = 45.0;
/// Its pump, cm³ a turn at a speed, rpm, and what its lowering valve opens to, mm².
const PUMP: (f64, f64) = (63.0, 1_700.0);
const LOWERS: f64 = 120.0;
/// The driver starts after this, s; gives a ram that stands still this long up; and holds a bed that is up this long.
const STARTS: f64 = 1.0;
const PATIENCE: f64 = 3.0;

/// Which way the driver's lever stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Lever {
    Up,
    Hold,
    Down,
}

/// A bed on its ram.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Hoist {
    label: String,
    hinge: JointId,
    load: BedLoad,
    oil: Network<f64>,
    ram: Handle<Telescopic>,
    pump: Handle<Pump>,
    valve: Handle<Orifice>,
    line: Node,
    lever: Lever,
    /// The ram's length before the step under way, m, and whether that step's oil was solved.
    was: f64,
    begun: bool,
    time: f64,
    /// How long it has stood still, s, and the steepest it has been, rad.
    stood: f64,
    most: f64,
    /// The angle its load let go at, rad.
    ran: Option<f64>,
}

/// The ram's length with the bed at `angle`, and how much that grows for each radian, m.
fn ram(angle: f64) -> (f64, f64) {
    let (sin, cos) = (kn_math::det::sin(angle), kn_math::det::cos(angle));
    let [ahead, up] = EYE;
    let eye = [ahead * cos - up * sin, ahead * sin + up * cos];
    let [x, y] = [eye[0] - FOOT[0], eye[1] - FOOT[1]];
    let long = kn_math::det::sqrt(x * x + y * y);
    (long, (y * eye[0] - x * eye[1]) / long.max(1e-9))
}

/// The ram's motion at a length and a rate.
fn sliding(long: f64, rate: f64) -> PortMotion {
    PortMotion::Sliding { travel: Meters::new(long - ram(0.0).0), rate: MetersPerSecond::new(rate) }
}

/// The pump's circuit, its relief valve open at so many bar.
fn circuit(relief: f64) -> (Network<f64>, Handle<Telescopic>, Handle<Pump>, Handle<Orifice>, Node) {
    let mut oil = Network::<f64>::default();
    let tank = Node::REFERENCE;
    let [line, held] = [(); 2].map(|()| oil.node(Domain::Hydraulic));
    oil.add(Volume::new(line, CubicMeters::new(2e-4), HYDRAULIC_OIL));
    let (cc, rpm) = PUMP;
    let speed = rpm * PI / 30.0;
    let size = CubicMetersPerRadian::from_cc_per_rev(cc);
    let flow = CubicMetersPerSecond::new(size.value() * speed);
    let pump = oil.add(Pump::new(tank, line, size, 0.93, 0.05, Pascals::from_bar(relief), speed));
    oil.add(Relief::new(line, tank, Pascals::from_bar(relief), flow));
    oil.add(Check::new(line, held, Pascals::from_bar(0.5), flow).seated());
    let plungers = PLUNGERS.map(|wide| [Meters::new(wide), Meters::new(EACH)]);
    let ram = oil.add(Telescopic::new(held, &plungers, CubicMeters::new(1.5e-3), HYDRAULIC_OIL));
    let valve = oil.add(Orifice::new(held, tank, SquareMeters::new(0.0), HYDRAULIC_OIL));
    (oil, ram, pump, valve, held)
}

/// Tipper `i`, its tail to the east, its hinge over `at`.
pub(super) fn hoist(world: &mut World, i: u32, at: DVec3) -> Option<Hoist> {
    let (label, kind, laden, relief) = CARRY.into_iter().zip(0..).find_map(|(c, k)| (k == i).then_some(c))?;
    let [long, deep, wide, thick] = BED;
    let hinge = at + DVec3::Y * HINGE;
    let group = 40 + i;
    let frame = Shape::cuboid(DVec3::new(long + 0.4, 0.25, 0.9));
    let place = Pose::at(hinge + DVec3::new(-0.5 * long, -0.35, 0.0));
    let frame = world.add_body(&BodyDesc::fixed(frame, Material::STEEL, place)).ok()?;
    world.set_group(frame, group);
    let plate = |size: DVec3, at: DVec3| (Part::new(Shape::cuboid(size), at), Material::STEEL);
    let half = 0.5 * deep;
    let made = Assembly::of(&[
        plate(DVec3::new(long, 3.0 * thick, wide), DVec3::Y * -half),
        plate(DVec3::new(thick, deep, wide), DVec3::X * (-0.5 * long)),
        plate(DVec3::new(long, deep, thick), DVec3::Z * (-0.5 * wide)),
        plate(DVec3::new(long, deep, thick), DVec3::Z * (0.5 * wide)),
    ])?;
    let middle = hinge + DVec3::new(-0.5 * long, half, 0.0);
    let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::new(long, deep, wide)), Material::STEEL, Pose::at(middle));
    let bed = world.add_body(&desc).ok()?;
    if !world.reshape(bed, &made) {
        return None;
    }
    world.set_group(bed, group);
    // Its own centre lies low, so its anchor is where the hinge is now.
    let anchors = [(frame, hinge), (bed, hinge)].map(|(b, p)| world.pose(b).map(|q| q.inverse().transform_point(p)));
    let [Some(on_frame), Some(on_bed)] = anchors else { return None };
    let limits = Some([Radians::new(0.0), Radians::new(STAY.to_radians())]);
    let joint = JointDesc::new(JointKind::Hinge { limits }, on_frame, on_bed, DVec3::NEG_Z);
    let hinge = world.add_joint(frame, bed, &joint).ok()?;
    let floor = |x: f64| on_bed + DVec3::new(x, 1.5 * thick, 0.0);
    let floor = Floor { ends: [floor(-long), floor(0.0)], up: DVec3::Y, width: Meters::new(wide) };
    let mut load = BedLoad::new(990 + i, bed, group, floor)?;
    let mut soil = Ledger::new();
    if !(soil.add(kind, ticks_in(Kilograms::new(laden))?.0) && load.fill(world, &mut soil)) {
        return None;
    }
    let (oil, ram, pump, valve, line) = circuit(relief);
    Some(Hoist {
        label: label.to_owned(),
        hinge,
        load,
        oil,
        ram,
        pump,
        valve,
        line,
        lever: Lever::Hold,
        was: self::ram(0.0).0,
        begun: false,
        time: 0.0,
        stood: 0.0,
        most: 0.0,
        ran: None,
    })
}

impl Hoist {
    /// The bed's angle, and how fast it goes up.
    fn motion(&self, world: &World) -> (f64, f64) {
        match world.joint_motion(self.hinge) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => (0.0, 0.0),
        }
    }

    /// The ram's pressure, bar, which of its stages moves, and how far out it is, m.
    pub(super) fn ram(&self) -> (f64, usize, f64) {
        let held = self.oil.get(self.ram);
        held.map_or((0.0, 0, 0.0), |r| (r.pressure().value() / 1e5, r.stage(), r.travel().value()))
    }

    /// How steep the bed stands and the most it has, degrees, and the angle its load let go at.
    #[cfg(test)]
    pub(super) fn tilted(&self, world: &World) -> ([f64; 2], Option<f64>) {
        ([self.motion(world).0, self.most].map(f64::to_degrees), self.ran.map(f64::to_degrees))
    }

    /// Works the lever: up until the bed is at its stay or the ram has stood still for a while, then down again if it still carries.
    fn drives(&mut self, (angle, rate): (f64, f64), dt: f64) {
        self.stood = if rate.abs() < 2e-3 { self.stood + dt } else { 0.0 };
        self.lever = match self.lever {
            Lever::Hold if self.most <= 0.0 && self.time > STARTS => {
                self.stood = 0.0;
                Lever::Up
            }
            Lever::Up if self.stood > PATIENCE && self.time > STARTS + PATIENCE => Lever::Down,
            Lever::Down if angle < 1e-3 && self.stood > PATIENCE => Lever::Hold,
            same => same,
        };
        self.most = if self.lever == Lever::Hold { self.most } else { self.most.max(angle).max(1e-6) };
        let (_, rpm) = PUMP;
        let turns = if self.lever == Lever::Up { rpm * PI / 30.0 } else { 0.0 };
        let turning = PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(turns) };
        self.oil.set_motion(self.pump, turning);
        let open = if self.lever == Lever::Down { LOWERS } else { 0.0 };
        if let Some(v) = self.oil.get_mut(self.valve) {
            v.set_area(SquareMeters::new(1e-6 * open));
        }
    }
}

impl Machine for Hoist {
    fn prepare(&mut self, world: &mut World, _ground: &Ground) {
        let step = world.settings().step;
        let dt = step.value();
        let (angle, rate) = self.motion(world);
        let (long, arm) = ram(angle);
        self.time += dt;
        self.drives((angle, rate), dt);
        self.oil.set_motion(self.ram, sliding(long, arm * rate));
        self.begun = self.oil.solve(step).is_ok();
        self.was = long;
        if let Some(PortDrive::Force { force, damping }) = self.oil.drive(self.ram) {
            let torque = NewtonMeters::new(arm * force.value());
            let damping = NewtonMeterSecondsPerRadian::new(arm * arm * damping.value());
            world.set_joint_drive(self.hinge, Drive::Torque { torque, damping });
        }
        self.load.open(self.lever != Lever::Hold);
        let _ = self.load.prepare(world);
        if self.ran.is_none() && self.load.sliding() {
            self.ran = Some(angle);
        }
    }

    fn commits(&mut self, world: &mut World, _ground: &Ground, out: &mut Vec<Commit>) {
        if self.begun {
            // The step just taken, at the rate the bed went on the mean.
            let (long, _) = ram(self.motion(world).0);
            self.oil.set_motion(self.ram, sliding(long, (long - self.was) / world.settings().step.value()));
            self.oil.commit();
        }
        out.extend(self.load.commits(world));
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        *self.load.soil()
    }

    fn describe(&self) -> String {
        let (bar, stage, out) = self.ram();
        let does = match self.lever {
            Lever::Up if self.stood > 0.5 && self.time > STARTS + 0.5 => "stands, its relief valve blowing",
            Lever::Up => "going up",
            Lever::Hold => "at rest",
            Lever::Down => "being let down",
        };
        let ran = self.ran.map_or_else(|| "hangs on".to_owned(), |a| format!("let go at {:.0}°", a.to_degrees()));
        format!(
            "tipper with {}: {does}, {:.0}° at most, ram {out:.2} m out on stage {stage} at {bar:.0} bar; the load {ran}, {:.1} t left",
            self.label,
            self.most.to_degrees(),
            self.load.soil().mass().value() / 1e3
        )
    }

    // Its oil's parts are saved apart (`Network::save`): the rest is written without them, and read back into them.
    fn save_state(&self) -> Result<Vec<u8>, String> {
        let oil = self.oil.save().map_err(|e| format!("a tipper's oil: {e}"))?;
        part::write(&(self, oil), "a tipper")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (mut read, oil): (Self, Vec<u8>) = part::read(bytes, "a tipper")?;
        std::mem::swap(&mut read.oil, &mut self.oil);
        read.oil.load(&oil).map_err(|e| format!("a tipper's oil: {e}"))?;
        *self = read;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
        h.f64(self.ram().0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_physics::Settings;

    /// By hand, the bed level: 15 t of sand in the middle of 5 m and its own 1.6 t turn it by some 407 kN·m, the ram 5.05 m out takes 80 kN, and its widest
    /// plunger 0.0201 m², 40 bar. At 107 l/min the four stages go at 89, 121, 172 and 251 mm/s. The sand lets go at its 20° on steel. The clay's 27 t
    /// take 72 bar on the first stage and a third more on the second, which is past a relief worn to 80: the ram stands where that begins, 0.95 m out.
    #[test]
    fn a_ram_goes_out_in_stages_and_stands_under_too_much() {
        let run = |i: u32| {
            let mut world = World::new(Settings::default());
            let mut h = hoist(&mut world, i, DVec3::ZERO).unwrap();
            let ground = Ground::new(kn_terrain_world::MacroMap::flat(
                0,
                kn_terrain_world::Strata::new(&[(SoilKind::Loam, 75_000)]),
            ));
            let (mut speeds, mut bars, mut last) = ([(); 5].map(|()| Vec::new()), [0.0_f64; 5], 0.0);
            for k in 0..(60 * 240) {
                h.prepare(&mut world, &ground);
                world.step();
                h.commits(&mut world, &ground, &mut Vec::new());
                let (bar, stage, out) = h.ram();
                if k % 24 == 0 {
                    if h.lever == Lever::Up {
                        if out - last > 1e-3 {
                            speeds[stage].push((out - last) * 10.0);
                        }
                        bars[stage] = bars[stage].max(bar);
                    }
                    last = out;
                }
                if k % 720 == 0 {
                    println!("{:5.1} s {:?} {:.1?}: {}", h.time, h.lever, h.tilted(&world), h.describe());
                }
            }
            let speeds = speeds.map(|mut s| {
                s.sort_by(f64::total_cmp);
                s.get(s.len() / 2).copied().unwrap_or(0.0)
            });
            println!("speeds {speeds:.3?}, bars {bars:.0?}");
            (h.tilted(&world), h.load.soil().mass().value(), speeds, bars)
        };
        let (([now, most], ran), left, speeds, bars) = run(0);
        assert!(now < 0.5 && most > 44.9 && left < 1.0);
        assert!((ran.unwrap() - 20.0).abs() < 1.0 && (bars[1] / 40.0 - 1.0).abs() < 0.12, "{ran:?} {bars:?}");
        for (got, by_hand) in speeds.iter().skip(1).zip([0.089, 0.121, 0.172, 0.251]) {
            assert!((got / by_hand - 1.0).abs() < 0.1, "{got} for {by_hand}");
        }
        let (([now, most], ran), left, _, bars) = run(1);
        assert!(now < 0.5 && ran.is_none() && (left / 27e3 - 1.0).abs() < 1e-3, "{now} {ran:?} {left}");
        assert!(
            (10.0..12.0).contains(&most) && (bars[1] / 72.0 - 1.0).abs() < 0.1 && bars[2] > 80.0,
            "{most} {bars:?}"
        );
    }
}
