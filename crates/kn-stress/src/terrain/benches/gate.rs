//! Bench 16 (`terrain.md` §3.14): a field's gate onto a dry road. In two of its three lanes a tractor comes out of wet clay, and what its tyres have picked up they leave behind them on the road for a hundred metres and more. A pickup
//! waits on each lane's verge until the tractor is well past, pulls out behind it, comes up to 50 km/h and brakes as hard as it can at one line: on the clean lane, on the mud, and on the mud with its tyres worn to the legal limit.
//! Far down the road the tractors speed up until their tyres throw out what is left, some of it on their own mudguards ([`kn_couple_dust::Dirt`]).

use kn_couple_dust::{Dirt, Panel, Throws};
use kn_couple_traction::{Clods, Life};
use kn_math::{DQuat, DVec3};
use kn_physics::{Drive, Pose, Settings, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata, World as Ground};
use kn_tyre::soft::Mud;
use kn_tyre::thermal::{LEGAL_DEPTH, Tread};
use kn_units::{Kelvin, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters};

use super::super::steering::{Aim, stanley};
use super::super::{Machine, Site, drawn};
use super::ground::f64_of;
use super::hillside::{NODE, NODES, PER_METER};
use crate::Hasher;
use crate::save::part;
use crate::seen::{Moving, Roll};
use crate::traction::mixed::PICKUP;
use crate::traction::rolling::{Make, Rolling, standing};

/// Where the field ends and the road begins, m along x.
const GATE: f64 = 36.0;
/// The lanes' middles along z: the clean one, the muddy one, and the one the worn tyres brake on.
const LANES: [f64; 3] = [8.0, 20.0, 32.0];
/// How full of water the field's clay is, of 255: 0.75, at which it sticks to a tyre.
const WET: u8 = 191;
/// The tractor: 5 t on four like tyres (an estimate of a small loader tractor's), its springs only its front axle's and its seat's give.
const TRACTOR: Make = Make {
    mass: 5_000.0,
    axles: [-1.3, 1.3],
    track: 0.85,
    body: DVec3::new(3.6, 1.1, 0.9),
    pivot: -0.35,
    size: "540/65R28 142D",
    pressure: None,
    wheel: 200.0,
    arm: 40.0,
    knuckle: 60.0,
    length: 0.5,
    ride: 2.0,
    damping: 0.4,
    sprung: 5_000.0 - 4.0 * 240.0 - 2.0 * 60.0,
    steer: 2.0e4,
};
/// Where it starts, m, how fast it goes, m/s, and where it stops.
const STARTS: f64 = 5.0;
const HAULS: f64 = 5.0;
const PARKS: f64 = 190.0;
/// Where they speed up, m, past every pickup's stop, and to what, m/s: over the 8.1 at which their tyres throw their mud out.
const SPURTS: f64 = 164.0;
const FAST: f64 = 10.0;
/// Each wheel's mudguard, two flat plates over it and behind it: how far from the hub they are, m, and how wide.
const GUARD: (f64, f64) = (0.82, 0.62);
/// How long each plate is, m.
const LONG: f64 = 1.1;
/// Where the pickups wait, m along and beside their lane, and how far the tractor is as they set off.
const WAITS: [f64; 2] = [44.0, 3.2];
const CLEAR: f64 = 100.0;
/// Over how much road they pull out, m, how fast they go then, m/s, how briskly they get there, m/s², and where they brake, and how hard they
/// would, m/s²: more than any tyre holds on mud.
const PULLS: f64 = 30.0;
const GOES: f64 = 50.0 / 3.6;
const BRISK: f64 = 3.0;
const LINE: f64 = 115.0;
const HARD: f64 = 9.0;
/// Each wheel's drive, a pickup's and a tractor's, N·m·s/rad: an engine on its governor through a gear.
const MOTOR: [f64; 2] = [5.0e3, 4.0e4];
/// The tractors' clods' numbers in the terrain's commits.
const CLODS: u32 = 960;

/// From beside the braking line, the road and the gate in sight; and how much of the ground is drawn, m across: from the field the tractors
/// start in to where they park.
pub(super) const LOOKS: ([DVec3; 2], f64) = ([DVec3::new(140.0, 16.0, 62.0), DVec3::new(100.0, 0.0, 20.0)], 206.0);

/// The bench.
pub(super) fn bench() -> Site {
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    if let Some(gate) = Gate::new(&mut world) {
        machines.push(Box::new(gate));
    }
    Site::new(world, Terrain::new(map()), Weather::default(), machines)
}

/// Clay up to the gate, and the road's rock beyond, as level.
fn map() -> MacroMap {
    let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 2 * PER_METER)])).with_moisture(WET);
    let road = map.add_strata(Strata::new(&[]));
    let mut tile = MacroTile::filled(MacroCell { base_moisture: WET, ..MacroCell::default() });
    for (i, j) in (0..NODES).flat_map(|i| (0..NODES).map(move |j| (i, j))) {
        if NODE * f64_of(i) >= GATE
            && let Some(cell) = tile.cell_mut(i, j)
        {
            cell.strata = road;
        }
    }
    map.set_tile(0, 0, tile);
    map
}

/// What a driver is at.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
enum Does {
    Waits,
    Drives,
    /// On the brakes, from this far along.
    Brakes(f64),
    /// Stands, after so many metres of braking.
    Stands(f64),
}

/// One of its vehicles.
#[derive(serde::Serialize, serde::Deserialize)]
struct Rig {
    tractor: bool,
    rig: Rolling,
    lane: usize,
    /// How fast it is to go now, m/s.
    asked: f64,
    does: Does,
    /// The mud on its tyres.
    clods: Vec<Clods>,
    /// What is on its mudguards, two to a wheel.
    dirt: Dirt,
}

/// The mudguards of the wheels at `hubs`, in its body's axes: over each and behind it.
fn guards(hubs: &[DVec3]) -> Vec<Panel> {
    let (off, wide) = GUARD;
    let size = [Meters::new(LONG), Meters::new(wide)];
    let half = core::f64::consts::FRAC_PI_2;
    let down = DQuat::from_rotation_x(core::f64::consts::PI);
    let ahead = DQuat::from_rotation_z(-half);
    hubs.iter()
        .flat_map(|&hub| {
            let (over, behind) = (Pose::new(hub + DVec3::Y * off, down), Pose::new(hub - DVec3::X * off, ahead));
            [Panel::new(over, size), Panel::new(behind, size)]
        })
        .collect()
}

impl Rig {
    fn new(world: &mut World, id: u32, (tractor, lane): (bool, usize), worn: bool) -> Option<Self> {
        let make = if tractor { &TRACTOR } else { &PICKUP };
        let z = *LANES.get(lane)?;
        let at = if tractor { (STARTS, z) } else { (WAITS[0], z + WAITS[1]) };
        let mut rig = Rolling::new(world, id, make, (standing(at, make.height()?, 0.0), 0.0))?;
        if worn {
            for tyre in &mut rig.tyres {
                let size = *tyre.tyre().size();
                let life = Life::new(&size, size.placard, Kelvin::STANDARD_AMBIENT);
                let tread = Tread { depth: LEGAL_DEPTH, ..*life.tread() };
                tyre.tyre_mut().live(life.with_tread(tread));
            }
        }
        let clods = if tractor { (0..4).map(|n| Clods::new(CLODS + id * 4 + n)).collect() } else { Vec::new() };
        let does = if tractor { Does::Drives } else { Does::Waits };
        let hubs: Vec<DVec3> = rig.wheels.iter().filter(|_| tractor).map(|w| w.place).collect();
        let dirt = Dirt::new(guards(&hubs));
        Some(Self { tractor, rig, lane, asked: 0.0, does, clods, dirt })
    }

    const fn make(&self) -> &'static Make {
        if self.tractor { &TRACTOR } else { &PICKUP }
    }

    /// How far along it is, m, and how fast it goes.
    fn goes(&self, world: &World) -> (f64, f64) {
        let along = world.pose(self.rig.body).map_or(0.0, |p| p.position.x);
        (along, world.velocity(self.rig.body).map_or(0.0, |(v, _)| v.x))
    }

    /// Its tyres read the ground for the coming step; the mud that a fast one throws out in it goes at its mudguards.
    fn rolls(&mut self, world: &mut World, ground: &Ground) {
        let packed = |rig: &Rolling| rig.tyres.iter().map(|t| t.tyre().mud().packed()).collect::<Vec<_>>();
        let before = packed(&self.rig);
        self.rig.prepare(world, ground);
        if !self.tractor {
            return;
        }
        for (((tyre, wheel), was), now) in
            self.rig.tyres.iter().zip(&self.rig.wheels).zip(before).zip(packed(&self.rig))
        {
            let size = tyre.tyre().size();
            let spin = world.joint_speed(wheel.hub).unwrap_or(0.0);
            if was > now && spin * spin * wheel.radius > Mud::thrown_at(size.lugs) {
                let mud = Kilograms::new((was - now) * Clods::most(tyre).value());
                let (radius, width) = (Meters::new(wheel.radius), size.tread);
                self.dirt.flung(&Throws { hub: wheel.place, axle: DVec3::NEG_Z, radius, width, mud });
            }
        }
    }

    /// The mud on its mudguards, kg.
    fn spattered(&self) -> f64 {
        let of = |p: &Panel| p.grime.layers()[1].value() * p.size.iter().map(|s| s.value()).product::<f64>();
        self.dirt.panels.iter().map(of).sum()
    }

    /// Its driver over a step of `h`, once `clear`.
    fn drive(&mut self, world: &mut World, h: f64, clear: bool) {
        let make = self.make();
        let (x, speed) = self.goes(world);
        let hauls = if x > SPURTS { FAST } else { HAULS };
        let (most, line) = if self.tractor { (hauls, PARKS) } else { (GOES, LINE) };
        self.does = match self.does {
            Does::Waits if clear => Does::Drives,
            Does::Drives if x >= line => Does::Brakes(x),
            Does::Brakes(from) if speed < 0.05 => Does::Stands(x - from),
            still => still,
        };
        let drives = self.does == Does::Drives;
        self.asked = if drives { (self.asked + BRISK * h).min(most) } else { 0.0 };
        if drives && let Some(pose) = world.pose(self.rig.body) {
            // A pickup comes over from its verge along a half cosine.
            let ahead = x + make.axles[1];
            let part = ((ahead - WAITS[0] - make.axles[1]) / PULLS).clamp(0.0, 1.0);
            let beside =
                if self.tractor { 0.0 } else { 0.5 * WAITS[1] * (1.0 + libm::cos(core::f64::consts::PI * part)) };
            let aim =
                Aim { x: ahead, z: LANES.get(self.lane).copied().unwrap_or(0.0) + beside, heading: 0.0, turn: 0.0 };
            let (angle, _) = stanley(pose, make.axles, aim, speed.max(1.0));
            let _ = self.rig.steer(world, make, angle.clamp(-0.6, 0.6));
        }
        let by = match self.does {
            Does::Drives => 0.0,
            Does::Brakes(_) if self.tractor => 2.0,
            _ => HARD,
        };
        self.rig.brake(make.mass, by);
        let [pickups, tractors] = MOTOR;
        let motor = if self.tractor { tractors } else { pickups };
        let damping = if drives { motor } else { 0.0 };
        for wheel in &self.rig.wheels {
            let torque = NewtonMeters::new(-damping * self.asked / wheel.radius);
            world.set_joint_drive(
                wheel.hub,
                Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(damping) },
            );
        }
    }
}

/// The three lanes: two tractors and three pickups.
#[derive(serde::Serialize, serde::Deserialize)]
struct Gate {
    rigs: Vec<Rig>,
}

impl Gate {
    fn new(world: &mut World) -> Option<Self> {
        let rigs =
            [((true, 1), false), ((true, 2), false), ((false, 0), false), ((false, 1), false), ((false, 2), true)];
        let rigs = (1..).zip(rigs).map(|(id, (which, worn))| Rig::new(world, id, which, worn));
        Some(Self { rigs: rigs.collect::<Option<_>>()? })
    }
}

impl Machine for Gate {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let h = world.settings().step.value();
        let clear = self.rigs.iter().filter(|r| r.tractor).all(|r| r.goes(world).0 > CLEAR);
        for rig in &mut self.rigs {
            rig.drive(world, h, clear);
            rig.rolls(world, ground);
            for (clods, tyre) in rig.clods.iter().zip(&rig.rig.tyres) {
                clods.weigh(world, tyre);
            }
        }
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        for rig in &mut self.rigs {
            rig.rig.commits(world, ground, out);
            for (clods, tyre) in rig.clods.iter_mut().zip(&rig.rig.tyres) {
                out.extend(clods.commits(tyre, ground));
            }
        }
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.rigs.iter_mut().flat_map(|r| &mut r.clods).any(|c| c.fill(id, soil))
    }

    fn carried(&self) -> Ledger {
        self.rigs.iter().flat_map(|r| &r.clods).fold(Ledger::default(), |mut all, c| {
            let _ = all.absorb(&mut c.carried());
            all
        })
    }

    fn describe(&self) -> String {
        let mud = |n: usize| {
            let of = self.rigs.get(n).map_or(&[][..], |r| &r.clods);
            of.iter().map(|c| c.carried().mass().value()).sum::<f64>()
        };
        let one = |n: usize| match self.rigs.get(n).map(|r| r.does) {
            Some(Does::Stands(after)) => format!("stopped in {after:.1} m"),
            Some(Does::Brakes(_)) => "brakes".to_owned(),
            Some(Does::Drives) => "drives".to_owned(),
            _ => "waits".to_owned(),
        };
        format!(
            "{:.0} and {:.0} kg of mud on the tractors' tyres, {:.1} kg thrown on the first one's guards; from 50 km/h the pickup on the clean road {}, the one on the mud {}, the one on it with worn tyres {}",
            mud(0),
            mud(1),
            self.rigs.first().map_or(0.0, Rig::spattered),
            one(2),
            one(3),
            one(4)
        )
    }

    fn show(&self, world: &World, out: &mut Moving) {
        for rig in &self.rigs {
            let Some(body) = world.pose(rig.rig.body) else { continue };
            out.guarded(&body, &rig.dirt);
            out.clad.push(rig.rig.body);
            let round = DQuat::from_rotation_arc(DVec3::X, DVec3::NEG_Z);
            for (wheel, tyre) in rig.rig.wheels.iter().zip(&rig.rig.tyres) {
                let (Some(at), Some((_, spin))) = (world.pose(wheel.body), world.velocity(wheel.body)) else {
                    continue;
                };
                let place = Pose { rotation: at.rotation * round, ..at };
                out.wheels.push(Roll { size: [wheel.radius, tyre.tyre().size().width.value()], place, spin });
                out.clad.push(wheel.body);
            }
            // Its body as high over its axles as the shape it is given has them.
            let hub = rig.rig.wheels.first().map_or(0.0, |w| w.place.y);
            if rig.tractor {
                let on = body.compose(&Pose::at(DVec3::Y * (hub + drawn::AXLE)));
                let axles = TRACTOR.axles.map(|x| DVec3::new(x, -drawn::AXLE, 0.0));
                drawn::tractor(&on, axles, out);
            } else {
                drawn::pickup(&body.compose(&Pose::at(DVec3::Y * (hub + drawn::SILL))), out);
            }
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a field's gate")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a field's gate")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        for rig in &self.rigs {
            h.f64(rig.asked);
            h.f64(match rig.does {
                Does::Waits => -1.0,
                Does::Drives => -2.0,
                Does::Brakes(x) | Does::Stands(x) => x,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// From one speed at one line the pickup on the mud a tractor left needs well over the clean road's length to stop in, and the one with worn tyres far more. By hand, `v² / (2 μ g)` goes as 1 to 1.6 to 2.8 where the mud covers the road
    /// (TRL's skid tests), and less where it lies thin. No mud is lost on the way.
    #[test]
    fn mud_from_a_field_makes_a_stop_longer() {
        let mut site = bench();
        let mut most = 0.0_f64;
        for second in 0..75 {
            for _ in 0..240 {
                site.step();
            }
            most = most.max(site.carried());
            if second % 5 == 0 {
                println!("{second} s: {}", site.describe()[0]);
            }
        }
        let text = site.describe()[0].clone();
        println!("{text}; {most:.0} kg at the most");
        let stops: Vec<f64> =
            text.split("stopped in ").skip(1).map(|t| t.split(' ').next().unwrap().parse().unwrap()).collect();
        assert_eq!(stops.len(), 3);
        assert!(site.balanced() && stops[0] < 14.0, "{stops:?}");
        // By then the first tractor has gone fast enough to throw its mud out: near three tenths of it leaves the tread towards the plate behind the wheel, a tenth towards the one over it.
        let guards: f64 = text.split("tyres, ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
        assert!(guards > 0.5 && text.starts_with("0 and"), "{text}");
        assert!(stops[1] > 1.25 * stops[0] && stops[2] > 1.3 * stops[1] && stops[2] < 3.0 * stops[0], "{stops:?}");
    }
}
