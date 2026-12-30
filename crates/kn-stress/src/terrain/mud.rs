//! Scene T2 (`terrain.md` §7.1): 100 four-wheeled vehicles driving without stop across a 200 × 200 m field of
//! saturated mud, half heavy clay and half loam over clay; `k` such fields side by side at scale `k`.
//!
//! Each vehicle is a rig with ideal drives, as plan 1.10 has it until the machines of 1e (§137): a 2 t body on four
//! rigid test wheels (`kn_couple_terrain::Shoe::wheel`, §144), which sink into the mud on Bekker's curve for a rigid
//! wheel, pay its compaction resistance, hold the body sideways to the soil's strength and leave their ruts. Its front
//! wheels are steered to its path by the Stanley rule, as T4's tractors' are (§152), and a drive row pushes every wheel
//! along its own heading at its axle with the same force, a four-wheel drive through open differentials held to its
//! speed by a stiff controller (the wheels' traction, slip and Lyasko's slip-sinkage come with the tyres of 1e); its
//! wheels hold it across and to its heading (§265); it pitches, rolls and settles with the ground.
//!
//! The field holds ten lanes 20 m apart, each a closed loop of two 164 m straights joined by half circles of 8 m
//! radius, driven by ten vehicles spaced evenly round it at 5 m/s: every point of a loop is passed again every 7.6 s,
//! so the ruts are passed over and over (multi-pass rutting, `terrain.md` §7.1), and every vehicle crosses both soils
//! twice a lap. The mud is the macro ground's moisture before weather, 224 of 255 (saturation 0.88, Wong's heavy clay
//! at 40 % moisture; the loam is past its own upper row, so it is Wong's sandy loam at 22 %: `kn_terrain_soil::wetted`).
//! The vehicles are let down onto the mud over their first 2 s, as a crane would lower them, while their speed rises:
//! the soil is rigid-plastic (it takes back nothing it was pressed), so a vehicle dropped onto it would sink to about
//! twice its resting depth, as the energy of the fall worked into the soil, and keep that rut (the test wheel's load
//! is eased on for the same reason, §144).

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Burden, ExternalKind, ExternalRowId, Material, Notebook, Notes, Pose, RowSide, Settings, Shape,
    World,
};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{GRAVITY, MacroCell, MacroMap, MacroTile, Strata, World as Ground};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians};

use super::halved::{self, Halved};
use super::steering::{Aim, ackermann, level, stanley};
use super::{Machine, Site, drawn};
use crate::Hasher;
use crate::save::part;
use crate::seen::Moving;
use kn_couple_dust::Wheel;
use kn_couple_terrain::{Shoe, TrackDetail};

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// Where whoever is watching the field stands, between the lanes halfway along their straights: a vehicle within
/// [`NEAR`] of it leaves full ruts, one further off a simple track (`docs/decisions.md` §1652). In a game this point
/// is the camera's; here it is fixed, so the scene runs the same every time.
const WATCH: DVec3 = DVec3::new(82.0, 0.0, 90.0);
/// How near a vehicle must come to leave full ruts, m, and how far it must go to stop: the field holds a vehicle
/// every 400 m², so a circle of 35 m holds about ten of them, and the five metres between the two keep a vehicle on
/// the edge from changing every few steps.
const NEAR: f64 = 35.0;
const FAR: f64 = 40.0;
/// The body: 4.6 m long, 1 m tall, 1.8 m wide, 2 t, a pickup's size and weight.
const BODY: DVec3 = DVec3::new(4.6, 1.0, 1.8);
const MASS: f64 = 2_000.0;
/// The wheels: 0.5 m radius and 0.4 m wide (a flotation tyre, as soft-ground vehicles run), on axles 1.4 m either
/// side of the middle and 0.8 m either side of the centre line, at the body's bottom, so the body clears the ground by
/// a radius. Bekker's rigid wheel holds for wheels over 0.5 m across sinking less than a sixth of their diameter (Wong
/// 2008, §4.1): a quarter of the 2 t on these sinks 15 cm into the wet loam and 3 cm into the wet clay. On the light
/// truck's 0.4 m by 265 mm it sank 31 cm into the loam, past its own axle in the ruts, where the model no longer holds
/// (`docs/decisions.md` §161).
const WHEEL: [f64; 2] = [0.5, 0.4];
const AXLES: [f64; 2] = [-1.4, 1.4];
const TRACK: f64 = 0.8;
/// The speed along the path, m/s, and the time it takes to reach it, s.
pub(crate) const SPEED: f64 = 5.0;
const START: f64 = 2.0;
/// A field: 200 m square, ten lanes 20 m apart, each a loop whose half circles of radius 8 m are centred 18 m in
/// from the field's ends; ten vehicles a lane.
pub(crate) const FIELD: f64 = 200.0;
pub(crate) const LANES: u32 = 10;
pub(crate) const PER_LANE: u32 = 10;
pub(crate) const RADIUS: f64 = 8.0;
pub(crate) const ENDS: [f64; 2] = [18.0, 182.0];
/// The mud: the macro ground's moisture byte, saturation 0.88.
pub(crate) const MUD: u8 = 224;
/// The rows' caps: far above any drive, so the drives are ideal.
const DRIVE: f64 = 1e8;

/// A closed loop: two straights along x at `z ± radius` from `ends[0]` to `ends[1]`, joined by half circles. T2's
/// run from `ENDS[0]` to `ENDS[1]` round `RADIUS`.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Lane {
    /// Its middle line across the field.
    pub(crate) z: f64,
    /// Where its straights start and end along x.
    pub(crate) ends: [f64; 2],
    /// Its half circles' radius.
    pub(crate) radius: f64,
}

impl Lane {
    /// Its length, m.
    pub(crate) fn length(self) -> f64 {
        2.0 * (self.ends[1] - self.ends[0]) + core::f64::consts::TAU * self.radius
    }

    /// The point `s` metres round it (x, z), its heading there (forward is `(cos θ, 0, -sin θ)`), and the heading's
    /// rate per metre.
    pub(crate) fn at(self, s: f64) -> (f64, f64, f64, f64) {
        let pi = core::f64::consts::PI;
        let ([a, b], r, z) = (self.ends, self.radius, self.z);
        let straight = b - a;
        let s = s.rem_euclid(self.length());
        if s < straight {
            (a + s, z - r, 0.0, 0.0)
        } else if s < straight + pi * r {
            let t = (s - straight) / r;
            (b + r * libm::sin(t), z - r * libm::cos(t), -t, -1.0 / r)
        } else if s < 2.0 * straight + pi * r {
            (b - (s - straight - pi * r), z + r, pi, 0.0)
        } else {
            let t = (s - 2.0 * straight - pi * r) / r;
            (a - r * libm::sin(t), z + r * libm::cos(t), pi - t, -1.0 / r)
        }
    }
}

/// One vehicle.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Vehicle {
    /// What it is called on a bench, if anything.
    label: String,
    lane: Lane,
    body: BodyId,
    /// Its wheels: rear left, rear right, front left, front right.
    wheels: Vec<Shoe>,
    /// The drive along its heading; two rows that hold nothing, across it and about `y` (its wheels hold it there);
    /// and the crane holding it up until it is let down.
    drive: [ExternalRowId; 4],
    /// How far round its lane it should be, m, and the time since it set off, s.
    s: f64,
    time: f64,
    /// The mud's resistance to its wheels over the last step, N, and how far its axles stand below where they
    /// would on the unrutted ground, m.
    resisted: f64,
    sunk: f64,
    /// Whether it is near enough to whoever is watching to leave full ruts.
    #[serde(default)]
    near: bool,
}

impl Vehicle {
    /// Sets the drive rows to follow its lane, the coming step's point on it moved on at the speed of the moment: its
    /// front wheels steered to it by the Stanley rule, and its drive pushing every wheel along its own heading with the
    /// same force, at its axle. Its wheels hold it across and to its heading; no row twists it or pushes it sideways
    /// (§265).
    fn drive(&mut self, world: &mut impl Burden) -> bool {
        let Some(pose) = world.pose(self.body) else { return false };
        let h = world.settings().step.value();
        self.time += h;
        self.sunk = WHEEL[0] + 0.5 * BODY.y - pose.position.y;
        let ease = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (self.time / START).min(1.0));
        let speed = SPEED * ease;
        self.s += speed * h;
        let (x, z, heading, turn) = self.lane.at(self.s + AXLES[1]);
        let (angle, rate) = stanley(pose, AXLES, Aim { x, z, heading, turn }, speed);
        let base = AXLES[1] - AXLES[0];
        let mut thrust = (DVec3::ZERO, DVec3::ZERO);
        for (n, (ax, across)) in AXLES.iter().flat_map(|&ax| [(ax, -TRACK), (ax, TRACK)]).enumerate() {
            let steer = if ax > 0.0 { ackermann(base, angle, across) } else { 0.0 };
            if ax > 0.0
                && let Some(wheel) = self.wheels.get_mut(n)
            {
                wheel.steer(Radians::new(steer));
            }
            let along = level(pose.rotation * DVec3::new(libm::cos(steer), 0.0, -libm::sin(steer)));
            let axle = pose.transform_point(DVec3::new(ax, -0.5 * BODY.y, across));
            thrust.0 += along;
            thrust.1 += (axle - pose.position).cross(along);
        }
        let crane = MASS * GRAVITY * (1.0 - ease);
        // The drive is four-wheel through open differentials: each wheel pushes along its own heading at its axle with
        // the same force, the row's, and the row holds the sum of their speeds along their headings at four times the
        // rule's. Through the body's middle, it and the wheels' resistance at the axles made a couple that pitched the
        // body forward onto its front wheels; along the body's heading, it left a steered front wheel's resistance
        // pulling the front out of a turn with nothing pushing it in (§265).
        let rows = [
            (thrust.0, thrust.1, 4.0 * rate, DRIVE),
            (DVec3::Z, DVec3::ZERO, 0.0, 0.0),
            (DVec3::ZERO, DVec3::Y, 0.0, 0.0),
            (DVec3::Y, DVec3::ZERO, 0.0, crane),
        ];
        let mut ok = true;
        for (row, (force, moment, rate, cap)) in self.drive.iter().zip(rows) {
            let side = [RowSide::Body { body: self.body, force, point: pose.position, moment }];
            ok &= world.set_external_row_sides(*row, &side)
                && world.set_external_row(*row, ExternalKind::Bounded { cap, slope: 0.0, rate });
        }
        ok
    }
}

impl Vehicle {
    /// Sets how much of a track its wheels leave: full ruts within [`NEAR`] of [`WATCH`], a simple track once it has
    /// gone [`FAR`] from it. What its wheels have already cut stays as it was, so coming near redraws nothing.
    fn watched(&mut self, world: &World) {
        let Some(pose) = world.pose(self.body) else { return };
        let (x, z) = (pose.position.x - WATCH.x, pose.position.z - WATCH.z);
        let away = kn_math::det::hypot(x, z);
        self.near = if self.near { away <= FAR } else { away <= NEAR };
        let detail = if self.near { TrackDetail::Full } else { TrackDetail::Simple };
        for wheel in &mut self.wheels {
            wheel.detail(detail);
        }
    }
}

impl Halved for Vehicle {
    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        let mut book = Notebook::new(world);
        let _ = self.drive(&mut book);
        self.watched(world);
        Shoe::all_foresee(&mut self.wheels, world, ground);
        for wheel in &mut self.wheels {
            let _ = wheel.prepare(&mut book, ground);
        }
        book.close()
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        self.resisted = self.wheels.iter().map(|w| w.resistance(world).map_or(0.0, |r| r.value())).sum();
        Shoe::all_commits(&mut self.wheels, world, ground)
    }
}

impl Machine for Vehicle {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        Some(self)
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        halved::prepare(self, world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.tell(world, ground));
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn rolling(&self, world: &World) -> Vec<Wheel> {
        let (Some(pose), Some((v, _))) = (world.pose(self.body), world.velocity(self.body)) else { return Vec::new() };
        let speed = MetersPerSecond::new(libm::hypot(v.x, v.z));
        let down = |w: &Shoe| pose.transform_point(w.local()) - DVec3::Y * WHEEL[0];
        let one = |w| Wheel { at: down(w), speed, vehicle: (Kilograms::new(MASS), 0.25), width: Meters::new(WHEEL[1]) };
        self.wheels.iter().map(one).collect()
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn describe(&self) -> String {
        let (lap, sunk, kn) = (self.s / self.lane.length(), self.sunk * 100.0, -self.resisted / 1e3);
        format!("{}{lap:.2} laps gone, sunk {sunk:.1} cm, held back with {kn:.2} kN", self.label)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a vehicle")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a vehicle")?;
        Ok(())
    }

    fn show(&self, world: &World, out: &mut Moving) {
        out.roll(world, &self.wheels);
        if let Some(body) = world.pose(self.body) {
            drawn::pickup(&body, out);
            out.clad.push(self.body);
        }
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.s);
        h.f64(self.time);
    }
}

/// The ground: flat, 5 m of clay; in each field, 0.5 m of loam over it from x = 100 m on; all of it as wet as
/// `MUD` within the fields, `fields` of them side by side along z.
fn ground(fields: u32) -> MacroMap {
    let m = |x: i64| x * PER_METER;
    let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, m(5))]));
    let clay = map.add_strata(Strata::new(&[(SoilKind::Clay, m(5))]));
    let loam = map.add_strata(Strata::new(&[(SoilKind::Loam, m(1) / 2), (SoilKind::Clay, m(5))]));
    // Macro nodes are 2 m apart, 128 to a tile: a field is 100 nodes square, its loam from node 50.
    let rows = 100 * i64::from(fields);
    for tz in 0..=rows / 128 {
        let mut tile = MacroTile::filled(MacroCell::default());
        for j in 0i64..128 {
            for i in 0i64..100 {
                if let Some(c) = tile.cell_mut(i, j)
                    && tz * 128 + j < rows
                {
                    c.strata = if i >= 50 { loam } else { clay };
                    c.base_moisture = MUD;
                }
            }
        }
        map.set_tile(0, tz, tile);
    }
    map
}

/// The vehicle numbered `id` on `lane`, `s` metres round it, its wheels standing on the flat ground.
fn vehicle(world: &mut World, id: u32, lane: Lane, s: f64) -> Option<Vehicle> {
    let (x, z, heading, _) = lane.at(s);
    let y = WHEEL[0] + 0.5 * BODY.y;
    let half = 0.5 * heading;
    let rotation = DQuat::from_xyzw(0.0, libm::sin(half), 0.0, libm::cos(half));
    let at = DVec3::new(x, y, z);
    let material =
        Material { density: KilogramsPerCubicMeter::new(MASS / (BODY.x * BODY.y * BODY.z)), ..Material::STEEL };
    let desc = BodyDesc::dynamic(Shape::cuboid(BODY), material, Pose::new(at, rotation));
    let body = world.add_body(&desc).ok()?;
    let mut wheels = Vec::new();
    for (n, (ax, side)) in (1u32..).zip(AXLES.iter().flat_map(|&ax| [(ax, -TRACK), (ax, TRACK)])) {
        let local = DVec3::new(ax, -0.5 * BODY.y, side);
        wheels.push(Shoe::wheel(world, (body, id * 10 + n), local, WHEEL.map(Meters::new)).ok()?);
    }
    let drive = [
        row(world, body, at, DVec3::X, DVec3::ZERO)?,
        row(world, body, at, DVec3::Z, DVec3::ZERO)?,
        row(world, body, at, DVec3::ZERO, DVec3::Y)?,
        row(world, body, at, DVec3::Y, DVec3::ZERO)?,
    ];
    Some(Vehicle {
        label: String::new(),
        lane,
        body,
        wheels,
        drive,
        s,
        time: 0.0,
        resisted: 0.0,
        sunk: 0.0,
        near: true,
    })
}

/// An ideal drive's row on `body` through `at`: a force along `force` or a moment about `moment`, held still for now.
fn row(world: &mut World, body: BodyId, at: DVec3, force: DVec3, moment: DVec3) -> Option<ExternalRowId> {
    let side = [RowSide::Body { body, force, point: at, moment }];
    world.add_external_row(&side, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 }).ok()
}

/// The `PER_LANE` vehicles of a lane along `z`, spaced evenly round it, numbered from `first`.
pub(super) fn lane(world: &mut World, first: u32, z: f64) -> Vec<Vehicle> {
    let lane = Lane { z, ends: ENDS, radius: RADIUS };
    (0..PER_LANE)
        .filter_map(|v| vehicle(world, first + v, lane, lane.length() * f64::from(v) / f64::from(PER_LANE)))
        .collect()
}

/// Scene T2 at scale `k`.
#[must_use]
pub fn scene(k: u32) -> Site {
    let fields = k.max(1);
    let mut world = World::new(Settings::default());
    // Each machine on the solver that fits it (decision §1467).
    world.set_machine_solver(true);
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    let mut id = 1u32;
    for field in 0..fields {
        for l in 0..LANES {
            let z = FIELD * f64::from(field) + FIELD / f64::from(LANES) * (f64::from(l) + 0.5);
            let lane = Lane { z, ends: ENDS, radius: RADIUS };
            for v in 0..PER_LANE {
                let s = lane.length() * f64::from(v) / f64::from(PER_LANE);
                if let Some(vehicle) = vehicle(&mut world, id, lane, s) {
                    machines.push(Box::new(vehicle));
                }
                id += 1;
            }
        }
    }
    Site::new(world, Terrain::new(ground(fields)), Weather::default(), machines)
}

#[cfg(test)]
mod tests;
