//! A crawler's undercarriage, shared by C2's machines: two tracks of road-wheel stations under a hull, each on the
//! terrain's ground (`kn_couple_traction::GroundTrack`), each driven at its rear sprocket by a stiff hydrostatic motor
//! toward the speed its operator asks; the machine steers by skidding, the inner track slower. And the hull set down
//! on the ground's map, its stations just clear of it.

use kn_couple_terrain::Shoe;
use kn_couple_traction::{Drum, Gear, GroundTrack, Laid, Run, Track};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Drive, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion, MassProperties,
    Material, Pose, RowSide, Shape, World,
};
use kn_terrain::Commit;
use kn_terrain_world::{CellPos, MacroMap, UNIT, World as Ground};
use kn_track::shoe::Plate;
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons};
use rayon::prelude::*;

use crate::seen::Crawling;
use crate::terrain::dozer::f64_of;

/// An undercarriage's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spec {
    /// Road-wheel stations a track.
    pub stations: u32,
    /// Each track's length on the ground, m.
    pub run: f64,
    /// The sprocket's pitch radius, m.
    pub radius: f64,
    /// Each sprocket's mass, kg.
    pub sprocket: f64,
    /// How far the stations stand under the hull's bottom, m.
    pub drop: f64,
    /// The tracks' centres either side of the hull's middle, m.
    pub gauge: f64,
    /// The shoes.
    pub plate: Plate,
    /// The sprocket motors' stiffness, N m s/rad: a hydrostatic drive holding its speed.
    pub motor: f64,
}

impl Spec {
    /// Where the stations stand in the frame of a hull `height` tall: left track (−z) then right, rear to front.
    #[must_use]
    pub fn feet(&self, height: f64) -> Vec<DVec3> {
        let bottom = -0.5 * height - self.drop;
        let cell = self.run / f64::from(self.stations.max(1));
        let (run, stations) = (self.run, self.stations);
        [-self.gauge, self.gauge]
            .into_iter()
            .flat_map(|z| (0..stations).map(move |i| DVec3::new(-0.5 * run + (f64::from(i) + 0.5) * cell, bottom, z)))
            .collect()
    }
}

/// The time a machine is set down over, s.
const LOWER: f64 = 1.0;

/// The belly's plates: no longer than this along the hull, m, and two across it, numbered from here in the terrain's
/// commits; each asks the ground only while it hangs less than this over it, m.
const PAN: f64 = 1.7;
pub(super) const PAN_ID: u32 = 1_000_000;
const NEAR: f64 = 0.15;

/// Two tracks under a hull, and their sprockets' hinges.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Undercarriage {
    spec: Spec,
    /// Left (−z) then right.
    tracks: Vec<GroundTrack>,
    hubs: Vec<JointId>,
    /// The hull, its belly between the tracks, and its stations' bottoms in its frame.
    hull: BodyId,
    belly: Vec<Shoe>,
    feet: Vec<DVec3>,
    /// The hand that sets the machine down (its lift, then its holds against pitch and roll), the machine's weight,
    /// N, and the time it has let go over, s.
    hand: Option<[ExternalRowId; 3]>,
    weight: f64,
    lowered: f64,
    /// The paving under it for the coming step.
    #[serde(skip)]
    laid: Laid,
}

impl Undercarriage {
    /// The tracks of `spec` under `hull`, which stands at `pose` and is `height` tall, in collision group `group`;
    /// their ground ids `id * 10 + 1` and `+ 2`. A hand under the hull holds the machine's `weight`, N, level, and
    /// lets go over its first second by a half cosine, so its stations come to their depth without the overshoot a
    /// sudden load would press into the soil for good (as TR-01 sets its crawler down, `kn-couple-traction`'s
    /// tests).
    pub fn new(
        world: &mut World,
        (hull, pose, height): (BodyId, Pose, f64),
        (spec, weight): (Spec, f64),
        id: u32,
    ) -> Option<Self> {
        let bottom = -0.5 * height - spec.drop;
        let (mut tracks, mut hubs) = (Vec::new(), Vec::new());
        let feet = spec.feet(height);
        let each = usize::try_from(spec.stations.max(1)).ok()?;
        for ((k, z), feet) in (1u32..).zip([-spec.gauge, spec.gauge]).zip(feet.chunks(each)) {
            let local = DVec3::new(-0.5 * spec.run, bottom + spec.radius, z);
            let spin = 0.5 * spec.sprocket * spec.radius * spec.radius;
            let at = Pose::new(pose.transform_point(local), pose.rotation);
            let sprocket = body(world, (spec.sprocket, DVec3::new(0.8, 0.8, 0.3)), [spin; 3], at, id)?;
            let hinge = JointDesc::new(JointKind::Hinge { limits: None }, local, DVec3::ZERO, DVec3::Z);
            let hub = world.add_joint(hull, sprocket, &hinge).ok()?;
            let radius = Meters::new(spec.radius);
            let gear = Gear { frame: hull, heading: DVec3::X, sprocket, hub, axle: DVec3::Z, radius };
            let stations = feet.to_vec();
            let run = Run { stations, length: Meters::new(spec.run), plate: spec.plate };
            let track = Track::new(world, gear, &run).ok()?;
            tracks.push(GroundTrack::new(world, track, id * 10 + k).ok()?);
            hubs.push(hub);
        }
        let mut row = |force: DVec3, moment: DVec3, cap: f64| {
            let side = RowSide::Body { body: hull, force, point: pose.position, moment };
            world.add_external_row(&[side], ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }).ok()
        };
        let tip = weight * spec.run;
        let hand =
            [row(DVec3::Y, DVec3::ZERO, weight)?, row(DVec3::ZERO, DVec3::X, tip)?, row(DVec3::ZERO, DVec3::Z, tip)?];
        let belly = belly(world, (hull, id), &spec)?;
        Some(Self {
            spec,
            tracks,
            hubs,
            hull,
            belly,
            feet,
            hand: Some(hand),
            weight,
            lowered: 0.0,
            laid: Laid::default(),
        })
    }

    /// The paving that lies on the ground for the coming step.
    pub fn paved(&mut self, laid: &Laid) {
        self.laid.clone_from(laid);
    }

    /// Sets each sprocket's motor toward the hull's `speed` along its heading, m/s, and its `yaw` rate, rad/s.
    pub fn steer(&self, world: &mut World, speed: f64, yaw: f64) {
        for (hub, rate) in self.hubs.iter().zip(self.rates(speed, yaw)) {
            let drive = Drive::Torque {
                torque: NewtonMeters::new(self.spec.motor * rate),
                damping: NewtonMeterSecondsPerRadian::new(self.spec.motor),
            };
            world.set_joint_drive(*hub, drive);
        }
    }

    /// The sprockets' rates, rad/s, left then right, for the hull's `speed` along its heading, m/s, and its `yaw` rate,
    /// rad/s: the belt under a track at `z` runs back at the hull's speed there, `v + ω z`, and the sprocket turns
    /// against it.
    #[must_use]
    pub fn rates(&self, speed: f64, yaw: f64) -> [f64; 2] {
        [-self.spec.gauge, self.spec.gauge].map(|z| -(speed + yaw * z) / self.spec.radius)
    }

    /// How far each sprocket has turned about the hull's `z`, rad, the left (−z) one's first.
    #[must_use]
    pub fn turned(&self, world: &World) -> [f64; 2] {
        let angle = |k: usize| match self.hubs.get(k).and_then(|h| world.joint_motion(*h)) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => 0.0,
        };
        [angle(0), angle(1)]
    }

    /// Its tracks as they stand and go round, for a drawing.
    #[must_use]
    pub fn seen(&self, world: &World) -> Crawling {
        let Spec { run, radius, gauge, plate, .. } = self.spec;
        Crawling {
            hull: self.hull,
            sprockets: self.hubs.iter().filter_map(|h| Some(world.joint_bodies(*h)?.1)).collect(),
            turned: self.turned(world),
            run,
            radius,
            gauge,
            shoe: [plate.width.value(), plate.pitch.value()],
            bottom: self.feet.first().map_or(0.0, |f| f.y),
            wheels: self.spec.stations,
        }
    }

    /// The tracks, left (−z) then right.
    #[must_use]
    pub fn tracks(&self) -> &[GroundTrack] {
        &self.tracks
    }

    /// The sprockets' hinges under the hull, left (−z) then right, for a machine that drives them itself.
    #[must_use]
    pub fn hubs(&self) -> &[JointId] {
        &self.hubs
    }

    /// Track `side`'s parking brake, at `torque` on its sprocket from the next step on.
    pub fn brake(&mut self, side: usize, torque: NewtonMeters) {
        if let Some(track) = self.tracks.get_mut(side) {
            track.track_mut().set_brake(torque);
        }
    }

    /// Track `side`'s sprocket let go by its motor and held by `torque`: a track off its wheels, wedged under its
    /// rollers.
    pub fn wedge(&mut self, world: &mut World, side: usize, torque: NewtonMeters) {
        if let (Some(hub), Some(track)) = (self.hubs.get(side), self.tracks.get_mut(side)) {
            let none = NewtonMeterSecondsPerRadian::new(0.0);
            world.set_joint_drive(*hub, Drive::Torque { torque: NewtonMeters::new(0.0), damping: none });
            track.track_mut().set_brake(torque);
        }
    }

    /// Track `side` driven by friction on `drum` from the next step on; by its sprocket's teeth with none.
    pub fn drum(&mut self, side: usize, drum: Option<Drum>) {
        if let Some(track) = self.tracks.get_mut(side) {
            track.track_mut().set_drum(drum);
        }
    }

    /// The most track `side`'s chain takes from its sprocket's teeth from the next step on before it skips.
    pub fn teeth(&mut self, side: usize, most: Option<Newtons>) {
        if let Some(track) = self.tracks.get_mut(side) {
            track.track_mut().set_teeth(most);
        }
    }

    /// What worn running gear drags on track `side`'s chain from the next step on, over a sound one's.
    pub fn drag(&mut self, side: usize, extra: Newtons) {
        if let Some(track) = self.tracks.get_mut(side) {
            track.track_mut().set_drag(extra);
        }
    }

    /// Works out what [`Self::prepare`] sets for the coming step without touching the world, so many machines can look at the ground at
    /// once: neither they nor the ground may move between the two.
    pub fn foresee(&mut self, world: &World, ground: &Ground) {
        let Self { tracks, laid, hull, belly, .. } = self;
        tracks.par_iter_mut().for_each(|t| t.foresee_over(world, ground, laid));
        let Some(pose) = world.pose(*hull) else { return };
        for pan in belly.iter_mut().filter(|pan| near(ground, pose, pan)) {
            pan.foresee(world, ground);
        }
    }

    /// Phase 1: the hand let go a little more, and the tracks' rows set from the ground.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) {
        if let Some(hand) = self.hand {
            let h = world.settings().step.value();
            self.lowered += h;
            // To half a step, for the sum's rounding.
            if self.lowered >= LOWER - 0.5 * h {
                for row in hand {
                    let _ = world.remove_external_row(row);
                }
                self.hand = None;
            } else {
                let ease = 0.5 + 0.5 * libm::cos(core::f64::consts::PI * self.lowered / LOWER);
                for (row, cap) in hand.into_iter().zip([1.0, self.spec.run, self.spec.run]) {
                    let kind = ExternalKind::Bounded { cap: self.weight * cap * ease, slope: 0.0, rate: 0.0 };
                    let _ = world.set_external_row(row, kind);
                }
            }
        }
        for t in &mut self.tracks {
            let _ = t.prepare_over(world, ground, &self.laid);
        }
        let Some(pose) = world.pose(self.hull) else { return };
        for pan in &mut self.belly {
            let _ = if near(ground, pose, pan) { pan.prepare(world, ground) } else { pan.lift(world) };
        }
    }

    /// Phase 3: the tracks' step finished, and their ruts as the terrain's commits.
    pub fn commits(&mut self, world: &World, ground: &Ground, out: &mut Vec<Commit>) {
        for t in &mut self.tracks {
            t.finish(world);
            out.extend(t.commits(world, ground));
        }
        for pan in &mut self.belly {
            out.extend(pan.commits(world, ground));
        }
    }

    /// Each station's sinkage under the virgin ground, m: the left track's rear to front, then the right's.
    #[must_use]
    pub fn each(&self) -> Vec<f64> {
        self.tracks.iter().flat_map(GroundTrack::sinkage).map(Meters::value).collect()
    }

    /// Each station's bottom's height, m, as the hull stands now: the left track's rear to front, then the right's.
    #[must_use]
    pub fn bottoms(&self, world: &World) -> Vec<f64> {
        let Some(pose) = world.pose(self.hull) else { return Vec::new() };
        self.feet.iter().map(|f| pose.transform_point(*f).y).collect()
    }

    /// Each station's load, N, over the last step: the left track's rear to front, then the right's.
    #[must_use]
    pub fn loads(&self) -> Vec<f64> {
        self.tracks.iter().flat_map(|t| t.track().loads()).map(|n| n.value()).collect()
    }

    /// Each station's bottom in the hull's frame, in the order of [`Self::loads`].
    #[must_use]
    pub fn feet(&self) -> &[DVec3] {
        &self.feet
    }

    /// The ground's push up on its belly over the last step, N: nothing until the tracks are in the ground up to it.
    #[must_use]
    pub fn belly(&self, world: &World) -> f64 {
        self.belly.iter().filter_map(|pan| pan.force(world)).map(|n| n.value()).sum()
    }

    /// Whether the hand has let go.
    #[must_use]
    pub const fn down(&self) -> bool {
        self.hand.is_none()
    }

    /// The stations' mean sinkage under the virgin ground, m.
    #[must_use]
    pub fn sinkage(&self) -> f64 {
        let sunk: Vec<f64> = self.tracks.iter().flat_map(GroundTrack::sinkage).map(Meters::value).collect();
        let n = f64::from(u32::try_from(sunk.len()).unwrap_or(1).max(1));
        sunk.iter().sum::<f64>() / n
    }
}

/// The belly of machine `id` under `hull`: steel plates between the tracks, as long as the hull. They carry nothing until
/// the tracks are in the ground up to them; then they sink on the soil's own curve, and a machine whose tracks sink no
/// further than its belly hangs on it, bogged.
fn belly(world: &mut World, (hull, id): (BodyId, u32), spec: &Spec) -> Option<Vec<Shoe>> {
    let Shape::Box { half_extents: half } = world.shape(hull)? else { return None };
    let wide = half.z.min(spec.gauge - 0.5 * spec.plate.width.value());
    let along = (1..=16u32).find(|&n| f64::from(n) * PAN >= 2.0 * half.x).unwrap_or(16);
    let long = 2.0 * half.x / f64::from(along);
    let mut out = Vec::new();
    for (k, i) in (0..along).flat_map(|i| [(2 * i, i), (2 * i + 1, i)]) {
        let z = if k % 2 == 0 { -0.5 * wide } else { 0.5 * wide };
        let local = DVec3::new((f64::from(i) + 0.5) * long - half.x, -half.y, z);
        let number = PAN_ID + id * 100 + k;
        out.push(Shoe::pan(world, (hull, number), local, [long, wide].map(Meters::new)).ok()?);
    }
    Some(out)
}

/// Whether `pan`, under a body at `pose`, hangs within [`NEAR`] of the ground at its middle or a corner.
pub(crate) fn near(ground: &Ground, pose: Pose, pan: &Shoe) -> bool {
    let (at, [long, wide]) = (pan.local(), pan.size().map(|s| 0.5 * s.value()));
    [(0.0, 0.0), (-long, -wide), (-long, wide), (long, -wide), (long, wide)].iter().any(|&(x, z)| {
        let p = pose.transform_point(at + DVec3::new(x, 0.0, z));
        ground.surface(CellPos::under(Meters::new(p.x), Meters::new(p.z))) > p.y - NEAR
    })
}

/// A body of `mass` and `size` with `inertia` about its centre at `pose`, in collision group `group`.
pub fn body(
    world: &mut World,
    (mass, size): (f64, DVec3),
    inertia: [f64; 3],
    pose: Pose,
    group: u32,
) -> Option<BodyId> {
    body_moving(world, (mass, size), inertia, pose, group, (DVec3::ZERO, DVec3::ZERO))
}

/// [`body`] set off at a velocity, m/s, and a turning rate, rad/s, world.
pub(crate) fn body_moving(
    world: &mut World,
    (mass, size): (f64, DVec3),
    inertia: [f64; 3],
    pose: Pose,
    group: u32,
    (velocity, angular_velocity): (DVec3, DVec3),
) -> Option<BodyId> {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let desc =
        BodyDesc { velocity, angular_velocity, ..BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props) };
    let id = world.add_body(&desc).ok()?;
    world.set_group(id, group);
    Some(id)
}

/// A uniform box's principal moments of inertia, kg m², for `mass` kg and `size` m (`m (b² + c²) / 12`).
#[must_use]
pub fn box_inertia(mass: f64, size: DVec3) -> [f64; 3] {
    let (l, h, w) = (size.x, size.y, size.z);
    [mass * (h * h + w * w) / 12.0, mass * (l * l + w * w) / 12.0, mass * (l * l + h * h) / 12.0]
}

/// The hull's pose with its centre over (`x`, `line`) that sets the stations at `feet` (in the hull's frame) down on
/// `map`'s ground: tilted to the least-squares plane through the ground's heights under them, and raised until the
/// highest ground under them just touches its station, so the hand that sets it down lowers it onto the ground from
/// rest rather than letting it fall onto it.
#[must_use]
pub fn set_down(map: &MacroMap, (x, line): (f64, f64), feet: &[DVec3]) -> Option<Pose> {
    let height = |x: f64, z: f64| {
        let c = CellPos::under(Meters::new(x), Meters::new(z));
        f64_of(map.height_units(c)) * UNIT.value()
    };
    let n = f64::from(u32::try_from(feet.len()).ok()?.max(1));
    let samples: Vec<(f64, f64, f64)> = feet.iter().map(|f| (f.x, f.z, height(x + f.x, line + f.z))).collect();
    let (mx, mz, mh) = samples.iter().fold((0.0, 0.0, 0.0), |s, p| (s.0 + p.0 / n, s.1 + p.1 / n, s.2 + p.2 / n));
    let moment = |pick: fn(&(f64, f64, f64)) -> f64, mean: f64| {
        let (num, den) = samples.iter().fold((0.0, 0.0), |(a, b), p| {
            let d = pick(p) - mean;
            (a + d * (p.2 - mh), b + d * d)
        });
        if den > 0.0 { num / den } else { 0.0 }
    };
    // The stations stand on a grid, so the plane's two slopes are fitted apart.
    let (slope_x, slope_z) = (moment(|p| p.0, mx), moment(|p| p.1, mz));
    let normal = DVec3::new(-slope_x, 1.0, -slope_z).normalize_or(DVec3::Y);
    let rotation = DQuat::from_rotation_arc(DVec3::Y, normal);
    let under = DVec3::new(x, mh - mx * slope_x - mz * slope_z, line);
    let mut pose = Pose::new(under - rotation * DVec3::new(0.0, feet.first()?.y, 0.0), rotation);
    let lift = feet
        .iter()
        .map(|f| {
            let p = pose.transform_point(*f);
            height(p.x, p.z) - p.y
        })
        .fold(f64::NEG_INFINITY, f64::max);
    pose.position.y += lift;
    Some(pose)
}
