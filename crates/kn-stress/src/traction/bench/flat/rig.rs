//! The rig: its state, a frame of it and what it reads.

use kn_tyre::brush::{Axis, Savkoor, Slip};
use kn_tyre::envelope::{RoadEdge, TandemCam, layout};
use kn_tyre::gas::{BEAD_GAP, Bead, Cavity, bleed};
use kn_tyre::load::scrub_moment;
use kn_tyre::patch::half_length;
use kn_tyre::size::Generated;
use kn_tyre::soft::{Mode, SoftTyre, compaction, thrust};
use kn_tyre::thermal::{GripWindow, Heat, Surroundings, Temperatures, ThermalNetwork, Tread};
use kn_tyre::wet;
use kn_units::{Joules, Kelvin, Kilograms, Meters, MetersPerSecond, Newtons, Pascals, Seconds, SquareMeters, Watts};

use super::setting::{Ground, PAN, Specimen, Sweep, mud};

/// A frame, s: also the thermal network's own step.
const FRAME: f64 = 1.0 / 60.0;
/// The room and the belt, 20 °C.
const ROOM: Kelvin = Kelvin::STANDARD_AMBIENT;
/// A nail's hole, 5 mm across, m².
const NAIL: f64 = core::f64::consts::PI * 2.5e-3 * 2.5e-3;
/// The kerb: its height and where it starts and ends along the belt's four metres, m.
const KERB: (f64, [f64; 2]) = (0.05, [1.5, 2.5]);
const BELT: f64 = 4.0;
/// The belt's speeds, km/h: least, most, and a key's step.
const SPEEDS: (f64, f64, f64) = (10.0, 200.0, 10.0);
/// What a key puts in or lets out of the tyre, a share of its placard pressure.
const PUFF: f64 = 0.1;

/// What the rig reads after a frame. Forces are the ground's on the wheel: along its heading (forward positive) and
/// across it (left positive).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    /// The belt's speed, m/s.
    pub speed: f64,
    /// The slip ratio and the slip angle, rad.
    pub slip: (f64, f64),
    /// The load the rig holds, N.
    pub load: f64,
    /// The force along and across, N.
    pub force: [f64; 2],
    /// The aligning moment, N·m.
    pub aligning: f64,
    /// The pneumatic trail it stands for, m: none where the side force is slight.
    pub trail: Option<f64>,
    /// The most the ground can give along and across, N: the friction ellipse's half-axes (on mud, the clay's strength).
    pub most: [f64; 2],
    /// How much of the friction ellipse the force takes, 0 to 1 (on mud, of the clay's strength).
    pub used: f64,
    /// The share of the patch that slides.
    pub sliding: f64,
    /// The greatest force along and across over the load since the rig was set.
    pub peak: [f64; 2],
    /// The gauge pressure, Pa.
    pub pressure: f64,
    /// The tyre's deflection, m.
    pub deflection: f64,
    /// Whether its rim stands on its folded sidewalls.
    pub bottomed: bool,
    /// Whether the bead has come off its seat.
    pub unseated: bool,
    /// The tread's surface, the carcass and the gas, °C.
    pub celsius: [f64; 3],
    /// The tread left, m.
    pub tread: f64,
    /// The grip the heat, the wear and the water leave, over the reference's.
    pub grip: f64,
    /// The speed it starts to plane at, m/s, in water.
    pub planing: Option<f64>,
    /// How far the road lifts the wheel, m, and its slope there, over the kerb.
    pub road: (f64, f64),
    /// The tyre's sinkage, m, whether it stays round in the soil, and the soil's compaction drag, N, in mud.
    pub mud: Option<(f64, bool, f64)>,
}

/// Where the wheel is, to draw.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wheel {
    /// Its free radius, width and rim radius, m.
    pub size: [f64; 3],
    /// Its centre's height over the belt, m.
    pub height: f64,
    /// Its steer to the left, rad.
    pub steer: f64,
    /// How far it has rolled, rad.
    pub rolled: f64,
    /// How far along its four metres the belt has run, m.
    pub belt: f64,
}

/// The flat-track rig.
#[derive(Clone, Debug)]
pub struct FlatTrack {
    specimen: Specimen,
    ground: Ground,
    sweep: Sweep,
    /// The belt's speed asked, km/h, and the load, a share of the tyre's rated load.
    kmh: f64,
    tyre: Generated,
    bead: Bead,
    window: GripWindow,
    cavity: Cavity,
    network: ThermalNetwork,
    air: Kilograms,
    /// The hole it leaks through, m².
    hole: f64,
    heat: Temperatures,
    tread: Tread,
    time: f64,
    belt: f64,
    rolled: f64,
    reading: Reading,
}

/// The tyre's shape under its load at one pressure: its deflection, its patch's half-length, and the room its air has.
struct Stand {
    deflection: Meters,
    half: Meters,
    gauge: Pascals,
}

/// The road's answer at one slip.
struct Answer {
    force: [f64; 2],
    aligning: f64,
    most: [f64; 2],
    used: f64,
    sliding: f64,
    grip: f64,
    planing: Option<f64>,
    road: (f64, f64),
    mud: Option<(f64, bool, f64)>,
    /// The power sliding in the tread, W.
    power: f64,
}

impl FlatTrack {
    /// The rig with a new `specimen` at its placard pressure and room temperature on `ground`, swept by `sweep` at
    /// 60 km/h. `None` if the tyre's designation gives none.
    #[must_use]
    pub fn new(specimen: Specimen, ground: Ground, sweep: Sweep) -> Option<Self> {
        let tyre = specimen.tyre()?;
        let (window, abradability) = tyre.class.compound();
        // The tractor's rear tyre three quarters full of liquid, as the lab's other tractors run.
        let ballast = if specimen == Specimen::Tractor { 0.75 } else { 0.0 };
        let cavity = Cavity::of(tyre.free, tyre.rim, tyre.width, ballast);
        let load = tyre.load.nominal_load;
        let deflection = tyre.spring.deflection(load, tyre.placard);
        let half = half_length(tyre.free, deflection, tyre.construction);
        let air = Cavity::fill(tyre.placard, ROOM, cavity.gas_volume(half, tyre.tread, deflection));
        let network = ThermalNetwork::of(tyre.width, tyre.free, tyre.rim, tyre.tread, air.value());
        let reading = Reading {
            speed: 0.0,
            slip: (0.0, 0.0),
            load: load.value(),
            force: [0.0; 2],
            aligning: 0.0,
            trail: None,
            most: [0.0; 2],
            used: 0.0,
            sliding: 0.0,
            peak: [0.0; 2],
            pressure: tyre.placard.value(),
            deflection: deflection.value(),
            bottomed: false,
            unseated: false,
            celsius: [ROOM.to_celsius(); 3],
            tread: tyre.tread_depth.value(),
            grip: 1.0,
            planing: None,
            road: (0.0, 0.0),
            mud: None,
        };
        Some(Self {
            specimen,
            ground,
            sweep,
            kmh: 60.0,
            tyre,
            bead: tyre.class.bead(),
            window,
            cavity,
            network,
            air,
            hole: 0.0,
            heat: Temperatures::at(ROOM),
            tread: Tread::new(tyre.tread_depth, abradability),
            time: 0.0,
            belt: 0.0,
            rolled: 0.0,
            reading,
        })
    }

    /// The tyre on it, its belt's ground and its sweep.
    #[must_use]
    pub const fn setting(&self) -> (Specimen, Ground, Sweep) {
        (self.specimen, self.ground, self.sweep)
    }

    /// The tyre.
    #[must_use]
    pub const fn tyre(&self) -> &Generated {
        &self.tyre
    }

    /// Puts another ground on the belt, the tyre as it is.
    pub fn set_ground(&mut self, ground: Ground) {
        self.ground = ground;
        self.reading.peak = [0.0; 2];
        (self.time, self.belt) = (0.0, 0.0);
    }

    /// Sweeps it another way, the tyre as it is.
    pub fn set_sweep(&mut self, sweep: Sweep) {
        self.sweep = sweep;
        self.reading.peak = [0.0; 2];
        self.time = 0.0;
    }

    /// The belt a step of 10 km/h faster or slower, within 10 to 200 km/h.
    pub fn faster(&mut self, faster: bool) {
        let (least, most, step) = SPEEDS;
        self.kmh = (self.kmh + if faster { step } else { -step }).clamp(least, most);
    }

    /// A tenth of the placard pressure put in, or let out, at the tyre's temperature.
    pub fn inflate(&mut self, more: bool) {
        let stand = self.stand();
        let puff = self.tyre.placard.value() * if more { PUFF } else { -PUFF };
        let gauge = Pascals::new((stand.gauge.value() + puff).max(0.0));
        self.air = Cavity::fill(gauge, self.heat.gas, self.room(&stand));
    }

    /// Drives a nail into it.
    pub fn puncture(&mut self) {
        self.hole = self.hole.max(NAIL);
    }

    /// The tread worn at once to the legal limit, or put back new.
    pub fn wear(&mut self) {
        let legal = kn_tyre::thermal::LEGAL_DEPTH;
        let worn = self.tread.depth.value() <= legal.value();
        self.tread.depth = if worn { self.tread.new } else { legal };
    }

    /// The air's room as the tyre stands.
    fn room(&self, stand: &Stand) -> kn_units::CubicMeters {
        self.cavity.gas_volume(stand.half, self.tyre.tread, stand.deflection)
    }

    /// How it stands under the load: its pressure and its deflection found together, each following from the other
    /// (three passes: the deflection moves the air's room by a few per cent at most, so each pass gains two digits).
    fn stand(&self) -> Stand {
        let t = &self.tyre;
        let mut deflection = Meters::new(self.reading.deflection);
        let mut out = Stand { deflection, half: Meters::new(0.0), gauge: Pascals::new(0.0) };
        for _ in 0..3 {
            let half = half_length(t.free, deflection, t.construction);
            let room = self.cavity.gas_volume(half, t.tread, deflection);
            let gauge = Cavity::gauge(Cavity::pressure(self.air, self.heat.gas, room));
            deflection = t.spring.deflection(t.load.nominal_load, gauge);
            out = Stand { deflection, half: half_length(t.free, deflection, t.construction), gauge };
        }
        out
    }

    /// The belt's speed now, m/s.
    fn speed(&self) -> f64 {
        (self.kmh / 3.6).min(self.ground.fastest())
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let speed = self.speed();
        let stand = self.stand();
        // Over the kerb the wheel rolls free: the rig reads the kerb, not a slip.
        let slip = if self.ground == Ground::Kerb { (0.0, 0.0) } else { self.sweep.at(self.time) };
        let load = self.tyre.load.nominal_load;
        let answer = if self.ground == Ground::Mud { self.soft(&stand, slip) } else { self.hard(&stand, slip, speed) };
        let rolling = self.tyre.rolling.force(load, stand.gauge, MetersPerSecond::new(speed), self.heat.carcass);
        self.warm(&stand, (answer.power, rolling.value() * speed), speed);
        self.wear_down(answer.power);
        self.leak(&stand, answer.force[1]);
        let [fx, fy] = answer.force;
        let fz = load.value();
        let [px, py] = self.reading.peak;
        self.reading = Reading {
            speed,
            slip,
            load: fz,
            force: answer.force,
            aligning: answer.aligning,
            trail: (fy.abs() > 0.02 * fz).then(|| -answer.aligning / fy),
            most: answer.most,
            used: answer.used,
            sliding: answer.sliding,
            peak: [px.max(fx.abs() / fz), py.max(fy.abs() / fz)],
            pressure: stand.gauge.value(),
            deflection: stand.deflection.value(),
            bottomed: self.tyre.spring.bottomed(stand.deflection),
            unseated: self.hole >= BEAD_GAP.value(),
            celsius: [self.heat.surface, self.heat.carcass, self.heat.gas].map(Kelvin::to_celsius),
            tread: self.tread.depth.value(),
            grip: answer.grip,
            planing: answer.planing,
            road: answer.road,
            mud: answer.mud,
        };
        self.time += FRAME;
        self.belt = (self.belt + speed * FRAME).rem_euclid(BELT);
        let radius = kn_tyre::patch::rolling_radius(
            self.tyre.free,
            stand.deflection,
            self.tyre.rim / 2.0,
            self.tyre.construction,
        );
        let turn = speed * (1.0 + slip.0) / radius.value().max(1e-3) * FRAME;
        self.rolled = (self.rolled + turn).rem_euclid(core::f64::consts::TAU);
    }

    /// The brush on asphalt, dry, wet or over the kerb.
    fn hard(&self, stand: &Stand, (kappa, alpha): (f64, f64), speed: f64) -> Answer {
        let t = &self.tyre;
        let load = t.load.nominal_load;
        let water = self.ground.water();
        let v = MetersPerSecond::new(speed);
        let grip = self.window.grip(self.heat.grip()) * wet::grip(&self.tread, water, stand.gauge, v);
        let brush = t.load.brush(load, stand.gauge, stand.half, grip);
        let tan = libm::tan(alpha);
        let slipping = libm::hypot(kappa, tan) * speed;
        let ratio = Savkoor::DRY.ratio(MetersPerSecond::new(slipping));
        // The rig steers the wheel to the left by `alpha`, so the belt carries the tread to its right and the ground
        // pushes the wheel to the left.
        let f = brush.force(Slip::from_practical(kappa, tan), load, ratio);
        let aligning = f.aligning.value() + scrub_moment(f.force, t.carcass().spring[1]).value();
        // Its grip is the peak it can reach at this speed, not its static friction.
        let [mx, my] = [Axis::Along, Axis::Across].map(|a| brush.peak(load, &Savkoor::DRY, v, a) * load.value());
        let [fx, fy] = f.force.map(Newtons::value);
        let road = if self.ground == Ground::Kerb { self.kerb(stand) } else { (0.0, 0.0) };
        let [sx, sy] = f.sliding.map(Newtons::value);
        let onset = wet::hydroplaning_speed(stand.gauge, water, wet::drainage(&self.tread)).value();
        Answer {
            // At a steady load the kerb's slope tips the road's push back on the wheel.
            force: [fx - load.value() * road.1, fy],
            aligning,
            most: [mx, my],
            used: libm::hypot(fx / mx.max(1e-9), fy / my.max(1e-9)),
            sliding: f.sliding_share,
            grip,
            planing: onset.is_finite().then_some(onset),
            road,
            mud: None,
            power: (sx * kappa * speed).abs() + (sy * tan * speed).abs(),
        }
    }

    /// The road under the wheel over the kerb: its height over the belt and its slope, by the tandem cams.
    fn kerb(&self, stand: &Stand) -> (f64, f64) {
        let t = &self.tyre;
        let cams = TandemCam::of(t.free, stand.half);
        let wide = t.width.value() > 0.45;
        let (offsets, count) = layout(Meters::new(cams.reach()), t.tread, wide);
        let (rise, [from, to]) = KERB;
        // Between its two edges both raise the ground, outside only one does: the belt lies one rise under nought.
        let heights = [Meters::new(-rise); kn_terrain_contact::MAX_SAMPLES];
        let edge =
            |at: f64, way: f64| RoadEdge { point: [at - self.belt, 0.0], normal: [way, 0.0], rise: Meters::new(rise) };
        let edges = [edge(from, 1.0), edge(to, -1.0)];
        cams.effective(&offsets, &heights, count, &edges).map_or((0.0, 0.0), |r| (r.height.value(), r.slope))
    }

    /// The tyre in the mud: how far it sinks, the thrust the clay gives at the slip, and the drag of pressing it down.
    fn soft(&self, stand: &Stand, (kappa, alpha): (f64, f64)) -> Answer {
        let none = Answer {
            force: [0.0; 2],
            aligning: 0.0,
            most: [0.0; 2],
            used: 0.0,
            sliding: 0.0,
            grip: 1.0,
            planing: None,
            road: (0.0, 0.0),
            mud: None,
            power: 0.0,
        };
        let Some((law, shear)) = mud() else { return none };
        let t = &self.tyre;
        let load = t.load.nominal_load;
        let nominal = t.spring.deflection(load, t.placard);
        let area = 2.0 * half_length(t.free, nominal, t.construction).value() * t.tread.value();
        let tyre = SoftTyre::of(t.free, t.tread, stand.gauge, (t.spring.carcass, nominal, area));
        let sunk = tyre.sink(&law, load, PAN);
        let drag = compaction(&law, t.tread, sunk.sinkage, Meters::new(0.0)).value();
        // Driven, the soil is sheared by `1 − V / (r ω) = κ / (1 + κ)` of the way; braked, by `1 − r ω / V = −κ`
        // (Wong 2008, §2.5).
        let along = if kappa > 0.0 { kappa / (1.0 + kappa) } else { kappa };
        let across = libm::tan(alpha);
        let slip = libm::hypot(along, across);
        let push = |i: f64| thrust(&shear, &sunk, (t.tread, t.lugs), load, i).value();
        let (force, most) = (push(slip.min(1.0)), push(1.0));
        let part = |s: f64| if slip > 0.0 { force * s / slip } else { 0.0 };
        Answer {
            force: [part(along) - drag, part(across)],
            most: [most; 2],
            used: if most > 0.0 { (force / most).min(1.0) } else { 0.0 },
            mud: Some((sunk.sinkage.value(), sunk.mode == Mode::Rigid, drag)),
            ..none
        }
    }

    /// A frame's heat: `power` sliding in the tread and `rolling` turned in the carcass, W.
    fn warm(&mut self, stand: &Stand, (power, rolling): (f64, f64), speed: f64) {
        let around = Surroundings {
            air: ROOM,
            road: ROOM,
            rim: ROOM,
            speed: MetersPerSecond::new(speed),
            half_length: stand.half,
            patch: SquareMeters::new(2.0 * stand.half.value() * self.tyre.tread.value()),
            wet: self.ground == Ground::Wet,
        };
        let heat = Heat::of(Watts::new(power), Watts::new(rolling));
        self.heat = self.network.step(self.heat, heat, &around, Seconds::new(FRAME));
    }

    /// A frame's wear by `power` sliding.
    fn wear_down(&mut self, power: f64) {
        let t = &self.tyre;
        let blister = self.window.wear(self.heat.surface);
        self.tread = self.tread.worn(self.tread.loss(Joules::new(power * FRAME), 1.0, blister, (t.tread, t.free)));
    }

    /// A frame's leak, and the bead pulled off its seat by `side` newtons across once the air is low enough.
    fn leak(&mut self, stand: &Stand, side: f64) {
        if self.bead.unseats(stand.gauge, Newtons::new(side), stand.half) {
            self.hole = self.hole.max(BEAD_GAP.value());
        }
        let room = self.room(stand);
        self.air = bleed(self.air, SquareMeters::new(self.hole), (room, self.heat.gas), Seconds::new(FRAME));
    }

    /// What it read over the last frame.
    #[must_use]
    pub const fn reading(&self) -> Reading {
        self.reading
    }

    /// Where the wheel stands, to draw.
    #[must_use]
    pub fn wheel(&self) -> Wheel {
        let t = &self.tyre;
        let sunk = self.reading.mud.map_or(0.0, |m| m.0);
        let flat = if self.reading.mud.is_some() { 0.0 } else { self.reading.deflection };
        Wheel {
            size: [t.free.value(), t.width.value(), 0.5 * t.rim.value()],
            height: t.free.value() - flat - sunk + self.reading.road.0,
            steer: self.reading.slip.1,
            rolled: self.rolled,
            belt: self.belt,
        }
    }

    /// The kerb's height and its two edges along the belt, m, where the belt carries one.
    #[must_use]
    pub fn kerb_at(&self) -> Option<(f64, [f64; 2])> {
        (self.ground == Ground::Kerb).then_some((KERB.0, KERB.1.map(|x| x - self.belt)))
    }
}
