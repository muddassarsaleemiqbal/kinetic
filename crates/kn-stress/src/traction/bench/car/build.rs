//! A vehicle built from its design: a body on four sprung corners. Each corner's carrier slides up and down, its spring,
//! damper and stops between it and the body (`corner.rs`); a front corner's knuckle turns in it about a kingpin, held by a
//! tie rod to the rack the driver's hands turn (`steered.rs`); and the wheel turns on its hub.

use kn_couple_traction::{Hitch, Rates, Road, Rolled, Sprung, Tired, Tyre};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose, Settings,
    Shape, World,
};
use kn_suspension::spring::{AntiRoll, Bar};
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    Kelvin, KilogramMetersSquared, Kilograms, Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters,
    Newtons, Pascals, Seconds,
};

use super::corner::{aired, carried, corner};
use super::design::{Design, Spring};
use super::driver::Bicycle;
use super::live::{self, Live};
use super::semi::{Carries, Semi};
use super::steered::Steered;
use super::towed::{Aid, Latch, Towed, Trailer};
use crate::traction::air::{Air, Kit};

/// The air's density at 15 °C and sea level, kg/m³ (ISO 2533).
pub(super) const AIR: f64 = 1.225;
/// The least a load-sensing valve lets through, of what the pedal asks: a broken spring must not leave an axle without brakes.
const EASED: f64 = 0.2;

/// One corner.
pub(super) struct Corner {
    pub tyre: Tyre,
    /// The hub the wheel turns on.
    pub hub: JointId,
    /// Its spring, damper and stops, from the body to its carrier.
    pub sprung: Sprung,
    /// What the road and the years take out of its spring.
    pub tired: Tired,
    /// Its carrier, and at the front the knuckle that turns in it.
    pub carrier: BodyId,
    pub knuckle: Option<BodyId>,
    /// Its strut under its top, where its arm can fold, and the weld that then gives.
    pub strut: Option<(BodyId, JointId)>,
}

/// The vehicle: its corners front left, front right, rear left, rear right.
pub(super) struct Car {
    pub world: World,
    /// The road's slab.
    pub road: BodyId,
    pub body: BodyId,
    pub corners: Vec<Corner>,
    pub design: Design,
    pub steered: Steered,
    /// The air its rear axle rides on, left spring first.
    pub air: Option<Air>,
    /// What it tows.
    pub towed: Option<Trailer>,
    /// Its live rear axle, where it has one.
    pub live: Option<Live>,
    /// Its semi-trailer.
    pub semi: Option<Semi>,
    /// Its anti-roll bars.
    bars: Vec<Rolled>,
    /// Where the whole vehicle's centre is in its body's frame, on its centre line under the body's centre.
    drop: DVec3,
}

pub(super) struct Place {
    pub tilt: DQuat,
    pub speed: f64,
}

impl Place {
    pub fn pose(&self, local: DVec3) -> Pose {
        Pose { position: self.tilt * local, rotation: self.tilt }
    }
}

pub(super) fn body(
    w: &mut World,
    (mass, size): (f64, DVec3),
    inertia: [f64; 3],
    pose: Pose,
    motion: [DVec3; 2],
) -> Option<BodyId> {
    shaped(w, (mass, Shape::cuboid(size)), inertia, pose, motion)
}

/// A body of a mass and a shape, in the vehicle's own group.
pub(super) fn shaped(
    w: &mut World,
    (mass, shape): (f64, Shape),
    inertia: [f64; 3],
    pose: Pose,
    motion: [DVec3; 2],
) -> Option<BodyId> {
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props);
    [desc.velocity, desc.angular_velocity] = motion;
    let id = w.add_body(&desc).ok()?;
    w.set_group(id, 1);
    Some(id)
}

/// The road as a slab the body lands on if it rolls over; the tyres stand on the road by their own rows.
/// It ends just short of `edge` along `x`, where there is one, clear of what hangs there.
fn ground(world: &mut World, place: &Place, edge: Option<f64>) -> Option<BodyId> {
    let shape = Shape::cuboid(DVec3::new(4e3, 1.0, 4e3));
    let pose = place.pose(DVec3::new(edge.map_or(0.0, |x| x - 0.1 - 2e3), -0.5, 0.0));
    world.add_body(&BodyDesc::fixed(shape, Material::STEEL, pose)).ok()
}

/// A cube whose steel would weigh `mass`, its side at least 40 mm.
pub(super) fn lump(mass: f64) -> DVec3 {
    DVec3::splat(libm::cbrt(mass / 7_850.0).max(0.04))
}

impl Car {
    /// `design` standing at the origin on a road tilted by `tilt` from level, heading along its `+x` at `speed`, its
    /// tyres at their free radius on the road, which ends at `edge` where that is given. `None` if it cannot be built.
    pub fn new(design: Design, (tilt, edge): (DQuat, Option<f64>), speed: f64) -> Option<Self> {
        let d = design;
        let mut world = World::new(Settings::default());
        let place = Place { tilt, speed };
        let [front, rear] = d.tyres;
        let size = |name| {
            let plain = Generated::from(&Designation::parse(name)?, None)?;
            Some(if d.run_flat { plain.run_flat() } else { plain })
        };
        let sizes = [size(front)?, size(rear)?];
        let unsprung = 4.0 * d.corner.iter().sum::<f64>() + live::more(&d);
        let sprung = d.mass - unsprung;
        // The whole vehicle's centre where the design has it: the corners sit at their hubs, their two axles as far
        // ahead as behind, and the body makes up the rest.
        let hubs = 0.5 * (sizes[0].free.value() + sizes[1].free.value());
        let height = (d.mass * d.height - unsprung * hubs) / sprung;
        let forward = (d.front - 0.5) * d.wheelbase * d.mass / sprung;
        let [l, h, w] = d.size;
        let ahead = place.tilt * DVec3::X * speed;
        let centre = DVec3::new(forward, height, 0.0);
        let road = ground(&mut world, &place, edge)?;
        let (own, centre) = d.cab.map_or((sprung, centre), |([cab, ahead, high], _)| {
            let own = sprung - cab;
            (own, (centre * sprung - DVec3::new(0.5 * d.wheelbase + ahead, high, 0.0) * cab) / own)
        });
        let inertia = [h * h + w * w, l * l + w * w, l * l + h * h].map(|s| own * s / 12.0);
        let still = [ahead, DVec3::ZERO];
        let chassis = body(&mut world, (own, DVec3::new(l, h, w)), inertia, place.pose(centre), still)?;
        if let Some((cab, size)) = d.cab {
            caged(&mut world, (chassis, centre), (cab, size), 0.5 * d.wheelbase, &place)?;
        }
        let live = if d.live {
            Some(Live::new(&mut world, (chassis, centre), (&d, sizes[1].free.value()), &place)?)
        } else {
            None
        };
        let mut corners = Vec::new();
        for (axle, side) in [(0, -1.0), (0, 1.0), (1, -1.0), (1, 1.0)] {
            let size = sizes.get(axle)?;
            let live = live.as_ref().filter(|_| axle == 1);
            corners.push(corner(&mut world, (chassis, centre), (&d, size), (axle == 0, side), (&place, live))?);
        }
        let bars = corners
            .chunks(2)
            .zip(d.bars)
            .filter(|(_, bar)| *bar > 0.0)
            .map(|(pair, bar)| barred(&mut world, chassis, pair, (d.track, bar)))
            .collect::<Option<Vec<_>>>()?;
        let air = match d.springs {
            [_, Spring::Air] => Some(on_air(&mut world, chassis, &d, corners.get(2..)?)?),
            _ => None,
        };
        let steered = Steered::new(&mut world, (chassis, centre), &corners, &d, &place)?;
        // One made to pull a semi-trailer is steered with the kingpin's load on it: its centre is that whole's.
        let front = if d.cab.is_some() { d.loaded()[1] } else { d.front };
        let drop = DVec3::new((front - 0.5) * d.wheelbase, d.height, 0.0) - centre;
        Some(Self {
            world,
            road,
            body: chassis,
            corners,
            design,
            steered,
            air,
            towed: None,
            semi: None,
            live,
            bars,
            drop,
        })
    }

    /// Puts `towed` on its ball, rolling behind it at `speed`. False where it could not be.
    pub fn hitch(&mut self, how: (Towed, Aid, Latch), speed: f64) -> bool {
        let place = Place { tilt: DQuat::IDENTITY, speed };
        self.towed = Trailer::new(&mut self.world, self.body, &self.design, how, &place);
        self.towed.is_some()
    }

    /// Sets it before its semi-trailer that `carries` so, the kingpin `ahead` of its rear axle, on a road leant by `tilt`, both rolling at
    /// `speed`. False where it could not be.
    pub fn couple(&mut self, (carries, ahead): (Carries, f64), (tilt, speed): (DQuat, f64)) -> bool {
        let place = Place { tilt, speed };
        self.semi = Semi::new(&mut self.world, self.body, (carries, ahead - 0.5 * self.design.wheelbase), &place);
        self.semi.is_some()
    }

    /// The driven axles turned with `torque` between them, N·m, each wheel with half its axle's: open differentials.
    pub fn drive(&mut self, torque: f64) {
        for (pair, share) in self.corners.chunks(2).zip(self.design.driven) {
            for c in pair.iter().filter(|_| share > 0.0) {
                // Rolling ahead turns a wheel back about its own `z`.
                let torque = NewtonMeters::new(-0.5 * share * torque);
                let drive = Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(0.0) };
                self.world.set_joint_drive(c.hub, drive);
            }
        }
    }

    /// Still air's drag on the body, `½ ρ C_d A v²` against its way, through its middle.
    fn drag(&mut self) {
        let (Some((v, _)), Some(pose)) = (self.world.velocity(self.body), self.world.pose(self.body)) else { return };
        let force = v * (-0.5 * AIR * self.design.drag * v.length());
        self.world.apply_force(self.body, force, pose.position);
    }

    /// One step on the road each wheel stands on. False where a row could not be set.
    pub fn step<R: Road>(&mut self, road: impl Fn(&Tyre) -> R) -> bool {
        self.drag();
        let speed = self.motion()[0].length();
        let mut fine = self.steered.prepare(&mut self.world, MetersPerSecond::new(speed));
        for bar in &mut self.bars {
            fine &= bar.prepare(&mut self.world);
        }
        for c in &mut self.corners {
            let under = road(&c.tyre);
            fine &= c.tyre.prepare(&mut self.world, &under);
            fine &= c.sprung.prepare(&mut self.world, (Kelvin::STANDARD_AMBIENT, MetersPerSecond::new(speed)));
        }
        if let Some(towed) = &mut self.towed {
            fine &= towed.prepare(&mut self.world, &road);
        }
        if let Some(semi) = &mut self.semi {
            fine &= semi.prepare(&mut self.world, &road);
        }
        if let Some(air) = &mut self.air {
            fine &= air.prepare(&mut self.world);
        }
        self.world.step();
        let step = Seconds::new(self.world.settings().step.value());
        if let Some(air) = &mut self.air {
            air.finish(&self.world);
        }
        for c in &mut self.corners {
            c.tyre.finish(&self.world);
            let _ = c.tired.finish(&mut c.sprung, step);
        }
        if let Some(towed) = &mut self.towed {
            towed.finish(&self.world);
        }
        if let Some(semi) = &mut self.semi {
            semi.finish(&self.world);
        }
        fine
    }

    /// The share of what its pedal asks that corner `n`'s brake is let have: behind, where an air spring tells a load-sensing valve
    /// what stands on it, as much as that is of what the brakes are made for.
    pub fn eased(&self, n: usize) -> f64 {
        let (Some(air), Some(side)) = (&self.air, n.checked_sub(2)) else { return 1.0 };
        let Some((bar, _)) = air.bags(&self.world).nth(side) else { return 1.0 };
        let full = carried(&self.design, 1, self.design.loaded()) / air.kit().spring.area.value();
        (bar.value() / full).clamp(EASED, 1.0)
    }

    /// The furthest its cab's front corners are from the point `middle` of the road, m.
    pub fn reaches(&self, middle: DVec3) -> f64 {
        let (pose, d) = (self.pose(), &self.design);
        let Some(([_, ahead, _], [l, _, w])) = d.cab else { return 0.0 };
        let nose = (1.0 - d.loaded()[1]) * d.wheelbase + ahead + 0.5 * l;
        let corner = |side: f64| pose.position + pose.rotation * DVec3::new(nose, 0.0, side * 0.5 * w) - middle;
        [-1.0, 1.0].map(corner).iter().map(|c| libm::hypot(c.x, c.z)).fold(0.0, f64::max)
    }

    /// It as its driver has learnt it: each axle's tyres at the load they stand under.
    pub fn learnt(&self) -> Bicycle {
        let d = &self.design;
        // One that pulls a semi-trailer has the kingpin's load on it.
        let [mass, front] = if self.semi.is_some() { d.loaded() } else { [d.mass, d.front] };
        let stiff = |n: usize, share: f64| {
            self.corners.get(n).map_or(0.0, |c| {
                let size = c.tyre.size();
                let load = Newtons::new(0.5 * share * mass * 9.806_65);
                2.0 * size.load.cornering_stiffness(load, Pascals::new(size.placard.value())).value()
            })
        };
        Bicycle {
            mass,
            // About a uniform body of its wheelbase's length between its axles (Gillespie 1992: `m a b`), and the kingpin's load where it is.
            yaw: d.wheelbase * d.wheelbase * {
                let pin = if mass > d.mass { (mass * front - d.mass * d.front) / (mass - d.mass) } else { front };
                let own = d.mass * (d.front * (1.0 - d.front) + (d.front - front) * (d.front - front));
                own + (mass - d.mass) * (pin - front) * (pin - front)
            },
            arms: [(1.0 - front) * d.wheelbase, front * d.wheelbase],
            stiff: [stiff(0, front), stiff(2, 1.0 - front)],
        }
    }

    /// Its pose, the whole vehicle's centre as the position.
    pub fn pose(&self) -> Pose {
        self.world
            .pose(self.body)
            .map_or(Pose::IDENTITY, |p| Pose { position: p.position + p.rotation * self.drop, ..p })
    }

    /// Its centre's velocity and its spin.
    pub fn motion(&self) -> [DVec3; 2] {
        let (v, w) = self.world.velocity(self.body).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let arm = self.world.pose(self.body).map_or(DVec3::ZERO, |p| p.rotation * self.drop);
        [v + w.cross(arm), w]
    }

    /// The rim speed of corner `n`'s wheel at its loaded rolling radius, m/s.
    pub fn rim(&self, n: usize) -> f64 {
        self.corners.get(n).map_or(0.0, |c| spun(&self.world, c))
    }

    /// How fast corner `n`'s wheel goes the way it points, m/s: on a bend each runs a path of its own.
    pub fn along(&self, n: usize) -> f64 {
        let wheel = self.corners.get(n).and_then(|c| self.world.joint_bodies(c.hub)).map(|(_, wheel)| wheel);
        let goes = wheel.and_then(|w| Some((self.world.pose(w)?.rotation * DVec3::Z, self.world.velocity(w)?.0)));
        goes.map_or(0.0, |(axle, v)| v.dot(DVec3::Y.cross(axle).normalize_or_zero()))
    }
}

/// The rim speed of a corner's wheel at its loaded rolling radius, m/s.
pub(super) fn spun(world: &World, c: &Corner) -> f64 {
    let spin = match world.joint_motion(c.hub) {
        Some(JointMotion::Turning { rate, .. }) => -rate.value(),
        _ => 0.0,
    };
    let [down, _] = c.tyre.deflection();
    // A tyre rolls at about its free radius less a third of its deflection (Clark 1981; Pacejka 2012, §1.2.1).
    spin * (c.tyre.size().free.value() - down.value() / 3.0)
}

/// A cab welded to the frame, the front axle `x` ahead of the vehicle's middle. It is in no group, so that what folds up against it
/// strikes it.
fn caged(
    world: &mut World,
    (chassis, centre): (BodyId, DVec3),
    ([mass, ahead, high], [l, h, w]): ([f64; 3], [f64; 3]),
    x: f64,
    place: &Place,
) -> Option<()> {
    let at = DVec3::new(x + ahead, high, 0.0);
    let inertia = [h * h + w * w, l * l + w * w, l * l + h * h].map(|s| mass * s / 12.0);
    let still = [place.tilt * DVec3::X * place.speed, DVec3::ZERO];
    let cab = body(world, (mass, DVec3::new(l, h, w)), inertia, place.pose(at), still)?;
    world.set_group(cab, 2);
    let weld = JointDesc::new(JointKind::Fixed, at - centre, DVec3::ZERO, DVec3::X);
    world.add_joint(chassis, cab, &weld).ok().map(|_| ())
}

/// An anti-roll bar of a diameter between the carriers of a `pair` of corners `track` apart.
pub(super) fn barred(world: &mut World, chassis: BodyId, pair: &[Corner], (track, bar): (f64, f64)) -> Option<Rolled> {
    let [left, right] = pair else { return None };
    let bar = AntiRoll { bar: Bar::solid(Meters::new(bar)), span: Meters::new(track - 0.45), arm: Meters::new(0.25) };
    let ends = [left, right].map(|c| Hitch { body: c.carrier, point: DVec3::ZERO });
    let mut rolled = Rolled::bar(world, (chassis, DVec3::Y), ends, (bar, 40.0)).ok()?;
    // Its links hang on studs half as thick as it is, of 8.8 steel: 480 MPa in shear.
    let stud = 0.5 * bar.bar.diameter.value();
    rolled.holds = Some(480e6 * core::f64::consts::FRAC_PI_4 * stud * stud);
    Some(rolled)
}

/// The rear `pair` of corners' air springs, each from the chassis to its carrier, on a slide that takes all but its push.
fn on_air(world: &mut World, chassis: BodyId, d: &Design, pair: &[Corner]) -> Option<Air> {
    let [_, shock] = d.dampers;
    let mut air = Air::new(Kit::LORRY, Newtons::new(aired(shock, carried(d, 1, [d.mass, d.front]))));
    let over = world.pose(chassis)?;
    for c in pair {
        let hub = over.rotation.inverse() * (world.pose(c.carrier)?.position - over.position);
        let top = Hitch { body: chassis, point: hub + DVec3::Y * Kit::LORRY.spring.height.value() };
        let none = Rates { springs: [0.0; 3], dampers: [0.0; 3], mounts: [0.0; 3] };
        air.hang(world, (top, Hitch { body: c.carrier, point: DVec3::ZERO }), none)?;
    }
    Some(air)
}
