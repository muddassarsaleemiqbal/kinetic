//! Setting a tyre's rows for the coming step from its road and its last state.

use kn_math::DVec3;
use kn_physics::{Burden, ExternalKind, RowSide, World};
use kn_terrain_contact::SurfaceClass;
use kn_tyre::gas::runflat;
use kn_tyre::patch::{half_length, rolling_radius};
use kn_tyre::relax::transport;
use kn_tyre::size::Generated;
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals, Radians, Seconds};

use super::life::FLAT_ROLLING;
use super::soil::sheared;
use super::wheel::{IDLE_NORMAL, IDLE_SERIES, State, Tyre};
use super::{Road, RoadPoint};
use crate::decks::Sides;

/// Standard gravity, m/s² (ISO 80000-3), to read the load the tyre carries as a mass.
const GRAVITY: f64 = 9.806_65;

/// How soil and snow wear a tread, over asphalt (`tyres.md` §4.2: 0.25 on wet clay and mud, 0.05 on snow; sharp quarry
/// rock wears it 2.2 times as fast, which the ground does not tell yet).
const SOIL_ABRASION: f64 = 0.25;
const SNOW_ABRASION: f64 = 0.05;

/// Where the tyre meets its road this step.
pub(super) struct Contact {
    /// The wheel's centre, where every row acts.
    pub(super) centre: DVec3,
    /// The contact point on the road.
    pub(super) point: DVec3,
    /// The road's normal, the heading along it and the axle's line across it.
    pub(super) frame: [DVec3; 3],
    /// The camber's sine, the wheel's top leaning toward `across` positive.
    pub(super) camber: f64,
    /// The radial deflection, the loaded radius.
    pub(super) deflection: f64,
    pub(super) loaded: f64,
    /// From the centre toward the road, in the wheel's own frame.
    pub(super) down: DVec3,
    pub(super) road: RoadPoint,
}

impl Tyre {
    /// Where the tyre meets `road`, or `None` where it stands clear of it (or lies flat on it, its axle along the
    /// normal). The contact point is the rim's lowest point toward the road in the wheel's plane, `r_l` from the centre
    /// along the normal's part in that plane (a cambered wheel's patch centre, Pacejka 2012, §4.3).
    pub(super) fn contact(&self, world: &World, road: &impl Road) -> Option<Contact> {
        self.contact_on(world, road.under(world.pose(self.wheel)?.position)?)
    }

    /// [`Self::contact`] on the road `found` under its centre.
    fn contact_on(&self, world: &World, found: RoadPoint) -> Option<Contact> {
        let pose = world.pose(self.wheel)?;
        let centre = pose.position;
        let axle = pose.rotation * self.axle;
        let n = found.normal.try_normalize()?;
        let height = (centre - found.point).dot(n);
        let in_plane = n - axle * n.dot(axle);
        let share = in_plane.length();
        if share.is_nan() || share < 1e-6 {
            return None;
        }
        let loaded = height / share;
        // A dented rim's free radius is less where the dent comes round, and its plane leans by what is pushed aside.
        let down = pose.rotation.inverse() * (in_plane * (-1.0 / share));
        let (dent, aside) = self.rim.toward(down);
        let deflection = self.size.free.value() - dent - loaded;
        if deflection.is_nan() || deflection <= 0.0 {
            return None;
        }
        let point = centre - in_plane * (loaded / share);
        let forward = n.cross(axle).try_normalize()?;
        let across = forward.cross(n);
        // The in-plane normal `n − a (n · a)` leans toward `across` by `−n · a` of its length `cos γ`.
        let camber = -n.dot(axle) + aside / self.size.free.value() + self.lean.dot(down);
        Some(Contact { centre, point, frame: [n, forward, across], camber, deflection, loaded, down, road: found })
    }

    /// Sets the rows for the coming step from `road` under the wheel: all idle where it stands clear. False where the
    /// wheel is gone or the world refused a row.
    pub fn prepare(&mut self, world: &mut impl Burden, road: &impl Road) -> bool {
        self.prepare_held(world, road, f64::INFINITY)
    }

    /// [`Self::prepare`] on a road that carries no more than `most` newtons along its normal: the gas spring in series
    /// with a ground that yields at that load and pushes nothing back (`super::ground`).
    pub(super) fn prepare_held(&mut self, world: &mut impl Burden, road: &impl Road, most: f64) -> bool {
        let Some(pose) = world.pose(self.wheel) else { return false };
        let found = road.under(pose.position);
        if !self.stand_on(world, found.and_then(|f| f.on)) {
            return false;
        }
        let Some(c) = found.and_then(|f| self.contact_on(world.world(), f)) else { return self.idle(world) };
        let Some((_, spin)) = world.velocity(self.wheel) else { return false };
        let h = world.settings().step.value();
        let size = self.size;
        let pressure = Pascals::new(self.pressure);
        let [n, forward, across] = c.frame;
        let axle = forward.cross(n).try_normalize().unwrap_or(across);
        let deflection = Meters::new(c.deflection);
        let (load, normal) = self.pushes(deflection, pressure, most);
        // The rolling transport `ω r_e` (a forward roll turns the wheel backward about its axle), gated.
        let half = half_length(size.free, deflection, size.construction);
        let effective = rolling_radius(size.free, deflection, size.rim / 2.0, size.construction).value();
        let rolling = -spin.dot(axle) * effective;
        let (speed, carried) = transport(self.state.transport, MetersPerSecond::new(rolling), half, Seconds::new(h));
        self.state.transport = carried;
        // The patch's rolling radius, renewed only by the tread the step brought in (`State::radius`).
        let span = 2.0 * half.value();
        let fresh = if span > 0.0 { (speed.value() * h / span).clamp(0.0, 1.0) } else { 1.0 };
        let radius = if self.state.radius > 0.0 { self.state.radius } else { effective };
        self.state.radius = radius + (effective - radius) * fresh;
        let fz = Newtons::new(load);
        // A living tyre's rubber grips by its heat, and one whose rim is down on its sidewalls half as well
        // (`super::life`).
        let bottomed = size.spring.bottomed(deflection);
        let grip = c.road.grip * self.life.as_ref().map_or(1.0, |l| l.grip(bottomed));
        let brush = size.load.brush(fz, pressure, half, grip);
        let secant = brush.secant(self.state.force.map(Newtons::new), fz);
        let ratio = c.road.sliding.ratio(MetersPerSecond::new(self.state.slip));
        let mut own = [0.0, self.own_slip(speed.value(), rolling >= 0.0, c.camber)];
        let mut tread = secant.map(|s| speed.value() * s);
        let mut cap = brush.friction.map(|f| ratio * f * load);
        // On soil the tread shears the soil by Janosi's law in place of the brush's friction (`super::soil`).
        let soil = c.road.soil.filter(|s| s.class != SurfaceClass::Rigid).map(|soil| {
            // Its slip is counted forward, and its rolling speed without a sign.
            let ground = speed.value() * rolling.signum() + self.state.ahead;
            // The lugs stand out of the mud packed between them by less.
            let size = Generated { lugs: Meters::new(size.lugs.value() * self.mud.open()), ..size };
            sheared(&size, &soil, (half, deflection), load, (speed.value().abs().max(ground.abs()), self.state.slip))
        });
        if let Some(shear) = soil {
            (own, tread, cap) = ([0.0; 2], [shear.tread; 2], [shear.cap; 2]);
        }
        self.hold_bead(&mut cap, load);
        let trail =
            soil.map_or_else(|| brush.trail(self.state.force.map(Newtons::new), fz, ratio).value(), |s| s.trail);
        self.state.trail += (trail * rolling.signum() - self.state.trail) * fresh;
        let [mu_x, mu_y] = brush.friction;
        let mu = ratio * (mu_x + mu_y) / 2.0;
        let camber = Radians::new(libm::asin(c.camber.clamp(-1.0, 1.0)));
        self.take_turn(n, pose.rotation * self.axle);
        let turn = self.turn((fz, pressure), half, (speed.value() * rolling.signum(), camber), (mu, soil));
        let aside = self.aside(camber, deflection);
        let series = |i: usize| ExternalKind::Series {
            stiffness: self.stiffness.spring.get(i).copied().unwrap_or(0.0),
            damping: self.stiffness.damper.get(i).copied().unwrap_or(0.0),
            deflection: self.state.bend.get(i).copied().unwrap_or(0.0),
            tread: tread.get(i).copied().unwrap_or(0.0),
            drift: own.get(i).copied().unwrap_or(0.0),
            cap: cap.get(i).copied().unwrap_or(0.0),
        };
        let resist = self.resists((fz, pressure), rolling, bottomed) * c.loaded;
        // Every row acts at the patch's rolling radius below the centre, so a stuck patch moves the hub `r dθ` for each
        // turn `dθ` whatever the load does meanwhile (`State::radius`).
        let lever = (c.point - c.centre) * (self.state.radius / c.loaded);
        // On a deck each row gives back what it gives the wheel, at the patch (`crate::decks`).
        let foot = c.centre + lever;
        // The sideways force comes in behind the patch's middle, and the load and the force along to the side of it. What
        // that turns the wheel with is taken off its own axle: a leaning wheel's tread does run in and out a little there as
        // it rolls, but the camber's effect is already the tread's drifts (Pacejka's camber term `(1 − ε_γ) Ω sin γ` with
        // `ε_γ = 1`).
        let own_axle = pose.rotation * self.axle;
        let square = |moment: DVec3| moment - own_axle * moment.dot(own_axle);
        let (behind, aside) = (forward * -self.state.trail, across * aside);
        let side = |force: DVec3, off: DVec3| {
            let own = RowSide::Body {
                body: self.wheel,
                force,
                point: c.centre,
                moment: lever.cross(force) + square(off.cross(force)),
            };
            Sides::new((own, None), self.on, (force, foot + off, DVec3::ZERO))
        };
        let turning_side = |moment: DVec3| {
            let own = RowSide::Body { body: self.wheel, force: DVec3::ZERO, point: c.centre, moment };
            Sides::new((own, None), self.on, (DVec3::ZERO, foot, moment))
        };
        // About the normal less its part along the axle, as above: a leaning wheel's rolling is no turn slip.
        let twist = square(n);
        let [r_normal, r_along, r_across, r_rolling, r_brake, r_turn] = self.rows;
        let held = |cap: f64| ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 };
        (self.state.touching, self.state.down) = (true, c.down);
        (self.state.soft, self.state.abrasive) = match c.road.soil.map(|s| s.class) {
            None | Some(SurfaceClass::Rigid) => (false, 1.0),
            Some(SurfaceClass::SnowOverSoil) => (true, SNOW_ABRASION),
            Some(_) => (true, SOIL_ABRASION),
        };
        world.set_external_row_sides(r_normal, side(n, aside).all())
            && world.set_external_row_sides(r_along, side(forward, aside).all())
            && world.set_external_row_sides(r_across, side(across, behind).all())
            && world.set_external_row_sides(r_rolling, turning_side(axle).all())
            && world.set_external_row_sides(r_turn, turning_side(twist).all())
            && world.set_external_row(r_normal, normal)
            && world.set_external_row(r_along, series(0))
            && world.set_external_row(r_across, series(1))
            && world.set_external_row(r_rolling, held(resist))
            && world.set_external_row(r_brake, held(self.brake))
            && world.set_external_row(r_turn, turn)
    }

    /// The load the tyre's gas spring puts on its road at `deflection` and gauge `pressure`, and its row: no more than `most`.
    fn pushes(&mut self, deflection: Meters, pressure: Pascals, most: f64) -> (f64, ExternalKind) {
        let size = self.size;
        // The gas spring linearised at the deflection the step starts from: its tangent, and the position that gives
        // its force there exactly (`F = −k x` at no rate).
        let load = size.spring.force(deflection, pressure).value();
        let tangent =
            size.spring.stiffness(pressure) + if size.spring.bottomed(deflection) { size.spring.rim } else { 0.0 };
        // The carcass's radial damping on the load it carries, where its class has a published figure
        // (`kn_tyre::size::Class::radial_damping_ratio`); elsewhere none, and the suspension's damper carries the wheel
        // hop (`docs/decisions.md`, the traction rows' entry).
        let carried = libm::sqrt(size.spring.stiffness(pressure) * load.max(0.0) / GRAVITY);
        self.state.damper = 2.0 * size.class.radial_damping_ratio() * carried;
        let row = ExternalKind::Compliant {
            stiffness: tangent,
            damping: self.state.damper,
            position: -load / tangent,
            least: 0.0,
            most: most.max(0.0),
        };
        (load, row)
    }

    /// Its rolling resistance under load `fz` at gauge `pressure`, its rim passing at `rolling` m/s, on its sidewalls or
    /// not, N.
    fn resists(&self, (fz, pressure): (Newtons, Pascals), rolling: f64, bottomed: bool) -> f64 {
        let size = self.size;
        // On its rim it has no standing wave, which runs in a carcass its air holds out.
        let (flat, fastest) = if self.life.is_some() && bottomed {
            (FLAT_ROLLING, size.rolling.critical_speed(pressure).value())
        } else if size.run_flat && runflat::rolls(pressure, size.placard) > 1.0 {
            // Its inserts are squeezed, and hold no standing wave either.
            (runflat::rolls(pressure, size.placard), size.rolling.critical_speed(pressure).value())
        } else {
            (1.0, f64::INFINITY)
        };
        let turning = MetersPerSecond::new(rolling.abs().min(fastest));
        flat * size.rolling.force(fz, pressure, turning, self.carcass).value()
    }

    /// How far to the side of the wheel plane's foot the load comes in, toward `across`: a cambered tyre's crown carries it
    /// on the shoulder it leans on (`kn_tyre::patch::Crown`), and its carcass bends the way the road pushes it.
    fn aside(&mut self, camber: Radians, deflection: Meters) -> f64 {
        let carcass = self.stiffness.spring[1];
        let bent = if carcass > 0.0 { self.state.force[1] / carcass } else { 0.0 };
        let spread = self.size.crown().lateral_load(camber, deflection);
        self.state.lopsided = spread.shares[1] - spread.shares[0];
        spread.centre.value() + bent
    }

    /// Twists its tread by what its wheel was turned at no rate since the step ([`Tyre::turned`]), about the road's normal
    /// `n` less its part along the `axle`, as its turn row reads it.
    fn take_turn(&mut self, n: DVec3, axle: DVec3) {
        let by = core::mem::take(&mut self.state.turned);
        if by != DVec3::ZERO {
            self.state.twist += by.dot(n - axle * n.dot(axle));
        }
    }

    /// The rows for a tyre clear of its road: nothing but its brake. Its carcass springs back and its tread forgets.
    fn idle(&mut self, world: &mut impl Burden) -> bool {
        let transport = self.state.transport;
        self.state = State { transport, ..State::default() };
        let [r_normal, r_along, r_across, r_rolling, r_brake, r_turn] = self.rows;
        let held = |cap: f64| ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 };
        world.set_external_row(r_turn, IDLE_SERIES)
            && world.set_external_row(r_normal, IDLE_NORMAL)
            && world.set_external_row(r_along, IDLE_SERIES)
            && world.set_external_row(r_across, IDLE_SERIES)
            && world.set_external_row(r_rolling, held(0.0))
            && world.set_external_row(r_brake, held(self.brake))
    }
}
