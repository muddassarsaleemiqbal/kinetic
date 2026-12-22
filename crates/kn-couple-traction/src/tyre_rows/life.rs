//! A tyre's own life in the world (`tyres.md` §3, §4; issue #148, `docs/decisions.md` §508): the air it holds and
//! loses, its heat, and its tread.
//!
//! After each step the tyre's gauge pressure is its own air's, `m R T_g / V(δ)` less the atmosphere
//! ([`kn_tyre::gas::Cavity`]), so a loaded or a hot tyre stands at more than it was filled to cold, and a holed one goes
//! down. Sixty times a second (`tyres.md` §4.1: every time constant is a second or more) the work the tyre did since the
//! last such tick heats it, wears it, and its air bleeds out through its liner and its holes:
//! - **Heat** ([`ThermalNetwork`]): the tread's sliding work on hard ground (on soil the soil shears, not the rubber) and
//!   the carcass's hysteresis, its rolling resistance's work and its radial damper's. The rows then read the carcass's
//!   temperature for the rolling resistance, and the compound's grip window at the tread's ([`GripWindow`]).
//! - **Wear** ([`Tread::loss`]): the sliding work over the tread's band, times the ground's abrasiveness.
//! - **Air** ([`bleed`]): permeation, and every hole as an orifice (ISO 6358-1:2013). Below its unseating pressure a
//!   sideways load past its bead's hold unseats the tyre ([`Bead`]), and the open bead is a hole of its own. A bead
//!   with little or no air on it, or off its seat, passes the wheel's torque only up to its friction ([`Bead::torque`]):
//!   braked or driven past it the rim turns in its tyre.
//!
//! - **Burst** ([`burst_pressure`]): past what its cords hold, less as they heat, the tyre rents open, throws its tread and
//!   comes off its bead: overfilled, or run hot on too little air, past its critical speed or behind a glowing brake.
//!
//! A tyre whose rim is down on its sidewalls keeps half its grip and rolls at four times its resistance (`tyres.md`
//! §3.1).

use kn_physics::World;
use kn_tyre::gas::{BEAD_GAP, Bead, Cavity, RENT, bleed, burst_pressure};
use kn_tyre::patch::half_length;
use kn_tyre::size::Generated;
use kn_tyre::thermal::{GripWindow, Heat, Surroundings, Temperatures, ThermalNetwork, Tread};
use kn_units::{
    CubicMeters, Joules, Kelvin, Kilograms, Meters, MetersPerSecond, Newtons, Pascals, Radians, Seconds, SquareMeters,
    Watts,
};

use super::Tyre;

/// Between two ticks of the heat, the wear and the leak, s.
const TICK: f64 = 1.0 / 60.0;
/// The grip a tyre keeps with its rim on its sidewalls, and its rolling resistance over its own (`tyres.md` §3.1).
const FLAT_GRIP: f64 = 0.5;
pub(super) const FLAT_ROLLING: f64 = 4.0;

/// What stands round a tyre: the air, the road's surface and the rim its brake heats, and whether water stands on the
/// road.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Around {
    /// The air.
    pub air: Kelvin,
    /// The road's surface; a [`super::GroundTyre`] sets it from the ground it finds.
    pub road: Kelvin,
    /// The rim.
    pub rim: Kelvin,
    /// Whether standing water cools it; a [`super::GroundTyre`] sets it from the ground it finds.
    pub wet: bool,
}

impl Around {
    /// All of it at `t`, dry.
    #[must_use]
    pub const fn at(t: Kelvin) -> Self {
        Self { air: t, road: t, rim: t, wet: false }
    }
}

/// The work done since the last tick.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Done {
    seconds: f64,
    /// The tread's sliding on hard ground, and that times the ground's abrasiveness on any ground, J.
    slid: f64,
    worn: f64,
    /// The carcass's rolling resistance and damping, J.
    flexed: f64,
}

/// A tyre's air, heat and tread.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Life {
    cavity: Cavity,
    air: Kilograms,
    /// Every hole in it but its bead's.
    hole: SquareMeters,
    bead: Bead,
    unseated: bool,
    /// How far the rim has turned in it, radians, forward.
    #[serde(default)]
    turned: f64,
    /// Whether it has burst.
    #[serde(default)]
    burst: bool,
    network: ThermalNetwork,
    heat: Temperatures,
    window: GripWindow,
    tread: Tread,
    around: Around,
    done: Done,
}

impl Life {
    /// A new tyre of `size` filled to gauge pressure `gauge` cold, with nothing on it, at `temperature`, as is everything
    /// round it: its class's bead, compound and tread.
    #[must_use]
    pub fn new(size: &Generated, gauge: Pascals, temperature: Kelvin) -> Self {
        let cavity = Cavity::of(size.free, size.rim, size.width, 0.0);
        let air = Cavity::fill(gauge, temperature, cavity.gas_volume(Meters::new(0.0), size.tread, Meters::new(0.0)));
        let (window, abradability) = size.class.compound();
        Self {
            cavity,
            air,
            hole: SquareMeters::new(0.0),
            bead: size.class.bead(),
            unseated: false,
            turned: 0.0,
            burst: false,
            network: ThermalNetwork::of(size.width, size.free, size.rim, size.tread, air.value()),
            heat: Temperatures::at(temperature),
            window,
            tread: Tread::new(size.tread_depth, abradability),
            around: Around::at(temperature),
            done: Done::default(),
        }
    }

    /// The same tyre with `tread` on it, worn or of another make.
    #[must_use]
    pub const fn with_tread(mut self, tread: Tread) -> Self {
        self.tread = tread;
        self
    }

    /// The same tyre warmed to `temperatures`, its air's pressure with it.
    #[must_use]
    pub const fn warmed(mut self, temperatures: Temperatures) -> Self {
        self.heat = temperatures;
        self
    }

    /// Opens a hole of area `hole` in it: a nail's, a cut's, a valve's.
    pub fn puncture(&mut self, hole: SquareMeters) {
        let a = hole.value();
        if a.is_finite() && a > 0.0 {
            self.hole = SquareMeters::new(self.hole.value() + a);
        }
    }

    /// Cuts it with slits of area `bite`, unless it is let down as fast already.
    pub(super) fn pinch(&mut self, bite: SquareMeters) {
        if self.hole.value() < bite.value() {
            self.hole = bite;
        }
    }

    /// Mends it: its holes plugged, its bead seated, and filled again to `gauge` at its gas's temperature. A burst one is
    /// past mending.
    pub fn mend(&mut self, gauge: Pascals) {
        if self.burst {
            return;
        }
        self.hole = SquareMeters::new(0.0);
        self.unseated = false;
        let volume = self.cavity.gas_volume(Meters::new(0.0), Meters::new(0.0), Meters::new(0.0));
        self.air = Cavity::fill(gauge, self.heat.gas, volume);
    }

    /// Sets what stands round it.
    pub const fn set_around(&mut self, around: Around) {
        self.around = around;
    }

    /// What stands round it.
    #[must_use]
    pub const fn around(&self) -> &Around {
        &self.around
    }

    /// Its tread's surface, its carcass and its gas.
    #[must_use]
    pub const fn temperatures(&self) -> &Temperatures {
        &self.heat
    }

    /// Its tread.
    #[must_use]
    pub const fn tread(&self) -> &Tread {
        &self.tread
    }

    /// The air in it.
    #[must_use]
    pub const fn air(&self) -> Kilograms {
        self.air
    }

    /// Whether its bead has come off its rim.
    #[must_use]
    pub const fn unseated(&self) -> bool {
        self.unseated
    }

    /// How far its rim has turned in it, forward: a tyre with a tube has torn its valve off within a few degrees.
    #[must_use]
    pub const fn turned(&self) -> Radians {
        Radians::new(self.turned)
    }

    /// Whether it has burst.
    #[must_use]
    pub const fn has_burst(&self) -> bool {
        self.burst
    }

    /// The share of its road's grip its rubber gives as warm as it is, its rim down on its sidewalls or not.
    pub(super) fn grip(&self, bottomed: bool) -> f64 {
        self.window.grip(self.heat.grip()) * if bottomed { FLAT_GRIP } else { 1.0 }
    }

    /// The heat, the wear and the leak of the work done since the last tick, on a tyre of `size` rolling at `speed`
    /// with a patch `half` long to its middle and its air in `volume`.
    fn tick(&mut self, size: &Generated, (speed, half): (f64, Meters), volume: CubicMeters) {
        let Done { seconds, slid, worn, flexed } = core::mem::take(&mut self.done);
        let step = Seconds::new(seconds);
        let around = Surroundings {
            air: self.around.air,
            road: self.around.road,
            rim: self.around.rim,
            speed: MetersPerSecond::new(speed),
            half_length: half,
            patch: SquareMeters::new(2.0 * half.value() * size.tread.value()),
            wet: self.around.wet,
        };
        let blister = self.window.wear(self.heat.surface);
        self.tread = self.tread.worn(self.tread.loss(Joules::new(worn), 1.0, blister, (size.tread, size.free)));
        let heat = Heat::of(Watts::new(slid / seconds), Watts::new(flexed / seconds));
        self.heat = self.network.step(self.heat, heat, &around, step);
        let gauge = Cavity::gauge(Cavity::pressure(self.air, self.heat.gas, volume));
        let held = burst_pressure(size.placard, self.heat.carcass).value();
        if !self.burst && (gauge.value() > held || held <= 0.0) {
            (self.burst, self.unseated) = (true, true);
            self.tread.depth = Meters::new(0.0);
            self.puncture(RENT);
        }
        let gap = if self.unseated { BEAD_GAP.value() } else { 0.0 };
        self.air = bleed(self.air, SquareMeters::new(self.hole.value() + gap), (volume, self.heat.gas), step);
    }
}

impl Tyre {
    /// Gives the tyre a life of its own: from the next step on its pressure is its air's, and it heats, wears and leaks.
    /// Without one it stands at the pressure it was built with, its carcass at the temperature it was set to.
    pub fn live(&mut self, life: Life) {
        self.life = Some(life);
        self.stand(Meters::new(0.0), Meters::new(0.0));
    }

    /// Its life, where it has one.
    #[must_use]
    pub const fn life(&self) -> Option<&Life> {
        self.life.as_ref()
    }

    /// Its life, to hole it, mend it or set what stands round it.
    pub const fn life_mut(&mut self) -> Option<&mut Life> {
        self.life.as_mut()
    }

    /// Its gauge pressure.
    #[must_use]
    pub const fn pressure(&self) -> Pascals {
        Pascals::new(self.pressure)
    }

    /// Holds the along row's `cap` to what the bead passes under `load`, where that is less.
    pub(super) fn hold_bead(&mut self, cap: &mut [f64; 2], load: f64) {
        let rim = Meters::new(0.5 * self.size.rim.value());
        let radius = self.state.radius;
        self.state.bead = self.life.as_ref().filter(|_| radius > 0.0).and_then(|life| {
            let torque = life.bead.torque(Pascals::new(self.pressure), rim, (life.unseated, Newtons::new(load)));
            Some(torque.value() / radius).filter(|most| *most < cap[0])
        });
        if let Some(most) = self.state.bead {
            cap[0] = most;
        }
    }

    /// Its pressure and its carcass's temperature from its life, deflected by `deflection` over a patch `half` long to
    /// its middle.
    fn stand(&mut self, deflection: Meters, half: Meters) {
        let Some(life) = &self.life else { return };
        let volume = life.cavity.gas_volume(half, self.size.tread, deflection);
        self.pressure = Cavity::gauge(Cavity::pressure(life.air, life.heat.gas, volume)).value();
        self.carcass = life.heat.carcass;
    }

    /// After the step, its rows read back: its life carried on by the step's work.
    pub(super) fn age(&mut self, world: &World) {
        let h = world.settings().step.value();
        let size = self.size;
        let deflection = if self.state.touching {
            size.spring.deflection(Newtons::new(self.state.spring), Pascals::new(self.pressure))
        } else {
            Meters::new(0.0)
        };
        let half = half_length(size.free, deflection, size.construction);
        let work = if self.state.touching { self.work(world, h) } else { Done::default() };
        let along = world.external_row_rate(self.rows[1]).unwrap_or(0.0);
        // A rim turning in its tyre slips by the row's rate: slower than the road when it is braked.
        let turned = if self.rim_slips() { -along * h / self.state.radius } else { 0.0 };
        let (side, gauge) = (self.state.force[1], Pascals::new(self.pressure));
        let speed = world.velocity(self.wheel).map_or(0.0, |(v, _)| v.length());
        let Some(life) = &mut self.life else { return };
        life.done.seconds += h;
        life.done.slid += work.slid;
        life.done.worn += work.worn;
        life.done.flexed += work.flexed;
        life.turned += turned;
        if self.state.touching && life.bead.unseats(gauge, Newtons::new(side), half) {
            life.unseated = true;
        }
        if life.done.seconds >= TICK * (1.0 - 1e-9) {
            let volume = life.cavity.gas_volume(half, size.tread, deflection);
            life.tick(&size, (speed, half), volume);
        }
        self.stand(deflection, half);
    }

    /// Whether its rim turned in it over the last step.
    fn rim_slips(&self) -> bool {
        self.state.bead.is_some_and(|most| self.state.touching && self.state.force[0].abs() >= 0.999 * most)
    }

    /// The step's work on its rubber: the tread's force along and across times its slip past the road, and the rolling
    /// resistance's and the radial damper's.
    fn work(&self, world: &World, h: f64) -> Done {
        let [normal, along, across, rolling, ..] = self.rows;
        let force = |row| world.external_row_force(row).unwrap_or(0.0);
        let rate = |row| world.external_row_rate(row).unwrap_or(0.0);
        // What a rim slips in its tyre wears the bead, not the tread.
        let tread = if self.rim_slips() { 0.0 } else { force(along) * rate(along) };
        let slid = (tread + force(across) * rate(across)).abs() * h;
        let squeeze = rate(normal);
        Done {
            seconds: h,
            slid: if self.state.soft { 0.0 } else { slid },
            worn: slid * self.state.abrasive,
            flexed: ((force(rolling) * rate(rolling)).abs() + self.state.damper * squeeze * squeeze) * h,
        }
    }
}
