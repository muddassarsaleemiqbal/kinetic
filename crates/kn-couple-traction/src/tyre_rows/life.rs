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
//! - **Wear** ([`Tread::loss`]): the sliding work over the tread's band, times the ground's abrasiveness. A leaning tyre
//!   works its shoulder harder and wears it first, and worn to a cone it pulls toward its worn side as if it leaned there.
//! - **Air** ([`bleed`]): permeation, and every hole as an orifice (ISO 6358-1:2013). Below its unseating pressure a
//!   sideways load past its bead's hold unseats the tyre ([`Bead`]), and the open bead is a hole of its own. A bead
//!   with little or no air on it, or off its seat, passes the wheel's torque only up to its friction ([`Bead::torque`]):
//!   braked or driven past it the rim turns in its tyre.
//!
//! - **Burst** ([`burst_pressure`]): past what its cords hold, less as they heat, the tyre rents open, throws its tread and
//!   comes off its bead: overfilled, or run hot on too little air, past its critical speed or behind a glowing brake.
//!
//! - **Cut** ([`kn_tyre::gas::Sidewall`]): its side pushed along a sharp edge is scored; scored through, the slit lets the air out by its
//!   length. A long one runs, which bursts it, and so does a long score deep in its cords.
//!
//! - **Fire** ([`scorch`]): a flame's heat soaks through its side until the cords there let go.
//!
//! - **Run flat** ([`runflat`]): inserts in its sidewalls carry it without air, for as long as their heat lets them.
//!
//! - **Driven flat** ([`folded`]): the walls its rim runs on are kneaded hot and come apart in some kilometres.
//!
//! A tyre whose rim is down on its sidewalls keeps half its grip and rolls at four times its resistance (`tyres.md`
//! §3.1).

use kn_physics::World;
use kn_tyre::gas::{AirLine, Bead, Cavity, RENT, SEATS, Sidewall, bleed, burst_pressure, folded, runflat, scorch};
use kn_tyre::patch::half_length;
use kn_tyre::season::{Season, Shod};
use kn_tyre::size::Generated;
use kn_tyre::thermal::{AIR_HEAT, GripWindow, Heat, Surroundings, Temperatures, ThermalNetwork, Tread};
use kn_units::{
    CubicMeters, Joules, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Pascals, Radians,
    Seconds, SquareMeters, Watts,
};

use super::Tyre;

/// Between two ticks of the heat, the wear and the leak, s.
const TICK: f64 = 1.0 / 60.0;
/// The grip a tyre keeps with its rim on its sidewalls, and its rolling resistance over its own (`tyres.md` §3.1).
const FLAT_GRIP: f64 = 0.5;
/// Water's density and specific heat at 20 °C, kg/m³ and J/(kg K): a tyre's liquid keeps its air as cool.
const WATER: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(998.2);
const WATER_HEAT: f64 = 4_184.0;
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
    /// What a fire lets fall on its side, W/m².
    #[serde(default)]
    pub flame: f64,
}

impl Around {
    /// All of it at `t`, dry.
    #[must_use]
    pub const fn at(t: Kelvin) -> Self {
        Self { air: t, road: t, rim: t, wet: false, flame: 0.0 }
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
    /// The part of that made in the sidewalls folded under its rim, J.
    #[serde(default)]
    folded: f64,
    /// The rim's rubbing in the bead it slips in, J.
    #[serde(default)]
    rubbed: f64,
    /// `worn` times how much more of its load the half toward `across` carried.
    #[serde(default)]
    leaning: f64,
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
    #[serde(default)]
    shod: Shod,
    tread: Tread,
    /// How much deeper the tread's half toward `across` is than the other, m.
    #[serde(default)]
    lopsided: f64,
    around: Around,
    done: Done,
    /// The air line on it.
    #[serde(default)]
    line: Option<AirLine>,
    /// The heat its rim makes rubbing in its bead, W.
    #[serde(default)]
    rubs: f64,
    /// The deepest score in its sidewalls, how long one is that has reached their cords, and how long a slit goes through them, m.
    #[serde(default)]
    scored: f64,
    #[serde(default)]
    corded: f64,
    #[serde(default)]
    slit: f64,
    /// The share a run-flat tyre's inserts have used of their life without air.
    #[serde(default)]
    spent: f64,
    /// The cords of the side a fire has been at, until it is as cool as the rest again.
    #[serde(default)]
    scorched: Option<Kelvin>,
    /// The sidewalls its rim runs on, until they are as cool as the rest again.
    #[serde(default)]
    walls: Option<Kelvin>,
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
            bead: size.bead(),
            unseated: false,
            turned: 0.0,
            burst: false,
            network: ThermalNetwork::of(size.width, size.free, size.rim, size.tread, air.value()),
            heat: Temperatures::at(temperature),
            window,
            shod: Shod::common(size.class.season()),
            tread: Tread::new(size.tread_depth, abradability),
            around: Around::at(temperature),
            lopsided: 0.0,
            done: Done::default(),
            line: None,
            rubs: 0.0,
            scored: 0.0,
            corded: 0.0,
            slit: 0.0,
            spent: 0.0,
            scorched: None,
            walls: None,
        }
    }

    /// The same tyre of `size` made for `season`: a car's in winter, or a lorry's.
    #[must_use]
    pub fn suited(mut self, size: &Generated, season: Season) -> Self {
        let (common, abradability) = (size.class.season(), size.class.compound().1);
        let (window, wears) = season.compound();
        self.window = window;
        self.shod = Shod::new(season, common);
        self.tread = Tread::new(size.tread_depth, abradability * wears);
        self
    }

    /// How it is shod for its season.
    #[must_use]
    pub const fn shod(&self) -> Shod {
        self.shod
    }

    /// The same tyre of `size` with a share `share` of it water or brine, as a tractor's is for its weight, filled again
    /// to `gauge`: the less air it has left, the harder its spring as it is squeezed (`tyres.md` §3.1), and the water
    /// keeps that air cool. The liquid's mass is its wheel's ([`Self::ballast`]).
    #[must_use]
    pub fn ballasted(mut self, size: &Generated, share: f64, gauge: Pascals) -> Self {
        self.cavity = Cavity::of(size.free, size.rim, size.width, share);
        self.mend(gauge);
        let [.., gas] = &mut self.network.capacity;
        *gas = self.air.value() * AIR_HEAT + self.cavity.ballast_mass(WATER).value() * WATER_HEAT;
        self
    }

    /// The mass of the liquid in it at `density`.
    #[must_use]
    pub fn ballast(&self, density: KilogramsPerCubicMeter) -> Kilograms {
        self.cavity.ballast_mass(density)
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

    /// Its side goes `along` an edge that is `bite` deep in it, or is pushed onto one: scored that deep, or slit as far.
    pub(super) fn score(&mut self, size: &Generated, bite: Meters, along: Meters, half: f64) {
        let side = Sidewall::of(size);
        let thick = side.thick.value();
        if side.cords(bite) > 0.0 {
            self.corded += along.value();
        }
        let through = bite.value() - thick;
        self.scored = self.scored.max(bite.value().min(thick));
        if through > 0.0 {
            // As long as the edge is wide where it comes out inside, and as far as it is drawn.
            self.slit = self.slit.max(2.0 * half * through) + along.value();
        }
    }

    /// How deep its sidewalls are scored, and how long the slit through them is.
    #[must_use]
    pub const fn cuts(&self) -> [Meters; 2] {
        [Meters::new(self.scored), Meters::new(self.slit)]
    }

    /// Puts an air line on it, or takes it off: from the next tick on it fills, and seats a loose bead if it blows the air in faster
    /// than the gap lets it out. A burst tyre holds none.
    pub const fn connect(&mut self, line: Option<AirLine>) {
        self.line = line;
    }

    /// Mends it: its holes plugged, its cuts vulcanised, its bead seated, and filled again to `gauge` at its gas's temperature. A burst one is
    /// past mending.
    pub fn mend(&mut self, gauge: Pascals) {
        if self.burst {
            return;
        }
        self.hole = SquareMeters::new(0.0);
        (self.scored, self.corded, self.slit) = (0.0, 0.0, 0.0);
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

    /// The heat it takes from its rim, through its beads and its air; less than nothing where it is the hotter. Half of what the
    /// rim makes by turning in its bead goes into the rim, the other half into the tyre.
    #[must_use]
    pub fn from_rim(&self) -> Watts {
        let rim = self.around.rim.value();
        let beads = self.network.carcass_rim * (rim - self.heat.carcass.value());
        Watts::new(beads + self.network.gas_rim * (rim - self.heat.gas.value()) - 0.5 * self.rubs)
    }

    /// The heat its rim makes by turning in its bead.
    #[must_use]
    pub const fn bead_heat(&self) -> Watts {
        Watts::new(self.rubs)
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

    /// How deep its tread is on the half away from `across` and on the half toward it.
    #[must_use]
    pub fn halves(&self) -> [Meters; 2] {
        [-0.5, 0.5].map(|side| Meters::new((self.tread.depth.value() + side * self.lopsided).max(0.0)))
    }

    /// The angle of the cone a tread `tread` wide has worn to, radians, as a lean toward `across`: its lower half rolls on
    /// a smaller radius.
    pub(super) fn cone(&self, tread: Meters) -> f64 {
        let half = 0.5 * tread.value();
        if half > 0.0 { -self.lopsided / half } else { 0.0 }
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

    /// Soaks a fire's heat into its side over `step`, and gives the hottest its cords are anywhere, there or folded under its rim ([`scorch`], [`folded`]).
    fn soak(&mut self, size: &Generated, step: Seconds) -> Kelvin {
        let walls = self.walls.map_or(0.0, Kelvin::value).max(self.heat.carcass.value());
        let (carcass, falls) = (Kelvin::new(walls).unwrap_or(self.heat.carcass), self.around.flame);
        let Some(cords) = self.scorched.or((falls > 0.0).then_some(carcass)) else { return carcass };
        let now = scorch::soaked(cords, falls, (self.around.air, self.heat.gas), Sidewall::of(size).thick, step);
        let hotter = now.value() > carcass.value();
        self.scorched = (falls > 0.0 || hotter).then_some(now);
        if hotter { now } else { carcass }
    }

    /// Lets `step` go by for a tyre of `size` that no rows hold up, a parked lorry's or one on a rack.
    pub fn waits(&mut self, size: &Generated, step: Seconds) {
        self.done.seconds += step.value();
        let none = Meters::new(0.0);
        self.tick(size, (0.0, none), self.cavity.gas_volume(none, size.tread, none));
    }

    /// The hottest a fire has its cords, while it is hotter there than the rest.
    #[must_use]
    pub const fn scorched(&self) -> Option<Kelvin> {
        self.scorched
    }

    /// The share a run-flat tyre's inserts have used of the time they last without air.
    #[must_use]
    pub const fn spent(&self) -> f64 {
        self.spent
    }

    /// The share of its road's grip its rubber gives as warm as it is, its rim down on its sidewalls or not.
    pub(super) fn grip(&self, bottomed: bool) -> f64 {
        self.window.grip(self.heat.grip()) * self.shod.road * if bottomed { FLAT_GRIP } else { 1.0 }
    }

    /// The heat, the wear and the leak of the work done since the last tick, on a tyre of `size` rolling at `speed`
    /// with a patch `half` long to its middle and its air in `volume`.
    fn tick(&mut self, size: &Generated, (speed, half): (f64, Meters), volume: CubicMeters) {
        let Done { seconds, slid, worn, flexed, folded, rubbed, leaning } = core::mem::take(&mut self.done);
        self.rubs = rubbed / seconds;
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
        let loss = |work: f64| self.tread.loss(Joules::new(work), 1.0, blister, (size.tread, size.free));
        // Each half loses twice its share of the whole's.
        let (whole, uneven) = (loss(worn), 2.0 * loss(leaning).value().copysign(leaning));
        self.tread = self.tread.worn(whole);
        let most = 2.0 * self.tread.depth.value();
        self.lopsided = (self.lopsided - uneven).clamp(-most, most);
        let heat = Heat::of(Watts::new(slid / seconds), Watts::new((flexed - folded + 0.5 * rubbed) / seconds));
        self.heat = self.network.step(self.heat, heat, &around, step);
        if folded > 0.0 || self.walls.is_some() {
            let was = self.walls.unwrap_or(self.heat.carcass);
            let now = folded::kneaded(was, Watts::new(folded / seconds), size, (around.speed, around.air), step);
            self.walls = (folded > 0.0 || now.value() > self.heat.carcass.value()).then_some(now);
        }
        let gauge = Cavity::gauge(Cavity::pressure(self.air, self.heat.gas, volume));
        let side = Sidewall::of(size);
        let held = burst_pressure(size.placard, self.soak(size, step)).value();
        let scored = self.corded * side.cords(Meters::new(self.scored));
        let runs = side.runs(Meters::new(scored.max(self.slit)), gauge);
        if size.run_flat {
            // Only a turning one is squeezed.
            if speed.abs() > 1.0 {
                let spent = runflat::spent((gauge, size.placard), self.heat.carcass, step);
                self.spent = (self.spent + spent).min(1.0);
            }
        }
        if !self.burst && (gauge.value() > held || held <= 0.0 || runs || self.spent >= 1.0) {
            (self.burst, self.unseated) = (true, true);
            self.tread.depth = Meters::new(0.0);
            self.puncture(RENT);
        }
        let inside = (volume, self.heat.gas);
        if let Some(line) = self.line.filter(|_| !self.burst) {
            self.air = Kilograms::new(self.air.value() + line.gives(self.air, inside, step).value());
            let gauge = Cavity::gauge(Cavity::pressure(self.air, self.heat.gas, volume));
            self.unseated &= gauge.value() < SEATS.value();
        }
        let gauge = Cavity::gauge(Cavity::pressure(self.air, self.heat.gas, volume));
        let gap = if self.unseated { Bead::gap(gauge).value() } else { 0.0 };
        let slit = side.gapes(Meters::new(self.slit), gauge).value();
        self.air = bleed(self.air, SquareMeters::new(self.hole.value() + gap + slit), inside, step);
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
        life.done.folded += work.folded;
        life.done.rubbed += work.rubbed;
        life.done.leaning += work.worn * self.state.lopsided;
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
        let pulled = force(along) * rate(along);
        let (tread, rubbed) = if self.rim_slips() { (0.0, pulled.abs() * h) } else { (pulled, 0.0) };
        let slid = (tread + force(across) * rate(across)).abs() * h;
        let squeeze = rate(normal);
        let rolled = (force(rolling) * rate(rolling)).abs();
        let spring = self.size.spring;
        let down = spring.bottomed(spring.deflection(Newtons::new(self.state.spring), Pascals::new(self.pressure)));
        Done {
            seconds: h,
            slid: if self.state.soft { 0.0 } else { slid },
            worn: slid * self.state.abrasive,
            leaning: 0.0,
            rubbed,
            flexed: (rolled + self.state.damper * squeeze * squeeze) * h,
            folded: if down { (1.0 - 1.0 / FLAT_ROLLING) * rolled * h } else { 0.0 },
        }
    }
}
