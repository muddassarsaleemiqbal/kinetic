//! Everything a diesel lives on, carried by the machine it drives (`machines-engines.md` §3 to §5): its cooling, its oil, its
//! fuel from the tank to the rail, its air filter and oil as they age, and its exhaust line, in one network of their own.
//!
//! An engine alone steps on inputs that say it is warm and well fed ([`Inputs::warm`]). An [`EngineRoom`] puts what its
//! circuits have come to in their place ([`EngineRoom::feed`]), and after the engine's step gives them what the engine did
//! ([`EngineRoom::run`]): its heat, its fuel, its soot and its speed. Its tank sloshes as the machine moves, so a low one's
//! pick-up is bared on a slope or in a hard turn.

use kn_drivetrain::belt::{Asked, Belt, BeltSpec};
use kn_engine::engine::{Engine, Inputs, Outputs};
use kn_math::DVec3;
use kn_net_core::{Network, Settings};
use kn_net_fluid::{DIESEL, HYDRAULIC_OIL};
use kn_storage::tank::Tank;
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Kelvin, Kilograms, KilogramsPerCubicMeter,
    KilogramsPerSecond, Meters, NewtonMeters, Newtons, Pascals, RadiansPerSecond, Seconds, SquareMeters,
    SquareMetersPerSecond, Watts,
};

use crate::{
    Cooling, CoolingInputs, CoolingSpec, ExhaustLine, FuelInputs, FuelSpec, FuelSystem, LubeSpec, Lubrication, Outside,
    Service, TankAir,
};

mod wreck;
pub use wreck::EngineWreck;

/// The 4.5 L diesel that the rest are in proportion to, by the air they draw at their rating: that air, kg/s; its heat to its
/// water, W; its fuel, kg/s; its exhaust, m³/s at 700 K; its oil pump's stroke, cm³ a turn, and its sump, L.
const FOUR: (f64, f64, f64, f64, [f64; 2]) = (0.17, 70e3, 7.4e-3, 0.6, [20.0, 12.0]);
/// Its oil's density, kg/m³, its heat capacity with what it wets, J/K, and what cools it, W/K: its cooler in the water and its
/// sump's skin (estimates, `docs/decisions.md` §609).
const OIL: (f64, f64, [f64; 2]) = (870.0, 30e3, [450.0, 15.0]);
/// Its belt: the crank's pulley's radius, m, the least wrap, rad, its mass, kg/m, its length, m, and its tension, N; the power its water pump takes at its
/// rating and its alternator's, W; and how much warmer than outside the air under its hood is, K (estimates).
const BELT: ([f64; 5], [f64; 2], f64) = ([0.09, 2.5, 0.12, 1.8, 700.0], [1_000.0, 1_200.0], 35.0);
/// The water that eats one injector away, m³ (estimate).
const EATS: f64 = 50e-6;

/// The steps its circuits are primed in, s.
const PRIMES: f64 = 1.0 / 60.0;
/// How full a tank filled to the brim is.
const BRIM: f64 = 0.997_3;

/// What is round a machine over a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surroundings {
    /// What its tank feels, m/s², in the tank's frame: its acceleration less gravity.
    pub felt: DVec3,
    /// The air's way past the machine, m/s, in its frame: it cools the radiator on top of the fan.
    pub wind: DVec3,
    /// The air's density.
    pub density: KilogramsPerCubicMeter,
    /// Its relative humidity, 0 to 1.
    pub humidity: f64,
    /// The dust in it.
    pub dust: KilogramsPerCubicMeter,
}

impl Surroundings {
    /// Still, clean, half damp air round a machine standing level.
    #[must_use]
    pub const fn still() -> Self {
        Self {
            felt: DVec3::new(0.0, 9.806_65, 0.0),
            wind: DVec3::ZERO,
            density: KilogramsPerCubicMeter::new(1.2),
            humidity: 0.5,
            dust: KilogramsPerCubicMeter::new(0.0),
        }
    }
}

/// An engine's circuits, its tank and its exhaust line.
pub struct EngineRoom {
    /// The circuits' network.
    pub net: Network<f64>,
    /// Its cooling.
    pub cooling: Cooling,
    /// Its oil.
    pub lube: Lubrication,
    /// Its fuel system.
    pub fuel: FuelSystem,
    /// Its air filter and its oil's age.
    pub service: Service,
    /// Its catalysts and its soot filter.
    pub exhaust: ExhaustLine,
    /// The belt that turns its water pump, its fan and its alternator.
    pub belt: Belt,
    /// Its fuel tank.
    pub tank: Tank,
    /// The air and the water in it.
    pub tank_air: TankAir,
    /// Its oil's temperature, K.
    oil: f64,
    /// How many of the 4.5 L engine it is, by its air.
    share: f64,
    /// The fuel it asked for over the last step, kg/s.
    asked: f64,
}

impl EngineRoom {
    /// The circuits of `engine`, a diesel that draws `air` at `rated`, all at `warm`, with `tank` in still air. `None` if a
    /// part cannot be built.
    #[must_use]
    pub fn diesel(
        engine: &Engine,
        (air, rated): (KilogramsPerSecond, RadiansPerSecond),
        tank: Tank,
        warm: Kelvin,
    ) -> Option<Self> {
        let (four, heat, burns, exhaust, [stroke, litres]) = FOUR;
        let share = air.value() / four;
        let mut net = Network::<f64>::new(Settings::default());
        let cooling = Cooling::lay(&mut net, &CoolingSpec::diesel(Watts::new(heat * share), rated)?, warm);
        let oil = LubeSpec {
            displacement: CubicMetersPerRadian::from_cc_per_rev(stroke * share),
            filter_drop: Pascals::new(0.3e5),
            rated_speed: rated.value(),
            gallery: CubicMeters::new(0.5e-3 * share),
            sump: (
                SquareMeters::new(0.09 * share),
                CubicMeters::new(1.25e-3 * litres * share),
                CubicMeters::new(1e-3 * litres * share),
            ),
        };
        let lube = Lubrication::lay(&mut net, &engine.spec.pump, &oil, HYDRAULIC_OIL);
        let most = KilogramsPerSecond::new(burns * share);
        let fuel = FuelSystem::lay(&mut net, &FuelSpec::diesel(most, rated, DIESEL, true, false), DIESEL);
        // SAE 15W-40, as the engine's friction has it.
        let grade = (SquareMetersPerSecond::new(110e-6), SquareMetersPerSecond::new(14.8e-6));
        let service = Service::new(air.value(), Kilograms::new(OIL.0 * oil.sump.2.value()), grade);
        let tank_air = TankAir::new(&tank, &outside(101_325.0, Kelvin::STANDARD_AMBIENT, 0.5));
        let [pulley, wrap, mass, length, tension] = BELT.0;
        let belt = Belt::new(BeltSpec {
            pulley: Meters::new(pulley),
            wrap,
            mass: mass * share,
            length: Meters::new(length),
            tension: Newtons::new(tension * share),
        });
        Some(Self {
            net,
            belt,
            cooling,
            lube,
            fuel,
            service,
            exhaust: ExhaustLine::diesel(CubicMetersPerSecond::new(exhaust * share), warm),
            tank,
            tank_air,
            oil: warm.value() + 5.0,
            share,
            asked: 0.0,
        })
    }

    /// Brings the circuits to where `engine` turning at `omega` has them, its pumps' pressures up and its rail full: a
    /// machine that is met running.
    pub fn prime(&mut self, engine: &Engine, omega: f64) {
        let (dt, warmth) = (Seconds::new(PRIMES), Kelvin::STANDARD_AMBIENT);
        let air = (DVec3::ZERO, Surroundings::still().density, warmth);
        let (heat, feed) = (
            CoolingInputs { omega, heat: 0.0, cooler: 0.0, gas: 0.0, air },
            FuelInputs {
                omega,
                asked: 0.0,
                key: true,
                primer: 0.0,
                starved: false,
                water: false,
                tank: self.tank_air.gauge(),
                fuel: warmth,
            },
        );
        for _ in 0..240 {
            self.cooling.drive(&mut self.net, &heat, dt);
            self.lube.drive(&mut self.net, (omega, 0.0), engine.viscosity(self.oil));
            let _ = self.fuel.drive(&mut self.net, &feed, dt);
            let _ = self.net.step(dt);
        }
    }

    /// Puts what its circuits have come to in the engine's inputs for the step.
    pub fn feed(&self, i: &mut Inputs) {
        i.t_coolant = self.cooling.block(&self.net);
        i.t_oil = self.oil;
        i.oil_pressure = Some(self.lube.pressure(&self.net));
        i.fuel_supply = self.fuel.supply(&self.net);
        self.service.feed(i);
        self.exhaust.feed(i);
        i.water = self.cooling.at_head(&self.net);
    }

    /// Steps them over `dt` behind the engine, which gave `out` with `i` working on it and turns at `omega` now, amid
    /// `around`. False if the network did not settle.
    pub fn run(
        &mut self,
        engine: &mut Engine,
        (i, out): (&Inputs, &Outputs),
        omega: f64,
        around: &Surroundings,
        dt: Seconds,
    ) -> bool {
        let h = dt.value();
        let (density, capacity, [cooler, skin]) = OIL;
        let to_water = cooler * self.share * (self.oil - self.cooling.coolant(&self.net));
        let lost = skin * self.share * (self.oil - i.t_ambient);
        self.oil += h * (out.q_oil - to_water - lost) / (capacity * self.share);
        let warmth = Kelvin::new(i.t_ambient).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let air = (around.wind, around.density, warmth);
        let turned = self.turn(omega, i.t_ambient, dt);
        let heat = CoolingInputs { omega: turned, heat: out.q_coolant, cooler: to_water, gas: out.gas_to_coolant, air };
        self.cooling.lose(&mut self.net, out.coolant[0] * h);
        self.cooling.drive(&mut self.net, &heat, dt);
        self.lube.drive(&mut self.net, (omega.max(0.0), i.theta), engine.viscosity(self.oil) * i.oil_age);
        self.lube.lose(&mut self.net, CubicMeters::new((out.oil_lost + out.emissions.blue) * h / density));

        let late = self.exhaust.run(i, out, dt).value();
        self.asked = if i.fuel_on { out.fuel_asked + late } else { 0.0 };
        self.draw(engine, (i, omega), around, dt);
        let oil = Kelvin::new(self.oil).unwrap_or(Kelvin::STANDARD_AMBIENT);
        self.service.run(engine, (out, oil), around.dust, dt);
        self.net.step(dt).is_ok_and(|r| r.converged)
    }

    /// Runs the belt behind the crank at `omega`, and gives the speed its pulleys see, as the crank's.
    fn turn(&mut self, omega: f64, outside: f64, dt: Seconds) -> f64 {
        if !self.cooling.faults.belt {
            self.belt.throw();
        }
        let (_, [pump, alternator], hood) = BELT;
        let was = self.belt.share().max(0.1);
        let rated = self.cooling.spec.pump.2.value().max(1.0);
        let fan = self.cooling.fan(omega * was).1.max(0.0) / (was * was);
        let asked = Asked {
            squared: NewtonMeters::new(fan + self.share * pump * omega * omega / (rated * rated * rated)),
            steady: NewtonMeters::new(self.share * alternator / omega.max(30.0)),
        };
        let share = self.belt.step(RadiansPerSecond::new(omega), asked, outside + hood - 273.15, dt);
        self.cooling.faults.belt = !self.belt.parted();
        omega * share
    }

    /// The fuel it asked for, drawn from its tank with what water is in it.
    fn draw(&mut self, engine: &mut Engine, (i, omega): (&Inputs, f64), around: &Surroundings, dt: Seconds) {
        let warmth = Kelvin::new(i.t_ambient).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let _ = self.tank.advance(around.felt, dt.value());
        let feed = FuelInputs {
            omega,
            asked: self.asked,
            key: i.fuel_on,
            primer: 0.0,
            starved: self.tank.starved() || self.tank.liquid().value() <= 0.0,
            water: self.tank_air.drawn(&self.tank),
            tank: self.tank_air.gauge(),
            fuel: warmth,
        };
        let taken = self.fuel.drive(&mut self.net, &feed, dt);
        let (wet, share) = self.fuel.water();
        self.tank_air.take(wet);
        self.tank_air.step(&self.tank, &outside(i.p_ambient, warmth, around.humidity), warmth, dt);
        let through = share * self.asked.max(0.0) / DIESEL.density.value() * dt.value();
        let cylinders = engine.spec.geometry.cylinders;
        let eaten = through / f64::from(u32::try_from(cylinders).unwrap_or(1).max(1)) / (EATS * self.share);
        for k in 0..cylinders {
            if let Some(c) = engine.condition_mut(k) {
                c.injector = (c.injector - eaten).max(0.0);
            }
        }
        self.tank.set_liquid(CubicMeters::new((self.tank.liquid().value() - taken.value()).max(0.0)));
    }

    /// Fills its tank to the brim and blocks its cap's valves: the air left over the fuel is all there is to draw on.
    pub fn block_cap(&mut self) {
        self.tank.set_liquid(CubicMeters::new(BRIM * self.tank.spec().capacity().value()));
        self.tank_air.open(&self.tank, &outside(101_325.0, Kelvin::STANDARD_AMBIENT, 0.5));
        self.tank_air.blocked = true;
    }

    /// Its oil's temperature.
    #[must_use]
    pub fn oil(&self) -> Kelvin {
        Kelvin::new(self.oil).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// The fuel and the oil that run out of their lines.
    #[must_use]
    pub fn spills(&self) -> [KilogramsPerSecond; 2] {
        let [fuel, oil] = [self.fuel.spills(&self.net), self.lube.spills(&self.net)];
        [fuel * DIESEL.density.value(), oil * OIL.0].map(|kg| KilogramsPerSecond::new(kg.max(0.0)))
    }

    /// Its save: its network's and its own.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, kn_save::Error> {
        let own = (self.cooling, self.lube, self.fuel, self.service, self.exhaust, self.belt);
        kn_save::to_bytes(&(self.net.save()?, own, &self.tank, self.tank_air, [self.oil, self.share, self.asked]))
    }

    /// Reads [`Self::save`]'s bytes back into circuits laid the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error> {
        let (net, own, tank, tank_air, [oil, share, asked]): (Vec<u8>, _, _, _, [f64; 3]) = kn_save::from_bytes(bytes)?;
        self.net.load(&net)?;
        (self.cooling, self.lube, self.fuel, self.service, self.exhaust, self.belt) = own;
        (self.tank, self.tank_air) = (tank, tank_air);
        (self.oil, self.share, self.asked) = (oil, share, asked);
        Ok(())
    }
}

/// The air outside a tank.
const fn outside(pressure: f64, temperature: Kelvin, humidity: f64) -> Outside {
    Outside { pressure: Pascals::new(pressure), temperature, humidity }
}
