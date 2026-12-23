//! The machines' benches and monster scenes (plan 1.19; `docs/design/machines.md` §5, §6.2), as plain stepped code
//! that `kn-lab-machines` draws and the tests check. Nothing here is in [`crate::Kind::ALL`]: the core gate's
//! scenes and their fingerprints are unchanged.
//!
//! - [`specs`]: the reference machines, copies of the validated cases'.
//! - [`cold`]: bench 1's cold start (battery, starter and the 4.5 L diesel; the intake's air from `kn-atmo`).
//! - [`mounted`]: bench 1's engine on its mounts: a three, four or six rocking and shaking its block on rubber.
//! - [`farm`]: bench 2's gensets: block loads, synchronising and load sharing on `kn-net-ac`.
//! - [`axle`]: bench 3's e-axle: EM-05's machine and inverter off the EV pack on an inertia dyno.
//! - [`starter`]: bench 3's motor starts (direct on line, star–delta, soft starter, VFD) and a lost phase.
//! - [`cells`]: bench 5's cell lab: the EV pack with a weak or nailed cell, balancing and fire barriers.
//! - [`crank`]: bench 5's cold-crank rig: ST-02's battery cranked at −18 °C or run down against Peukert's law.
//! - [`wagon`]: bench 5's tank wagon (and M5's): ST-06's barrel sloshing in a braked wagon.
//! - [`tanker`]: ST-06 on rails: tank wagons, bare and baffled, braked by plan 1.14's air brake on its rails.
//! - [`field`]: DT-04 on soil: the tractor ploughing loam on its tyres through a mounted plough's hitch.
//! - [`split`]: DT-05 on tyres: an axle on a split-μ road through each kind of differential (bench 4's second station).
//! - [`pto`]: bench 4's PTO station: DT-07's PTO, shear bolt and baler behind the 4.5 L diesel on its governor.
//! - [`bank`]: a load-sensing pump and its sections, for a machine's rams and motors.
//! - [`digger`]: a 20 t excavator worked by its engine, pump, valves and rams, digging T1's trench.
//! - [`yard`]: a switchyard: a transformer's inrush under its relay, an arc on the board, and a bank that resonates with a drive.
//! - [`searchlight`]: a light on a turntable, its slip rings, its plug and its electric jack.
//! - [`tail_lift`]: a truck's tail lift on a 12 V hydraulic power pack.
//! - [`barrier`]: a level crossing's barrier: pumped up, held by a coil, let down by its own weight.
//! - [`hoist`]: bench 3's hoist on a variable-frequency drive, its braking resistor and its brake.
//! - [`offroad`]: a pickup through a part-time or a full-time transfer case, on snow, crossed humps and hills.
//! - [`wet_brakes`]: a heavy machine's discs in oil on two accumulators, and a parking brake on springs.
//! - [`powertrain`]: an engine, converter, box and two axles to put in a vehicle in place of motors in its hubs.
//! - [`tractor`]: bench 4's powershift stepping under load behind the 4.5 L diesel on an inertia dyno ([`stand`],
//!   [`unit`]).
//! - [`scenes`]: the monster scenes M1, M3, M4 and M5, timed against their budgets; M4's machines on the ground and M5's
//!   wagons on rails.

pub mod air;
pub mod artic;
pub mod axle;
pub mod backhoe;
pub mod baler;
pub mod bank;
pub mod barrier;
pub mod car;
pub mod cells;
pub mod chainsaw;
pub mod cold;
pub mod crank;
pub mod digger;
pub mod dumper;
pub mod elevator;
pub mod express;
pub mod farm;
pub mod field;
pub mod forklift;
pub mod helped;
pub mod hoist;
pub mod hydro;
pub mod hydrostat;
pub mod lifter;
pub mod loader;
pub mod mounted;
pub mod mower;
pub mod mowing;
pub mod petrol;
pub mod plumbed;

pub mod night;
pub mod offroad;
pub mod oil_tank;
pub mod powertrain;
pub mod pto;
mod ram;
pub mod scenes;
pub mod scooter;
pub mod searchlight;
pub mod specs;
pub mod split;
pub mod splitter;
pub mod sprayer;
pub mod stand;
pub mod standby;
pub mod starter;
pub mod tail_lift;
pub mod tanker;
pub mod telehandler;
pub mod tractor;
pub mod trouble;
pub mod truck;
pub mod turbine;
pub mod unit;
pub mod wagon;
pub mod water;
pub mod wet_brakes;
pub mod whip;
pub mod workshop;
pub mod worksite;
pub mod yard;
