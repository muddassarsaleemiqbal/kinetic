//! The machines lab (`--lab machines`, `machines.md` §6.2; plan 1.19): the machines' benches and their monster scenes
//! in the game, to watch them and to time them.
//!
//! - **Benches** (`1` to `6`): a 4.5 L diesel's cold start off its batteries at −18 °C, the intake's air from the
//!   atmosphere; two gensets on one bus taking block loads, synchronising and sharing; a 15 kW motor started four ways
//!   and an e-axle off its pack; a tractor's powershift stepping under load on an inertia dyno, a stalled axle on a
//!   split-μ road and a PTO spinning up a baler; an EV pack's cell lab, a cold-crank rig and two tank wagons braking;
//!   and one of the monster scenes M1, M3, M4 (its machines on the ground) and M5 (its wagons on rails).
//! - **Keys:** on bench 1, `[` and `]` the day's temperature, `B` one or two batteries, `C` their charge, `G` the glow
//!   plugs, `F` a winter more on its earth strap, `J` jump leads, and past it (`Tab`) an engine on its mounts, one with its circuits and their
//!   troubles, a mower on an air-cooled engine, a helicopter's gas turbine on a test stand and a petrol V8 or a radial on a dynamometer with five fuels, with keys of their own on the panel; on bench 2, `-` and `=` a load block off or on, `Enter` synchronise the second set, `O` open its breaker,
//!   `F` force it shut out of step, `K` cut its fuel, `X` fail its
//!   exciter, `H` droop or the load-share line, `Tab` a site whose mains fail (`Enter`), its set, its transfer switch, its UPS and its pumps' controller, and a switchyard with an inrush, an arc and a resonance to try, a searchlight on slip rings with an electric jack, and an express under its contact line, their keys on the panel; on bench 3, `Tab` the next station (direct on line, star–delta, soft starter,
//!   VFD, a workshop's single-phase motor, e-axle), `Enter` start the motor, `P` lose a phase, `J` jam its shaft, `K` take
//!   its overload relay away (it burns out), `N` put a catalogue's motor in its place, `-` and `=` the e-axle's accelerator, `U` unplug its
//!   pack, `G` its inverter off or shorting its machine, `T` a tow, `H` its coolant hotter; on bench 4, `Tab` the next station (dyno, split-μ axle, PTO), `-` and `=` the dyno's load, the up and down
//!   arrows a group step under load or the axle's next differential, `Enter` engage or brake the PTO, `J` jam the
//!   baler, and past it a truck, an articulated truck, a car with three gearboxes, a towed compressor with its tools, a log splitter, a backhoe loader, a four-wheel drive, a truck's tail lift, a grain elevator on a roller chain, a scooter on a belt that shifts itself and a disc mower in a field, with keys of their own on the panel; on bench 5, `Tab`
//!   the next station (cells, crank rig, wagons), `Enter` the cells' next duty or the rig's crank, `K` a weak cell, `N`
//!   a nail, `F` fire barriers, `P` the coolant pump, `X` reset the BMS, `-` and `=` the rig's rate or the wagons'
//!   braking, `C` its charger, `N` a month on, `P` water for its battery, `F` its box and
//!   `J` a spark in it, `[` and `]` its bath, `T` the time warp; on bench 6, `Tab` the next scene and `[` and `]` its
//!   scale. `R` starts the bench again. The camera flies as in the other labs.
//! - **Stepping:** the world goes on in beats of a sixtieth of a second, four 240 Hz steps, in full, and is drawn between
//!   the last two (`kn_shell::beat`). A bench whose beat costs more than there is time for goes slower than real time, so
//!   the frame rate shows what it costs. The cell lab and the crank
//!   rig can warp time sixty or six hundred times, in longer steps.
//! - **Panel** (F3): what the bench shows (speeds, volts, amps, frequency, the synchroscope, the box's gear), the
//!   frame's time, and on bench 6 the machines' share and the whole against the scene's budget, green or red, and the
//!   process's resident memory beside the scene's own budget for it.
//! - **Drawing:** each engine as a block coloured by its state and its flywheel turning with the crank (at speed
//!   its bar is a blur; `,` slows the lab until it can be followed), the box's output beside a tractor's; colours picked in sRGB and the camera exposed for the sun
//!   (`palette`, `docs/decisions.md` §267).
//! - **Works:** behind the row stand the machines' own works (`works`): cranks with their rods, pistons and camshafts, shafts, belts,
//!   chains, rams, the hoist's rope and load, each at its solver's angle or length.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress` and, for the types
//! its panel and its drawing read, `kn-storage`, `kn-couple-machines`, `kn-engine` and `kn-geom`; the lab's logic is in plain, tested functions (`sim`,
//! `panel`, `palette`).

mod benches;
mod look;
mod palette;
mod panel;
mod plugin;
mod sim;
mod works;

pub use benches::benches;
pub use plugin::MachinesLabPlugin;
