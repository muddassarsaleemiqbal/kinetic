//! The machines lab (`--lab machines`, `machines.md` §6.2; plan 1.19): the machines' benches and their monster scenes
//! without traction, in the game, to watch them and to time them.
//!
//! - **Benches** (`1`, `2`, `4`, `6`): a 4.5 L diesel's cold start off its batteries at −18 °C, the intake's air from
//!   the atmosphere; two gensets on one bus taking block loads, synchronising and sharing; a tractor's powershift
//!   stepping under load on an inertia dyno; and one of the monster scenes M1, M3, M4 and M5. Benches 3 (motor starts
//!   and the e-axle) and 5 (cells and the tank wagon alone) are not built yet; the traction parts of bench 4 and the
//!   scenes wait for plan 1.14 (`docs/decisions.md` §305).
//! - **Keys:** on bench 1, `[` and `]` the day's temperature, `B` one or two batteries, `C` their charge, `G` the glow
//!   plugs; on bench 2, `-` and `=` a load block off or on, `Enter` synchronise the second set, `O` open its breaker,
//!   `H` droop or the load-share line; on bench 4, `-` and `=` the dyno's load, the up and down arrows a group step
//!   under load; on bench 6, `Tab` the next scene and `[` and `]` its scale. `R` starts the bench again. The camera
//!   flies as in the other labs.
//! - **Stepping:** every frame runs the bench's four 240 Hz steps for one 60 fps frame in full, so the frame rate shows
//!   what the bench costs.
//! - **Panel** (F3): what the bench shows (speeds, volts, amps, frequency, the synchroscope, the box's gear), the
//!   frame's time, and on bench 6 the machines' share and the whole against the scene's budget, green or red.
//! - **Drawing:** each engine as a block coloured by its state and its flywheel turning at the crank's speed (scaled
//!   down to be seen), the box's output beside a tractor's; colours picked in sRGB and the camera exposed for the sun
//!   (`palette`, `docs/decisions.md` §267).
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell` and `kn-stress`; the lab's logic
//! is in plain, tested functions (`sim`, `panel`, `palette`).

mod look;
mod palette;
mod panel;
mod plugin;
mod sim;

pub use plugin::MachinesLabPlugin;
