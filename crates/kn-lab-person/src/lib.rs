//! The person lab (`--lab person`, `person.md` §8.2; plan 1.36): the person's benches and monster scenes in the game,
//! to watch them, to try them and to time them. Its ten benches are picked with `1` to `9` and `0`.
//!
//! - **Bench 1, balance** (`1`, where the lab opens): a worker standing to be pushed (`P`, 60 N·s at the pelvis,
//!   PER-02's), struck on the head by a 5 kg block (`B`) or by lightning in the ground 12 m off (`L`), either of which
//!   puts them out limp, or pinned under 300 kg (`C`, and again to free them), which takes their breath, and walkers up
//!   180 mm stairs, through mud and snow and up a 10° ramp, lap after lap.
//! - **Bench 2, moving ground and water** (`2`): riders on truck beds braking at ±2 and ±3 m/s², a crane walkway
//!   swaying, a boat deck heaving, a walker wading into a river 0.6 m deep, one standing in it, and one who swims a pool 1.7 m deep
//!   to its bank and walks out, lap after lap; `B` drops the block on the swimmer's head, who sinks and drowns.
//! - **Bench 3, the cab** (`3`): a worker sits down onto a cab's seat and takes the wheel with both hands; `←` and `→`
//!   turn it a tenth of a turn, the hands following on the rim; beside it a belted operator in a cab stopping hard (`U`
//!   takes the belt off), and behind it a worker who opens a cab's door by its handle and swings it shut; `K` locks it, and
//!   then they give up at it. Beyond, three on a farm track: one on a seat bolted down, one on a sprung seat, and one on a
//!   sprung seat set for a child.
//! - **Bench 4, the ladder and the trench** (`4`): a worker climbs a 4 m ladder, three points always holding; `I` makes
//!   the rungs wet and climbs again; beside it a worker carries a 20 kg crate, and one climbs out of a 1 m trench and
//!   walks on, lap after lap.
//! - **Bench 5, comfort** (`5`): a worker in a −10 °C, 10 m/s gale, one in a heated cab's air, one walking up a 10°
//!   ramp, two in an autumn wind at 5 °C, the last of them in the rain, and an operator riding a cab: their skin and
//!   core, metabolic rate, reserve and the seat's ISO 2631-1 value.
//! - **Bench 6, the monster scenes** (`6`): `Tab` the next of P1–P5, `[` and `]` halve and double its scale, 1 to 8
//!   times; in P3's town a tram runs through the crowd, which waits for it; `H` runs its determinism check (its hash
//!   after two seconds on one thread and on ten; the frame waits).
//! - **Bench 7, live machines** (`7`): three workers take hold of machines whose insulation has failed to the casing:
//!   an earth wire that is whole, a residual-current device, neither. The current through each, and what it does to the
//!   hand and the heart. Behind them three reach over a tractor's drive shaft at 540 rpm: in a guard on its chain, in
//!   one that has seized to the shaft, and bare. `K` switches the supply and the tractors off.
//! - **Bench 8, tools in the hands** (`8`): one pumps a jack under a trailer's end, one tightens a nut until the torque
//!   wrench clicks, one fills a tank until the nozzle shuts itself off, one puts out a burning pan with a powder
//!   extinguisher, and one clips jump leads on until a flat battery's starter turns; `K` lets the jack down and lights
//!   the pan again.
//! - **Bench 9, slopes too steep to walk** (`9`): one slides down a smooth slope of 38° sitting, one scrambles up 18° and
//!   over the top, one up 33° of rough rock.
//! - **Bench 10, running, jumping and crouching** (`0`): one runs laps, leaps on the long sides and rests after every second
//!   lap, one jumps on the spot, one goes bent under a beam lower than their head.
//! - `R` builds the bench again; `V` looks through the first person's eyes (`kn-camera`'s first-person camera) and
//!   back to the flying camera; `O` cycles the overlays (balance: the centre of mass of everyone with a full body and capture point on the
//!   ground; reach: the hands' lines; comfort: physiology in the panel); `F3` hides and shows the panel.
//! - **Stepping:** the world goes on in beats of a sixtieth of a second, four 240 Hz steps, in full, and is drawn
//!   between the last two (`kn_shell::beat`). A bench whose beat costs more than there is time for goes slower than
//!   real time, so the frame rate shows what it costs.
//! - **Drawing:** every body from the shape the solver collides and weighs, one mesh and material per shape and
//!   colour, shared; a body taken out of the world (a fallen worker replaced) is hidden.
//!
//! Part of the game layer (plan, section 19.2). The benches and scenes are `kn-stress`'s (`person`), built and
//! stepped headless the same way by the forge.

mod benches;
mod look;
mod panel;
mod people;
mod plugin;
mod sim;
mod view;

pub use benches::benches;
pub use plugin::PersonLabPlugin;
