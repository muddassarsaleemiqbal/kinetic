//! The air-and-water lab (`--lab air-water`, `air-water.md` §8.2; plan 1.24): the air and water's benches and its
//! monster scenes AW1 to AW6 (`kn-stress`'s `air_water`) in the game, to watch and to time. Its six benches are picked
//! with `1` to `6`; `Tab` puts up a bench's next station and `Enter` does its one act.
//!
//! - **Bench 1, the wind tunnel** (`1`): a sharp cube, a round pole through its drag crisis, a pickup (`Enter` its
//!   bonnet), a wing (`Enter` its flap, then down over the floor) and a radiator with its fan behind an air conditioner's condenser (`Enter` works the engine
//!   harder, then the cooler too) and a wing on a spar that gives, which flutters past some wind until it breaks (`Enter` lead in its
//!   nose, then a free aileron, lead in that, and a cable to it);
//!   `[` and `]` the wind, 5 to 60 m/s.
//! - **Bench 2, the helicopter** (`2`): the light two-bladed helicopter in the hover (`Enter` near the ground and up),
//!   sinking into its own wake (`Enter` flies out of it), cruising (`Enter` stops its engine), cruising until its nose
//!   is pushed over and its blades knock its mast off (`Enter`), and short of a post its blades break on (`Enter`), its
//!   blades drawn at their flap over the swashplate the pilot tilts; in an icing cloud (`Enter` the blades' heaters); and over a
//!   barge in a swell (`Enter` lands on her deck, and lifts off again); and over a dry field, and, on the last two stations, over loose snow and open water (`Enter` climbs out of what the wash blows up). Then a light aeroplane that lands: its nose
//!   gear sound, then (`Enter`) with its shimmy damper worn out, then with a nose leg that folds and puts its
//!   propeller in the runway, then dropped on so hard that its legs bend, with its elevator's cable parted, and in a cold that slackens its cables; and a helicopter run
//!   up on its legs, its blades' lag dampers sound and (`Enter`) worn out; and one hovering with a blade out of track and too heavy (`Enter` sets it right); and a light aeroplane on floats, off the water (`Enter` down onto it, and off again); and one in a dive that goes ever faster, its wing sound, then (`Enter`) with the skin round its spar loose, which wrings it off, then with rain water in it, which flutters it off.
//!   And a light aeroplane in cloud, whose pilot flies by gyroscope instruments: its vacuum pump sound,
//!   then (`Enter`) dead for eleven minutes, the horizon leaning and the pilot trusting it, then the same with the pilot on the turn needle.
//! - **Bench 3, the towing tank** (`3`): a barge's tilt test (`Enter` moves the weight), a hull on the tow line
//!   (`Enter` the next speed), a planing boat (`Enter` head waves) a boat rocked by another's wake (`Enter` again), and a beach a slanting sea breaks on and runs along, with crates adrift in
//!   its surf (`Enter` drops the tide and brings it back), a boat the tide leaves on the sand (`Enter` turns the tide), one hauled out on a
//!   slip (`Enter` lets her down, hauls her out), the planing boat on hydrofoils (`Enter` the carriage's next speed), and the same boat on a stern
//!   drive (`Enter` trims its leg out, too far, then a boulder, then thrown into gear at full revs).
//! - **Bench 4, propulsion and damage** (`4`): a screw and the rudder in its wash (`Enter` clean, cavitating, drawing
//!   air, in still water, stopping a ship, held still), a boat on a waterjet (`Enter` its bucket), three barges holed alike, two boats at anchor (`Enter` more chain), and one
//!   cooled by the sea (`Enter` its shaft's gland nipped dry, then backed off, a bag over its strainer, its seacock shut, opened again, its brass fitting broken off), and one coming alongside a quay
//!   on fenders (`Enter` made fast as a ship goes by, the same on slack lines, coming in too fast), and one weighing her anchor by her windlass
//!   (`Enter` in a gale, then with the anchor under a rock), two at anchor in a short sea, one of them on nylon (`Enter` the other too), and two adrift in a gale, one to a sea anchor
//!   (`Enter` the other streams hers), and last a fire boat that her own monitor drives about (`Enter` her screws hold her, then over her side).
//! - **Bench 5, the ford** (`5`): a 4×4 with its stock intake and one with a snorkel, driven into a river; and (`Tab`) four over a frozen
//!   lake: over thick ice, slowly over thin, through it at the speed of the wave they raise under it, and one parked on ice it crossed on;
//!   three bridges in a flood, which digs the ground from under the one with the shallow footing and leaves the one with stone round
//!   its pier standing; and logs that a flood brings down to a low bridge (`Enter` takes
//!   its pier away).
//! - **Bench 6, the monster scenes** (`6`, where the lab opens, on the aircraft): `Tab` the next (the boats, the ship,
//!   the helicopters, the trucks, the aircraft, the coast); `[` and `]` halve and double its scale (1 to 8 times; the
//!   ship, the trucks and the coast to 2).
//!   `G`, over a scene with a sea, works the same sea out on the graphics card and shows how far it lies from the one
//!   the boats float on ([`gpu`]).
//! - `R` builds the bench again; `Space` holds it. The camera flies as in the other labs (WASD, the right mouse button
//!   held to look, Q and E, Shift) and goes along with a craft under way.
//! - **Stepping:** the world goes on in beats of a sixtieth of a second, four 240 Hz steps, in full, and is drawn between
//!   the last two (`kn_shell::beat`). A bench whose beat costs more than there is time for goes slower than real time, so
//!   the frame rate shows what it costs.
//! - **Panel** (F3): the bench's instruments; on bench 6 the air and water's own time over the last 120 frames against
//!   the scene's budget (§5.2), green within it and red past it, the physics' and the re-split's time, the sea's wave
//!   height and what the craft did.
//! - **Drawing:** every body from the shape the solver collides and weighs, one mesh and one material per shape and
//!   colour, shared; a bench's loose parts, a hull's own shell and the water around it from where the bench has them;
//!   the monster scenes' sea each frame, the ridge the aircraft fly over and the trucks' road with its ford and puddles.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress`, `kn-physics`,
//! `kn-math`, `kn-units` and, for the ocean's own amplitudes, `kn-water-surface`.

mod benches;
mod chart;
mod gpu;
mod gyro;
mod look;
mod panel;
mod plugin;
mod props;
mod readouts;
mod rig;
mod scenery;
mod sim;
mod windlass;

pub use benches::benches;
pub use plugin::AirWaterLabPlugin;
