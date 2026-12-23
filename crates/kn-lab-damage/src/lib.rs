//! The damage lab (`--lab damage`, `damage-wear.md` §8.2; plan 1.29): the damage-and-wear benches and monster scenes in
//! the game, to watch them and to time them. Its seven benches are picked with `1` to `7`.
//!
//! - **Bench 1, the testing machine** (`1`): `Tab` the next station, a cantilever bent past its plastic hinge and let
//!   go, a column pressed until it buckles, a bolted lap joint slipping and shearing off, a fillet weld pulled apart, a
//!   lattice jib pulled down until its laces buckle and it folds, a
//!   door's skin struck by a ball, twice as hard each time, that lies in each dent until one tears it, two steel beams pushed
//!   down of which the one nothing holds sideways rolls over, and three aluminium tubes, two of them welded,
//!   three crates on a deck that tips, two of them strapped, lifting gear pulled until it gives,
//!   ropes that part and whip back, nuts that gall and twist off, and arms of steel, iron and concrete that bend or snap.
//! - **Bench 2, the crash rig** (`2`): a 1500 kg car with its crush zones, glass, radiator, starter cable and bonnet
//!   driven unbraked into a rigid wall; `[` and `]` its speed, 15 to 90 km/h, and it is driven in again. `Tab`, a crash sled
//!   with somebody in it, their belt (`B`) and airbag (`G`) as asked, beside somebody with neither, both behind a steering wheel on a column that folds, a solid one or
//!   none (`C`). `Tab` again, what comes after:
//!   the car with its diesel running on, which boils dry past a holed radiator, dies past a cut fuel line and, driven hard
//!   before (`L`), sets its own oil and diesel alight; `Q` its key, `O` its turbocharger's oil line loose, `F` foam, `T` time eight times as fast.
//! - **Bench 3, the fatigue rig** (`3`): an excavator boom's weld toe cycled at a hundred times its duty, and three
//!   steel plates on the coast, painted, chipped and galvanised; `T` skips a year for both.
//! - **Bench 4, the workshop bay** (`4`): `Tab` the next stand, a brake dyno, a disc and two drum brakes on one hill, a filter feeding a bearing, a hose in hot
//!   oil, a motor winding under an insulation tester and a blower's loom behind the wrong fuse (`B` a rag in it, `P` the next fuse), each run faster than real time; `Q` the quick service, `B` stands
//!   the brake in water, `P` fits it with the next kind of pads, `N` leaves it a night in the rain.
//! - **Bench 5, the fire bay** (`5`): a diesel pool under a loaded steel portal frame in a closed room. `L` lights it,
//!   `P` held sprays powder, `C` floods the room with CO₂, `F` covers the pool with foam (`C` and `F` again stop), `G` has the frame of aluminium or of steel. `Tab`, the fire yard, a lorry over a
//!   leaking diesel or petrol line (`P`), a chafed battery lead (`C`), water in a jet or a fog (`W`); `Tab` again, a meadow of dry grass with a pickup in it, a track and a road across it: `L` lights it, `W` drops a live wire into it and `V` one on a line that cuts out fast, `E`
//!   leaves the pickup's engine idling, `[` `]` turn the wind down and up, `F`
//!   soaks a strip, `H` has a damp day or a dry one, `T` plants spruces along the road.
//! - **Bench 6, the monster preview** (`6`, where the lab opens): `Tab` the next scene (DW1 the collapse, DW2 the
//!   pile-up, DW3 the crane yard, DW4 the fleet, DW5 the fires, DW6 all at once); `[` and `]` halve and double its
//!   scale, 1 to 8 times; `T` skips thirty days of calendar time for its wear and fatigue, `Y` a year; `H` runs the
//!   scene's determinism check, its hash after two seconds on one thread and on ten (the frame waits for it).
//! - **Bench 7, the worn yard** (`7`): three pairs side by side, a sound part and a worn one at the same work: two rams
//!   holding two tonnes each, two flywheels running down on their bearings, two bars out over the coast; `T` skips a
//!   year, `Q` fits new parts. `Tab`, a mobile crane on its outriggers worked by its levers (the arrows, `[` `]`, `-` `=`, held): its
//!   limiter works its load chart out as it goes and stops it past that, unless `L` turns its key, and then it goes over; `V` the wind,
//!   `P` a block of steel on the hook, a wall panel or a lifting magnet over three plates, which `O` switches. `Tab` again, a forklift with a crate on its forks (the arrows drive it, `[` `]` tilt its mast,
//!   `-` `=` lift, `B` brakes, all held): its load slides off if it brakes with its forks level, and too much of one lifts its back wheels; `P` another load. `Tab` again, a telehandler (the arrows its boom,
//!   `[` `]` its forks, `G` `H` its feet, `B` `N` its frame, all held): its limiter stops it short of going over, unless `L` turns its key; `C` cuts its boom's chains, `V` bursts its forks' slave hose, `P` another load or a slope. `Tab` again,
//!   a food tanker's barrel: `P` its pump, `V` a bag over its vent, `L` a vacuum valve, `K` a dent, `T` steams it out and `H` hoses it down; more pressure outside than it holds and it falls in. `Tab` again,
//!   a roller shutter: the up and down arrows work it, `H` by hand or its motor, `P` puts something under it, `L` the switch in its edge, `C` its catch, `K` breaks a spring, `T` half a year, `V` the wind, `Q` mends it. `Tab` again, an air hose that
//!   comes apart at its claws and whips: `B` works the breaker, `V` the compressor's valve, `H` lays turns in the hose, `P` pins the claws, `K` knocks them round, `L` an air fuse, `G` a sling, `Q` lays it anew. `Tab` again, a truck
//!   that knocks a power pole down: the up and down arrows walk a person to its wire and back, `P` has them shuffle, `V` the truck's speed, `G` the ground, `H` the wires new or rusted, `Q` once more.
//! - `X` steps through the lenses, on every bench: the bodies painted by the stress in what joins them, by how tired they are, by their faults, or as they are; and what the pointer is on is read out
//!   beside it, its weight, its worst joint's stress and load, the life it has used and what is wrong with it.
//! - `R` builds the bench again. The camera flies as in the other labs.
//! - **Stepping:** the world goes on in beats of a sixtieth of a second, four 240 Hz steps, in full, and is drawn between
//!   the last two (`kn_shell::beat`). A bench whose beat costs more than there is time for goes slower than real time, so
//!   the frame rate shows what it costs.
//! - **Panel** (F3): on bench 1 the station's load and response and its state; on bench 2 the car's speed, how far its
//!   front folded and the work it took, the radiator, the fuse, the glass and the bonnet's dent, or its engine, its
//!   leaks and its fire; on bench 3 the weld
//!   toe's Miner sum and crack and the plates' loss; on bench 4 the stand's instruments; on bench 5 the fire's heat
//!   release, the room's oxygen, the hottest steel and the share of its strength it keeps, the welds broken and the
//!   block's drop; on bench 6 the damage and wear crates' average and worst frame over the last 120 frames against the
//!   scene's budget (`damage-wear.md` §5.2), green within it and red past it, the physics' and the networks' share,
//!   what has happened in the scene and the last determinism check; on bench 7 how far each ram stands out and its
//!   pressure, each wheel's speed and its bearing's life, and each bar's side and the share of its strength in use.
//! - **Drawing:** every body from the shape the solver collides and weighs, one mesh and one material per shape and
//!   colour, shared, so Bevy draws each kind instanced; a body taken out of the world (a blasted or buckled column) is
//!   hidden, and a dented one is drawn from its skin.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress`, `kn-physics`,
//! `kn-math` and, for the states it reads, `kn-impact`, `kn-structure` and `kn-fatigue`.

mod barrel;
mod benches;
mod crane;
mod forklift;
mod lens;
mod look;
mod meadow;
mod panel;
mod plugin;
mod pole;
mod shutter;
mod sim;
mod telehandler;
mod whip;
mod works;

pub use benches::benches;
pub use plugin::DamageLabPlugin;
