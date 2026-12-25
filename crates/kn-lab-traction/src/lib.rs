//! The traction lab (`--lab traction`, `tyres-tracks-rail.md` §8.2; plan 1.14): what tyres, tracks and rail wheels do
//! on their ground, in the game, to watch it and to time it.
//!
//! - **Bench 1, the flat-track tyre rig** (`1`, where the lab opens): one loaded wheel on a moving belt, swept slowly
//!   through slip. `Tab` the next tyre (a sedan's, a truck's, a tractor's), `G` the next ground (dry, 2 mm of water, a
//!   50 mm kerb, mud), `T` the next sweep (slip angle, slip ratio, both, rolling free), `[` and `]` the belt's speed,
//!   `-` and `=` air out and in, `P` a nail, `L` the tread worn to its legal limit or new again. On the belt stand the
//!   friction ellipse and the force in it, a metre of arrow for the wheel's whole load.
//! - **Bench 2, the vehicles** (`2`): `Tab` the next, a sedan, a sports coupe, a pickup or a loaded truck; `T` the next
//!   test, ISO 3888's lane change between its cones (`[` `]` its speed), ISO 4138's 50 m circle ever faster, a full
//!   stop (`G` on a wet road, `L` on worn treads, `P` with ABS or locked), a 20° slope to stand on, and free driving on
//!   the arrow keys (`B` backs), its wheel straightening itself when they are let go. A test that is over starts again by itself.
//! - **Bench 3, the crawlers** (`3`): `Tab` a 20 t excavator's undercarriage, a 40 t bulldozer's or a 16 t
//!   tractor's on rubber belts, `G` its ground,
//!   firm loam, ground wet to mud or a 25° clay hillside, `T` its move, straight on, a turn or a turn on the spot. `P`
//!   opens and shuts its outer track's grease valve and `L` pumps both up and puts a thrown track back. Its road wheels'
//!   shoes are coloured by their load, blue to red, with a bar over each as tall; the top run hangs by its own sag. On
//!   the hillside a set track stays on through the turn, and a slack one comes off its idler. In mud the tractor's
//!   belts slip on their drums, and `-` cuts a quarter of its outer belt's cords: with three quarters gone it snaps.
//! - **Bench 4, the tractor** (`4`): `Tab` its next work, a drawbar test as OECD Code 2 runs it on concrete and on
//!   loam, the pull behind it growing until its wheels spin, and a strip ploughed with six furrows; `-` lets its tyres
//!   down to 0.8 bar and `=` pumps them to 1.6. A test that has spun out starts again, its pull at 15 % slip kept. After
//!   them a sprayer whose 24 m boom hangs as a pendulum, bends and whips: `G` ruts, a bank or level ground ahead of it,
//!   `L` its boom pinned to it or hanging, `P` a post that folds its right tip, `H` its nozzles, `T` stop or drive.
//! - **Bench 5, the railway** (`5`): `Tab` the next station. A lone wheelset swaying on its cones at Klingel's
//!   wavelength, `[` `]` its speed and `L` its treads worn or new; a locomotive and four wagons through 600 m of
//!   crushed leaves, `[` `]` the driver's notch and `G` the sand; a wagon's leading wheelset round a 150 m curve,
//!   `[` `]` the push on it and `G` the grease on its flange, up to Nadal's limit and off the rails; and a wagon
//!   through a 1:9 turnout, `T` its blades thrown, under it too. A run that is over starts again by itself.
//! - **Bench 6, the monster preview** (`6`): `Tab` the next scene, C2 (the dozer pushing and the excavator digging, on
//!   their own tracks), C3 (the freight train through its yard ladder and onto its grade) and C4 (the tractors
//!   ploughing); `[` and `]` its size, 1 to 8 times, or 4 to 40 wagons; `H` runs its determinism check, its hash after
//!   half a second on one thread and on the pool's (the frame waits for it). C1, the hundred pickups, is timed by `kn-stress` alone.
//! - **Bench 7, the corner** (`7`): a pickup's front wheel on its own links, on a rig. `T` the next push on it, `Tab` its bushes, `[` `]` its
//!   tie rod's end lower or higher, `G` its upper arm tilted or level, `L` its ball joints dry.
//! - **Bench 8, the tipper** (`8`): parked across a slope with 10 t on, its body going up. `[` `]` the slope, `Tab` clay that sticks or
//!   sand that runs.
//! - **Bench 9, the haul road** (`9`): a laden articulated hauler down a hill of one in ten. `G` its retarder on or off, `[` `]` the speed its
//!   driver holds, `P` its parking brake, `H` its engine's key, `Tab` its axles' oil cold or as warm as a day's work has it, `=` and `-` its
//!   body up and down (the same key again holds it), `L` the next load, `T` its steering pump's coupling sheared or mended. On its brakes alone
//!   their oil heats until the cab warns. It starts again at the hill's foot.
//! - `F` carries the camera with the scene's first machine or lets it go, `R` builds the bench again. The camera flies
//!   as in the other labs.
//! - **Stepping:** the world goes on in beats of a sixtieth of a second, four 240 Hz steps, in full, and is drawn between
//!   the last two (`kn_shell::beat`). A bench whose beat costs more than there is time for goes slower than real time, so
//!   the frame rate shows what it costs. The rig of bench 1 answers a beat at a time, at steady slip.
//! - **Panel** (F3): on benches 2 to 5 each station's figures beside the hand formula's; on bench 1 the slip, the forces and the moment, the trail, the peak grip, the pressure, the three
//!   temperatures, the tread and what the ground does; on bench 6 the traction's average and worst frame over the last
//!   120 frames against the scene's budget (§6.2), green within it and red past it, the whole simulation's, what the
//!   scene's machines are doing and the last determinism check. The train is measured against its budget at the forty
//!   wagons the budget is for.
//! - **Drawing:** a scene's bodies from the shapes the solver collides and weighs, its ground from the terrain's own
//!   surface, made again every half second, and its rails along the network's own centrelines.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress`, `kn-physics` and, for
//! what it draws, the terrain's and the rail network's crates; the lab's logic is in plain, tested functions (`sim`,
//! `panel`, `props`).

mod benches;
mod cars;
mod ground;
mod haul;
mod look;
mod palette;
mod panel;
mod plugin;
mod props;
mod rails;
mod sim;
mod yard;

pub use benches::benches;
pub use plugin::TractionLabPlugin;
