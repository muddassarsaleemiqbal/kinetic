//! The traction monster scenes (`tyres-tracks-rail.md` §6.1, plan 1.14), each timed frame by frame against §6.2's
//! budgets: the traction's own share (the wheel, shoe and coupler rows and the brakes' rigging) and the whole
//! simulation.
//!
//! - **C1** ([`mixed`]): T2's field laid in bands of asphalt with raised crossings, gravel, mud and snow, and its
//!   hundred vehicles now 4×4 pickups on their own sprung arms, steered knuckles, tyres and brakes, stopping once a
//!   lap.
//! - **C2** ([`c2`]): its dozer ([`dozer`]), T3's 40 t dozer pushing its heap, standing and driving on its own tracks
//!   on the terrain's ground, steered by its tracks' speeds; and its excavator ([`excavator`]), a 20 t crawler
//!   digging T1's trench from its own tracks, the arm's loads carried into its hull. Both ride on [`crawler`]'s
//!   undercarriage.
//! - An articulated [`hauler`] of the 25 t class on six 23.5R25s, for the construction site of the level-of-detail
//!   scenes (`crate::lod`).
//! - **C4** ([`plough`]): T4's four tractors and their six-furrow ploughs, each driven on its own four tyres on the
//!   field's loam, steered through its front knuckles.
//! - **C3**, a freight train through a yard ladder ([`train`]): two six-axle locomotives and forty four-axle wagons
//!   on bogies, coupled by AAR knuckles, their brake pipe charged, running at 60 km/h through six turnouts and onto a
//!   1.5 % grade, where the pipe is vented and the train stops on its air brakes and holds.
//!
//! Beside them stand the traction lab's benches ([`bench`], §8.2).

pub mod air;
pub mod bench;
pub mod c2;
pub mod crawler;
pub mod dozer;
pub mod excavator;
pub(crate) mod hauler;
pub mod mixed;
pub mod plough;
pub mod rolling;
pub mod train;
