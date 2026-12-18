//! The traction monster scenes (`tyres-tracks-rail.md` §6.1, plan 1.14), each timed frame by frame against §6.2's
//! budgets: the traction's own share (the wheel, shoe and coupler rows and the brakes' rigging) and the whole
//! simulation.
//!
//! - **C2**, its dozer ([`dozer`]): T3's 40 t dozer pushing its heap, standing and driving on its own tracks on the
//!   terrain's ground, steered by its tracks' speeds. The excavator is to come.
//! - **C3**, a freight train through a yard ladder ([`train`]): two six-axle locomotives and forty four-axle wagons
//!   on bogies, coupled by AAR knuckles, their brake pipe charged, running at 60 km/h through six turnouts and onto a
//!   1.5 % grade, where the pipe is vented and the train stops on its air brakes and holds.

pub mod dozer;
pub mod train;
