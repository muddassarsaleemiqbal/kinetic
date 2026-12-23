//! The coupling of the traction crates to the multibody world (`tyres-tracks-rail.md` §4, §8.1; plan 1.14): each
//! contact's rows, set each step from what lies under it and the state its last step left, and read back after the
//! solve into that state.
//!
//! A tyre stands on its road through a compliant one-sided normal row, rolls and slides through two series rows
//! paired on its friction ellipse, and meets its rolling resistance and its brake about its axle
//! ([`tyre_rows`]). A crawler track stands on its stations' compliant normal rows and holds and slides through each
//! station's series rows, which drive its belt from its sprocket ([`track_rows`]). A rail wheelset presses its rails
//! through each wheel's Hertz normal and creeps on them through Polach's creep rows ([`rail_rows`]), and knuckle
//! couplers join vehicles through their
//! draft gear ([`coupler_rows`]); their air brakes act on their wheels and part
//! with their couplers ([`brake_rows`]). Every row acts
//! through the wheel's axle with the moment of its contact point about it, so a fast wheel's spin is not read and
//! splits no step (`tyres-tracks-rail.md` §4.2, K5).

pub mod brake_rows;
pub mod coupler_rows;
mod decks;
mod dig;
pub mod rail_rows;
pub mod suspension_rows;
pub mod track_rows;
pub mod tyre_rows;

pub use brake_rows::{
    BrakeLead, Controller, Hose, Lining, Magnet, MagnetSpec, Rigging, Rubbed, SCam, Shoe, Shoes, Stands,
};
pub use coupler_rows::{BufferStop, Buffered, Buffers, Coupler, Hitch};
pub use decks::{Decks, Laid, Over, Tread};
pub use rail_rows::{Axle, HotBox, Lubricator, Motored, PointMachine, Rails, Sander, SlipControl, Welded, Wheelset};
pub use suspension_rows::{
    Aired, Boxed, Felt, Parts, Rates, Rolled, Shock, Slung, Sprung, Steering, Supply, TieRod, Tired,
};
pub use track_rows::{
    Chain, Drum, End, Gear, GroundTrack, Guides, Held, Link, LinkTrack, Mount, Roller, Run, Track, Wearing, pin_drag,
};
pub use tyre_rows::{
    ASPHALT_MODULUS, ASPHALT_POISSON, Around, BrakeHeat, Clods, GroundTyre, Life, Plane, RimHeat, Road, RoadPoint,
    Soil, Tyre,
};
