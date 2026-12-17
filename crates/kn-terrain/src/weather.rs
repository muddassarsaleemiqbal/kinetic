//! The 1 Hz weather tick (`terrain.md` §3.6).

mod tick;

pub use tick::Weather;
pub(crate) use tick::weather_tick;
