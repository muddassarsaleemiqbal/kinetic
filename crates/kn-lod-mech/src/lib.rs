//! Mechanical level of detail (`docs/design/lod-mechanical.md`; plan 1.38): what a machine's bodies and joints become
//! when it is far away or stands still. [`Locker`] locks its joints while nothing moves them, so that a parked or
//! travelling machine is stepped as the few rigid parts it is, and hands each back the moment its load asks.

mod lock;

pub use lock::{LOCK_AFTER, LOCK_BELOW, LOCK_SHARE, Locker};
