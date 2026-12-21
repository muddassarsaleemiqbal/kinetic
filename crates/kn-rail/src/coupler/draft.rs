//! A preloaded friction spring.

use kn_units::{Meters, MetersPerSecond, Newtons};

/// A friction spring: a buffer, or a draft gear.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Draft {
    /// The force at the start of its stroke.
    pub preload: Newtons,
    /// The force at its solid stop.
    pub solid: Newtons,
    /// Its stroke.
    pub stroke: Meters,
    /// The share of the closing force it gives back while opening: 0.35 for EN 15551 buffers, 0.30 for AAR draft gear.
    pub returned: f64,
}

/// Whether a spring was last closing or opening.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stroke {
    opening: bool,
}

impl Draft {
    /// The spring's force at closure `closed` moving at `rate` (positive closing); none when open, and the solid force
    /// at and past its stroke, where the solver's solid-stop row takes over.
    pub fn force(&self, stroke: &mut Stroke, closed: Meters, rate: MetersPerSecond) -> Newtons {
        let (u, s) = (closed.value(), self.stroke.value());
        if u.is_nan() || u <= 0.0 || s.is_nan() || s <= 0.0 {
            return Newtons::new(0.0);
        }
        // At rest it keeps the curve it was last on.
        if rate.value() > 0.0 {
            stroke.opening = false;
        } else if rate.value() < 0.0 {
            stroke.opening = true;
        }
        let (p, top) = (self.preload.value(), self.solid.value());
        let closing = p + (top - p) * (u / s).min(1.0);
        Newtons::new(if stroke.opening { self.returned * closing } else { closing })
    }
}
