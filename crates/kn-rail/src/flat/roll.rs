//! A wheel rolling over its flat.
//!
//! On a flat of half angle `h` the wheel stands on whichever end of the chord is nearer its lowest point, so with the
//! flat's middle `θ` from straight down its axle sinks by `r (1 − cos(h − |θ|))`: the parabola `x²/(2r)` down to the
//! flat's middle and its mirror image up again, which is the fresh flat's track of Newton and Clark (1979) and of Wu
//! and Thompson (*J. Sound Vib.* 251(1), 2002). It bears `r sin(h − |θ|)` behind the axle until the middle passes
//! under it and as far ahead after, so what it gives up in height it gives up in turning.
//!
//! - **Over a step** the wheel turns through part of the flat or all of it, so the contact takes the mean of both over
//!   the angle it sweeps, each a closed integral. The wheel pressed on that mean is given the step's share of its fall
//!   and its rise; the blow itself is over in a millisecond, far inside a step.
//! - **The blow:** at the middle the axle's fall `V h` turns to a rise `V h`, a change of `V L / r`. Past the speed
//!   `V_c = √(a r)`, with `a` what drives the wheel down (its load over its own mass), the wheel can no longer follow
//!   the flat and flies over it: it falls `a t² / 2`, meets the far end's circle after `t = L / (V + V_c)`, and strikes
//!   at `V_c L / r` whatever its speed (Vér, Ventres and Myles, *J. Sound Vib.* 46(3), 1976).

use kn_units::{Meters, MetersPerSecond, MetersPerSecondSquared, Radians};
use libm::{asin, cos, sin, sqrt};

use super::Flat;

/// Where a wheel stands on its flat, meaned over what a step sweeps.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stand {
    /// How far the axle sinks.
    pub sink: Meters,
    /// How far along the wheel's rolling plane it bears from under the axle, towards the side the flat's angle is
    /// measured to.
    pub lead: Meters,
}

impl Flat {
    /// Half the angle the flat spans at the wheel's centre.
    pub(super) fn half_angle(&self) -> f64 {
        let (r, l) = (self.radius.value(), self.chord.value());
        if r.is_nan() || r <= 0.0 { 0.0 } else { asin((0.5 * l / r).clamp(0.0, 1.0)) }
    }

    /// The integrals of the sink and of the lead from the flat's middle to `t`.
    fn swept(&self, t: f64) -> (f64, f64) {
        let (r, h) = (self.radius.value(), self.half_angle());
        let x = t.abs().min(h);
        let sink = r * (x - (sin(h) - sin(h - x)));
        // The lead is odd about the middle, so its integral is even.
        (sink.copysign(t), -r * (cos(h - x) - cos(h)))
    }

    /// Where the wheel stands as the flat's middle turns from `from` to `to` past straight down.
    #[must_use]
    pub fn stand(&self, from: Radians, to: Radians) -> Stand {
        let (a, b) = (from.value().min(to.value()), from.value().max(to.value()));
        let span = b - a;
        if span.is_nan() || span <= 0.0 {
            return Stand::default();
        }
        let ((sink_a, lead_a), (sink_b, lead_b)) = (self.swept(a), self.swept(b));
        Stand { sink: Meters::new((sink_b - sink_a) / span), lead: Meters::new((lead_b - lead_a) / span) }
    }

    /// The speed the wheel strikes its rail with as it rolls over the flat at `speed`, pressed down at `pressed`.
    #[must_use]
    pub fn blow(&self, speed: MetersPerSecond, pressed: MetersPerSecondSquared) -> MetersPerSecond {
        let r = self.radius.value();
        if r.is_nan() || r <= 0.0 {
            return MetersPerSecond::new(0.0);
        }
        let flies = sqrt((pressed.value() * r).max(0.0));
        MetersPerSecond::new(speed.value().abs().min(flies) * self.chord.value() / r)
    }
}
