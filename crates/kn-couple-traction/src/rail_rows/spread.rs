//! The rails under a wheelset pushed apart (`rail.md` §4.2).
//!
//! - **Where a rail lies:** half the edge's laid widening outward of its table's place, and its fastenings' set there
//!   on top. Each wheel is read on its own rail (`prepare.rs`), so a wheelset on spread track finds its flanges later
//!   and its treads further out.
//! - **How it gives:** a rail on fastenings stands in series with the contact. Pressed `N` at an angle `γ`, it moves
//!   `N sin γ / k` outward, `N sin² γ / k` along the contact's normal, so the contact's load at an approach `δ` is the
//!   `N` for which Hertz's approach and that together are `δ`, and the row takes both compliances. An edge with no
//!   fastenings holds its rails rigidly, as before.
//! - **How it is spread:** after the step the whole side force on the wheel is put on its rail's fastenings, an
//!   elastic–perfectly plastic spring (`kn_rail::derail::spread`), and what they gave is kept there
//!   ([`Wheelset::wear_track`]). Two wheels flanging their rails apart, or one flange held hard over by a curve,
//!   spread them more with every wheel that passes.
//! - **The fall:** with both rails' sets together past 35 mm (`kn_rail::derail::DROP`) the wheel off its flange drops
//!   inside its rail, and the wheelset is derailed.

use kn_math::DVec3;
use kn_rail::derail::{DROP, Fastening};
use kn_rail_network::{Network, Side};
use kn_units::{Meters, NewtonsPerMeter};
use libm::pow;

use super::joints::Dip;
use super::wheelset::{Rails, Wheelset};

/// Newton steps for a contact's load on a rail that gives. The approach is concave in the load, so from a load below
/// they rise to it without passing it; six leave less than a part in 10⁹.
const STEPS: u32 = 6;

/// The rails under a wheelset: how far each lies outward of its table's place (the left, on the inner side, then the
/// right), and how much further out one newton moves it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Laid {
    pub out: [f64; 2],
    pub gives: f64,
    /// How each sags at its joints (`joints.rs`).
    pub dips: [Dip; 2],
    /// Whether the fastenings have let the gauge go so wide that a wheel falls in.
    pub gone: bool,
}

impl Laid {
    /// The rails lying as `dips` has them as well (`joints.rs`): the left one's outside is the track's lateral side.
    pub(super) fn lying(self, dips: [Dip; 2]) -> Self {
        let ([left, right], [l, r]) = (self.out, dips);
        Self { out: [left + l.aside, right - r.aside], dips, ..self }
    }
}

impl Wheelset {
    /// The rails under its cursor.
    pub(super) fn laid(&self, rails: &Rails<'_>) -> Laid {
        let half = rails
            .network
            .edge(self.cursor.edge)
            .map_or(0.0, |e| 0.5 * (e.frame(self.cursor.station).gauge - e.gauge).value());
        let Some(bed) = rails.network.bed(self.cursor.edge) else { return Laid { out: [half; 2], ..Laid::default() } };
        let set = bed.set_at(self.cursor.station).map(Meters::value);
        let k = bed.stiffness.value();
        Laid {
            out: set.map(|s| half + s),
            gives: if k > 0.0 { 1.0 / k } else { 0.0 },
            dips: [Dip::default(); 2],
            gone: set.iter().sum::<f64>() >= DROP.value(),
        }
    }

    /// After [`Self::finish`]: leaves on the track what this wheelset did to it over the step. Its wheels' side forces
    /// spread the rails past what their fastenings hold, and a switch it ran through against its blades is damaged.
    pub fn wear_track(&mut self, network: &mut Network) {
        if let Some(switch) = self.forced.take() {
            network.damage(switch);
        }
        if self.derailed {
            return;
        }
        self.scrub(network);
        let station = self.cursor.station;
        let Some(lateral) = network.edge(self.cursor.edge).map(|e| DVec3::from(e.frame(station).lateral)) else {
            return;
        };
        let pushes = self.pushes();
        let Some(bed) = network.bed_mut(self.cursor.edge) else { return };
        let (stiffness, yield_load) = (bed.stiffness, bed.yield_load);
        for ((side, way), (push, set)) in
            [(Side::Inner, 1.0), (Side::Outer, -1.0)].into_iter().zip(pushes.into_iter().zip(bed.set_at(station)))
        {
            // The rail takes the wheel's push outward, the other way from the rail's on the wheel.
            let load = -way * push.dot(lateral);
            let mut fastening = Fastening { stiffness, yield_load, set };
            let _ = fastening.load(set + Meters::new(load / stiffness.value().max(1.0)));
            if fastening.set != set {
                bed.spread(station, side, fastening.set - set);
            }
        }
    }
}

/// The stiffness of a row that stops a wheel striking its rail with energy `brings` as deep as Hertz's contact stops it,
/// `reference` the load at Hertz's `scale`, already pressed on it with `load`, on a rail that moves `gives` per newton. The
/// contact's work from nothing to an approach is `2/5 N δ`, so the wheel goes in until that has grown by what it brings;
/// the row is the spring that starts at `load` and takes the same work over the same way. At the tangent of where it
/// was, a flange at speed would go a millimetre deep in one step and be thrown back in the next with meganewtons.
pub(super) fn struck((reference, scale): (f64, f64), (load, brings): (f64, f64), gives: f64) -> f64 {
    let from = scale * pow(load / reference, 2.0 / 3.0);
    let to = scale * pow(2.5 * (0.4 * load * from + brings) / (reference * scale), 0.4);
    let deeper = to - from;
    // Too light a blow to tell the spring from the tangent.
    if deeper < 1e-3 * from.max(1e-3 * scale) {
        return 0.0;
    }
    let stiffness = 2.0 * (brings - load * deeper) / (deeper * deeper);
    stiffness / (1.0 + gives * stiffness.max(0.0))
}

/// The load `N` at an approach of `approach`, `reference` the load at Hertz's `scale`, on a rail that moves `gives` per
/// newton along the contact's normal: with it the row's tangent stiffness, both compliances in series.
pub(super) fn load_at(approach: f64, (reference, scale): (f64, f64), gives: f64) -> (f64, NewtonsPerMeter) {
    let hertz = |delta: f64| reference * pow(delta / scale, 1.5);
    if gives <= 0.0 {
        let load = hertz(approach);
        return (load, NewtonsPerMeter::new(1.5 * load / approach));
    }
    let into = |load: f64| scale * pow(load / reference, 2.0 / 3.0);
    // A load neither compliance alone would need more than half the approach for.
    let mut load = hertz(0.5 * approach).min(0.5 * approach / gives);
    for _ in 0..STEPS {
        let delta = into(load);
        load += (approach - delta - gives * load) / (2.0 * delta / (3.0 * load) + gives);
    }
    (load, NewtonsPerMeter::new(1.0 / (2.0 * into(load) / (3.0 * load) + gives)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 700 kg wheel at 0.3 m/s brings 31.5 J: from clear of its rail Hertz's contact stops it at 0.18 mm, where
    /// `2/5 N δ` is that, and the row's spring at the same depth. Pressed already, it goes in less far for as much.
    #[test]
    fn a_struck_wheel_is_stopped_where_hertz_stops_it() {
        let (reference, scale) = (1.0e5, 7.0e-5);
        let brings = 0.5 * 700.0 * 0.3 * 0.3;
        let into = |k: f64, load: f64| (libm::sqrt(load * load + 2.0 * k * brings) - load) / k;
        let deep = |load: f64| {
            let k = struck((reference, scale), (load, brings), 0.0);
            let d = scale * pow(load / reference, 2.0 / 3.0) + into(k, load);
            (0.4 * reference * pow(d / scale, 1.5) * d, d)
        };
        let (work, clear) = deep(0.0);
        assert!((work / brings - 1.0).abs() < 1e-9, "{work} against {brings}");
        let held = 0.4 * 5.0e4 * scale * pow(0.5, 2.0 / 3.0);
        let (work, pressed) = deep(5.0e4);
        assert!((work / (brings + held) - 1.0).abs() < 1e-9 && pressed > clear);
        // Too light a blow to tell from the tangent, and a rail that gives is softer.
        assert!(struck((reference, scale), (5.0e4, 1e-9), 0.0) == 0.0);
        assert!(struck((reference, scale), (0.0, brings), 1e-9) < struck((reference, scale), (0.0, brings), 0.0));
    }
}
