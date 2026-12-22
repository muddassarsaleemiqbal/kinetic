//! An aircraft's trailing wake (`air-water.md` §5.1, the "trailing vortex wake buffer"): the two tip vortices it
//! sheds as straight Burnham–Hallock segments ([`kn_atmo::wake::VortexSegment`]) every quarter second, each drifting
//! with the wind and sinking at the pair's own descent speed `Γ / (2π b_eff)`, decaying as fast as the air's turbulence
//! has it ([`kn_atmo::wake::decay_time`]) and dropped after [`LIFE`]. Another aircraft's wings read them through the aero body's field, which is what makes an encounter.

use kn_atmo::wake::{VortexSegment, core_radius, decay_time, effective_span, initial_circulation, sink_speed};
use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Seconds};

/// How often a pair of segments is shed, s.
pub const SHED: f64 = 0.25;
/// How long a segment is kept, s.
const LIFE: f64 = 40.0;

/// What a wake is shed from: the wing's lift and span and the air's density, speed past it and wind.
#[derive(Clone, Copy, Debug)]
pub struct Shedding {
    /// The lift the wing carries.
    pub lift: Newtons,
    /// The wing's span.
    pub span: Meters,
    /// The air's density.
    pub density: KilogramsPerCubicMeter,
    /// The airspeed.
    pub speed: MetersPerSecond,
    /// The wind the wake drifts in, world axes, m/s.
    pub wind: DVec3,
    /// The turbulence's dissipation there, m²/s³.
    pub dissipation: f64,
}

/// One aircraft's wake.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Wake {
    /// Each segment and the velocity it drifts at (wind and sink), world axes.
    segments: Vec<(VortexSegment, DVec3)>,
    /// Where the tip vortices left the wing at the last shedding: port, starboard.
    tips: Option<[DVec3; 2]>,
}

impl Wake {
    /// How many segments it holds.
    #[must_use]
    pub fn len(&self) -> usize {
        self.segments.len()
    }

    /// Whether it holds none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.segments.is_empty()
    }

    /// Sheds the pair of segments from the last tips to `tips` (port, starboard) at `now`, and drops the old ones.
    pub fn shed(&mut self, now: f64, tips: [DVec3; 2], from: &Shedding) {
        if let Some([port, starboard]) = self.tips {
            let gamma = initial_circulation(from.lift, from.density, from.speed, from.span);
            let core = core_radius(from.span);
            let drift = from.wind - DVec3::Y * sink_speed(gamma, from.span).value();
            let segment = |a: DVec3, b: DVec3| VortexSegment {
                from: a,
                to: b,
                circulation: gamma,
                core,
                born: Seconds::new(now),
                decay: decay_time(gamma, from.span, from.dissipation),
            };
            // Lift up: the port vortex turns forward along the flight (from old to new), the starboard one aft.
            self.segments.push((segment(port, tips[0]), drift));
            self.segments.push((segment(tips[1], starboard), drift));
        }
        self.tips = Some(tips);
        self.segments.retain(|(s, _)| now - s.born.value() <= LIFE);
    }

    /// Lays the wake an aircraft flying straight at `ground_velocity` would have left in the `history` seconds
    /// before `now`, ending at its tips `tips`.
    pub fn seed(&mut self, now: f64, tips: [DVec3; 2], ground_velocity: DVec3, history: f64, from: &Shedding) {
        let mut age = (history / SHED).floor() * SHED;
        while age > 0.0 {
            let back = ground_velocity * age;
            self.shed(now - age, [tips[0] - back, tips[1] - back], from);
            age -= SHED;
        }
        self.shed(now, tips, from);
    }

    /// The segments that have drifted to within `radius` of `centre` by `now`, moved to where they are.
    pub fn near(&self, centre: DVec3, radius: f64, now: f64, into: &mut Vec<VortexSegment>) {
        for (s, drift) in &self.segments {
            let moved = *drift * (now - s.born.value());
            let (from, to) = (s.from + moved, s.to + moved);
            let reach = radius + (to - from).length();
            if (from - centre).length_squared() <= reach * reach {
                into.push(VortexSegment { from, to, ..*s });
            }
        }
    }
}

/// The tip vortices' places for a wing of `span` centred at `centre` with its starboard along `starboard` (unit).
#[must_use]
pub fn tips(centre: DVec3, starboard: DVec3, span: Meters) -> [DVec3; 2] {
    let half = starboard * (effective_span(span).value() / 2.0);
    [centre - half, centre + half]
}

/// The velocity `segments` induce at `point` at `now`.
#[must_use]
pub fn induced(segments: &[VortexSegment], point: DVec3, now: f64) -> DVec3 {
    segments.iter().map(|s| s.velocity_at(point, Seconds::new(now))).sum()
}
