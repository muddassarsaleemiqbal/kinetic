//! The kinetic battery model (Manwell & McGowan, "Lead acid battery storage model for hybrid energy systems", *Solar
//! Energy* 50(5), 1993): a lead-acid cell's charge in two wells, the available charge at the plates (a share `c`)
//! and the bound charge in the bulk acid (`1 − c`), joined by a conductance `k`. A high current empties the available
//! well before the bound charge can follow; at rest the bound charge flows back and the voltage recovers.
//!
//! Over a step of constant current the two wells move exactly (Manwell & McGowan's closed form, eq. 6 and 7), so the
//! step length changes nothing:
//!
//! ```text
//! q1 ← q1 e + (q0 k' c − I)(1 − e)/k' − I c (k'Δt − 1 + e)/k'
//! q2 ← q2 e + q0 (1 − c)(1 − e) − I (1 − c)(k'Δt − 1 + e)/k',      e = exp(−k'Δt),  q0 = q1 + q2
//! ```
//!
//! **Peukert at constant current.** With one `k'` the model cannot follow Peukert's law: fitted to a 100 Ah, `k` =
//! 1.20 battery from C/20 to C/1 its runtime is off by up to 3.5 % (`docs/decisions.md` §182). Peukert's law is
//! what a battery's rating states (Doerffel & Sharkh, *J. Power Sources* 155(2), 2006), so `k'` is a function of the
//! current, tabulated when the battery is made so that each constant current from the 20-hour rate to 600 times it
//! runs exactly Peukert's time: `t = H (I_ref / I)^k`. A varying current keeps the wells' exchange, so a rest still
//! gives charge back.

/// Currents in the table, log-spaced from the 20-hour rate.
const RATES: usize = 25;

/// The span of the table, as `ln(I_max / I_ref)`: 600 times the 20-hour rate (30 C).
const SPAN: f64 = 6.396_929_655_216_146;

/// One step of the table in `ln I`.
const DELTA: f64 = SPAN / 24.0;

/// How far below empty a counted cell may be driven, a share of its capacity: its voltage falls to zero over it
/// (`Cell::open_circuit`).
pub const OVER_DISCHARGE: f64 = 0.05;

/// The level below which the open-circuit voltage falls into its knee, and how far it falls, V.
const KNEE: f64 = 0.05;
const KNEE_DEPTH: f64 = 0.35;

/// What an empty available well adds to a cell's resistance, against its fresh one.
const THIN: f64 = 1.5;

/// A lead-acid cell's two wells: their parameters and the table of their exchange rate against current.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Kibam {
    /// The available well's share of the charge.
    pub(crate) c: f64,
    /// The full charge of both wells against the rated capacity.
    pub(crate) ratio: f64,
    /// The rated discharge time, s (20 h for a C20 rating).
    pub(crate) hours: f64,
    /// `k'` (1/s) at currents `I_ref e^(j Δ)`.
    rates: [f64; RATES],
    /// The share of the full charge usable at temperature, as `(°C, share)` rising in temperature.
    pub(crate) cold: Vec<(f64, f64)>,
}

/// `v[k]`, or zero out of range.
fn at(v: &[f64; RATES], k: usize) -> f64 {
    v.get(k).copied().unwrap_or(0.0)
}

/// `k` as a number.
fn real(k: usize) -> f64 {
    f64::from(u32::try_from(k).unwrap_or(0))
}

/// The available well's charge after `t` seconds of current `i` from full, in units of the full charge.
fn available(c: f64, k: f64, i: f64, t: f64) -> f64 {
    let e = kn_math::det::exp(-k * t);
    c * e + (k * c - i) * (1.0 - e) / k - i * c * (k * t - 1.0 + e) / k
}

/// How long a constant current `i` (units of the full charge a second) runs from full before the available well is
/// empty, s: the root of [`available`], by bisection (it falls monotonically to below zero by `1/i`).
fn runtime(c: f64, k: f64, i: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, 1.0 / i);
    for _ in 0..64 {
        let mid = 0.5 * (lo + hi);
        if available(c, k, i, mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

impl Kibam {
    /// The wells of a cell rated for `hours` seconds at its 20-hour current with Peukert exponent `peukert`, its
    /// available share `c` and its full charge `ratio` times its rating, usable in the cold as `cold` says. Above the
    /// current where `c · ratio` reaches Peukert's capacity, the table holds its last rate and the battery outlasts
    /// Peukert's time. `None` if the parameters are out of range or the 20-hour rate itself cannot be met.
    #[must_use]
    pub fn fit(c: f64, ratio: f64, hours: f64, peukert: f64, cold: Vec<(f64, f64)>) -> Option<Self> {
        if !(c > 0.0 && c < 1.0 && ratio > 1.0 && hours > 0.0 && peukert >= 1.0) {
            return None;
        }
        let mut rates = [0.0; RATES];
        let mut last = None;
        for (j, slot) in rates.iter_mut().enumerate() {
            // In units of the full charge: the rated current is 1 / (hours · ratio) a second.
            let x = kn_math::det::exp(DELTA * real(j));
            let i = x / (hours * ratio);
            let want = hours * kn_math::det::pow(1.0 / x, peukert);
            // Past the current where the available well alone outlasts Peukert's time, `k'` holds its last value.
            if !(runtime(c, 1e3, i) > want && runtime(c, 1e-12, i) < want) {
                *slot = last?;
                continue;
            }
            let (mut lo, mut hi) = (kn_math::det::ln(1e-12), kn_math::det::ln(1e3));
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if runtime(c, kn_math::det::exp(mid), i) < want {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            *slot = kn_math::det::exp(0.5 * (lo + hi));
            last = Some(*slot);
        }
        Some(Self { c, ratio, hours, rates, cold })
    }

    /// `k'` (1/s) at a current of `rate` times the rated capacity a second, interpolated in `ln I`; held at the
    /// table's ends (at rest, the 20-hour rate's).
    #[must_use]
    pub fn rate(&self, rate: f64) -> f64 {
        let x = rate.abs() * self.hours;
        if x <= 1.0 {
            return at(&self.rates, 0);
        }
        let s = kn_math::det::ln(x) / DELTA;
        let mut j = 0;
        while j + 2 < RATES && real(j + 1) <= s {
            j += 1;
        }
        let f = kn_math::det::clamp(s - real(j), 0.0, 1.0);
        let (a, b) = (kn_math::det::ln(at(&self.rates, j)), kn_math::det::ln(at(&self.rates, j + 1)));
        kn_math::det::exp(a + f * (b - a))
    }

    /// The share of the full charge usable at `t` (K): 1 when warm, less in the cold.
    #[must_use]
    pub fn usable(&self, t: f64) -> f64 {
        let c = t - 273.15;
        let mut last: Option<(f64, f64)> = None;
        for &(tc, share) in &self.cold {
            if c <= tc {
                return last.map_or(share, |(t0, s0)| s0 + (share - s0) * (c - t0) / (tc - t0));
            }
            last = Some((tc, share));
        }
        last.map_or(1.0, |(_, s)| s)
    }
}

/// A cell's charge: two wells for lead-acid, as fractions of their full charge; or the counted state of charge in
/// the first alone.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wells {
    pub(crate) available: f64,
    pub(crate) bound: f64,
}

impl Wells {
    /// Full.
    #[must_use]
    pub fn full(kibam: Option<&Kibam>) -> Self {
        Self::at(kibam, 1.0)
    }

    /// At rest with state of charge `z`.
    #[must_use]
    pub fn at(kibam: Option<&Kibam>, z: f64) -> Self {
        kibam.map_or(Self { available: z, bound: 0.0 }, |k| Self { available: k.c * z, bound: (1.0 - k.c) * z })
    }

    /// The state of charge: both wells (below zero for a counted cell driven past empty).
    #[must_use]
    pub fn total(&self) -> f64 {
        self.available + self.bound
    }

    /// The available well's charge against its full charge: what the acid at the plates, and so the open-circuit
    /// voltage, reads.
    #[must_use]
    pub fn plates(&self, kibam: &Kibam) -> f64 {
        self.available / kibam.c
    }

    /// How far the open-circuit voltage falls, V, as the available well nears the floor the cold leaves: a knee over
    /// the last 5 % of its level, to 0.35 V at the floor (`machines-storage.md` §6.3; the depth is an estimate that
    /// takes a cell from 1.94 V to about 1.6 V).
    #[must_use]
    pub fn knee(&self, kibam: &Kibam, t: f64) -> f64 {
        let level = self.level(kibam, t);
        if level >= KNEE {
            return 0.0;
        }
        let s = 1.0 - kn_math::det::max(level, 0.0) / KNEE;
        KNEE_DEPTH * s * s
    }

    /// How many times its fresh resistance a cell has with its available well this empty: the acid in its plates' pores carries the
    /// current, and carries it worse the less of it is left. `1 + 1.5 u⁴` of the share `u` used up is fitted to a maker's table of
    /// currents and times (CSB GPL121000), where it decides when a heavy current reaches its cut-off. The cold slows what is left and
    /// is the resistance's own business; it uses up none.
    #[must_use]
    pub fn thin(&self, kibam: &Kibam) -> f64 {
        let used = 1.0 - kn_math::det::clamp(self.plates(kibam), 0.0, 1.0);
        1.0 + THIN * used * used * used * used
    }

    /// The available well's level above the floor the cold leaves (0 at the floor, 1 full).
    #[must_use]
    pub fn level(&self, kibam: &Kibam, t: f64) -> f64 {
        let usable = kn_math::det::max(kibam.usable(t), 1e-6);
        (self.available / kibam.c - (1.0 - usable)) / usable
    }

    /// Moves the charge over `dt` seconds: `drain` (fractions of the cell's capacity a second, discharge positive,
    /// self-discharge in it) at a terminal current of `rate` times the rated capacity a second.
    pub fn advance(&mut self, kibam: Option<&Kibam>, drain: f64, rate: f64, dt: f64) {
        let Some(k) = kibam else {
            self.available = kn_math::det::clamp(self.available - drain * dt, -OVER_DISCHARGE, 1.0);
            return;
        };
        let i = drain / k.ratio;
        let kp = k.rate(rate);
        let q0 = self.total();
        let e = kn_math::det::exp(-kp * dt);
        let ramp = (kp * dt - 1.0 + e) / kp;
        let q1 = self.available * e + (q0 * kp * k.c - i) * (1.0 - e) / kp - i * k.c * ramp;
        let q2 = self.bound * e + q0 * (1.0 - k.c) * (1.0 - e) - i * (1.0 - k.c) * ramp;
        // Charge past full is gassed away; the available well cannot go below empty.
        self.available = kn_math::det::clamp(q1, 0.0, k.c);
        self.bound = kn_math::det::clamp(q2, 0.0, 1.0 - k.c);
    }
}
