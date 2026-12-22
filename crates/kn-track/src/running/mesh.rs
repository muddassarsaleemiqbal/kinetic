//! Where a link chain meets its running gear, in the track's plane (`tracks.md` §2, §3.1): its bushes in the sprocket's
//! gullets, and its rails on a wheel's tread and flanges. All lengths in metres.
//!
//! **Sprocket.** A gullet is ISO 606's roller seat: an arc a hair wider than the bush, `r_i = 0.505 d₁`, over a seating
//! angle `α = 140° − 90° / z`, and tangent to its two ends the convex flanks of the teeth beside it, arcs of
//! `r_e = 0.12 d₁ (z + 2)` (ISO 606:2015, the minimum tooth form; `z` the pitches round the pitch circle). A seated bush
//! bears on the two places where the seat meets the flanks, and one climbing out bears on a flank, so each gullet is two
//! arcs the bush's centre stays clear of, by `r_e + d₁ / 2`: the seat as a vee, the load of a wrapped link shared by its
//! two sides. A tooth ends at its tip circle, `d + (1 − 1.6 / z) p_t − d₁` across, `p_t` the gullets' own spacing;
//! past it a bush is free. A crawler's sprocket often has an odd number of teeth and meets the chain with every second
//! one, so that each wears half as fast.
//!
//! **Skipping.** Each tooth a chain is wrapped on takes a part of its pull. With the bush pressed on the flank at the
//! pressure angle `φ` from its links' line, and the links on a tooth's two sides `α` apart, the three forces balance at
//! `T_{k+1} = T_k sin φ / sin(α + φ)` (R. C. Binder, *Mechanics of the Roller Chain Drive*, 1956; no friction, on the
//! safe side), so after `n` teeth the chain comes off as tight as its slack run hangs, and with less slack tension than
//! that it climbs over the tips. A chain worn `ε` longer seats on a circle `ε` larger, higher on the flank where `φ` is
//! steeper, and holds less; past the tips it does not hold at all.
//!
//! **Wheel.** An idler or a roller is a tread, a circle the links' rails roll on, between two flanges. A flange's face
//! leans out from the tread at the flange angle `δ` to the wheel's axis (Wickens, *Fundamentals of Rail Vehicle
//! Dynamics*, 2003, §2.3, the same conical flange as a railway wheel's), its foot the guides' clearance from the rail, and
//! ends at its height. A rail pressed aside meets the flange along the face's normal, so it is pushed back down onto the
//! tread as it is pushed in, and one lifted over the flange's top is free to come off: de-tracking (§6.1).

use core::f64::consts::PI;

/// A drive sprocket.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sprocket {
    /// Its gullets.
    pub teeth: u32,
    /// The gullets from one bush of the chain to the next: 1, or 2 where the chain meets every second tooth.
    pub skip: u32,
    /// The bush's outside diameter `d₁`.
    pub bush: f64,
    /// The pitch circle's radius.
    pub radius: f64,
}

/// Where two things meet: the unit normal from the wheel towards the chain, the gap along it (negative for an overlap)
/// and the point on the wheel, both in the wheel's own axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Meeting {
    /// The normal.
    pub normal: [f64; 2],
    /// The gap.
    pub gap: f64,
    /// The point.
    pub point: [f64; 2],
}

impl Sprocket {
    /// A sprocket of `teeth` gullets, met by every `skip`-th, for a chain of `pitch` with bushes of diameter `bush`.
    /// `None` for fewer than three pitches round it, or a bush that does not fit between two teeth.
    #[must_use]
    pub fn new(teeth: u32, skip: u32, pitch: f64, bush: f64) -> Option<Self> {
        let round = f64::from(teeth) / f64::from(skip);
        if skip == 0 || round < 3.0 || !(pitch > 0.0 && bush > 0.0) {
            return None;
        }
        let radius = pitch / (2.0 * libm::sin(PI / round));
        let own = Self { teeth, skip, bush, radius };
        (bush < own.spacing()).then_some(own)
    }

    /// The turn from one gullet to the next.
    fn step(&self) -> f64 {
        2.0 * PI / f64::from(self.teeth.max(1))
    }

    /// The gullets' spacing along the pitch circle's chord.
    fn spacing(&self) -> f64 {
        2.0 * self.radius * libm::sin(0.5 * self.step())
    }

    /// The pitches round the pitch circle `z`.
    #[must_use]
    pub fn round(&self) -> f64 {
        f64::from(self.teeth) / f64::from(self.skip.max(1))
    }

    /// The tip circle's radius.
    #[must_use]
    pub fn tip(&self) -> f64 {
        self.radius + 0.5 * ((1.0 - 1.6 / f64::from(self.teeth.max(2))) * self.spacing() - self.bush)
    }

    /// The pressure angle of a bush on a chain worn `wear` longer: from the line across its gullet to the flank's normal
    /// where it bears. `None` past the teeth's tips.
    #[must_use]
    pub fn pressure(&self, wear: f64) -> Option<f64> {
        let out = self.radius * (1.0 + wear.max(0.0));
        if out >= self.tip() {
            return None;
        }
        let half = 0.5 * (140.0 - 90.0 / self.round()).to_radians();
        let flank = 0.12 * self.bush * (self.round() + 2.0);
        let from = flank + 0.505 * self.bush;
        // The flank's own middle stands this far out over the pitch circle's; the bush rides round it.
        let middle = self.radius - from * libm::cos(half);
        Some(libm::asin(((out - middle) / from).clamp(-1.0, 1.0)))
    }

    /// How many times its slack run's tension a chain worn `wear` longer passes to it, wrapped on `wrapped` teeth, before
    /// it climbs over them and skips.
    #[must_use]
    pub fn passes(&self, wear: f64, wrapped: u32) -> f64 {
        let Some(phi) = self.pressure(wear) else { return 0.0 };
        let between = 2.0 * PI / self.round();
        let tooth = libm::sin(between + phi) / libm::sin(phi);
        (libm::pow(tooth, f64::from(wrapped)) - 1.0).max(0.0)
    }

    /// The gullet whose middle, at `k` steps round from the sprocket's own x axis, is nearest the bush centred at `at`
    /// in the sprocket's axes.
    fn nearest(&self, at: [f64; 2]) -> f64 {
        libm::round(libm::atan2(at[1], at[0]) / self.step())
    }

    /// Where the bush centred at `at`, in the sprocket's own axes, meets the two sides of the gullet nearest it: the
    /// side at the lower angle, then the one at the higher. `None` for a side it stands past the tip of.
    #[must_use]
    pub fn sides(&self, at: [f64; 2]) -> [Option<Meeting>; 2] {
        let middle = self.nearest(at) * self.step();
        let (sin, cos) = (libm::sin(middle), libm::cos(middle));
        let flank = 0.12 * self.bush * (self.round() + 2.0);
        let seat = 0.505 * self.bush;
        // From the gullet's middle the seat's ends lie half the seating angle either side of the way in.
        let half = 0.5 * (140.0 - 90.0 / self.round()).to_radians();
        let (out, side) = (self.radius - (seat + flank) * libm::cos(half), (seat + flank) * libm::sin(half));
        [-side, side].map(|side| {
            let centre = [out * cos - side * sin, out * sin + side * cos];
            let (dx, dy) = (at[0] - centre[0], at[1] - centre[1]);
            let far = libm::hypot(dx, dy);
            let normal = [dx / far, dy / far];
            let point = [centre[0] + flank * normal[0], centre[1] + flank * normal[1]];
            (far > 0.0 && libm::hypot(point[0], point[1]) <= self.tip()).then_some(Meeting {
                normal,
                gap: far - flank - 0.5 * self.bush,
                point,
            })
        })
    }
}

/// An idler's or a roller's running surface.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tread {
    /// Its radius.
    pub radius: f64,
    /// The flanges' angle to the wheel's axis, rad, and their height over the tread; no flanges for a height of 0.
    pub angle: f64,
    /// Their height.
    pub height: f64,
    /// The clearance between a rail in the middle of the tread and each flange's foot.
    pub clearance: f64,
}

impl Tread {
    /// Where a rail, the straight line from `ends[0]` to `ends[1]` about the wheel's centre, meets the tread: at its
    /// nearest place to the centre. `None` where the rail runs through the centre.
    #[must_use]
    pub fn rolls(&self, [a, b]: [[f64; 2]; 2]) -> Option<Meeting> {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx * dx + dy * dy;
        let along = if length > 0.0 { (-(a[0] * dx + a[1] * dy) / length).clamp(0.0, 1.0) } else { 0.0 };
        let near = [a[0] + along * dx, a[1] + along * dy];
        let far = libm::hypot(near[0], near[1]);
        (far > 0.0).then(|| {
            let normal = [near[0] / far, near[1] / far];
            Meeting { normal, gap: far - self.radius, point: normal.map(|n| n * self.radius) }
        })
    }

    /// Whether a rail standing `aside` of the tread's middle is still between the flanges' crests: past one it has come
    /// off the wheel.
    #[must_use]
    pub fn holds(&self, aside: f64) -> bool {
        aside.abs() < self.clearance + self.height.max(0.0) / libm::tan(self.angle).max(1e-6)
    }

    /// Where a rail standing `lift` over the tread and `aside` of its middle meets the flange on its `side` (1 or −1
    /// along the wheel's axis): the normal's parts out from the axle and along it, and the gap. `None` over the
    /// flange's top.
    #[must_use]
    pub fn guides(&self, lift: f64, aside: f64, side: f64) -> Option<([f64; 2], f64)> {
        (lift < self.height).then(|| {
            let (sin, cos) = (libm::sin(self.angle), libm::cos(self.angle));
            ([cos, -side * sin], (self.clearance - side * aside) * sin + lift * cos)
        })
    }
}
