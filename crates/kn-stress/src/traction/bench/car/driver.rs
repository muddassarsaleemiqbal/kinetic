//! What the driver does with the wheel and the pedals, and what the brakes' own controller does with the driver's foot.

/// The fastest the front wheels are turned, rad/s: 540° a second of a steering wheel geared 16 to 1
/// (`tyres-tracks-rail.md` §5.2).
const RATE: f64 = 0.59;
/// The most they turn, rad: the rack's lock.
pub(super) const LOCK: f64 = 0.6;

/// How far ahead in time a driver looks, s, and in how many steps.
const SIGHT: f64 = 0.5;
const STEPS: u32 = 30;
/// The slip angle a skilled driver steers the front tyres no further past, rad: about where they give their most.
const PEAK: f64 = 0.16;

/// A vehicle as its driver has learnt it: two axles on a line, each with its tyres' cornering stiffness (the bicycle
/// model; Gillespie 1992, §6).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Bicycle {
    /// Its mass, kg, and its yaw inertia, kg·m².
    pub mass: f64,
    pub yaw: f64,
    /// From its centre to its front and rear axles, m.
    pub arms: [f64; 2],
    /// Its front and rear axles' cornering stiffness, N/rad.
    pub stiff: [f64; 2],
}

impl Bicycle {
    /// The steer, radians to the left, that brings the vehicle's path over the next moments closest to the line it is
    /// to follow, held for as long: MacAdam's optimal preview driver (C. C. MacAdam, *Application of an optimal
    /// preview control for simulation of closed-loop automobile driving*, IEEE Trans. SMC-11, 1981). It rolls ahead at
    /// `v`, slides left at `slide` and turns left at `turn` rad/s; the line is `line(d)` to its left `d` metres on,
    /// both in its own frame now.
    pub(super) fn preview(&self, v: f64, [slide, turn]: [f64; 2], line: impl Fn(f64) -> f64) -> f64 {
        let v = v.max(2.0);
        let ([a, b], [cf, cr]) = (self.arms, self.stiff);
        let dt = SIGHT / f64::from(STEPS);
        // Two runs side by side: as it goes with its wheels straight, and what one radian of steer adds.
        let mut free = [0.0, 0.0, slide, turn];
        let mut unit = [0.0; 4];
        let advance = |s: &mut [f64; 4], steer: f64| {
            let [y, heading, vy, r] = *s;
            let front = cf * (steer - (vy + a * r) / v);
            let rear = cr * ((b * r - vy) / v);
            // Backward in the slides' own damping, so that a slow, stiff vehicle's step holds.
            let damp = 1.0 + dt * (cf + cr) / (self.mass * v);
            let spin = 1.0 + dt * (cf * a * a + cr * b * b) / (self.yaw * v);
            let vy1 = vy + dt * ((front + rear) / self.mass - v * r) / damp;
            let r1 = r + dt * (a * front - b * rear) / self.yaw / spin;
            *s = [y + dt * (v * heading + vy1), heading + dt * r1, vy1, r1];
        };
        let (mut top, mut bottom) = (0.0, 0.0);
        for k in 1..=STEPS {
            advance(&mut free, 0.0);
            advance(&mut unit, 1.0);
            let off = line(v * dt * f64::from(k)) - free[0];
            top += off * unit[0];
            bottom += unit[0] * unit[0];
        }
        let steer = if bottom > 0.0 { top / bottom } else { 0.0 };
        // Never more slip on the front tyres than gives their most.
        let along = (slide + a * turn) / v;
        steer.clamp(along - PEAK, along + PEAK)
    }
}

/// `now` turned towards `asked` for `dt` at the fastest a driver turns it.
pub(super) fn turned(now: f64, asked: f64, dt: f64) -> f64 {
    let step = RATE * dt;
    now + (asked.clamp(-LOCK, LOCK) - now).clamp(-step, step)
}

/// The slip ratio an anti-lock channel holds a front and a rear wheel at: a front tyre's peak, and the rear short
/// of its own, so that it keeps the side force that holds the vehicle straight.
const SLIPS: [f64; 2] = [0.08, 0.065];
/// How hard it answers a slip off that, shares of the brake a second for each unit of slip, and the fastest it takes a
/// brake off and puts it back on: a modulator dumps in tens of milliseconds and builds several times slower.
const ANSWER: f64 = 150.0;
const DUMP: f64 = 15.0;
const BUILD: f64 = 5.0;
/// Under this speed it leaves the wheels to lock, m/s.
const SLOW: f64 = 2.0;

/// One wheel's anti-lock channel: the share of the driver's braking it lets through, by the tone ring's rim speed
/// against the vehicle's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Channel(pub f64);

impl Channel {
    /// The share let through after `dt` on a front or a rear wheel, its rim at `rim` m/s on a vehicle at `v`.
    pub(super) fn pass(&mut self, front: bool, [rim, v]: [f64; 2], dt: f64) -> f64 {
        if v < SLOW {
            self.0 = 1.0;
            return 1.0;
        }
        let slip = 1.0 - rim / v;
        let held = if front { SLIPS[0] } else { SLIPS[1] };
        self.0 += (ANSWER * (held - slip)).clamp(-DUMP, BUILD) * dt;
        self.0 = self.0.clamp(0.02, 1.0);
        self.0
    }
}
