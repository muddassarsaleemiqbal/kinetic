//! The fall and get-up state machine.

/// Where a person's balance stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum State {
    /// On their feet, the balance controller in charge.
    Standing,
    /// Off the ground after a drop.
    Airborne,
    /// Landing a drop on bending knees.
    Landing,
    /// Falling, braced.
    Falling,
    /// Lying still, face up or face down.
    Lying {
        /// Face up.
        supine: bool,
    },
    /// Getting up.
    GettingUp(Stage),
}

/// A stage of getting up (§4.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Stage {
    /// Rolling from face up to face down.
    Roll,
    /// Pushing up onto hands and knees.
    PushUp,
    /// Half-kneeling and standing.
    Rise,
}

/// What the machine reads each step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sense {
    /// Whether a foot or a hand touches anything.
    pub touching: bool,
    /// How far the capture point lies from the best reachable foothold, m.
    pub escape: f64,
    /// How far the centre of mass has dropped since the feet left the ground, m.
    pub drop: f64,
    /// The centre of mass's downward speed, m/s.
    pub down_speed: f64,
    /// The impact speed at a landing's first contact, m/s.
    pub impact_speed: f64,
    /// The trunk's change of velocity this step from outside forces, m/s.
    pub knock: f64,
    /// The trunk's spin, rad/s.
    pub spin: f64,
    /// The body's kinetic energy per kilogram, J/kg.
    pub kinetic: f64,
    /// Whether water carries half the body's weight or more: it goes on bobbing and drifting, however long it lies.
    pub afloat: bool,
    /// The trunk's forward axis dotted with up: positive face up.
    pub facing_up: f64,
    /// The centre of mass's height over its standing height.
    pub height: f64,
    /// Whether the capture point lies inside the support polygon.
    pub captured: bool,
    /// Whether a crouch roll is set up for the landing (raises the speed the legs absorb).
    pub crouched: bool,
    /// Whether more bears on the trunk than they can lift: they stay down under it.
    pub held_down: bool,
}

/// What the machine asks of the body this step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mode {
    /// The state.
    pub state: State,
    /// The joints' stiffness over their standing stiffness.
    pub stiffness: f64,
    /// The joints' damping ratio.
    pub damping_ratio: f64,
    /// Whether the person is stuck and asks to be helped clear (the stand-clear prompt).
    pub stuck: bool,
    /// Whether nothing holds the body: it falls without bracing itself.
    pub limp: bool,
}

/// The capture point's escape that makes a fall, m (§4.1).
pub const ESCAPE: f64 = 0.75;
/// The escape's duration before a fall, ms (§4.1).
const ESCAPE_TIME: u64 = 80;
/// An airborne drop: past 1.2 m, or falling faster than 4.5 m/s (§4.1).
const AIRBORNE_DROP: f64 = 1.2;
const AIRBORNE_SPEED: f64 = 4.5;
/// The landing speeds the legs absorb: stiff-legged, and with a crouch roll, m/s (§4.1).
const ABSORB_STIFF: f64 = 3.8;
const ABSORB_CROUCH: f64 = 6.5;
/// A knock that fells: the trunk's velocity change, m/s, or spin, rad/s (§4.1).
const KNOCK: f64 = 2.2;
const SPIN: f64 = 5.0;
/// The braced fall's stiffness share, within §4.2's 10–20 %, and its damping ratio.
const BRACED: f64 = 0.15;
const BRACED_DAMPING: f64 = 0.7;
/// What is left of the joints' stiffness with every muscle slack, over their standing stiffness: the tissue's own, some
/// 10 N·m/rad at a hip in the middle of its reach (estimate).
const LIMP: f64 = 0.01;
/// Out for good: until someone brings the person round, ms.
pub const GOOD: u64 = u64::MAX;
/// Lying still: kinetic energy under 0.15 J/kg for 350 ms (§4.2).
const STILL: f64 = 0.15;
const STILL_TIME: u64 = 350;
/// A fall into water is over this long after it began, ms, moving or not (estimate, `docs/decisions.md` §962).
const AFLOAT_TIME: u64 = 1_000;
/// A landing's knee bend lasts this long before standing again, ms: estimate (`docs/decisions.md` §344).
const LANDING_TIME: u64 = 300;
/// Each stage's shortest and longest durations, ms (§4.4's ranges).
const ROLL_TIME: (u64, u64) = (400, 600);
const PUSH_UP_TIME: (u64, u64) = (500, 700);
const RISE_TIME: (u64, u64) = (600, 900);
/// The push-up stage ends with the centre of mass this high over standing: estimate (`docs/decisions.md` §344).
const ON_ALL_FOURS: f64 = 0.40;
/// On hands and knees it stands at least this high, over standing: estimate (`docs/decisions.md` §539).
const ON_KNEES: f64 = 0.32;
/// Standing again: the centre of mass at 85 % of its standing height (§4.4).
const RISEN: f64 = 0.85;
/// Pinned: no upward progress for 3 s (§4.4), ms.
const STUCK_TIME: u64 = 3000;
/// The least rise that counts as progress, over the standing height: estimate.
const PROGRESS: f64 = 0.02;
/// How long without progress the push-up has come as far as it will, ms (estimate, `docs/decisions.md` §711).
const HALTED: u64 = 100;
/// Facing up or down past this dot product counts as supine or prone.
const FACE: f64 = 0.5;

/// The machine.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fall {
    state: State,
    /// Steps per second.
    rate: u64,
    /// Steps in the present state.
    held: u64,
    /// Steps the escape has lasted.
    escaped: u64,
    /// Steps the body has been still.
    still: u64,
    /// Getting up: the highest height reached, over standing, and the steps since it rose.
    best: f64,
    since_progress: u64,
    /// The steps the person is still out for.
    out: u64,
}

impl Fall {
    /// Standing, stepped at `rate` Hz.
    #[must_use]
    pub fn new(rate: u32) -> Self {
        Self {
            state: State::Standing,
            rate: u64::from(rate),
            held: 0,
            escaped: 0,
            still: 0,
            best: 0.0,
            since_progress: 0,
            out: 0,
        }
    }

    /// The strength goes out of the body for `ms` milliseconds, or [`GOOD`]: it falls limp from where it is, lies, and
    /// gets up only once that is over. Nought brings it round.
    pub fn fell(&mut self, ms: u64) {
        self.out = if ms == GOOD { GOOD } else { self.steps(ms) };
        if self.out > 0 && !matches!(self.state, State::Falling | State::Lying { .. }) {
            self.enter(State::Falling);
        }
    }

    /// The body goes down where it is, having let go of what it held on by: it lies still, then gets up.
    pub fn goes_down(&mut self) {
        self.enter(State::Falling);
    }

    /// Whether the person is out.
    #[must_use]
    pub const fn is_out(&self) -> bool {
        self.out > 0
    }

    /// The state.
    #[must_use]
    pub fn state(&self) -> State {
        self.state
    }

    /// `ms` milliseconds in whole steps, rounded up.
    fn steps(&self, ms: u64) -> u64 {
        (ms * self.rate).div_ceil(1000)
    }

    fn enter(&mut self, state: State) {
        self.state = state;
        self.held = 0;
        self.still = 0;
        self.escaped = 0;
    }

    /// One step: reads `sense`, moves the state on, and says what the body should do.
    pub fn step(&mut self, sense: &Sense) -> Mode {
        self.held = self.held.saturating_add(1);
        let knocked = sense.knock > KNOCK || sense.spin > SPIN;
        if self.out > 0 && self.out < GOOD {
            self.out -= 1;
        }
        match self.state {
            State::Standing => {
                self.escaped = if sense.escape > ESCAPE { self.escaped + 1 } else { 0 };
                if knocked || self.escaped > self.steps(ESCAPE_TIME) {
                    self.enter(State::Falling);
                } else if !sense.touching && (sense.drop > AIRBORNE_DROP || sense.down_speed > AIRBORNE_SPEED) {
                    self.enter(State::Airborne);
                }
            }
            State::Airborne => {
                if sense.touching {
                    let absorbs = if sense.crouched { ABSORB_CROUCH } else { ABSORB_STIFF };
                    self.enter(if sense.impact_speed > absorbs { State::Falling } else { State::Landing });
                }
            }
            State::Landing => {
                if knocked || sense.escape > ESCAPE {
                    self.enter(State::Falling);
                } else if self.held >= self.steps(LANDING_TIME) && sense.captured {
                    self.enter(State::Standing);
                }
            }
            State::Falling => {
                let over = sense.kinetic < STILL || (sense.afloat && self.held >= self.steps(AFLOAT_TIME));
                self.still = if over { self.still + 1 } else { 0 };
                // Still at standing height on its feet, the body never went down: it stands, not lies
                // (`docs/decisions.md` §404).
                if self.still >= self.steps(STILL_TIME) {
                    self.enter(if self.out == 0 && sense.height >= RISEN && sense.captured {
                        State::Standing
                    } else {
                        State::Lying { supine: sense.facing_up > 0.0 }
                    });
                }
            }
            State::Lying { .. } if self.out > 0 || sense.held_down => {}
            State::Lying { supine } => {
                self.best = sense.height;
                self.since_progress = 0;
                self.enter(State::GettingUp(if supine { Stage::Roll } else { Stage::PushUp }));
            }
            State::GettingUp(_) if sense.held_down => {
                self.enter(State::Lying { supine: sense.facing_up > 0.0 });
            }
            State::GettingUp(stage) => self.get_up(stage, sense, knocked),
        }
        self.mode()
    }

    fn get_up(&mut self, stage: Stage, sense: &Sense, knocked: bool) {
        if knocked {
            self.enter(State::Falling);
            return;
        }
        if sense.height > self.best + PROGRESS {
            self.best = sense.height;
            self.since_progress = 0;
        } else {
            self.since_progress = self.since_progress.saturating_add(1);
        }
        let (least, most) = match stage {
            Stage::Roll => ROLL_TIME,
            Stage::PushUp => PUSH_UP_TIME,
            Stage::Rise => RISE_TIME,
        };
        let done = self.held >= self.steps(least)
            && match stage {
                Stage::Roll => sense.facing_up < -FACE,
                Stage::PushUp => sense.height >= ON_ALL_FOURS,
                Stage::Rise => sense.height >= RISEN && sense.captured,
            };
        let next = match (stage, done) {
            (Stage::Roll, true) => Some(State::GettingUp(Stage::PushUp)),
            (Stage::PushUp, true) => Some(State::GettingUp(Stage::Rise)),
            (Stage::Rise, true) => Some(State::Standing),
            // Up on hands and knees only, and no longer coming up: the rise goes from there.
            (Stage::PushUp, false)
                if self.held >= self.steps(most)
                    && sense.height >= ON_KNEES
                    && self.since_progress >= self.steps(HALTED) =>
            {
                Some(State::GettingUp(Stage::Rise))
            }
            // Wedged part of the way up a rise, against a wall or over an edge, they let themselves down and begin anew
            // (`docs/decisions.md` §1309).
            (Stage::Rise, false) if self.stuck() && sense.height < RISEN => Some(State::Falling),
            // A stage that has run its longest without its goal starts again: from the roll if the body lies face
            // up, else the same stage.
            (_, false) if self.held >= self.steps(most) => {
                Some(State::GettingUp(if sense.facing_up > FACE { Stage::Roll } else { stage }))
            }
            (_, false) => None,
        };
        if let Some(n) = next {
            let again = n == self.state;
            self.enter(n);
            // The same stage run on may end as soon as its goal is met.
            if again {
                self.held = self.steps(least);
            }
        }
    }

    /// Whether the person getting up has made no upward progress for 3 s.
    fn stuck(&self) -> bool {
        matches!(self.state, State::GettingUp(_)) && self.since_progress >= self.steps(STUCK_TIME)
    }

    fn mode(&self) -> Mode {
        let (stiffness, damping_ratio) = match self.state {
            _ if self.out > 0 => (LIMP, BRACED_DAMPING),
            State::Falling | State::Lying { .. } => (BRACED, BRACED_DAMPING),
            _ => (1.0, 1.0),
        };
        Mode { state: self.state, stiffness, damping_ratio, stuck: self.stuck(), limp: self.out > 0 }
    }
}
