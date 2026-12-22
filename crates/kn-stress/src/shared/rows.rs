//! The frame's rows (`consistency.md` §3.1's table): each system's share of a 60 fps frame, average and worst.

/// The whole frame's budget, ms: average and worst. The rows' own worsts sum to more and never fall in one frame.
pub const WHOLE: (f64, f64) = (8.0, 12.0);

/// A system's row in the shared frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Row {
    /// The multibody solve: contacts, joints and structure.
    Physics,
    /// Electric, hydraulic and heat networks, their ports to the world among them.
    Networks,
    /// Soil, tools in it and what falls from them.
    Terrain,
    /// Tyres and tracks on the ground.
    Traction,
    /// Engines and drivelines.
    Machines,
    /// Air on the vehicles.
    AirWater,
    /// Surface water and erosion.
    RunOff,
    /// Fire, wear, fatigue and corrosion.
    Damage,
    /// The weather over the island and what it lays on the ground and the lines.
    Weather,
    /// People's bodies' control, their physiology and the crowd.
    People,
    /// The level-of-detail manager and what it keeps at the statistical level.
    Detail,
    /// The vehicles' computers.
    Computers,
    /// The flow view's observer.
    FlowView,
    /// The career.
    Career,
}

impl Row {
    /// Every row, in the design's order.
    pub const ALL: [Self; 14] = [
        Self::Physics,
        Self::Networks,
        Self::Terrain,
        Self::Traction,
        Self::Machines,
        Self::AirWater,
        Self::RunOff,
        Self::Damage,
        Self::Weather,
        Self::People,
        Self::Detail,
        Self::Computers,
        Self::FlowView,
        Self::Career,
    ];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Physics => "physics core",
            Self::Networks => "networks",
            Self::Terrain => "terrain",
            Self::Traction => "tyres and tracks",
            Self::Machines => "machines",
            Self::AirWater => "air and water",
            Self::RunOff => "surface water",
            Self::Damage => "damage and wear",
            Self::Weather => "weather",
            Self::People => "people",
            Self::Detail => "level of detail",
            Self::Computers => "computers",
            Self::FlowView => "flow view",
            Self::Career => "career",
        }
    }

    /// Its share of the frame, ms: average and worst.
    #[must_use]
    pub const fn share(self) -> (f64, f64) {
        match self {
            Self::Physics => (2.10, 3.30),
            Self::Networks => (0.80, 1.30),
            Self::Terrain => (0.80, 1.40),
            Self::Traction => (0.60, 1.10),
            Self::Machines => (0.60, 1.00),
            Self::AirWater => (0.60, 1.10),
            Self::RunOff => (0.20, 0.35),
            Self::Damage => (0.50, 1.20),
            Self::Weather => (0.30, 0.40),
            Self::People => (0.60, 0.90),
            Self::Detail => (0.30, 0.60),
            Self::Computers => (0.40, 0.80),
            Self::FlowView => (0.10, 0.15),
            Self::Career => (0.05, 0.10),
        }
    }

    /// Whether the system is built, so that the scene runs it and its row is a measurement.
    #[must_use]
    pub const fn built(self) -> bool {
        !matches!(self, Self::RunOff | Self::Computers | Self::FlowView | Self::Career)
    }

    /// Its place in [`Row::ALL`].
    fn index(self) -> usize {
        Self::ALL.iter().position(|r| *r == self).unwrap_or(0)
    }
}

/// A frame's or a step's time in each row, ms.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rows([f64; Row::ALL.len()]);

impl Rows {
    /// Adds `ms` to `row`.
    pub fn add(&mut self, row: Row, ms: f64) {
        if let Some(r) = self.0.get_mut(row.index()) {
            *r += ms;
        }
    }

    /// `row`'s time.
    #[must_use]
    pub fn get(&self, row: Row) -> f64 {
        self.0.get(row.index()).copied().unwrap_or(0.0)
    }

    /// Every row's together.
    #[must_use]
    pub fn total(&self) -> f64 {
        self.0.iter().sum()
    }

    /// Adds `other`'s rows to these.
    pub fn merge(&mut self, other: &Self) {
        for (a, b) in self.0.iter_mut().zip(other.0) {
            *a += b;
        }
    }

    /// Each row the larger of these and `other`'s.
    pub fn raise(&mut self, other: &Self) {
        for (a, b) in self.0.iter_mut().zip(other.0) {
            *a = a.max(b);
        }
    }

    /// Each row divided by `n`.
    #[must_use]
    pub fn over(&self, n: f64) -> Self {
        Self(self.0.map(|r| r / n))
    }
}
