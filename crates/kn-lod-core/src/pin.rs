//! The hard pins that hold an entity at LOD0 (`lod.md` §3.1).

/// At most this many entities are hard-pinned at once: the occupied vehicle, an instrument, a flow-view target, a
/// camera feed.
pub const MAX_PINS: usize = 4;

/// The pins on an entity, one bit each. Any bit set locks it to LOD0, counted against the budget first.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct PinMask(pub u8);

/// How a pin promotes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PinKind {
    /// On the step it is seen: contact, boarding, a crash or a fault. Always LOD1 to LOD0, so cheap.
    Synchronous,
    /// From a prepared tier, through the queue: attaching takes the player long enough for the build.
    Prepared,
}

impl PinMask {
    /// The player sits in, drives or stands on it.
    pub const PLAYER_OCCUPIED: Self = Self(1);
    /// An instrument, a data logger or an explain-mode probe is on it.
    pub const INSTRUMENT_ATTACHED: Self = Self(1 << 1);
    /// It is inside the flow view's focus.
    pub const FLOW_VIEW_TARGET: Self = Self(1 << 2);
    /// A camera feed or high-zoom optics are on it.
    pub const CAMERA_FOCUS_ZOOM: Self = Self(1 << 3);
    /// It is within the player's on-foot reach for tools.
    pub const PLAYER_REACH_TOOL: Self = Self(1 << 4);
    /// Its swept guard box meets an LOD0 entity's.
    pub const CONTACT_PROXIMITY: Self = Self(1 << 5);
    /// A crash, a fire, a short, a live lift or a fracture cascade is under way in it.
    pub const ACTIVE_TRANSIENT_FAULT: Self = Self(1 << 6);
    /// It is coupled to a pinned entity by a tow bar, sling, hitch, coupler or umbilical.
    pub const COUPLED_TETHER: Self = Self(1 << 7);

    /// No pin.
    pub const NONE: Self = Self(0);

    /// Whether any pin is set.
    #[must_use]
    pub const fn any(self) -> bool {
        self.0 != 0
    }

    /// Both masks' pins.
    #[must_use]
    pub const fn with(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    /// How it promotes: synchronously if any of its pins is seen on the step (contact, boarding, a fault, a tether or
    /// reach), otherwise through a prepared tier.
    #[must_use]
    pub const fn kind(self) -> PinKind {
        let synchronous = Self::PLAYER_OCCUPIED.0
            | Self::PLAYER_REACH_TOOL.0
            | Self::CONTACT_PROXIMITY.0
            | Self::ACTIVE_TRANSIENT_FAULT.0
            | Self::COUPLED_TETHER.0;
        if self.0 & synchronous != 0 { PinKind::Synchronous } else { PinKind::Prepared }
    }
}
