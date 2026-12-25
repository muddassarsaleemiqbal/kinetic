//! The law a cell's memory of pressure is written and read through (`docs/decisions.md` §161).

use kn_terrain_soil::{Bekker, Condition, SoilKind, packed_sinkage};
use kn_terrain_world::{CELL, CellPos, Layer, Spot, UNIT, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals};

use super::rut::rut_height;

/// The sinkage law of the bank soil at `cell` with its solid surface at `solid` (40 µm units): its fill's kind
/// there or its strata's under the cell's original surface (`World::kind_at`; the top kind at or over the ground), wetted
/// as the cell is (`kn_terrain_soil::Condition`), and on fill as stiff as that is packed ([`laid_law`]). Loose soil over the bank does not count: the memory is the
/// bank's. Nor does frost ([`unfrozen`]).
///
/// A cell's memory is a pressure, and the depth it was pressed by is Bekker's sinkage under that pressure,
/// `z = (p / k)^(1 / n)` (Bekker 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.2). The pressure and the
/// depth stand for each other only through the law of the soil that carried it, so a contact writes it through this
/// law at the floor it pressed to and reads it back through this law at the cell's bank: the same law, since nothing
/// but a deeper press, which writes it again, moves the bank down. Read through another soil's law it means another
/// depth, and with Wong's small exponents a very different one (Table 2.3: a wet heavy clay's 91 kPa at 0.2 m, read
/// through a wet sandy loam's `n = 0.2`, is 17 m).
#[must_use]
pub fn bank_law(world: &World, cell: CellPos, solid: i64) -> Bekker {
    let spot = world.spot(cell);
    let [law] = bank_laws(&spot, solid, [unfrozen(&spot)]);
    law
}

/// [`bank_law`] of `spot` in each of `states`.
pub(crate) fn bank_laws<const N: usize>(spot: &Spot<'_>, solid: i64, states: [Condition; N]) -> [Bekker; N] {
    let laid = spot.fill_at(solid).map(Layer::density);
    let kind = bank_kind(spot, solid);
    states.map(|state| laid_law(&state, (kind, false), laid))
}

/// The ground of `spot` without the frost in it, the state its memory of pressure is written and read in.
///
/// Frost stiffens the ground up to a hundredfold, by the centimetre it deepens and the kelvin it cools, and neither
/// deepens a rut nor fills it. Were the memory frozen ground's own pressure, every such change would have to change it
/// to keep the rut's depth, and the most it holds, 10 MPa, is under what a rut 10 cm deep in frozen loam stands for.
pub(super) fn unfrozen(spot: &Spot<'_>) -> Condition {
    Condition::wet(spot.condition().saturation)
}

/// The sinkage law of a soil in `state`, frozen or not: its bank's, or where it is fill `laid` as dense as that,
/// that density's ([`packed_sinkage`]): soft where it is tilled, stiff where it is rolled. Frozen, the ice in it bears and not its packing.
pub(super) fn laid_law(
    state: &Condition,
    (kind, frozen): (SoilKind, bool),
    laid: Option<KilogramsPerCubicMeter>,
) -> Bekker {
    let law = state.law(kind, frozen);
    laid.filter(|_| !frozen).map_or(law, |density| packed_sinkage(kind, density, law))
}

/// The soil in the bank at `spot` with its solid surface at `solid`, as [`bank_law`] reads it.
fn bank_kind(spot: &Spot<'_>, solid: i64) -> SoilKind {
    spot.kind_at(solid).or_else(|| spot.strata().and_then(|s| s.layers().last().map(|l| l.0))).unwrap_or(SoilKind::Loam)
}

/// How the ground leans at `cell`: the cosine of its slope, by which a depth measured straight down is longer than the
/// way through the soil square to the ground, the way Bekker's plate presses it (Bekker 1969; Wong, *Theory of Ground
/// Vehicles*, 4th ed., 2008, §2.4: `z` is the plate's travel along its load, square to the surface it bears on).
///
/// Heights, datums and depths stay straight down everywhere, as the ground's cells keep them; the law alone is read at
/// the depth square to the ground ([`Crossed::pressure`], [`Crossed::sinkage`]). Read at the depth straight down, soil
/// on 30° bore 10 % too much at a given rut (issue #135).
///
/// Read from the ground as it lay before any tool or wheel cut or pressed it, a cell either side, as every contact reads
/// its hill (`docs/decisions.md` §426, §496): the memory is written and read back through it, so it may not turn with
/// the rut it measures. Ground graded flat out of a hillside therefore still reads by the hill's own slope.
#[must_use]
pub fn lean(world: &World, cell: CellPos) -> f64 {
    leans(&world.spot(cell))
}

/// [`lean`] at `spot`.
fn leans(spot: &Spot<'_>) -> f64 {
    let height = |units: i64| i32::try_from(units).map_or(0.0, f64::from) * UNIT.value();
    let run = 2.0 * CELL.value();
    let [west, east, north, south] = spot.originals_round().map(height);
    let (x, z) = ((east - west) / run, (south - north) / run);
    1.0 / libm::sqrt(1.0 + x * x + z * z)
}

/// A layer of the bank a contact has come down through: its law, and the depths under the contact's datum at which
/// what it meets of the layer starts and ends, metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossed {
    /// The layer's sinkage law.
    pub law: Bekker,
    /// Where it starts under the datum: 0 for the layer the datum lies in.
    pub top: f64,
    /// Where it ends under the datum, or the contact's floor where the floor lies in it.
    pub bottom: f64,
    /// The cosine of the ground's slope there ([`lean`]).
    pub lean: f64,
}

impl Crossed {
    /// How much of the layer has been pressed, square to the ground.
    #[must_use]
    pub fn pressed(&self) -> Meters {
        Meters::new((self.bottom - self.top) * self.lean)
    }

    /// Bekker's virgin pressure under a contact of `width` at the layer's end, [`Self::pressed`] of it pressed.
    #[must_use]
    pub fn pressure(&self, width: Meters) -> Pascals {
        self.law.pressure(width, self.pressed())
    }

    /// How far straight down `pressure` presses a contact of `width` into the layer.
    #[must_use]
    pub fn sinkage(&self, width: Meters, pressure: Pascals) -> Meters {
        Meters::new(self.law.sinkage(width, pressure).value() / self.lean)
    }
}

/// The layers of `cell`'s bank between a contact's virgin `datum` and its `floor` (heights, metres), from the top:
/// each with its own law, wetted and frozen as [`bank_law`]'s: the soil laid on the cell (`World::fill`),
/// then its strata under it. The first layer reaches up without end and the last down without end; the last layer
/// given is the one the floor lies in, with nothing met of it where the floor lies at the datum.
///
/// Soil laid in layers yields layer by layer: what a contact meets of a layer it meets from that layer's own top, not
/// from the ground's (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.4: a plate pressed through a snow cover
/// presses the ground under it from there). Read through the lower soil's law as if that soil reached up to the
/// surface, 15 cm of snow over loam held a light truck's wheel back as a wall of loam 20 cm high
/// (`docs/decisions.md` §518).
pub fn crossed(world: &World, cell: CellPos, datum: f64, floor: f64) -> impl Iterator<Item = Crossed> + '_ {
    let spot = world.spot(cell);
    crossed_in(&spot, spot.condition(), datum, floor)
}

/// [`crossed`] at `spot`, its ground in `state`.
pub(super) fn crossed_in<'a>(
    spot: &Spot<'a>,
    state: Condition,
    datum: f64,
    floor: f64,
) -> impl Iterator<Item = Crossed> + use<'a> {
    let (floor, lean) = (floor.min(datum), leans(spot));
    let one = alone(spot, &state, (datum, floor), lean);
    let more = one.is_none().then(|| {
        let met = strata(spot, state).filter(move |s| s.met(datum, floor));
        met.map(move |s| s.crossed(s.law(&state), (datum, floor), lean))
    });
    one.into_iter().chain(more.into_iter().flatten())
}

/// What a contact that comes from `datum` to `floor` meets at `spot` where that is the top layer of its native ground alone, as it nearly always is: neither fill
/// nor frost lies there.
fn alone(spot: &Spot<'_>, state: &Condition, (datum, floor): (f64, f64), lean: f64) -> Option<Crossed> {
    if state.frost().value() > 0.0 || !spot.fill().is_empty() {
        return None;
    }
    let &(kind, thick) = spot.strata()?.layers().first()?;
    let foot = rut_height(spot.original_units() - thick).value();
    (floor >= foot && datum > foot).then(|| Crossed {
        law: laid_law(state, (kind, false), None),
        top: 0.0,
        bottom: datum - floor,
        lean,
    })
}

/// A layer of a cell's bank, or the part of one that is frozen or is not, from the top of what is over it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Stratum {
    kind: SoilKind,
    /// How dense it is laid, where it is fill.
    laid: Option<KilogramsPerCubicMeter>,
    frozen: bool,
    /// The heights it lies between, m, the first without end over it and the last without end under it.
    top: f64,
    bottom: f64,
}

impl Stratum {
    /// The layer whose own span holds the `floor` is the last met; those wholly over the `datum` or under the floor are not met.
    fn met(&self, datum: f64, floor: f64) -> bool {
        self.bottom < datum && floor < self.top
    }

    fn law(&self, state: &Condition) -> Bekker {
        laid_law(state, (self.kind, self.frozen), self.laid)
    }

    fn crossed(&self, law: Bekker, (datum, floor): (f64, f64), lean: f64) -> Crossed {
        Crossed { law, top: (datum - self.top).max(0.0), bottom: datum - floor.max(self.bottom), lean }
    }
}

/// The layers of the bank at `spot` in `state`, from the top: the soil laid on its native bank, then what that has left under it.
fn strata<'a>(spot: &Spot<'a>, state: Condition) -> impl Iterator<Item = Stratum> + use<'a> {
    let laid = spot.fill();
    let [solid, original] = spot.heights();
    let native = solid - laid.iter().map(|l| i64::from(l.units)).sum::<i64>();
    let fill = laid.iter().rev().scan(solid, |top, l| {
        *top -= i64::from(l.units);
        Some((l.kind, *top, Some(l.density())))
    });
    let strata = spot.strata().map_or(&[][..], |s| s.layers());
    let bank = strata.iter().scan(original, |top, &(kind, thick)| {
        *top -= thick;
        Some((kind, *top, None))
    });
    let bank = bank.filter(move |&(_, bottom, _)| laid.is_empty() || bottom < native);
    let count = laid.len() + bank.clone().count();
    let bare = (count == 0).then_some(Stratum {
        kind: SoilKind::Loam,
        laid: None,
        frozen: state.hard(),
        top: f64::INFINITY,
        bottom: f64::NEG_INFINITY,
    });
    let layers = fill.chain(bank).enumerate().scan(f64::INFINITY, move |top, (i, (kind, bottom, on))| {
        let bottom = if i + 1 == count { f64::NEG_INFINITY } else { rut_height(bottom).value() };
        Some((kind, on, std::mem::replace(top, bottom), bottom))
    });
    // Frozen ground is a layer of its own in whichever it lies, reaching up without end where none of it has thawed.
    let surface = rut_height(solid).value();
    let frost = state.frost().value() > 0.0;
    let hard = if state.hard() { f64::INFINITY } else { surface - state.thawed.value() };
    let foot = surface - state.frozen.value();
    let split = move |(kind, laid, top, bottom): (SoilKind, Option<KilogramsPerCubicMeter>, f64, f64)| {
        let (high, low) = if frost { (hard.min(top).max(bottom), foot.min(top).max(bottom)) } else { (bottom, bottom) };
        [(top, high, false), (high, low, true), (low, bottom, false)]
            .into_iter()
            .filter(|(from, to, _)| from > to)
            .map(move |(top, bottom, frozen)| Stratum { kind, laid, frozen, top, bottom })
    };
    bare.into_iter().chain(layers.flat_map(split))
}

/// A cell's bank read once, for many depths to be asked of it (`docs/decisions.md` §1272): each layer with its law, and how the ground leans.
#[derive(Clone, Debug)]
pub struct Column {
    layers: Vec<(Stratum, Bekker)>,
    lean: f64,
}

impl Column {
    /// The bank of `cell` as it is.
    #[must_use]
    pub fn of(world: &World, cell: CellPos) -> Self {
        let spot = world.spot(cell);
        let state = spot.condition();
        let layers = strata(&spot, state).map(|s| (s, s.law(&state))).collect();
        Self { layers, lean: leans(&spot) }
    }

    /// The cosine of the ground's slope there ([`lean`]).
    pub(super) const fn lean(&self) -> f64 {
        self.lean
    }

    /// [`crossed`] of it.
    pub fn crossed(&self, datum: f64, floor: f64) -> impl Iterator<Item = Crossed> + '_ {
        let floor = floor.min(datum);
        let met = self.layers.iter().filter(move |(s, _)| s.met(datum, floor));
        met.map(move |(s, law)| s.crossed(*law, (datum, floor), self.lean))
    }

    /// The power of its depth that the pressure of a contact pressed from `datum` to `floor` rises with, where it meets one layer alone and that is 1 or less.
    pub(super) fn power(&self, datum: f64, floor: f64) -> Option<f64> {
        let mut met = self.crossed(datum, floor);
        met.next().map(|c| c.law.n).filter(|&n| n <= 1.0 && met.next().is_none())
    }

    /// [`virgin_pressure`] of it.
    pub(super) fn virgin_pressure(&self, (datum, floor): (f64, f64), width: Meters) -> Pascals {
        greatest(self.crossed(datum, floor), width)
    }
}

/// The most of the virgin pressures at the ends of the layers `met` under a contact of `width`.
fn greatest(met: impl Iterator<Item = Crossed>, width: Meters) -> Pascals {
    Pascals::new(met.map(|c| c.pressure(width).value()).fold(0.0, f64::max))
}

/// The virgin pressure a flat contact of `width` meets at `floor` under its `datum` in `cell`'s bank (heights,
/// metres): Bekker's at its depth in the layer its floor lies in, no less than what it took to press through each
/// layer over it, whose pressed soil goes down with it (Meyerhof and Hanna, "Ultimate bearing capacity of foundations
/// on layered soils under inclined load", *Can. Geotech. J.* 15, 1978: the punched block carries the footing's load
/// down onto the layer below).
#[must_use]
pub fn virgin_pressure(world: &World, cell: CellPos, (datum, floor): (f64, f64), width: Meters) -> Pascals {
    greatest(crossed(world, cell, datum, floor), width)
}

/// The pressure a cell remembers a contact by that pressed it from `datum` to `floor`: [`virgin_pressure`]'s, no more than
/// the soil's bearing capacity `most`. In frozen ground it is what the same depth stands for in it [`unfrozen`].
pub(super) fn kept(
    world: &World,
    cell: CellPos,
    (datum, floor): (f64, f64),
    (width, most): (Meters, Pascals),
) -> Pascals {
    let spot = world.spot(cell);
    let state = spot.condition();
    if state.frost().value() <= 0.0 {
        let virgin = greatest(crossed_in(&spot, state, datum, floor), width);
        return Pascals::new(virgin.value().min(most.value()).max(0.0));
    }
    let floor = floor.max(yields_to(world, cell, datum, width, most));
    let soft = crossed_in(&spot, unfrozen(&spot), datum, floor);
    Pascals::new(soft.map(|c| c.pressure(width).value()).fold(0.0, f64::max))
}

/// The height to which `pressure` presses a flat contact of `width` down from `datum` in `cell`'s bank (heights,
/// metres): down Bekker's virgin curve of each layer in turn, on into the next where it presses through one.
#[must_use]
pub fn yields_to(world: &World, cell: CellPos, datum: f64, width: Meters, pressure: Pascals) -> f64 {
    let mut low = datum;
    for c in crossed(world, cell, datum, f64::NEG_INFINITY) {
        low = datum - c.top - c.sinkage(width, pressure).value();
        if low > datum - c.bottom {
            break;
        }
        low = datum - c.bottom;
    }
    low
}
