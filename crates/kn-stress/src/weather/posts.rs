//! The yard's power (`weather-precip.md` §4): a site's 230 V supply on a post, with a distribution board looking each way whose
//! door has come off, and one more whose door is shut, each behind a 30 mA residual-current device. Driving rain gets into the
//! ones that face it and trips them; each is closed again once its board has dried.

use kn_couple_weather::{Board, terrain_weather};
use kn_math::Complex;
use kn_net::ac::{Leak, Line, ResidualCurrentDevice, Source};
use kn_net::protection::{Enclosure, Live, Proof, RIVER, Residual};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{
    Amps, Henries, KilogramsPerSquareMeter, Meters, Ohms, Radians, RadiansPerSecond, Seconds, SquareMeters, Volts,
};
use kn_weather::ground::Sky;
use kn_weather_synoptic::Sample;

use crate::save::part;

/// The ways the boards look: the four with their doors off, then the shut one's.
const WAYS: [(&str, f64, bool); 5] =
    [("north", 0.0, true), ("east", 90.0, true), ("south", 180.0, true), ("west", 270.0, true), ("west", 270.0, false)];

/// What a winter by a salted road left on the open ones' insulation; the first rain that drives in washes it off.
const SALT: KilogramsPerSquareMeter = KilogramsPerSquareMeter::new(5e-4);

/// One board and its device.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Fed {
    board: Board,
    device: Handle<ResidualCurrentDevice>,
    leaked: f64,
}

/// What a board reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reads {
    /// The way it looks.
    pub way: &'static str,
    /// Whether its door is off.
    pub open: bool,
    /// The most it has leaked since it was last closed.
    pub leaked: Amps,
    /// Whether its supply is on.
    pub on: bool,
}

/// The post.
pub struct Post {
    net: Network<Complex>,
    fed: Vec<Fed>,
}

impl Default for Post {
    fn default() -> Self {
        Self::new()
    }
}

impl Post {
    /// The boards, dry and on, each with a 100 W lamp.
    #[must_use]
    pub fn new() -> Self {
        let mut net = Network::<Complex>::default();
        net.set_frequency(RadiansPerSecond::new(100.0 * core::f64::consts::PI));
        let [a, b, c]: [Node; 3] = core::array::from_fn(|_| net.node(Domain::Electric));
        let (volts, ohms) = (Volts::new(230.0), Ohms::new(0.2));
        net.add(Source::balanced([a, b, c, Node::REFERENCE], volts, 0.0, ohms, Henries::new(0.0)));
        let fed = WAYS.map(|(_, bearing, open)| {
            let after = [net.node(Domain::Electric), net.node(Domain::Electric)];
            let law = Residual::general(Amps::new(0.030));
            let device = net.add(ResidualCurrentDevice::new(&[a, Node::REFERENCE], &after, law));
            net.add(Line::new(&[after[0]], &[after[1]], Ohms::new(529.0), Henries::new(0.0)));
            let leak = net.add(Leak::new(after[0], Node::REFERENCE));
            // 0.3 m high, two dozen terminals each with paths to earth twice as wide as they are long.
            let live = Live { height: Meters::new(0.1), area: SquareMeters::new(2e-3), paths: 48.0 };
            let size = (SquareMeters::new(0.02), Meters::new(0.3));
            let door = Radians::new(core::f64::consts::FRAC_PI_2);
            let mut enclosure = Enclosure::new(Proof::numeral(4), size, SquareMeters::new(1e-4), door, live);
            enclosure.open = open;
            enclosure.salt = SALT;
            let board = Board { enclosure, leak, faces: Radians::new(bearing.to_radians()), conductivity: RIVER };
            Fed { board, device, leaked: 0.0 }
        });
        Self { net, fed: fed.to_vec() }
    }

    /// `dt` passes over them in the weather of `sample` under `sky`.
    pub fn stand(&mut self, sample: &Sample, sky: &Sky, dt: Seconds) {
        let weather = terrain_weather(sample, sky);
        for fed in &mut self.fed {
            let _ = fed.board.stand((sample, &weather), Meters::ZERO, dt, &mut self.net);
            if fed.board.enclosure.film().value() <= 0.0
                && let Some(device) = self.net.get_mut(fed.device)
                && !device.closed()
            {
                device.close();
                fed.leaked = 0.0;
            }
        }
        let _ = self.net.step(Seconds::new(0.02));
        for fed in &mut self.fed {
            let now = self.net.get(fed.board.leak).map_or(0.0, |l| l.current().value());
            fed.leaked = fed.leaked.max(now);
        }
    }

    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let net = self.net.save().map_err(|e| format!("saving the yard's power: {e}"))?;
        part::write(&(net, &self.fed), "the yard's power")
    }

    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (net, fed): (Vec<u8>, Vec<Fed>) = part::read(bytes, "the yard's power")?;
        self.net.load(&net).map_err(|e| format!("reading the yard's power: {e}"))?;
        self.fed = fed;
        Ok(())
    }

    /// What each board reads.
    pub fn readings(&self) -> impl Iterator<Item = Reads> + '_ {
        WAYS.iter().zip(&self.fed).map(|(&(way, _, open), fed)| Reads {
            way,
            open,
            leaked: Amps::new(fed.leaked),
            on: self.net.get(fed.device).is_some_and(ResidualCurrentDevice::closed),
        })
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{
        JoulesPerKilogram, Kelvin, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Pascals, Seconds,
        WattsPerSquareMeter,
    };
    use kn_weather::ground::Sky;
    use kn_weather_synoptic::{PrecipKind, Sample, Wind};

    use super::Post;

    fn westerly(mm_an_hour: f64, humidity: f64) -> Sample {
        Sample {
            pressure: Pascals::new(100_000.0),
            temperature: Kelvin::new(288.0).unwrap(),
            dew_point: Kelvin::new(if humidity > 0.9 { 287.5 } else { 278.0 }).unwrap(),
            humidity,
            wind: Wind { east: MetersPerSecond::new(10.0), north: MetersPerSecond::new(0.0) },
            gust: 0.0,
            cloud: [1.0, 0.0, 0.0],
            rate: KilogramsPerSquareMeterSecond::new(mm_an_hour / 3600.0),
            kind: if mm_an_hour > 0.0 { PrecipKind::Rain } else { PrecipKind::None },
            visibility: Meters::new(5_000.0),
            energy: JoulesPerKilogram::new(0.0),
            ..Sample::default()
        }
    }

    /// A westerly drives heavy rain at the board that looks west: with its door off it trips, shut beside it it does not,
    /// and those looking the other three ways stay on. When it has blown dry it is on again.
    #[test]
    fn driving_rain_trips_the_board_that_faces_it() {
        let mut post = Post::new();
        let second = Seconds::new(1.0);
        for _ in 0..10 {
            post.stand(&westerly(36.0, 0.98), &Sky::default(), second);
        }
        let on: Vec<bool> = post.readings().map(|r| r.on).collect();
        assert_eq!(on, [true, true, true, false, true], "{:?}", post.readings().collect::<Vec<_>>());
        let sun = Sky { sunlight: WattsPerSquareMeter::new(600.0), longwave: WattsPerSquareMeter::new(330.0) };
        for _ in 0..1800 {
            post.stand(&westerly(0.0, 0.5), &sun, second);
        }
        assert!(post.readings().all(|r| r.on));
    }
}
