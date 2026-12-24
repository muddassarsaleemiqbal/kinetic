//! What the panel reads off the bench: the weather at the map's centre, and each bench's own readings, with what the
//! bench is still to carry named.

use kn_stress::machines::cold::Phase;
use kn_stress::weather::{Item, Lanes, Reached, Stand, Storm, WeatherBench};
use kn_units::{Kelvin, Meters, MetersPerSecond};
use kn_weather::Deck;
use kn_weather_lightning::{LightningStrikeEvent, TargetKind, thunder_delay};
use kn_weather_surface::comfort::{frostbite, wind_chill};
use kn_weather_synoptic::PrecipKind;

use crate::sim::Lab;

/// The test crane's in-service wind limit at the boom tip, m/s (WTH-18: its load chart's `v_i`, EN 13000).
const CRANE_LIMIT: f64 = 9.8;
/// How high a person's eyes are.
const EYES: Meters = Meters::new(1.8);
/// The short year, days (`kn_weather_synoptic::Calendar`'s default).
const YEAR: f64 = 112.0;

/// The map's middle, m east and north.
fn middle(storm: &Storm) -> (Meters, Meters) {
    if let Some(yard) = storm.yard() {
        return yard.place();
    }
    let grid = storm.weather().grid();
    let half = Meters::new(0.5 * crate::map::real(grid.size()) * grid.spacing().value());
    (half, half)
}

/// The day of the short year, the first of it day 1 as its METAR counts, and the time of day, from the storm's clock.
pub(crate) fn clock(storm: &Storm) -> String {
    let now = storm.now().value();
    let day = (now / 86_400.0).floor().rem_euclid(YEAR) + 1.0;
    let minutes = (now.rem_euclid(86_400.0) / 60.0).floor();
    format!("day {day:.0} of the short year, {:02.0}:{:02.0}", (minutes / 60.0).floor(), minutes.rem_euclid(60.0))
}

/// The weather at the map's centre.
pub(crate) fn centre(storm: &Storm) -> String {
    let (east, north) = middle(storm);
    let Some(w) = storm.weather().weather(east, north) else { return "no weather at the centre".to_owned() };
    let cloud = w.cloud.iter().copied().fold(0.0, kn_math::det::max);
    format!(
        "centre: {:.1} hPa, {:.1} °C{}, wind {:.1} m/s, {} {:.1} mm/h, cloud {:.0} %, sight {:.1} km, storm {:.0} J/kg",
        w.pressure.value() / 100.0,
        w.temperature.value() - 273.15,
        felt(w.temperature, w.wind.speed()) + &heat(storm, (east, north)),
        w.wind.speed().value(),
        falling(w.kind),
        w.rate.value() * 3_600.0,
        cloud * 100.0,
        storm.weather().sight(east, north, EYES).unwrap_or(w.visibility).value() / 1_000.0,
        w.energy.value(),
    )
}

/// How cold the wind makes air at `air` feel, in words, and how soon it freezes bare skin; nothing where it feels no colder.
fn felt(air: Kelvin, wind: MetersPerSecond) -> String {
    let felt = wind_chill(air, wind);
    if felt.value() > air.value() - 0.5 {
        return String::new();
    }
    let bites = frostbite(felt).map_or(String::new(), |t| format!(", freezing skin in {:.0} min", t.value() / 60.0));
    format!(" (feels {:.0} °C{bites})", felt.to_celsius())
}

/// The heat a person works in out there, as ISO 7243's index in the sun and in the shade, where it weighs on heavy work; nothing under 23 °C.
fn heat(storm: &Storm, at: (Meters, Meters)) -> String {
    let index = |shaded| storm.outdoors(at, shaded).map_or(f64::NAN, |around| around.wbgt().to_celsius());
    let (sun, shade) = (index(false), index(true));
    if sun > 23.0 { format!(" (WBGT {sun:.0} °C, {shade:.0} in the shade)") } else { String::new() }
}

/// How fast the bench's clock runs against the real one, each frame being a 60th of a second of weather and
/// `real` ms of real time.
pub(crate) fn pace(real: f64) -> String {
    let rate = (1_000.0 / 60.0) / real.max(1e-3);
    if rate >= 0.95 {
        "the weather's clock keeps real time".to_owned()
    } else {
        format!("at {:.0} fps the weather's clock runs at {rate:.2} of real time (T skips ahead)", 1_000.0 / real)
    }
}

/// What is falling, in words.
const fn falling(kind: PrecipKind) -> &'static str {
    match kind {
        PrecipKind::None => "nothing falling",
        PrecipKind::Drizzle => "drizzle",
        PrecipKind::Rain => "rain",
        PrecipKind::FreezingRain => "freezing rain",
        PrecipKind::Sleet => "sleet",
        PrecipKind::WetSnow => "wet snow",
        PrecipKind::DrySnow => "dry snow",
        PrecipKind::Hail => "hail",
    }
}

/// The bench's own readings, line by line.
pub(crate) fn bench(lab: &Lab) -> Vec<String> {
    let storm = &lab.storm;
    match lab.bench {
        WeatherBench::Map => {
            let mut out = vec!["T +1 h, Shift+T +24 h; +30 d waits for the speed pass".to_owned()];
            out.extend(storm.river().map(crate::river::words));
            out.extend(lab.forecast.iter().flat_map(|f| crate::outlook::lines(storm, f)));
            out
        }
        WeatherBench::Sky => sky(storm),
        WeatherBench::Ground => {
            let mut out = ground(storm);
            out.extend(lab.lanes.iter().flat_map(stops));
            out.extend(lab.plough.iter().map(crate::plough::words));
            out.extend(lab.avalanche.iter().map(crate::avalanche::words));
            out.extend(lab.bridges.iter().map(crate::bridge::words));
            out.extend(lab.snowed.iter().map(crate::snowed::words));
            out
        }
        WeatherBench::Wind => {
            let mut out = wind(storm);
            out.extend(lab.stand.iter().flat_map(|s| starts(s, lab.cranked)));
            out.extend(lab.woods.iter().flat_map(crate::woods::words));
            out.extend(lab.tarped.iter().map(crate::tarped::words));
            out
        }
        WeatherBench::Lightning => lightning(lab),
        WeatherBench::Monster(..) => {
            let mut out = lightning(lab);
            out.extend(wind(storm).into_iter().take(1));
            out.extend(reached(storm));
            out
        }
    }
}

/// What else a monster scene's weather reaches: its vehicles, its craft offshore and the sea under them, and its parked
/// vehicles.
fn reached(storm: &Storm) -> Vec<String> {
    let marked: Vec<Reached> = storm.reaches().into_iter().map(|(_, what, _)| what).collect();
    let mut out: Vec<String> = crate::reached::told(&marked).into_iter().collect();
    if let Some(site) = storm.site() {
        out.push(format!("{} machines on the site under the rain and the wind", site.machines()));
    }
    if let Some(craft) = storm.offshore() {
        out.push(format!(
            "boats and helicopters off the west coast, on a sea {:.1} m high",
            craft.sea().height().value()
        ));
    }
    if let Some(parked) = storm.parked() {
        let stood = parked.stood();
        let (open, all) = stood.cars;
        out.push(format!(
            "{all} parked, {open} in the open: packs down {:.2} % at most; chipped panels lost {:.1} µm, {:.1} µm in \
             a shed",
            stood.fade * 100.0,
            stood.rust.0.value() * 1e6,
            stood.rust.1.value() * 1e6,
        ));
        out.push(format!(
            "their brake fluid holds {:.2} % water at most and boils at {:.0} °C",
            100.0 * stood.brakes.0,
            stood.brakes.1.to_celsius()
        ));
        if let Some((cold, hot)) = stood.roof {
            out.push(format!("roofs from {:.0} to {:.0} °C", cold.to_celsius(), hot.to_celsius()));
        }
    }
    out
}

/// The clouds overhead, in words.
fn clouded(decks: [Option<Deck>; 3]) -> String {
    let names = ["low", "middle", "high"].into_iter().zip(decks).filter_map(|(name, deck)| deck.map(|_| name));
    let all: Vec<&str> = names.collect();
    if all.is_empty() { "clear overhead".to_owned() } else { format!("{} cloud overhead", all.join(" and ")) }
}

/// The sun and the light over the map's centre.
fn sky(storm: &Storm) -> Vec<String> {
    let (east, north) = middle(storm);
    let Some(light) = storm.weather().sunlit(storm.now(), east, north, Meters::new(0.0)) else {
        return vec!["no light at the centre".to_owned()];
    };
    let height = 90.0 - light.sun.zenith.value().to_degrees();
    let mut out = vec![
        format!("sun {height:.1}° up, {:.0}° from north", light.sun.azimuth.value().to_degrees()),
        format!(
            "{}: sunlight {:.0} W/m² ({:.0} direct, {:.0} diffuse), the sky's longwave {:.0} W/m²",
            clouded(storm.weather().overhead(east, north)),
            light.sunlight.global.value(),
            light.sunlight.direct.value(),
            light.sunlight.diffuse.value(),
            light.longwave.value(),
        ),
        format!("the sea off the coast {:.1} °C", storm.weather().sea(storm.now()).to_celsius()),
    ];
    out.extend(storm.yard().into_iter().flat_map(kn_stress::weather::Yard::readings).map(|s| crate::yard::words(&s)));
    if let Some(yard) = storm.yard() {
        out.push(crate::wire::words(&yard.line()));
        out.push(crate::fitted::power(&yard.fittings().shed()));
        out.push(crate::fitted::boom(&yard.fittings().boom()));
        let cars = [Item::BlackOut, Item::WhiteOut].into_iter().zip(yard.fittings().cars());
        out.extend(cars.map(|(item, car)| crate::fitted::glass(item, &car)));
        out.push(crate::fitted::headlamps(&yard.fittings().headlamps()));
        out.push(crate::fitted::door(&yard.fittings().door()));
        out.extend(yard.fittings().cars()[0].heated.map(|h| crate::fitted::heated(&h)));
        out.push(crate::fitted::bonnet(&yard.fittings().hood()));
        let [black, white] = yard.tops().map(|top| crate::yard::battered(&top));
        out.push(crate::yard::boards(yard.post()));
        out.push(format!("B lets hail fall; black pickup {black}; white {white}"));
    }
    out
}

/// The ground's water, ice and snow at the site.
fn ground(storm: &Storm) -> Vec<String> {
    let (east, north) = middle(storm);
    let Some(cover) = storm.weather().cover(east, north) else { return vec!["no ground at the site".to_owned()] };
    vec![
        format!(
            "site's road film {:.3} mm water, {:.3} mm ice; snow {:.2} mm water",
            cover.film.water.value(),
            cover.film.ice.value() / 0.917,
            cover.snow.water.value(),
        ),
        "the mud plot (drawn 1 km wide at the centre) takes this rain each second; its ground is the terrain lab's"
            .to_owned(),
    ]
}

/// The braking lanes: how each pickup's stop goes.
fn stops(lanes: &Lanes) -> Vec<String> {
    let treads = if lanes.worn() { "1.6 mm" } else { "new" };
    let held = if lanes.busy() { " (the weather waits for them)" } else { "" };
    let mut out =
        vec![format!("five pickups stop from 80 km/h on {treads} treads{held}; B again, N on the other treads")];
    out.extend(lanes.rows().map(|(laid, grip, cars)| crate::lanes::words(laid, grip, cars.reading())));
    out
}

/// The gauges: the first on a boom tip against the crane's limit, the second on a mast.
fn wind(storm: &Storm) -> Vec<String> {
    let mut out: Vec<String> = storm
        .gauges()
        .take(2)
        .map(|(gauge, reading)| {
            let v = reading.value();
            let alarm = if gauge.height.value() > 20.0 && v > CRANE_LIMIT { ", over the crane's limit" } else { "" };
            format!("gauge {:.0} m up: {v:.1} m/s{alarm}", gauge.height.value())
        })
        .collect();
    if out.is_empty() {
        out.push("no gauges on this bench".to_owned());
    }
    let bursts = storm.weather().bursts();
    if let Some(hardest) = bursts.iter().map(|b| b.peak.value()).max_by(f64::total_cmp) {
        out.push(format!("downbursts on the map: {}, {hardest:.0} m/s outward at the hardest", bursts.len()));
    }
    out
}

/// The cold-start stand: each engine's aid and how its start went.
fn starts(stand: &Stand, cranked: bool) -> Vec<String> {
    let told = if cranked { "K soaks them again and cranks" } else { "K cranks them" };
    let mut out = vec![format!("three 4.5 l diesels soaked at {:.0} °C; {told}", stand.celsius())];
    for (aid, r, started) in stand.readings() {
        let went = match (r.phase, started) {
            _ if !cranked => "standing".to_owned(),
            (_, Some(t)) => format!("started after {t:.1} s, {:.0} rpm", r.rpm),
            (Phase::Glowing, _) => format!("plugs heating, {:.1} V", r.volts),
            (Phase::Failed, _) => format!("did not start, down to {:.1} V", r.least_volts),
            _ => format!("cranking at {:.0} rpm, {:.0} A, {:.1} V", r.rpm, r.starter_amps, r.volts),
        };
        out.push(format!("{}: {went}", aid.name()));
    }
    out
}

/// What lightning did to the town, and the last strike's thunder at the map's centre.
fn lightning(lab: &Lab) -> Vec<String> {
    let storm = &lab.storm;
    let Some(town) = storm.town() else {
        let mut out = vec![format!("no town here; L strikes a pickup: {} left with a holed tyre", storm.holed())];
        out.extend(crate::fitted::driven(storm));
        out.extend(lab.last.as_ref().and_then(|last| thunder(storm, last, lab.landed)));
        return out;
    };
    let t = town.tally();
    let (trips, arcs, guarded) = town.state();
    let (spans, feeders) = town.size();
    let wire = if lab.wired { "an earthed wire over all" } else { "no earthed wire (O)" };
    let mut out = vec![
        format!("town: {spans} spans on {feeders} feeders, {guarded} spans behind arresters, {wire}"),
        format!(
            "strikes {} (lines {}, cranes {}): {} flashovers, {} clamped, {} arresters failed; {trips} trips, \
             {arcs} arcs",
            t.strikes, t.on_lines, t.on_cranes, t.flashovers, t.clamped, t.failed
        ),
    ];
    let (ice, down) = town.iced();
    if ice.value() > 0.0 || down > 0 || town.fallen() > 0 {
        let poles = town.fallen();
        out.push(format!("{:.0} mm of ice on its lines, {down} spans and {poles} poles down", ice.value() * 1e3));
    }
    out.extend(lab.last.as_ref().and_then(|last| thunder(storm, last, lab.landed)));
    out.push("L strikes the town: storms strike anywhere under them, and the town is a 64th of the map".to_owned());
    if let Some(yard) = &lab.masts {
        out.push(format!(
            "the {:.0} kA, {:.1} C round on the masts; M brings the next, G takes the town's arresters {}",
            yard.stroke().peak.value() * 1e-3,
            yard.charge().value(),
            if lab.guarded { "off" } else { "back on" },
        ));
        out.extend(yard.struck().iter().map(crate::mast::words));
        if yard.ring().play() > Meters::ZERO {
            out.push(format!("the crane's ring spalls and rocks by {:.1} mm", yard.ring().play().value() * 1e3));
        }
    }
    out
}

/// What the `last` strike, landed at `then`, went to, and its thunder on its way to the map's centre or heard there.
fn thunder(storm: &Storm, last: &LightningStrikeEvent, then: f64) -> Option<String> {
    let (east, north) = middle(storm);
    let far = kn_math::det::hypot(last.landed.east.value() - east.value(), last.landed.north.value() - north.value());
    let what = match last.target {
        Some((TargetKind::Line, _)) => "a line",
        Some((TargetKind::Machine, id)) if Storm::is_vehicle(id) => "a pickup, its driver safe in the steel cab",
        Some((TargetKind::Machine, _)) => "a crane",
        Some(_) => "a tall thing",
        None => "open ground",
    };
    let air = storm.weather().weather(east, north)?.temperature;
    let left = thunder_delay(Meters::new(far), air).value() - (storm.now().value() - then);
    let heard =
        if left > 0.0 { format!("its thunder is here in {left:.0} s") } else { "its thunder has come".to_owned() };
    Some(format!("last strike on {what}, {:.1} km off: {heard}", far / 1e3))
}
