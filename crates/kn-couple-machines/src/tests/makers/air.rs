//! MKR-04: a workshop's 2.2 kW compressor, 250 L/min of free air into 100 L between 6 and 8 bar, and an impact wrench that
//! drinks 450 L/min through 15 m of 10 mm hose, on a 25 °C day at 70 % humidity.

use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_fluid::{AIR, ATMOSPHERE, Governor, Moisture, Pipe, Receiver, Supply, Walls, mixing_ratio, saturation};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, CubicMetersPerSecondPascal, Kelvin, Kilograms, KilogramsPerSecond, Meters,
    Pascals, Seconds, WattsPerKelvin,
};

use super::close;

const DT: f64 = 0.05;
/// A litre a minute of free air, in kg/s at 25 °C.
fn free(liters_per_minute: f64) -> f64 {
    ATMOSPHERE.value() / (AIR.constant.value() * day().value()) * liters_per_minute / 6e4
}
fn day() -> Kelvin {
    Kelvin::from_celsius(25.0).unwrap()
}

/// The compressor, its pressure switch and its tank. A shop's compressor stops where a truck's blows off, which its tank
/// cannot tell apart: the governor stands for the switch and the check valve.
struct Shop {
    net: Network<f64>,
    tank: Handle<Receiver>,
    switch: Handle<Governor>,
    trigger: Handle<Supply>,
    at: Node,
    clock: f64,
}

fn shop(walls: Walls) -> Shop {
    let mut net = Network::<f64>::default();
    let [line, at] = core::array::from_fn(|_| net.node(Domain::Pneumatic));
    let tank = net.add(Receiver::new(at, CubicMeters::new(0.1), AIR, walls, day()));
    // The pipe from the pump's head.
    net.add(Receiver::new(line, CubicMeters::new(5e-4), AIR, Walls::Isothermal, day()));
    let fad = CubicMetersPerSecond::from_liters_per_minute(250.0);
    net.add(Supply::free_air(line, fad, AIR, (ATMOSPHERE, day())));
    let valves = [CubicMetersPerSecondPascal::new(8e-8); 2];
    let cut = [Pascals::from_bar(6.0), Pascals::from_bar(8.0)];
    let switch = net.add(Governor::new(line, at, cut, valves, 0.4));
    let trigger = net.add(Supply::new(at, KilogramsPerSecond::ZERO));
    Shop { net, tank, switch, trigger, at, clock: 0.0 }
}

impl Shop {
    /// The seconds until its tank's gauge crosses `bar`, up or down, with the wrench's trigger pulled or not.
    fn until(&mut self, bar: f64, pulled: bool) -> f64 {
        *self.net.get_mut(self.trigger).unwrap() =
            Supply::new(self.at, KilogramsPerSecond::new(if pulled { -free(450.0) } else { 0.0 }));
        let (start, mut before) = (self.clock, self.gauge());
        let rising = before < bar;
        loop {
            self.net.step(Seconds::new(DT)).unwrap();
            self.clock += DT;
            let now = self.gauge();
            if (now >= bar) == rising {
                return self.clock - start - DT * (now - bar) / (now - before);
            }
            before = now;
            assert!(self.clock - start < 600.0, "stuck at {now} bar");
        }
    }

    fn gauge(&self) -> f64 {
        self.net.get(self.tank).unwrap().pressure().value() / 1e5
    }
}

/// The tank's stopwatch, its steel holding the air at the day's 25 °C: 189.5 s up from empty; 59.2 s from 8 to 6 bar at the
/// trigger with the pump still running, 200 L/min short; 47.4 s back once it is let go; then 26.3 s with the pump stopped
/// at 8 bar by its switch (197.4 L of free air at 450 L/min), which starts it again at 6. 5 %.
#[test]
fn mkr_04_the_wrench_runs_for_as_long_as_the_tank_holds() {
    let mut s = shop(Walls::Isothermal);
    let up = s.until(7.98, false);
    let on = s.until(6.0, true);
    let back = s.until(7.98, false);
    for _ in 0..100 {
        s.net.step(Seconds::new(DT)).unwrap();
    }
    assert!(s.net.get(s.switch).unwrap().unloaded(), "the switch let it run past 8 bar");
    let off = s.until(6.0, true);
    s.net.step(Seconds::new(DT)).unwrap();
    assert!(!s.net.get(s.switch).unwrap().unloaded(), "the switch left it off at 6 bar");
    println!("up {up:.1} s, down {on:.1} s with the pump and {off:.1} s without, back {back:.1} s");
    for (got, want) in [(up, 189.5), (on, 59.2), (back, 47.4), (off, 26.3)] {
        assert!(close(got, want, 0.05), "{got} s, not {want}");
    }
}

/// A real tank's 1.26 m² of steel takes the air's heat at some 12 W/(m² K) (a gas stirred by its own jet; an estimate), so
/// it fills between the insulated tank's 135.4 s and the isothermal one's 189.5 s: 150 to 185 s on the wall clock, and warm.
#[test]
fn mkr_04_a_real_tank_is_warm_and_full_sooner() {
    let mut s = shop(Walls::Conducting(WattsPerKelvin::new(15.0)));
    let up = s.until(7.98, false);
    let warm = s.net.get(s.tank).unwrap().temperature().unwrap().value() - day().value();
    println!("up {up:.1} s, {warm:.1} K warm");
    assert!((150.0..185.0).contains(&up) && warm > 5.0, "{up} s, {warm} K");
}

/// The hose: 450 L/min from 7 bar loses 0.21 bar in 15 m of 10 mm bore (Darcy-Weisbach at a mean 9.6 kg/m³ and 11 m/s,
/// Crane TP-410). 5 %.
#[test]
fn mkr_04_the_hose_takes_a_fifth_of_a_bar() {
    let mut net = Network::<f64>::default();
    let [from, to] = core::array::from_fn(|_| net.node(Domain::Pneumatic));
    let seven = Pascals::from_bar(7.0);
    let store =
        |n, litres: f64| Receiver::new(n, CubicMeters::new(litres / 1e3), AIR, Walls::Isothermal, day()).charged(seven);
    net.add(store(from, 1e6));
    net.add(store(to, 0.1));
    net.add(Pipe::new(from, to, (Meters::new(0.010), Meters::new(15.0)), AIR, day()));
    net.add(Supply::new(to, KilogramsPerSecond::new(-free(450.0))));
    for _ in 0..200 {
        net.step(Seconds::new(DT)).unwrap();
    }
    let drop = (net.potential(from) - net.potential(to)) / 1e5;
    println!("{drop:.3} bar in the hose");
    assert!(close(drop, 0.21, 0.05), "{drop} bar");
}

/// An hour's running at 250 L/min, the air cooling to 20 °C in the tank at 8 bar: 241 g of water goes in as vapour and 30 g
/// leaves as vapour through the wrench, so the drain cup takes 210 mL. 10 %.
#[test]
fn mkr_04_an_hour_fills_a_glass_from_the_drain() {
    let cool = Kelvin::from_celsius(20.0).unwrap();
    let pressure = Pascals::from_bar(8.0) + ATMOSPHERE;
    let damp = mixing_ratio(saturation(day()) * 0.70, ATMOSPHERE);
    let held = Kilograms::new(pressure.value() * 0.1 / (AIR.constant.value() * cool.value()));
    let step = Kilograms::new(free(250.0));
    let mut water = Moisture::new(held, mixing_ratio(saturation(cool), pressure));
    for _ in 0..3600 {
        water.step((step, damp), (step, held), pressure, cool);
    }
    let cup = water.drain().value() * 1e3;
    println!("{cup:.0} mL in the cup");
    assert!(close(cup, 210.0, 0.10), "{cup} mL");
}
