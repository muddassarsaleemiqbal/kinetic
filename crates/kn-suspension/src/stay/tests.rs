//! A bonnet's strut of 150 N and 265 mm.

use super::*;

const fn strut() -> Stay {
    Stay::new(Newtons::new(150.0), Meters::new(0.265))
}

fn at(celsius: f64) -> Kelvin {
    Kelvin::from_celsius(celsius).unwrap()
}

/// All the way out at 20 °C it pushes with what it is sold as, and in, a quarter to a third more, as ACE print of theirs. Its force goes by 3.3 % for 10 K to a tenth of that, as makers say.
#[test]
fn it_pushes_as_makers_print() {
    let s = strut();
    let [out, inward] = [0.0, 0.265].map(|x| s.gas(Meters::new(x), at(20.0)).0.value());
    let cold = s.gas(Meters::new(0.0), at(-20.0)).0.value();
    println!("{out} {inward} {cold}");
    assert!((out - 150.0).abs() < 1e-9 && (0.24..0.36).contains(&(inward / out - 1.0)));
    let loses = (1.0 - cold / out) / 4.0;
    assert!((loses / 0.033 - 1.0).abs() < 0.1, "{loses}");
    // By hand: 4 cm³ of rod in 62 of room.
    let (gas, stiff) = s.gas(Meters::new(0.1), at(20.0));
    let on = s.gas(Meters::new(0.101), at(20.0)).0.value() - gas.value();
    assert!((on * 1e3 / stiff - 1.0).abs() < 0.01, "{on} {stiff}");
}

/// With the load off, it comes out at a few decimetres a second and is nearly stopped by its oil at the end.
#[test]
fn it_comes_out_slowly_and_lands_softly() {
    let s = strut();
    // A kilogram on its end.
    let (mut length, mut speed, mut time) = (s.long.value() - 0.265, 0.0_f64, 0.0);
    let (mut most, mut lands) = (0.0_f64, 0.0);
    let dt = 1.0 / 2400.0;
    while length < s.long.value() && time < 10.0 {
        let p = s.push(Meters::new(length), MetersPerSecond::new(-speed), at(20.0));
        speed = (speed + dt * (p.force + p.damping * speed)) / (1.0 + dt * p.damping);
        length += dt * speed;
        time += dt;
        most = most.max(speed);
        lands = speed;
    }
    println!("{time} s, {most} m/s, lands at {lands}");
    assert!((0.7..2.0).contains(&time) && (0.2..0.5).contains(&most) && lands < 0.3 * most);
}

/// Ten years take four tenths of its gas in a mild climate, and more of one that has run its life's travel; a hot one goes faster.
#[test]
fn it_goes_flat_over_the_years() {
    let after = |ran: f64, celsius: f64| {
        let mut s = strut();
        s.runs(Meters::new(-ran));
        s.ages(Seconds::new(10.0 * YEAR), at(celsius));
        s.left
    };
    let [mild, worn, hot] = [after(0.0, 20.0), after(10_000.0, 20.0), after(0.0, 35.0)];
    println!("{mild} {worn} {hot}");
    assert!((mild - (-0.5_f64).exp()).abs() < 1e-9 && worn < mild && hot < mild);
}
