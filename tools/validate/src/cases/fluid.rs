//! Oil and compressed air (`validation.md` §2.3 and §2.4).

mod actuate;
mod air;
mod line;
mod oil;

use crate::case::{Case, Tier};
use crate::outside::Outside;

pub(super) const CASES: &[Case] = &[
    Case {
        id: "HYD-01",
        about: "a sharp-edged orifice and a spool valve's metering",
        source: "Merritt, Hydraulic Control Systems, sections 3.2 and 5.2",
        tier: Tier::Ci,
        run: oil::orifice,
        outside: &[Outside::Modelica("HYD01", oil::orifice_model)],
    },
    Case {
        id: "HYD-02",
        about: "a line's loss, laminar and turbulent",
        source: "White, Fluid Mechanics, section 6.5; Haaland, J. Fluids Eng. 105(1), 1983",
        tier: Tier::Ci,
        run: line::line,
        outside: &[Outside::Modelica("HYD02", line::line_model)],
    },
    Case {
        id: "HYD-03",
        about: "a cylinder's force and speed, out and in",
        source: "Merritt, section 6.2; Esposito, Fluid Power with Applications, 7th ed., section 7.4",
        tier: Tier::Ci,
        run: oil::cylinder,
        outside: &[Outside::Modelica("HYD03", oil::cylinder_model)],
    },
    Case {
        id: "HYD-05",
        about: "a pump's and a motor's flow and torque with their losses",
        source: "Merritt, section 3.10; Esposito, sections 5.6 and 8.4",
        tier: Tier::Ci,
        run: oil::efficiency,
        outside: &[Outside::Modelica("HYD05", oil::efficiency_model)],
    },
    Case {
        id: "HYD-06",
        about: "a gas-charged accumulator filled slowly and fast",
        source: "ISO 5596; Esposito, section 7.10",
        tier: Tier::Ci,
        run: oil::accumulator,
        outside: &[Outside::Modelica("HYD06", oil::accumulator_model)],
    },
    Case {
        id: "HYD-07",
        about: "a load-sensing pump and pressure-compensated valves sharing its flow",
        source: "Manring, Hydraulic Control Systems, section 7.5; Jelali & Kroll, Hydraulic Servo-systems, ch. 3",
        tier: Tier::Ci,
        run: oil::load_sensing,
        outside: &[Outside::Modelica("HYD07", oil::load_sensing_model)],
    },
    Case {
        id: "HYD-10",
        about: "a reservoir heated by the oil a relief valve throttles into it",
        source: "Esposito, section 10.6; ASTM D341",
        tier: Tier::Gate,
        run: oil::heating,
        outside: &[Outside::Modelica("HYD10", oil::heating_model)],
    },
    Case {
        id: "PNE-01",
        about: "a receiver's fill, isothermal and adiabatic",
        source: "Beater, Pneumatic Drives, section 2.3; Moran & Shapiro, section 4.11",
        tier: Tier::Ci,
        run: air::fill,
        outside: &[Outside::Modelica("PNE01", air::fill_model)],
    },
    Case {
        id: "PNE-02",
        about: "air through a valve by its sonic conductance",
        source: "ISO 6358-1:2013, section 5.2; Beater, Pneumatic Drives, section 3.2",
        tier: Tier::Ci,
        run: line::valve,
        outside: &[Outside::Modelica("PNE02", line::valve_model)],
    },
    Case {
        id: "PNE-03",
        about: "a long air hose's drop, compressible and isothermal",
        source: "ISO 6358-1:2013; White, section 9.3; Beater, section 2.5",
        tier: Tier::Ci,
        run: line::air_line,
        outside: &[Outside::Modelica("PNE03", line::air_line_model)],
    },
    Case {
        id: "PNE-04",
        about: "an air cylinder's stall force, and its speed metered out",
        source: "Beater, Pneumatic Drives, section 4.3",
        tier: Tier::Ci,
        run: actuate::cylinder,
        outside: &[Outside::Modelica("PNE04", actuate::cylinder_model)],
    },
    Case {
        id: "PNE-05",
        about: "the water squeezed air drops, and its pressure dew point",
        source: "Alduchov & Eskridge, J. Appl. Meteor. 35(4), 1996; ASHRAE Fundamentals, ch. 1; ISO 8573-1",
        tier: Tier::Ci,
        run: actuate::condensate,
        outside: &[Outside::Modelica("PNE05", actuate::condensate_model)],
    },
    Case {
        id: "PNE-06",
        about: "a truck's and a trailer's air brakes, applied and released, and one chamber against its equations",
        source: "FMVSS 121 (49 CFR 571.121), S5.3.3 and S5.3.4; UN ECE R13, annex 6",
        tier: Tier::Gate,
        run: actuate::truck_brakes,
        outside: &[Outside::Modelica("PNE06", actuate::chamber_model)],
    },
];
