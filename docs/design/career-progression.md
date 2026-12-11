# Career: progression and the world's reactions

Domain specification for how the career opens up (the depth ladder, licences and certificates as in-world tests, the
logbook, reputation, assists, lessons, the sandbox) and how the world reacts around the company (storms, outages,
traffic, seasons, time skips, paid vehicle moves, machines left on site). Part of the career design; the master is
[`career.md`](career.md). Crates: `kn-licence` and `kn-company` (headless, group `career`), with world access and
skips in `kn-couple-career`.

**Sources:** ISO 15513:2000 (crane operators, slingers and signallers); Directive 2006/126/EC (driving licences);
Directive 2007/59/EC (train drivers); Directive 2009/128/EC (pesticide users); EN 50110-1:2013 (operation of
electrical installations); IEC 60364-6:2016 (verification); the FAA's Airman Certification Standards and Practical
Test Standards (U.S. government works); the IALA Maritime Buoyage System. Full list in §9.

---

## 1. Principles

- **No XP, no levels, no skill points.** The player's skill is the progression: what they can do in the cab, on foot
  and in the builder. The game records what they did (the logbook), never a score of how good they are.
- **What opens comes from the world:** a licence passed in a test, a building bought, a reputation earned with real
  customers, a machine owned or hired.
- **Nothing is locked that the player owns.** On their own land, the player may drive, operate and fly anything they
  own or hire; licences gate paid work and public roads, airspace and railways, as in reality.
- **Every gate says why** in plain words, and what would open it.

---

## 2. The depth ladder and fading hints

The ladder of `career.md` §2.4 (start an engine, fix a fault, wire a lamp, plumb a hose, build a sub-assembly, build a
machine) is met through real contracts. Help follows the player's real record:

- **Start hints** (plan §12.3) show for each machine class's procedure until the logbook shows the player has done it
  unaided three times; then they stop showing on their own, and can be turned back on.
- **Diagnosis hints** on the clipboard are always available in the plain layer; the logbook only changes their tone
  ("You've seen this before: the earth strap").
- **Kits and lessons** are offered when a contract first needs a step ("New to synchronising? The lesson kit takes
  about 20 minutes"), never forced.

---

## 3. Licences and certificates as in-world tests

### 3.1 The tests

| Licence or certificate | Real basis | Needed for | The test in the world |
| --- | --- | --- | --- |
| Car and light trailer | Directive 2006/126/EC, categories B and BE | Held at start | — |
| Tractor on public roads | Directive 2006/126/EC, category T | Farm work and haulage by tractor on roads | A short road drive with a trailer at the town's test centre |
| Heavy vehicle | Directive 2006/126/EC, categories C and CE | The five-axle crane and any heavy vehicle on public roads | Vehicle checks, a reversing exercise, a road drive with the examiner beside the player |
| Plant operator, per class | Site competence schemes; ISO 7130 operator training method | Excavators, dozers, wheel loaders, dump trucks and telehandlers on building plots and at the quarry | Tasks on the quarry's test ground: dig to a line, load a truck, travel a course |
| Crane operator, slinger and signaller | ISO 15513 | Paid lifting with a mobile crane | Set-up (outriggers, mats, configuration); a course of lifts with a test load through the chart's range; placing within tolerance; load swing kept small; a sling selection task |
| Electrical: installation and switching | EN 50110-1 (skilled and instructed persons); IEC 60364-6 | Power contracts on installations and the grid; the airport blackout | Verify a test installation (insulation resistance, continuity, earth loop impedance, RCD trip times); a switching exercise on the training substation with the five safety rules |
| Pesticide application | Directive 2009/128/EC | Paid spraying | Calibrate a sprayer; spray a test plot within rate and wind limits |
| Private pilot, helicopter or aeroplane | ICAO Annex 1; FAA certification standards | Flying one's own aircraft beyond one's own land | Pre-flight; take-off and landing (normal and crosswind for the aeroplane; hover and quick stop for the helicopter); a cross-country leg; an emergency (engine failure; autorotation) |
| Commercial pilot | As above, tighter tolerances | Paid flying | The private test's tasks at commercial tolerances, plus a sling-load task for the helicopter |
| Boat master | National small commercial vessel schemes; IALA buoyage | Paid boat work | Berthing, a tow, a pilotage passage by the buoys |
| Train driver | Directive 2007/59/EC, with route knowledge | Driving freight trains on the network | A brake continuity test; a run on the line obeying signals and speed limits; stops at marks within tolerance |

### 3.2 How a test works

- **Where:** a test centre in the world (the town's driving test centre, the quarry's test ground, the airport's flight
  school, the harbour, the rail depot, the training substation).
- **Who:** an examiner, a person in the world, who rides with the player or watches from the ground.
- **Judged by measures,** the same kind contracts use (`career-contracts.md` §4): a lift placed within tolerance, a
  stop within its mark, altitude, heading and airspeed held within the public certification standards' tolerances, an
  installation's test values recorded correctly. The examiner's sheet shows each item, met or not, with the reason.
- **Booking and fees:** a test is booked for a slot (a few game hours to a day ahead) and has a fee in the region's
  real range.
- **Retakes:** after a fail, a retake can be booked from the next game day.
- **No minimum logged hours.** Real licences require training hours (a private pilot's forty or so). The game asks only
  that the test is passed: required hours would be a grind, and the test already shows whether the player can fly.
  The logbook still records the hours.
- **Practice:** on the player's own land with owned or hired machines, in the lessons, or in the sandbox.

---

## 4. The logbook

The logbook records, from the machines' own meters while the player was at the controls:
- hours per machine class, kilometres, flights and landings, train runs;
- contracts by kind, and notable work (the heaviest lift, the longest train, the biggest load supplied);
- tests passed, with their dates.

It is diegetic first: certificates hang on the office wall, and the logbook lies on the desk. The engineering layer
shows its tables. It drives the fading hints (§2), and gives the player their own story ("1,000 hours on cranes").

---

## 5. What opens when

### 5.1 The usual order

| Stage | What typically opens | What opens it |
| --- | --- | --- |
| First hour | Small haulage, first workshop job | Start |
| First evening | Hired backhoe digs, small set hires, recoveries | Hire; reputation with first customers |
| First weeks | Tractor work, heavy vehicle on roads, plot digs, first plot lifts with a hired crane and the plain lift plan | Tractor and heavy vehicle tests; plant operator certificates |
| First months | Storm power work, parallel sets, the 250 kVA set, maker installations | Electrical certificate; power reputation |
| Later | Paid lifting with an owned crane; complex lifts with plans as deliverables | Crane certificate; lifting reputation |
| Later | Line patrols, sling loads, charter flights | Pilot licences |
| Later | Freight trains, harbour work | Train driver licence; boat master; a siding or dock owned or rented |
| When the storm comes | The airport blackout | Power pre-qualification (`career-contracts.md` §3.4.4) |

The order is a consequence, not a script: a player who wants to fly first can take the pilot tests early and hire an
aircraft.

### 5.2 Reputation

Per sector and per customer (`career-contracts.md` §5.4). It opens calls and tenders, and shows only as customers'
words in the plain layer.

### 5.3 Assists are devices, not perks

Every assist the plan allows (§12.3) is a real part with a price, fitted in a bay: an automatic gearbox, cruise
control, ABS, a crane's load moment indicator, a hover-hold, an autopilot, an excavator's or dozer's grade-control
system (a laser or satellite receiver and its controller on the machine, as real machine control is). A player who
wants help buys it and fits it; nothing is unlocked by progress.

---

## 6. Lessons and the sandbox

### 6.1 Lessons in career

Lessons (plan §24.3) are kits in career (`career-workshop.md` §5): Ohm's law with a lamp, a relay latch, star-delta
starting, synchronising two sets, a load-sensing circuit, bleeding air brakes. They are cheap, short, never required,
and offered when a contract first needs what they teach.

### 6.2 The sandbox, a parallel mode

- **Everything open:** every family and machine, no money, no licences, build anywhere (plan §12.2).
- **The same world**, with time and weather controls (career's input to `weather.md` §9.3 Q2: full controls in
  sandbox, the seeded simulation in career).
- **Missions:** special contracts (the airport blackout among them) playable standalone from a missions list.
- **Separate saves:** a sandbox design enters a career only by buying its parts in a bay that fits it
  (`career.md` §8).

---

## 7. The world reacts

### 7.1 Storms

- **Before:** the 72-hour forecast (`weather.md` §4.1) warns; customers book standby sets; cranes must be secured
  (slewed free, boom lowered as the chart requires); the player may pre-stage machines.
- **During:** the solvers make the faults: lightning flashovers and arrester failures, conductors down from wind or
  ice, trees across lines and roads, landslides on cut slopes, floods (`weather-precip.md`,
  `world-places-validator.md` §2.1).
- **After:** outage, clearance, flood pumping and repair needs appear (`career-contracts.md` §2.1). How often storms
  come is `weather.md` §9.3 Q1.

### 7.2 Outages cascade, really

A de-energised bus takes its real loads with it: the water pumping station stops and the town's water pressure falls
(hydrants weaken); fuel stations' submersible pumps stop and their dispensers are dead; traffic signals go dark and AI
traffic slows; street lights are out. Each is a real network consequence, and each can be a need.

### 7.3 Traffic

Travel times are real on the route layer. A road contract that closes a lane puts out real traffic management (cones,
barriers, temporary signals from the catalogue), and the route layer diverts AI traffic around a closure, whose
real delay is the value of delay for clearance contracts.

### 7.4 Seasons

- **Farming:** the crop calendar from the crop grids (`world-buildings-vegetation.md`): ploughing after harvest,
  seedbeds before sowing, spraying in spring, hay in early summer, haulage at harvest.
- **Winter:** frozen or waterlogged ground limits earthworks through the terrain's real trafficability; snow clearance
  and recovery work rise; cold starts get harder (`machines-engines.md`).
- **Summer:** events in place calendars bring generator hire; long days.
- **Night:** real darkness; night work needs real lights (lighting towers, work lamps).
- The career's farming line works best with a compressed seasonal year (`weather.md` §9.3 Q4, option B; `career.md`
  §14.2).

### 7.5 Time and skips

- **Sleep** in an owned bed (the base's bunk), in a vehicle's cab, or in a paid room in town; **wait** anywhere.
- **A skip stops at the first event** that needs the player:
  - an emergency call, when the company is on call;
  - an alarm from a machine with telemetry (its controller's modem part, `computers.md`);
  - a contract deadline drawing near, at a lead the player sets;
  - a forecast warning;
  - a scheduled step in a contract in hand (a customer's load change);
  - a predicted threshold, computed in closed form from the present state (a set's fuel low at its present load, a
    battery's charge at its standby drain, a tank's level at its draw).
- **What advances during a skip:** machines and contracts advance in closed form between those events: steady loads,
  fuel burned at the load, wear and corrosion through `advance_calendar` (`damage-wear-wear-faults.md` §5.3), batteries
  through their self-discharge (`machines-storage.md`), the world's LOD3 agents on their schedules (`lod.md`). The
  closed forms are checked against live runs (`CAR-36`).
- **Skips earn nothing by themselves** (`career.md` T8): a set on hire earns its day rate whether the player watches or
  sleeps, and burns its fuel and wears either way.

### 7.6 Paid vehicle moves (fast travel)

- Only between places the company owns (plan §12.3), only for the company's vehicles.
- Priced as the real move (`career-economy.md` §6): a low-loader for a machine that cannot drive on roads, a driver's
  time and fuel for one that can.
- The vehicle is moved out of sight along the route layer; the player travels with it, and the journey's game time
  passes as a skip that stops at events (§7.5).

### 7.7 Machines left on site

Player-owned vehicles and machines persist everywhere, always (`lod.md` §8.3, item 3). What happens to them is real:
- **Running machines keep running** at LOD2 (`lod.md` §8.3, item 2): a set on a supply contract keeps the customer
  powered and burns fuel; when the tank is empty it stops, and a supply contract's `BusQuality` measure fails as the
  lights go out.
- **Weather acts:** rain on open cabs and connectors, snow load on roofs and booms, cold soak, batteries
  self-discharging, corrosion at the site's corrosivity.
- **On a customer's site** after the contract ends: 48 game hours' grace, then a daily storage charge.
- **On a public road:** after a few hours the police have it towed to the impound, with a fine and a recovery charge,
  as real authorities do.
- **Hired machines** keep their hire running until returned.
- **No theft or vandalism** (`career.md` T15).

---

## 8. Validation cases

| ID | Case | Expected | Tier |
| --- | --- | --- | --- |
| `CAR-36` | Skip with a 250 kVA set at 60 % load and a half tank; compare with live running | Skip stops before fuel low within 1 game minute of the live time; fuel and wear match within 0.5 % | CI |
| `CAR-37` | Crane test: one lift placed 80 mm off against a 50 mm tolerance, one with swing over the limit | Fail, with both items named on the sheet | CI |
| `CAR-38` | Start hints after three unaided starts of the same class | Hints stop showing; turned back on by the setting | CI |
| `CAR-39` | The backhoe left on a public road; the set left running on a supply contract until empty | Towed after the set time with fine and charge; the set stops and the supply measure fails | Gate |

`CAR-30` (the first hour) and the agent-player runs are in `career.md` §6 and §11.

---

## 9. References

- ISO 15513:2000. *Cranes — Competency requirements for crane drivers (operators), slingers, signallers and
  assessors.*
- ISO 7130:2013. *Earth-moving machinery — Operator training — Content and methods.*
- Directive 2006/126/EC of the European Parliament and of the Council on driving licences.
- Directive 2007/59/EC on the certification of train drivers operating locomotives and trains on the railway system in
  the Community.
- Directive 2009/128/EC establishing a framework for Community action to achieve the sustainable use of pesticides.
- EN 50110-1:2013. *Operation of electrical installations — Part 1: General requirements.*
- IEC 60364-6:2016. *Low-voltage electrical installations — Part 6: Verification.*
- ICAO Annex 1, *Personnel Licensing.*
- Federal Aviation Administration. *Airman Certification Standards* and *Practical Test Standards* for private and
  commercial pilots, airplane and rotorcraft-helicopter (public domain).
- IALA. *Maritime Buoyage System.*
- Kinetic designs: `weather.md` §4 and §9.3, `weather-precip.md`, `world-places-validator.md` §2,
  `world-buildings-vegetation.md` (crop grids), `lod.md` §8.3, `machines-engines.md`, `machines-storage.md`,
  `damage-wear-wear-faults.md` §5.3, `computers.md` (being written).
