# Career: contracts

Domain specification for contracts: what a contract is, where it comes from, every line of work, how success is judged
by measurement, and how it is priced, paid and scored. Part of the career design; the master is
[`career.md`](career.md). Crate: `kn-contract` (headless, group `career`), with its world access in
`kn-couple-career`.

**Sources:** BS 7121-1:2016, ISO 12480-1:1997, ASME P30.1-2019, EN 13000:2010+A1:2014, ISO 4302:2016, CIRIA C703
(2003), HSE GS6 (2013), HSE HSG47 (2014), EN 1610:2015, ASTM D698, ASTM D6951, Peurifoy et al. (2018), EN 50160:2010,
ISO 8528-5:2018, ISO 8528-6:2005, IEEE 1547-2018, IEC 60364-6:2016, EN 50110-1:2013, IEEE 1366-2022, CEPA for ACER
(2018), EN 12195-1:2010, Council Directive 96/53/EC as amended by Directive (EU) 2015/719, EN 15528:2021, ASABE EP496.3,
ISO 16122-2:2015, ICAO Annex 2 and Annex 14, the airport blackout notes (ADR 0338 of the first game, design only).
Full list in §8.

---

## 1. What a contract is

A contract is four things, all data, all real:

1. **A cause** (`CauseRef`): the world state that makes the work needed. A tripped recloser on feeder 11-07; the
   fuel station's tank at 18 %; field 23's grass at cutting stage; parcel 4412's building plot entering its foundation
   stage; a car stopped on the coast road with a failed fuel pump. If the cause goes away (another firm repairs the
   feeder, the storm passes before a standby is needed), an offer is withdrawn; a contract in hand ends with payment for
   work done and costs incurred, as a real terminated contract does.
2. **Measures** (`Measure`): what must be true at the end, each read from a solver (§4). There is no objective that a
   measure cannot express, and no measure that reads anything but simulation state.
3. **A price** (§5.1): what the customer pays and on what basis (lump sum, rate per unit, day rate), with the penalties
   and the deadline's source.
4. **A deadline** with a real source: the UPS's remaining minutes, the aircraft's fuel, the crop's window before rain,
   the ship's sailing time, the train's path, the event's start, the customer's opening hours.

**No fake objectives.** No timer that is not a real clock, no checkpoint ring, no trigger volume that is not a real
work-site boundary, no "objective complete" that the simulation does not show. The loader refuses a template with an
objective that is not a `Measure` (`CAR-01`).

**Authored special contracts inject causes, never effects** (`career.md` §3.2). They may schedule weather, inject a
lightning strike at a point or a fault on a part through `kn-fault`'s public interface, set up the starting state of a
place from data (a battery bank's charge, an isolator's position), and bring AI aircraft or ships along the route layer.
They may not switch a light, open a breaker, or set a measure's value.

---

## 2. Where contracts come from

### 2.1 Needs from world facts

Every hour of game time, and at once on events, `kn-couple-career` collects `WorldFacts` (plain data defined in
`kn-career-core`), and `kn-contract` turns them into `Need`s:

| Source of need | Fact read | Example need |
| --- | --- | --- |
| Grid | Protection device states, de-energised buses, customers per bus (`world-places-validator.md` §2.1) | Temporary power for the water pumping station; tree off the line; replace a pole |
| Water and fuel networks | Tank volumes, pressures, burst nodes | Fuel delivery by rail or trailer; pump out a flooded underpass; isolate and repair a main |
| Traffic | AI vehicles stopped with real faults or off the road (`lod-systems.md` §3) | Recovery tow; roadside repair |
| Roads | Obstacles in lane prisms (fallen trees, landslide debris), snow depth on lanes | Clear the road; plough the pass |
| Crops | Field crop stage and soil moisture (`world-buildings-vegetation.md` crop grids) | Plough, harrow, spray, mow, bale, haul |
| Building plots | Parcels marked `BuildingPlot` in the world and their project stage | Site clearance, dig, trench for services, crane lifts, site power |
| Quarry and port | Stockpiles, ship arrivals and departures on the route layer, crusher state | Aggregate by rail; container and break-bulk lifts; port crane repair |
| Place schedules | Seeded calendars of events (a market, a concert, a show), farm and works schedules | Generator hire with lighting; a temporary stage lift |
| Machines in the world | Faults on customers' machines and AI-owned vehicles | Workshop jobs; on-site repair |
| Weather | Forecast storms, gales, freezing rain | Standby hire before a storm; secure a crane; grit or plough after |
| Airports and harbours | Aircraft and ship schedules, airfield state | Charter and cargo flights; boat transfers and tows |

Each need carries its cause, place, quantity (a volume, a mass, a load in kVA, a field area), urgency and the
customer's **value of delay** per hour (§5.1).

### 2.2 From needs to offers

`kn_contract::generate(facts, company, seed) -> Vec<Offer>` is pure:

1. **Match** each need to templates by kind (§6).
2. **Size** it: quantities from the need, the machines able to do it (owned, hireable, or the player's own designs that
   meet the template's capability tags), and travel distance on the route layer.
3. **Price** it (§5.1) and set its deadline from the cause.
4. **Filter** by what the company may accept: licences (`career-progression.md` §3), sector reputation for tenders,
   and reach. An offer the company cannot yet accept is still shown, greyed, with the reason ("Needs a crane
   certificate"), so the player sees what is ahead.
5. **Rank and cap:** the board shows at most about a dozen offers, ranked by urgency, value and distance; emergencies
   ring the phone.

The same facts and seed always give the same offers (`CAR-04`).

### 2.3 The board

The phone (a hand-held item), the office computer and the map show the same offers. Each has a plain title, the
customer, the place on the map, the pay, the deadline, and what it needs ("A backhoe loader: you can hire one"). In the
engineering layer it also shows the measures and their tolerances. Accepting it activates its work site, books any hire
and starts its clock.

### 2.4 Tenders and calls

- **Calls:** urgent needs go first to the nearest capable firm. The company is called when it is among them and its
  sector reputation is high enough; otherwise the need appears on the board for anyone to take.
- **Tenders:** large contracts (a building plot's whole earthworks, a season's hay for a farm, a month of quarry
  trains) are offered to pre-qualified firms, as real clients pre-qualify contractors: sector reputation, licences and
  the equipment to do it, owned or hired.

### 2.5 Work nobody takes

Routine needs left unclaimed are done by other firms out of sight, through the real end state, after a time drawn from
published statistics: storm outage restoration times from distribution reliability data (IEEE 1366 major-event-day
durations), recovery response times, and seasonal farm work windows. A grid fault in view of the player is never
"fixed by others" while the player watches; it waits until the place is out of sight and out of streaming detail. This
is the default of owner question Q2 (`career.md` §14.2). Special contracts always wait for the player.

---

## 3. The lines of work

Each table lists contract kinds, the cause that creates them, the machines used, and the measures that judge them.
The machines are the planned ready-builts and the player's own builds with matching capability; plant hire supplies
any class the company does not own (`career-economy.md` §5.4).

### 3.1 Haulage

| Kind | Cause | Machines | Measures |
| --- | --- | --- | --- |
| Small delivery | A merchant's order to a plot or farm | Pickup and trailer | `CargoDelivered` (mass, place, damage), `LoadSecured` |
| Farm haulage | Bales, grain or aggregate to move at harvest or on a plot | Tractor and 14 t tipping trailer | `CargoDelivered` by weighbridge mass |
| Fuel delivery | A station or farm tank below its reorder level | Rail tank wagons; small tanks by trailer | Tank volume rise at the customer equals the delivered volume; no spill |
| Machine move | A machine needed at another site | Self-driven (crane, tractor) or by rail | `CargoDelivered` of the machine; road rules |
| Site logistics | Materials on a plot or yard | Telehandler, wheel loader | `CargoDelivered` within the site |

- **Legal masses:** road masses and axle loads follow Directive 96/53/EC (as amended by 2015/719). A weighbridge at
  the quarry and the port measures real mass; overloading is fined at the weighbridge and harms reputation.
- **Load securing:** `LoadSecured` reads the cargo body's displacement relative to the bed over the trip. The plain
  layer suggests straps; the engineering layer shows the lashing calculation of EN 12195-1 (design accelerations of
  0.8 g forward and 0.5 g sideways and rearward for road transport).
- **A gap:** the planned vehicles have no road truck (rigid tipper or tractor unit with a low-loader). Heavy road
  haulage waits for one (owner question Q5, `career.md` §14.2).

### 3.2 Lifting

#### 3.2.1 Kinds

| Kind | Cause | Machines | Measures |
| --- | --- | --- | --- |
| Plot lifts | A building plot's steel, trusses, plant | Five-axle crane, telehandler | `LoadPlaced`, `LiftWithinLimits` |
| Plant set-down | A transformer, a set or a tank to place | Crane | `LoadPlaced` with orientation; `LiftWithinLimits` |
| Port lifts | A ship's break-bulk cargo | Crane on the quay | `LoadPlaced` per item; deadline from the ship's sailing |
| Recovery lifts | A vehicle off the road or in a river | Crane, telehandler | `CargoDelivered` (recovered to road); no further damage |
| Sling loads | Loads where no crane can reach | Piston helicopter with hook | `LoadPlaced`; hook limits |

#### 3.2.2 The lift plan

Real lifting is planned by a competent person and the plan's depth scales with the lift's complexity (BS 7121-1;
ISO 12480-1; ASME P30.1, which separates standard from critical lifts). The plan is a real object the game computes
from the crane's own chart and the world:

| Plan item | Computed from |
| --- | --- |
| Load mass, centre of gravity, dimensions and wind area | The cargo body (its parts' mass and geometry); rigging added |
| Crane configuration | Counterweight, boom length and angle, jib, outrigger spread, from the crane as built |
| Radius at pick and at set; chart capacity; utilisation | The crane's chart (the crane's own LMI data) at each radius on the path |
| Rigging | Sling type, working load limit and the angle factor at the planned leg angle |
| Ground bearing pressure | Outrigger force at the worst slew angle over the mat area, against the ground's allowable from `kn-terrain` (method of CIRIA C703) |
| Wind limit | The chart's in-service wind speed at the boom tip (EN 13000), reduced for the load's wind area (ISO 4302); compared with the forecast |
| Clearances | Overhead lines' safe distances (HSE GS6), structures, the slew path |
| Exclusion zone and sequence | The site and the path |

- **Plain layer:** the plan is made automatically. The player sees where to set up (a ghost of the crane and its mats),
  which configuration to set, which slings to use, and a green or amber light. Amber means a limit is close, with a fix
  ("Move the crane 2 m closer").
- **Engineering layer:** the plan is a document the player edits and exports, and a complex lift's customer requires it
  as a deliverable.
- **Judging:** `LiftWithinLimits` reads the crane's own LMI utilisation and the anemometer at the tip through the lift:
  no overload cut-out, no lift started above the wind limit, no slew into an exclusion zone. `LoadPlaced` reads the
  load's pose when it comes to rest and its slings are slack: within the template's position and angle tolerances (a
  default of 50 mm and 2°, tighter for bolted plant), no member overstress, no impact above the template's limit.

### 3.3 Digging and earthworks

| Kind | Cause | Machines | Measures |
| --- | --- | --- | --- |
| Service trench | A plot or a burst needs a water, power or drainage run | Backhoe loader, crawler excavator | `TrenchProfile`, `Compaction` of backfill; no service strike |
| Foundation dig | A plot's foundation stage | Excavator, ADT, dozer | `EarthVolume` to the design surface; spoil to the tip |
| Site levelling | A plot or yard to a formation level | Dozer, wheel loader, roller (when catalogued) | `EarthVolume`, formation tolerance, `Compaction` |
| Drainage ditch, pond | A farm's wet field (soil moisture) | Backhoe loader, excavator | `TrenchProfile` |
| Quarry production | The quarry's weekly order | Excavator, wheel loader, ADT | Tonnes over the weighbridge |
| Landslide clearance | Debris on a road after rain | Excavator, dozer, wheel loader | `RoadCleared`, debris volume removed |

- **Design surfaces:** each earthworks contract carries a design surface (a pad, a trench centreline with invert
  levels, a batter) drawn in the world as pegs and, in the plain layer, a ghost. The terrain solver keeps its real
  state; the measure compares them.
- **Volumes in bank cubic metres:** earthworks are paid by volume in place, as real contracts are; loose volume in
  trucks swells and compacted fill shrinks (Peurifoy et al., ch. 4). The terrain tracks density, so the bank volume
  moved is the mass removed divided by the in-situ dry density, and swell needs no table.
- **Tolerances:** template defaults follow common specification practice: trench invert depth ± 0.10 m and grade
  ± 0.5 % (as `world-places-validator.md` §4), formation level ± 25 mm on pads, pipe bedding and backfill to EN 1610.
- **Compaction:** relative compaction against the soil's standard Proctor maximum dry density (ASTM D698), default
  95 %, at sample points the inspector picks deterministically (default one per 250 m² per layer, layers no thicker than
  the roller's effective depth). The player can check first with a dynamic cone penetrometer (ASTM D6951; a hand-tool
  family to add in Phase 6 if `tools.md` lacks it).
- **Buried services:** the contract gives the utility records (as plans in the world), and real buried mains and ducts
  lie where the world placed them (`world-places-validator.md` §2.2). Practice follows HSG47: read the plans, locate
  with a cable-avoidance tool, dig trial holes by hand. A strike is a real rupture or fault; its repair cost and the
  supply lost are charged, and safety reputation falls.

### 3.4 Power

#### 3.4.1 Kinds

| Kind | Cause | Machines | Measures |
| --- | --- | --- | --- |
| Event hire | An event in a place's calendar | Small set, 250 kVA set, cables, distribution boards | `BusQuality` over the event; refuelled; returned |
| Temporary supply after an outage | A de-energised bus with critical customers (water pumping, care home, fuel station, cold store) | Sets and cable sets to the site's generator connection | `BusQuality` until the grid is restored; safe changeover |
| Standby before a storm | A forecast storm and a customer's insurance requirement | A set on site, connected through a changeover | Set ready (warm, fuelled, in AUTO); `BusQuality` if it runs |
| Parallel sets | A load larger than one set | Two sets, synchronising panel | `Synchronised`, load sharing, `BusQuality` |
| Load bank test | A customer's set due its annual test | Load bank (300 kW), cables | Test steps held per the template (ISO 8528-6 methods); a report deliverable |
| Grid repair (LV and 11 kV) | A fault on a feeder | Crane, Pickup, catalogue parts (`pole_mast`, `overhead_line`, fuse cut-outs) | Fault cleared; feeder energised; customers restored; safety steps done |
| Installations (makers) | A customer's workshop or off-grid system to build | Bay or on-site work | Bench goals; certificate tests (IEC 60364-6) |

#### 3.4.2 Measures for supply

- **`BusQuality`** samples a bus at 10 Hz: RMS voltage within the template's band (default ± 10 % of 230/400 V, after
  EN 50160), frequency within ± 2 % of 50 Hz (EN 50160's figure for supplies not synchronously connected to an
  interconnected system), held for the contract's duration; interruptions counted (none longer than the template's
  limit, default 3 s, except an agreed changeover). Transients on load steps follow the set's ISO 8528-5 class.
- **`Synchronised`** reads the breaker's close event: the frequency, voltage and phase-angle differences at closing
  within IEEE 1547's synchronising limits for the set's rating (0.3 Hz, 10 % and 20° up to 500 kVA; 0.2 Hz, 5 % and 15°
  to 1,500 kVA); then load shared within ± 10 % of rating in steady state, and no reverse-power trip.
- **Safe changeover:** the customer's supply is changed over only through a real changeover switch or an interlocked
  pair; a parallel with the dead grid that would back-feed the network is a real hazard to line crews and is refused by
  the interlock, or, if the player bypasses it, has its real consequences.

#### 3.4.3 Grid repair and safety

Grid repair follows the five safety rules of EN 50110-1: disconnect, secure against reconnection, verify absence of
voltage, earth and short-circuit, protect against adjacent live parts. Each is a real device the player uses (an
isolator, a lock, a voltage detector, an earthing set). The measure checks the feeder's real state when the work was
done (the earthing set present across the worked section). A missed step is not an error message: the network is what
it is.

#### 3.4.4 The airport blackout: a special contract

The first game's design notes (ADR 0338, design only) set the story; the career makes it a special contract built from
the same parts as every other:

- **When:** a scheduled storm night once the company is pre-qualified for power work (it has completed temporary-supply
  and parallel-set contracts and holds the electrical authorisation, `career-progression.md` §3). Also playable on its
  own from the main menu's missions.
- **Causes injected:** the storm (weather data); a lightning strike on the airport's 11 kV feeder (a strike event); the
  standby set's starting batteries discharged and its jacket heater's RCD tripped by a sheath leak (starting state from
  data, and a fault through `kn-fault`). The recloser's lockout, the airport's darkness, the set's failure to start and
  the UPS's running down all follow from the solvers.
- **Deadline:** the tower's UPS runtime and the holding aircraft's fuel, both real quantities. Annex 14's 15 s
  switch-over for Category I lighting is why the set exists; tonight it failed.
- **Measures, in order:** tower and navaids bus restored (`BusQuality`); airfield lighting circuits on (the CCRs'
  output current at their set step); terminal restored; the set never overloaded (no breaker trip, no transient beyond
  its ISO 8528-5 class); the aircraft lands (the route layer's aircraft lands only when the ILS and lighting it needs are
  measured on).
- **Price:** emergency rates plus a share of the airport's avoided loss (diversions and closure, §5.1). The reward also
  includes the 1 MW set's maintenance contract.

### 3.5 Rescue and recovery

| Kind | Cause | Machines | Measures |
| --- | --- | --- | --- |
| Breakdown recovery | An AI vehicle stopped with a real fault | Pickup, tow gear | `CargoDelivered` (vehicle at the workshop); then a workshop job |
| Off-road recovery | A vehicle in a ditch, a tractor bogged in a field | Winch, snatch block, telehandler, crane | Vehicle back on firm ground; no further damage |
| Road clearance | A tree or landslide in a lane | Excavator, wheel loader, crane | `RoadCleared` |
| Snow clearance | Snow depth on a route over its limit | Tractor or wheel loader with a plough | `RoadCleared` (depth on lanes along the route below the limit) |
| Flood pumping | Water in an underpass, a basement, a substation | Pumps, sets | Water level below the limit; equipment dry |
| Stranded people and supplies | People cut off by flood or snow (if Q3 (a)) | SUV, tractor, helicopter, boat | People delivered to a shelter; supplies delivered |

### 3.6 Farming

| Kind | Cause | Implements | Measures |
| --- | --- | --- | --- |
| Ploughing | Stubble after harvest; the crop calendar | Reversible plough | `FieldWorked` (≥ 95 % of cells ploughed to depth ± 20 mm) |
| Seedbed | A ploughed field before sowing | Power harrow | `FieldWorked` |
| Spraying | Crop stage and weed pressure | Trailed sprayer | Application rate within ± 10 % (the nozzle-flow tolerance of in-service sprayer inspection, ISO 16122-2); no spraying above the wind limit; no drift beyond the field |
| Mowing | Grass at cutting stage | Rotary mower | `FieldWorked` |
| Baling and haulage | Mown grass dried | Round baler, tipping trailer | `ProduceDelivered` (bales counted and weighed into the barn) |

- **Seasons and windows:** the crop grids' growing-degree-day model sets the stage, and rain sets the windows. The
  customer's value of delay comes from timeliness costs: yield lost per day of delay (ASABE EP496.3's timeliness
  coefficients).
- **Spraying needs the professional user's certificate** (Directive 2009/128/EC); the test is in-world
  (`career-progression.md` §3).
- **Gaps:** sowing and grain harvest need a seed drill and a combine, which the catalogue does not plan; until then the
  farmer does those out of sight, and haulage of the harvest is still a contract (owner question Q5).

### 3.7 Flights

| Kind | Cause | Aircraft | Measures |
| --- | --- | --- | --- |
| Line patrol | A feeder tripped in a storm with an unknown fault location | Piston helicopter with a camera part | Route flown within the corridor; each fault photographed (the camera part aimed at it); the faults found become repair needs |
| Sling loads | A lift where no crane reaches | Piston helicopter, hook | `LoadPlaced`; hook limit |
| Charter and cargo | A schedule between the two airports and airstrips | Light aircraft | `FlightCompleted` (arrival at the stand, fuel reserve at landing, gear and structure not overloaded, flown in VMC where VFR) |
| Survey | A plot or the quarry to map | Helicopter or aircraft with camera | Area covered at the set altitude band |

- **Paid flying needs a commercial licence.** A private licence lets the player fly their own aircraft; flying for
  hire needs the commercial test (`career-progression.md` §3).
- **Weather minima:** VFR flights need visual meteorological conditions (ICAO Annex 2); the forecast and the real
  visibility decide.

### 3.8 Shipping

| Kind | Cause | Machines | Measures |
| --- | --- | --- | --- |
| Harbour transfer | People or cargo between harbours and islands | Boat | `CargoDelivered`; no grounding; within the sea-state limit |
| Tow | An AI boat disabled at sea | Boat | Vessel at its berth |
| Port support | A ship waiting for cargo work (demurrage running) | Crane on the quay, telehandler | `LoadPlaced` per item before sailing |

### 3.9 Rail freight

| Kind | Cause | Machines | Measures |
| --- | --- | --- | --- |
| Aggregate | The quarry's stockpile and the port's or a plant's order | Diesel-electric locomotive, covered hoppers | `TrainDelivered` |
| Fuel | A depot's tank below reorder level | Locomotive, tank wagons | `TrainDelivered`; tank volume rise equals the delivered volume |
| Containers | A ship's boxes to the industrial park | Locomotive, container wagons | `TrainDelivered` |
| Shunting | Wagons to sort in a yard | Locomotive | Wagons in their roads |

`TrainDelivered` reads the wagons at the destination siding, each axle load within the line's category (EN 15528,
for example 22.5 t per axle on category D4), the brake continuity test done before departure (the brake pipe's
pressure measured at the last wagon), and departure within the path's window on the network. Driving needs the train
driver's licence.

### 3.10 Workshop jobs and maker orders

| Kind | Cause | Where | Measures |
| --- | --- | --- | --- |
| Repair | A customer's vehicle or machine with real faults | Owned bay, or on site | `FaultCleared` (the reported faults cleared, no new fault introduced, a road or function test) |
| Service | A customer's machine at its service hours | Bay or on site | Service inserts and fluids replaced (`damage-wear-wear-faults.md` §4.2) |
| Maker build | A customer's order for a maker project (workshop wiring, off-grid solar, log splitter, compressor and air lines, trailer brakes and lights) | Bay, then installed on site | The build's bench goals (as kits, `builder-kits.md` §5); certificate tests where wiring is involved |

Workshop pricing is diagnosis plus parts at list plus labour at the shop rate for the game time spent; a part replaced
that was not faulty is not paid for, and harms reputation if charged (`career-workshop.md` §2).

---

## 4. Judging by measurement

### 4.1 The measures

| Measure | Reads | Rate | Met when |
| --- | --- | --- | --- |
| `CargoDelivered` | Cargo body or vehicle id, pose, mass, damage state | Event + 1 Hz | At rest inside the destination polygon; mass within tolerance; damage below limit |
| `LoadSecured` | Cargo displacement relative to the bed | 10 Hz in transit | Peak displacement below limit |
| `LoadPlaced` | Load pose, sling tension, member utilisation, impacts | 10 Hz during the lift | At rest, slings slack, within pose tolerance; no overstress |
| `LiftWithinLimits` | Crane LMI utilisation, tip anemometer, slew angle | 10 Hz during the lift | No cut-out, no start above wind limit, no zone entry |
| `EarthVolume` | Terrain cell heights and densities vs design surface | On terrain deltas | Bank volume within tolerance; surface within level tolerance |
| `TrenchProfile` | Cells along the centreline: invert, width, grade | On terrain deltas | Within tolerance along the length |
| `Compaction` | Dry density at the inspector's sample points | On request | Each point at or above the relative compaction |
| `BusQuality` | Bus voltage, frequency, interruptions | 10 Hz | Within bands for the duration |
| `Synchronised` | Breaker close values; steady load shares | Event + 1 Hz | Within limits; shared; no reverse-power trip |
| `FieldWorked` | Crop grid cell states and tillage depth | On grid updates | Fraction and depth met |
| `ProduceDelivered` | Bale or load bodies counted and weighed at the destination | Event | Count and mass met |
| `FlightCompleted` | Aircraft pose, fuel, structure, flight log | Event + 1 Hz | At the stand; reserve kept; no overload; VMC kept |
| `TrainDelivered` | Wagons, axle loads, brake test record, departure time | Event | All conditions met |
| `FaultCleared` | Fault and wear states of the listed parts; new faults; test result | Event | Cleared; none new; test passed |
| `RoadCleared` | Obstacles and snow depth in lane prisms along a route | 1 Hz | Clear along the route |

Every measure is a pure function `evaluate(&Readings, &MeasureState) -> MeasureState` over cached readings, so it costs
microseconds (`career.md` §10.2) and is tested headless against a hand value (`CAR-05`–`CAR-19`).

### 4.2 Progress, remedy and failure

- **Progress** is shown in the plain layer as words and a bar ("about half dug"), and as margins in the engineering
  layer.
- **Remedy:** a measure not met can be put right until the deadline: an overdug trench is backfilled and compacted, a
  misplaced load lifted again, a missed field strip worked.
- **After the deadline:** the customer accepts with a deduction equal to their cost to put the defect right (priced
  from the same cost model), or, for a measure the template marks essential (the aircraft lands, the load is placed),
  the contract fails.
- **The inspector:** contracts with sample tests (compaction, certificates) are signed off by an inspector who comes to
  the site (an AI person on the route layer) at the time the player asks for, as on a real site.

---

## 5. Price, payment, deadlines, penalties and reputation

### 5.1 How an offer is priced

**Routine work, cost-plus**, as a contractor estimates it (Peurifoy et al., ch. 2 and 3 on owning and operating
costs):

```text
price = Σ machine_hours × owning_and_operating_rate(class)   (owned or hire rate, whichever the estimate assumes)
      + labour_hours × labour_rate                            (the player is the labour)
      + mobilisation (travel distance × rate)
      + materials at catalogue prices
      + overhead and profit markup                            (balance parameter, §8 of career-economy.md)
```

Machine and labour hours come from the need's quantity and published production rates for the class (bank cubic
metres an hour for an excavator of that size and bucket, hectares an hour for a plough of that width), never from a
tuned guess.

**Urgent work, value of delay:** the customer pays the cost-plus price plus a share of what the delay would cost them
over the time they would otherwise wait (§2.5):

```text
price = cost_plus + share × value_of_delay_per_hour × (expected_wait_hours − company_eta_hours)⁺
```

| Customer's loss | Source of the value |
| --- | --- |
| Electricity not supplied | Value of lost load by customer class (CEPA for ACER, 2018) × the bus's real load |
| A ship waiting | Demurrage per day from the ship's class |
| A crop past its window | Timeliness loss (ASABE EP496.3) × the crop's value |
| A road closed | Diversion time of the route layer's real traffic × a value of travel time |
| An airport closed | Diverted and cancelled flights from the schedule |

Out-of-hours work adds the common call-out practice of 1.5× to 2× labour rates. `share` is a balance parameter
(`career-economy.md` §8), one number for all lines, so no line is favoured by tuning.

### 5.2 Payment

- **Basis:** lump sum, a rate per unit (per bank cubic metre, per tonne, per hectare, per hour of supply) or a day rate
  for hires.
- **Stage payments** on long contracts at each stage's measures (as interim valuations on real works).
- **On completion** for the rest; paid into the ledger at once (no invoicing delays: a debtor ledger would add nothing
  to play).

### 5.3 Deadlines and penalties

- **Late completion:** a daily deduction equal to the customer's value of delay (liquidated damages), capped at the
  contract's price.
- **Damage to others' property:** the real repair cost from catalogue prices of the parts damaged, plus lost supply
  where a utility was struck; claimed on insurance if the company is covered (`career-economy.md` §7).
- **Fines:** overloads at a weighbridge, a machine left blocking a public road, flying outside VMC; amounts in data per
  region.
- **Withdrawal:** the player may withdraw from a contract in hand, paying the customer's abortive costs and losing
  reputation; there is no free cancel-and-retake (`AP-C7`).

### 5.4 Reputation

- **Per sector** (haulage, lifting, earthworks, power, rescue, farming, aviation, marine, rail, workshop) and per
  customer.
- **Score per contract:** on time, quality margin (how far inside tolerance), safety (overload cut-outs, strikes,
  incidents), damage.
- **Update:** an exponentially weighted moving average of scores per sector, so recent work counts most and one bad
  night does not end a career.
- **What it does:** calls and tenders (§2.4) go to firms with enough reputation; customers who were pleased call again.
  It is never a number in the plain layer, only customers' words.

---

## 6. Data format

Templates are RON data, validated on load. An example: a water service trench to a building plot.

```ron
ContractTemplate(
    id: "earthworks.service_trench",
    sector: Earthworks,
    title: "Trench for a water service",          // text key in the shipped game
    need: NeedSelector(kind: PlotService, service: Water),
    site: WorkSite(kind: Roadworks, allow_paved_dig: NeedField("crosses_road")),
    capability: [Tag("dig.trench"), Tag("backfill.compact")],
    measures: [
        TrenchProfile(centreline: NeedField("route"), invert_depth: m(1.0), depth_tol: m(0.10),
                      grade_tol: percent(0.5), width_min: m(0.45)),
        Compaction(layer_max: m(0.25), relative: percent(95.0), samples_per_area: per_m2(0.004)),
        NoServiceStrike,
    ],
    essential: [NoServiceStrike],
    pricing: CostPlus(production: "excavator.trench_bcm_per_h", labour: "operator"),
    deadline: CustomerDays(min: 2, max: 5),
    licence: None,
)
```

```rust
pub struct Contract {
    pub id: ContractId,
    pub template: TemplateId,
    pub cause: CauseRef,              // the world fact that makes it needed
    pub customer: CustomerId,
    pub site: Option<WorkSiteId>,
    pub measures: Vec<MeasureInstance>,
    pub essential: Vec<MeasureIndex>,
    pub price: PriceTerms,            // basis, amounts in Money, stage payments
    pub deadline: SimTime,
    pub deadline_source: DeadlineSource,
    pub state: ContractState,         // Offered | Accepted | Remedy | Completed | Failed | Withdrawn
}

pub enum MeasureState { Pending { progress: Ratio }, Met { margin: Ratio }, Failed { reason: FailReason } }
```

- Templates name only `Measure` kinds, need selectors and fields from the need; the schema has no field for a script.
- Special contracts add `stages`, each a list of measures that opens when the previous stage's measures are met, and
  `causes`, a list of injected causes with their times (§1).
- Mods add templates and special contracts in the same format; the loader validates every field and unit.

---

## 7. Validation cases

| ID | Case | Reference | Tolerance |
| --- | --- | --- | --- |
| `CAR-05` | `CargoDelivered`: a 600 kg pallet at rest in the polygon, then 0.3 m outside | Geometry | Exact |
| `CAR-06` | `LoadSecured`: an unstrapped 500 kg crate on a steel bed under a 0.5 g brake | Sliding with μ from EN 12195-1 | Slides; strapped case holds |
| `CAR-07` | `LoadPlaced`: a 4.0 t block set 40 mm and 60 mm off target | Pose | Pass and fail exactly |
| `CAR-08` | `LiftWithinLimits`: lift started at a tip gust above the chart's limit | Chart value | Fails at the threshold |
| `CAR-09` | `EarthVolume`: a 10 × 10 m pad cut 0.5 m in soil of 1,600 kg/m³ dry density | Grid method: 50 m³ bank | 0.5 % |
| `CAR-10` | `TrenchProfile`: a 20 m trench with one 0.15 m overdig | Profile | Fails at the cell; passes after remedy |
| `CAR-11` | `Compaction`: fill at 93 % and 96 % of Proctor maximum | ASTM D698 relative compaction | Exact at samples |
| `CAR-12` | `BusQuality`: a 230 V bus with a 1.5 s dip to 190 V | EN 50160 bands | Counts one interruption-free dip; fails a 4 s loss |
| `CAR-13` | `Synchronised`: closing at 0.25 Hz, 4 % and 12° on a 250 kVA set; then at 25° | IEEE 1547 limits | Pass, then fail |
| `CAR-14` | `FieldWorked`: a 4 ha field with a missed 3 m strip | Cell count | Exact |
| `CAR-15` | `ProduceDelivered`: 40 bales weighed into the barn | Count and mass | Exact |
| `CAR-16` | `FlightCompleted`: landing with 25 min of fuel against a 30 min reserve | Reserve rule | Fails |
| `CAR-17` | `TrainDelivered`: one hopper at 23.1 t per axle on a D4 line | EN 15528 | Fails |
| `CAR-18` | `FaultCleared`: a blown fuse replaced, and a second case where a good alternator was also swapped | Fault states | Pass; second unpaid part flagged |
| `CAR-19` | `RoadCleared`: snow at 30 mm and 80 mm against a 50 mm limit along a route | Depth samples | Pass and fail |

---

## 8. References

- BS 7121-1:2016. *Code of practice for safe use of cranes. General.* BSI.
- ISO 12480-1:1997. *Cranes — Safe use — Part 1: General.*
- ASME P30.1-2019. *Planning for Load Handling Activities.*
- EN 13000:2010+A1:2014. *Cranes — Mobile cranes.*
- ISO 4302:2016. *Cranes — Wind load assessment.*
- CIRIA C703 (2003). *Crane stability on site* (2nd ed.).
- HSE GS6 (4th ed., 2013). *Avoiding danger from overhead power lines.*
- HSE HSG47 (3rd ed., 2014). *Avoiding danger from underground services.*
- EN 1610:2015. *Construction and testing of drains and sewers.*
- ASTM D698. *Laboratory Compaction Characteristics of Soil Using Standard Effort.* ASTM D6951. *Use of the Dynamic Cone
  Penetrometer in Shallow Pavement Applications.*
- Peurifoy, R. L., Schexnayder, C. J., Schmitt, R. L., Shapira, A. *Construction Planning, Equipment, and Methods*
  (9th ed.). McGraw-Hill, 2018.
- EN 50160:2010. *Voltage characteristics of electricity supplied by public electricity networks.*
- ISO 8528-5:2018 and ISO 8528-6:2005. *Reciprocating internal combustion engine driven alternating current generating
  sets* — Part 5: Generating sets; Part 6: Test methods.
- IEEE 1547-2018. *Standard for Interconnection and Interoperability of Distributed Energy Resources with Associated
  Electric Power Systems Interfaces* (synchronisation parameter limits).
- IEC 60364-6:2016. *Low-voltage electrical installations — Part 6: Verification.*
- EN 50110-1:2013. *Operation of electrical installations — Part 1: General requirements.*
- IEEE 1366-2022. *Guide for Electric Power Distribution Reliability Indices.*
- Cambridge Economic Policy Associates for ACER (2018). *Study on the estimation of the value of lost load of
  electricity supply in Europe.*
- EN 12195-1:2010. *Load restraining on road vehicles — Safety — Part 1: Calculation of securing forces.*
- Council Directive 96/53/EC, as amended by Directive (EU) 2015/719 (maximum weights and dimensions).
- EN 15528:2021. *Railway applications — Line categories for managing the interface between load limits of vehicles
  and infrastructure.*
- ASABE EP496.3. *Agricultural Machinery Management* (timeliness).
- ISO 16122-2:2015. *Agricultural and forestry machinery — Inspection of sprayers in use — Part 2: Horizontal boom
  sprayers.*
- Directive 2009/128/EC. *Framework for Community action to achieve the sustainable use of pesticides.*
- ICAO Annex 2, *Rules of the Air* (VMC minima); ICAO Annex 14, *Aerodromes*, Volume I, chapter 8 (secondary power).
