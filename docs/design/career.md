# The career: design

Master architecture for Kinetic's career: a one-person contract-work company that does real work in the living
world, with a workshop, money, land and progression (Phase 6 of [`docs/PLAN.md`](../PLAN.md); plan sections 10, 12.2,
12.3, 12.4, 13.3, 22.5, 23 and 24). The career adds no physics. It reads the world's real state, turns real needs into
contracts, judges each contract by measuring the simulation, and keeps the company's books.

To keep every document focused and well under 800 lines, the domain specifications live beside this master:

| Document | Scope | Key choices |
| --- | --- | --- |
| **[`career-contracts.md`](career-contracts.md)** | What a contract is, where it comes from, every line of work, how it is judged, priced, paid and scored (`kn-contract`) | Every contract has a **cause** in the world's state and **measures** read from the solvers; needs collected from the grid, terrain, crops, traffic, routes and inventories; lift plans to BS 7121-1 / ISO 12480-1 / ASME P30.1 with EN 13000 wind limits; earthworks in bank cubic metres against a design surface; power judged by EN 50160 bands, ISO 8528-5 transients and IEEE 1547 synchronising limits; the airport blackout as an authored special contract that injects causes, never effects |
| **[`career-economy.md`](career-economy.md)** | Money, the ledger, prices from the catalogue, new and used machines, running costs, land and buildings, insurance, loans, the balance model (`kn-econ`) | Integer double-entry ledger; part prices from family data (material mass, process and the six-tenths rule); used machines carry real synthesised histories priced by ASABE D497 remaining-value curves and visible faults; cost-plus pay for routine work and value-of-delay pay for emergencies; plant hire for access without capital; sources and sinks after Adams & Dormans and Lehdonvirta & Castronova; an hours-to-milestone curve checked offline; arbitrage found as negative cycles |
| **[`career-workshop.md`](career-workshop.md)** | Workshops, hangars, docks and their bays, tools and benches, the inspection–diagnosis–repair–service loop, building and modifying, parts supply, salvage, kits (`kn-company`, seams to `damage-wear*.md` and `builder*.md`) | A bay's floor, door, height, floor load and crane hook bound what the builder may place; on-foot repair anywhere, building only in a bay; Quick Service bills the exact parts it fits; parts from a counter with real lead times; customers' machines arrive with real faults |
| **[`career-progression.md`](career-progression.md)** | The depth ladder, licences and certificates as in-world tests, the logbook, reputation, what opens when, sandbox, and the world's reactions: storms, outages, traffic, seasons, time skips, machines left on site, fast travel (`kn-licence`, `kn-couple-career`) | No XP, no levels: skill is shown by what the player does; tests follow ISO 15513, the EU driving and train-driver directives, EN 50110-1 and the public FAA certification standards; time skips stop at events; machines left on site stay real and keep running at LOD2 |

**Hardware target:** Apple M4 Mac mini (4 P + 6 E cores; the simulation has about 4.0 P-units in the game frame, under the background-load harness, `consistency.md` §3.1; 16 GB), High at 60 fps at 1080p (`16.7 ms`), simulation at 240 Hz with one
substep.
The career's own work is small by design: under `0.05 ms` a frame on the main thread on average, everything heavier on
a worker (§10).

**Clean-room rule:** no mission list, economy, price table, name, number or structure is taken from any other game.
Every rate, tolerance and procedure comes from public standards, textbooks and papers, cited where used. Prices are
calibrated against public list prices of real classes of goods, recorded with their source in data. Only permissively
licensed code and tools are used.

---

## 1. Goals and the owner's words

The owner (`PLAN.md` §12.3): *"A contract-work company: haulage, lifting, digging, power, rescue, flights, shipping and
rail freight. Earn money; buy land, workshops and parts. You do the work yourself (no hired drivers). Missions such as
the airport blackout are large special contracts."* And §23: *"I really love electrical circuits, hydraulic things,
pneumatic air-powered things, then gensets, excavators, cranes, construction equipment, tractors, PTOs."* And §24:
*"No normal player wants to read datasheets; they want to have fun playing the game."*

### 1.1 Already decided, not reopened

| Topic | Decision (plan section) |
| --- | --- |
| The company | A contract-work company; the player does every job personally; no hired drivers or crews (§12.3) |
| Lines of work | Haulage, lifting, digging, power, rescue, flights, shipping, rail freight; contracts weighted to electrical, hydraulic, pneumatic and PTO systems; farming through the seasons; workshop jobs (§12.3, §23.3) |
| Buying | Land, workshops and parts cost money; you build in workshops, hangars and docks you own, and their size limits what you can build (§12.2) |
| Time | Real time by default; sleep or wait to skip; fast travel only between places you own, paying to move your vehicle (§12.3) |
| World | AI traffic, trains, planes, ships and people on routes; a real grid, water and fuel supply that fails in storms, which contracts fix (§12.3) |
| Realism | Real by default; optional assists are real devices; hints for start procedures; all can be switched off (§12.3) |
| Controls and camera | Keyboard and mouse only; first-person cab view as the main view (§12.3) |
| Easy start | Driving within minutes; depth opens step by step; kits with manuals (§22.5) |
| Two layers | A new player meets no number they did not ask for in the first hour; the engineering layer is opt-in (§24) |
| Makers first | Schematics, parts lists, sizing and test reports for real projects come first among the engineering tools (§24) |
| Sandbox | Unlimited parts, build anywhere (§12.2) |
| Building in career | In the builder inside an owned workshop, with hand tools on foot for repair and service (`builder.md` §12.2 Q7) |
| Single player | No networking and nothing built for co-op (§11.4) |

### 1.2 Goals

| # | Goal | True by construction because | Proved by |
| --- | --- | --- | --- |
| C1 | No fake objective, ever | A contract can only be written in terms of `Measure`s that read solver state; a contract without a world `CauseRef` is refused by the loader | `CAR-01`, `CAR-02` |
| C2 | The world is the source of work | Needs are collected from world facts (a tripped recloser, a drained fuel tank, a crop at harvest stage); generation is a pure function of those facts and a seed | `CAR-03`, `CAR-04` |
| C3 | Minutes to fun, depth on request | The first contracts are the depth ladder (§2.4); the plain layer is the default | `CAR-30` (first-hour count of zero) |
| C4 | Progress by doing, not by grinding | Value-of-delay pricing for urgent work, plant hire for access, licences as tests of skill; milestone curve checked offline | `CAR-20`–`CAR-24` |
| C5 | Not exploitable | Every trade has a spread, every loop is checked for positive cycles, skips earn nothing by themselves | `CAR-25`, `CAR-26`, agent-player exploit probes |
| C6 | Never a dead end | No game over: the company keeps its base bay and the Pickup at worst; bankruptcy sells the rest at auction value | `CAR-27` |
| C7 | Cheap to run | Career logic is event-driven at 1 Hz; measures sample cached readings; generation runs on a worker | `CAR-40`, `CAR-41` |
| C8 | Deterministic | Integer money, counter-based seeds, sorted collections, simulation-time calendar | `CAR-42` |

---

## 2. The loop

### 2.1 The first hour (zero numbers the player did not ask for)

The career opens on a spring morning at 07:30 at the base, in the office beside the first workshop bay. The company
owns the Pickup (used, with its real history: a few years and a few tens of thousands of kilometres of wear), the bay
with its inspection pit, a set of hand tools, a multimeter and a phone. The phone is a hand-held item, and also the
contract board.

| Minutes | What happens | The step of the depth ladder | What the player sees |
| --- | --- | --- | --- |
| 0–5 | The phone rings: a farm's tipping trailer has dead lights and a weeping tipping hose; collect it, fix it, bring it back by 17:00. The player walks to the Pickup and starts it by the real procedure, with the start hint on | Start an engine | One plain goal line; the hint's steps on the windscreen edge; nothing else |
| 5–15 | Drive about 4 km to the farm, couple the trailer (hitch, electrical plug, breakaway cable), tow it back | Drive and tow | The road, the cab, the trailer in the mirror |
| 15–30 | In the bay the lights are dead. With the multimeter in hand, the hint points at the plug; a pin is corroded. Clean it, and the side lamps work; one tail lamp is smashed | Fix a fault | Plain hint ("No power at the lamp: check the plug"); the meter's own display, read in the world |
| 30–40 | The trailer lamp kit: its manual shows each step; fit the lamp, run its cable, clip the loom, test | Wire a lamp | The kit's booklet (`builder-kits.md`) |
| 40–50 | Replace the weeping tipping hose: unbolt, fit the new hose, bleed, test on the bay's hydraulic bench | Plumb a hose | The bench's own gauge, read in the world |
| 50–60 | Tow it back; the farmer checks the lamps and a full tip; payment; the phone shows two new offers | Get paid, choose | A price and a plain thank-you |

Prices are not counted as unasked numbers (`builder.md` §4.1). Every step is a real state: the corroded pin is a real
contact resistance, the weep a real leak area, the farmer's check the same `Measure`s any contract uses. This scripted
opening is the only authored routine contract; after it, every offer comes from the world.

### 2.2 The first evening (hours 1 to 4)

The offers on the phone come from what the world needs that evening, matched to what the company can reach. A typical
first evening holds three or four of these, chosen by the player:

- **Small haulage:** pallets from the builders' merchant to a house plot with the Pickup and a trailer; securing the load
  so it arrives where it was put.
- **A first dig with a hired machine:** a farm drainage ditch with a backhoe loader dry-hired from the plant-hire depot;
  the plain layer shows the pegs and a ghost of the finished ditch.
- **A first power job:** a small generating set on hire to a village evening event; connect, start, carry the load,
  refuel before it runs dry, take it back.
- **A first recovery:** a car broken down on the coast road (its fault is real, from `lod-systems.md` §3) towed to the
  bay; diagnose and repair it for the owner.

The evening ends with sleep in the office's bunk (a time skip that stops at the next morning or at an emergency call).
The company has bought its first tool (a clamp meter), perhaps a used trailer, and has its first reputation with three
customers.

### 2.3 The first month (about 10 to 30 hours of play)

- The first heavy machine, bought used with its real hours: a backhoe loader or a tractor (`career-economy.md` §4).
- The heavy vehicle driving test, taken in the world (`career-progression.md` §3).
- A house-plot dig measured in bank cubic metres against the drawn design, then backfill and compaction.
- A first lift with a hired crane under a plan the plain layer makes for the player (`career-contracts.md` §3.2).
- **The first storm:** a feeder trips; the water pumping station loses power; the company's hired set restores it and
  earns the price of the town's lost supply (`career-contracts.md` §3.4).
- The second workshop bay with its bridge crane; the first sub-assembly built in the builder (a log splitter ordered by
  a customer, one of the maker projects of `docs/catalogue/coverage-machines.md`).

### 2.4 The depth ladder

The career's early contracts are the plan's depth ladder (§22.5), so each step is taught by a real job:

| Step | First met in | System | Kit or lesson behind it |
| --- | --- | --- | --- |
| Start an engine | The first hour | Engine, starter, battery | Start hint; "Starting circuit" kit |
| Fix a fault | The first hour | DC circuit, connector | Multimeter lesson |
| Wire a lamp | The first hour | Lamp, relay, fuse, loom | "Lamp and relay" kit |
| Plumb a hose | The first hour | Hydraulic line, bleed | "Hydraulic cylinder rig" kit |
| Run a machine for pay | The first evening | Genset, load, fuel | "Small set and load bank" kit |
| Build a sub-assembly | The first month | Hydraulic power pack, valves, cylinder | Log splitter (maker project) |
| Synchronise two sets | Power line of work, month 2 or 3 | Synchroscope, droop, reverse power | "Synchronising two sets" lesson |
| Build a whole machine | When the player wants to | Everything | Their own design, in their own bay |

Nothing forces the ladder: a player who wants the full depth from the first minute takes the sandbox or skips the
hints, and a player who never builds anything still has a full career of driving and operating.

### 2.5 Later: months of play

Cranes and complex lifts; the crawler excavator on trenches near live services; the tractor and its implements
through planting, hay and harvest; the piston helicopter for line patrols and sling loads; the light aircraft between
the two airports; the boat on harbour work; freight trains from the quarry to the port; the 250 kVA and 1 MW sets on
long hires and grid emergencies; and the airport blackout, when it comes, as the company's biggest night
(`career-contracts.md` §3.4.4).

---

## 3. Architecture: the career reads the world

### 3.1 One owner per fact

The career owns only what no simulation owns: the company, its money, its contracts, its licences and its reputation.
Everything physical stays with its simulation, and the career reads it.

| Fact | Owner | The career's use |
| --- | --- | --- |
| A feeder's state, a bus voltage and frequency | `kn-net-ac`, `kn-net-protection` | Outage needs; power measures |
| Terrain heights, densities, compaction | `kn-terrain` | Earthworks needs and measures |
| Crop stage per field cell | `kn-world-veg` crop grids | Farming needs and measures |
| A tank's volume (fuel station, farm) | `kn-net-fluid` | Delivery needs; fuel bought by measured flow |
| An AI vehicle's fault | `kn-wear`, `kn-fault`, `lod-systems.md` | Recovery and workshop needs |
| A body's pose, sleep and stress | `kn-physics`, `kn-structure` | Lift and delivery measures |
| Weather now and forecast | `kn-weather-*` | Deadlines, wind limits, storm needs |
| Places, work sites, routes, ships and trains at LOD3 | `kn-world-places`, `kn-world-route`, `kn-lod-systems` | Need sources, destinations, paths |
| A part's price | Family data (`kn-family`) | Every purchase |
| A machine's wear and history | World save, keyed by part id (`damage-wear.md` §3.6) | Used values, insurance |
| Company, money, contracts, licences, reputation | **`kn-company`, `kn-econ`, `kn-contract`, `kn-licence`** | — |

### 3.2 The data flow

```text
  world state (solvers, LOD3 agents, crops, inventories, weather)
        │  kn-couple-career collects WorldFacts at 1 Hz (event-driven deltas)
        ▼
  needs ──────► kn-contract::generate (pure: facts + seed) ──► offers on the phone and office computer
                                                              │ player accepts
                                                              ▼
  kn-couple-career activates the work site, spawns real cargo, registers the measures' sensors
        │  Readings (cached solver values) at each measure's own rate
        ▼
  kn-contract::evaluate (pure: readings → Pending | Met | Failed) ──► completion, remedy or failure
        │
        ▼
  kn-econ ledger (payment, penalties, costs) ──► kn-company (reputation, logbook, fleet, property)
```

- **Pure core, thin coupler:** generation, evaluation, pricing and scoring are pure functions over plain data in the
  `career` crate group, with no solver or Bevy dependency. Only `kn-couple-career` touches solvers.
- **Causes, never effects:** the career never sets a solver's state to create work. A storm trips a recloser because
  the weather and network solvers made it trip. An authored special contract may inject a *cause* through a solver's
  own public event (a lightning strike at a point, a fault applied to a part by `kn-fault`), never an *effect* (lights
  off, a breaker open). The airport blackout starts with a strike on the feeder, and the rest follows from physics.
- **Work nobody takes:** routine needs left unclaimed are done by other firms out of sight, through the same real end
  state (a new pole part, the feeder reclosed), after a time drawn from published restoration statistics
  (`career-contracts.md` §2.5; an owner question, §14.2 Q2).

---

## 4. Cross-system seams

| System | The career gives | The career takes | Rate |
| --- | --- | --- | --- |
| **World** (`world*.md`) | Work-site activation (`WorkSiteVolume.active`, `allow_paved_dig`), parcels bought, buildings and infrastructure placed through the incremental pipeline (`world.md` §2.4) | Places, parcels, zoning, work sites, route layer, place schedules | Event; hourly |
| **Networks** (`kn-net-*`, `world-places-validator.md` §2) | Temporary connections at site boards (the player's cables are real parts) | Bus voltages, frequencies, breaker and recloser states, tank volumes, dispenser flow totals | 10 Hz on watched buses; events |
| **Terrain** (`terrain.md`) | Design surfaces for earthworks measures | Cell heights, densities, compaction, moisture (trafficability) | On terrain delta events |
| **Physics and structure** | Cargo and loads spawned as real bodies at the shipper | Poses, sleep, contacts, member utilisation, impact events | 10 Hz on watched bodies; events |
| **Damage and wear** (`damage-wear*.md`) | Used-machine histories through `advance_calendar` and duty integrals; Quick Service billing | Wear and fault states for prices, insurance and workshop jobs | On purchase, sale, service |
| **Machines** (`machines*.md`) | — | Hour meters, fuel used, start counts from the machines' own parts | Events |
| **Weather** (`weather*.md`) | — | Forecast, wind at height, lightning, snow, flood | Hourly; events |
| **LOD** (`lod*.md`) | Pins for machines on active contracts that need exact measures | Persistent player fleet; closed-form advance during skips | Event |
| **Builder** (`builder*.md`) | Bay limits (`BayLimits`), prices on the part card, the bill of materials cost | The bill of materials of a build | On edit |
| **Kits** (`builder-kits.md`) | Rewards, kit purchases | Kit completion | Event |
| **Person** (`person*.md`) | — | On-foot actions for tests and hand-tool checks; sleep | Events |
| **Computers** (`computers*.md`) | — | Remote alarms from a machine's controller (telemetry over its modem part), read on the phone | Event |
| **Flow view** (`flow-view*.md`) | — | Used freely for diagnosis in career (always available in career, `flow-view.md` §10.2 Q3) | — |
| **Sound** (`sound*.md`) | Phone ring, office ambience triggers | — | Events |
| **Agent player** (`docs/agent-player.md`) | Every career action through visible controls | — | — |

---

## 5. Two layers in the career

The plan's two layers (§24) apply to the career as to every system: the work and its measures are the same for
everyone; only what is shown changes.

| Aspect | Plain layer (default) | Engineering layer (opt-in) |
| --- | --- | --- |
| **Goals** | One to three plain lines ("Dig the ditch along the pegs", "Keep the lights on until midnight") with a ghost or marker in the world | The measures with their tolerances and live margins ("invert level −1.20 m ± 0.10 m, grade 0.8 % ± 0.5 %") |
| **Hints** | Short, friendly, with a fix ("The crane is too close to its limit: move it 2 m closer?") | The calculation behind the hint (duty chart utilisation, ground bearing pressure) |
| **Sizing** | Auto-sizing: "This job needs about 200 kVA: the 250 kVA set will do", "This load needs the long boom" | Load schedule with diversity, motor starting kVA, cable voltage drop; the crane's chart and radius table |
| **Lifts** | An automatic lift plan: crane position, configuration, slings, all checked; green or amber | The full lift plan document (`career-contracts.md` §3.2.2) to edit and export |
| **Power jobs** | A plain diagram of what goes where | A single-line diagram with protection settings and discrimination (IEC 60617 symbols) |
| **Earthworks** | Pegs, ghost surface, a fill bar ("about half done") | Cut and fill volumes, mass-haul diagram, level survey export |
| **Deliverables** | The customer's thank-you and the payment | Test reports and certificates from the player's real measurements: insulation resistance and RCD trip times (IEC 60364-6), a load bank test (ISO 8528-6), a lift plan, a compaction record; exported as PDF, SVG or CSV (plan §24.2) |
| **Money** | Prices, balance, a plain monthly summary | The ledger, cost per machine hour, contract margin analysis |
| **Reputation** | Customers' words ("The water board will call you for bigger jobs") | Sector scores and their history |

**Deliverables for makers:** contracts in the maker and power lines may *require* a deliverable in the engineering
layer (an installation certificate for a workshop's wiring, a commissioning record for a set). In the plain layer the
same contract still needs the real tests to be done; the certificate is filled in from them automatically and shown
as a single "Certified" line. The tests are never skipped, only their paperwork.

**The first-hour count:** every career panel uses the builder's typed `Readout` (`builder.md` §4.1). The agent player's
first-hour run (§2.1) must end with zero engineering or unasked readouts (`CAR-30`, Gate).

---

## 6. The agent player and balance tests

### 6.1 The agent player plays the career

The agent player acts only through keys, mouse and screenshots (`docs/agent-player.md`), so a career it can finish is a
career a person can finish. Its runs, each a script of goals with free exploration between:

| Run | What it does | Passes when |
| --- | --- | --- |
| **AP-C1 First hour** | §2.1 from a new career, plain layer | Done within 60 min of game time; zero unasked readouts; no hint left unresolved |
| **AP-C2 First evening** | Takes the four kinds of §2.2 from whatever the board offers | Each completed; payment matches the ledger; no stuck state |
| **AP-C3 Storm night** | Pre-stages a set before a forecast storm, takes the outage contract | Supply restored within the measure's bands; payment by lost-supply value |
| **AP-C4 Lift** | Hires the crane, accepts the automatic plan, makes the lift | Load placed within tolerance; no overload alarm |
| **AP-C5 Licence** | Takes the crane certificate test | Pass, or a fail with the examiner's reasons shown |
| **AP-C6 Airport blackout** | Plays the special contract start to end | Every stage done; the aircraft lands |
| **AP-C7 Exploit probes** | Buy-and-sell loops, selling a hired machine, repeated insured crashes, skipping time on a running hire, leaving machines on the road, overloading, contract cancel-and-retake | No net gain from any probe; every refusal shown plainly |
| **AP-C8 Long career** | Overnight: a season of mixed contracts with sleep, storms and purchases | No soft-lock, no unhandled state, memory flat, frame budget held |

Each problem becomes a GitHub issue with the build stamp, steps, frames, position, game time, and what was expected.

### 6.2 Offline balance runs (headless, not the agent player)

The agent player is too slow to explore an economy. `kn-career-sim` runs the career's pure core headless over a
statistical world: needs drawn from the same generators over recorded world-fact streams, task durations and success
rates calibrated from the agent player's and the owner's play logs, and a set of player strategies (specialist,
generalist, borrower, sleeper, exploiter). It checks the milestone curve, earning-rate parity between lines of work,
money-supply growth and arbitrage (`career-economy.md` §8, §9). It runs in `just balance`, never in `just ci`.

### 6.3 Telemetry stays local

Play logs (contracts taken, durations, outcomes, money over time) are written only to the player's own disk and read
only by the offline tools. Nothing is sent anywhere; any outward telemetry would be the owner's decision and is not
designed here.

---

## 7. Crate boundaries (`crates/kn-guard/layers.txt`, `PLAN.md` §19.2)

The career is a headless group, `career`, that uses only the foundation. It knows nothing of solvers, the world or
Bevy: world facts arrive as plain data defined in `kn-career-core`, filled by `kn-couple-career`. So a career change
rebuilds no solver, and a solver change rebuilds only the coupler.

```text
# Additions to crates/kn-guard/layers.txt (building on the world and build groups)
group career uses foundation
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                GROUP       RANK
kn-career-core         career      10
kn-econ                career      11
kn-contract            career      11
kn-licence             career      11
kn-company             career      12
kn-career              career      13
kn-career-sim          career      14
kn-couple-career       couple      26
kn-career-ui           game        34
kn-lab-career          game        35
kn-career-cli          tool        40
```

| Crate | Purpose |
| --- | --- |
| `kn-career-core` | Ids, `Money` (integer minor units), the game calendar on simulation time, sectors, `CauseRef`, `WorldFacts` and `Readings` as plain data, `BayLimits` |
| `kn-econ` | Price models, the double-entry ledger, depreciation and remaining value, used-machine history rules, hire, insurance, loans, rates and fines |
| `kn-contract` | Contract templates, need collection rules, generation, `Measure`s and their evaluation, pricing of offers, payment, penalties, reputation updates |
| `kn-licence` | Test definitions, examiners' schedules, certificates, the logbook |
| `kn-company` | The company: fleet register, property, contracts in hand, reputation, the career save section |
| `kn-career` | Thin facade over the group |
| `kn-career-sim` | Offline economy simulator, strategies, balance checks and reports (§6.2) |
| `kn-couple-career` | Fills `WorldFacts` and `Readings` from the solvers; activates work sites; spawns cargo; injects authored causes; closed-form advance during skips; the paid vehicle move |
| `kn-career-ui` | The phone, the office computer, the map's job pins, the ledger, and the engineering views (lift plan, single-line diagram, earthworks report) |
| `kn-lab-career` | `--lab career`: a small world with every contract kind for the agent player |
| `kn-career-cli` | Headless `sim`, `balance`, `validate-templates` and `price-check` |

`Money` is not a physical quantity, so it lives in `kn-career-core`, not `kn-units`. Every physical value a contract
uses (mass, volume, voltage, wind speed) is a `kn-units` type (CLAUDE.md rule 6). The builder reads `BayLimits` from
`kn-career-core` (the game group uses `career`), so no builder crate depends on the company.

---

## 8. Data formats and saves

- **Contract templates, licence tests, special contracts and price models are data** (RON, canonical ordering), the
  same toolchain as families (`builder-families.md`), so mods add them (plan §12.2: mods add missions). Templates name
  only `Measure` kinds and world-fact selectors; there is no field for a script that sets world state. Formats are in
  `career-contracts.md` §6 and `career-economy.md` §3.
- **The career save** is the world save (terrain and building deltas, vehicles, wear, LOD3 agents; `world.md`,
  `damage-wear.md` §3.6, `lod.md`) plus a company section in canonical text: fleet register by vehicle id, property by
  parcel id, contracts in hand with their measure state, licences, logbook, reputation, the ledger.
- **The ledger folds:** entries older than one game year fold into monthly summaries per account, as a real company
  closes its periods; the last year stays itemised. A ten-year career's section stays under 2 MB.
- **Versionless until the Pickup slice** (`PLAN.md` §13.1): before it, a save whose schema hash differs from the build's
  is refused with a plain message naming both builds, exactly as assembly files are (`builder.md` §5.1). From the
  Phase 3 Pickup slice on, a version number and automatic upgrades replace the hash.
- **Round trip is exact:** load then save gives the same bytes; save, load and continue gives the same simulation and
  ledger hashes as an uninterrupted run (`CAR-43`).
- **Sandbox and career saves are separate kinds.** A vehicle file from the sandbox or from another player can be built
  in a career bay only by buying its parts (its bill of materials priced and shown first) in a bay large enough.

---

## 9. Determinism (`PLAN.md` §17.4)

1. **Integer money.** `Money(i64)` in minor units. A price model evaluated in `f64` through `kn_math::det` is rounded
   once, half to even, at one defined point (`Money::from_model`). Interest and depreciation step daily in integers.
2. **The ledger balances:** every transaction is a set of postings summing to zero; the trial balance is checked after
   every transaction in debug and at every save.
3. **Counter-based seeds:** every random draw in generation, used-machine histories and test routes comes from
   `SplitMix64(world_seed ⊕ purpose ⊕ stable_id ⊕ game_day)`; no draw depends on iteration order or thread count.
4. **Sorted collections:** `BTreeMap`s and sorted `Vec`s by stable ids; no `HashMap` iteration.
5. **Simulation time only:** the calendar is simulation time; no wall clock reaches a result. A skip is a jump of
   simulation time computed the same way on every machine.
6. **Worker results** (generation, offline pricing of a used machine) are taken up at a fixed simulation tick in id
   order, never "when ready".
7. **Proof:** generation and evaluation give identical results on 1 and 10 threads (`CAR-42`); the offline simulator's
   runs are reproducible from their seed.

---

## 10. Monster scenes, budgets and memory

### 10.1 Scenes

| ID | Scene | What it stresses |
| --- | --- | --- |
| **CA1** | **Ten-year career, offline:** 10 game years, about 50,000 contracts, 1,000 strategy runs in `kn-career-sim` | Pure core speed; balance statistics; ledger folding |
| **CA2** | **Storm night, live:** 40 feeders tripped across the region, 200 open offers, 12 contracts in hand, 30 watched buses | Need collection and generation under a burst; measure sampling |
| **CA3** | **Fifty-machine site:** a 200 × 200 m earthworks contract with 50 machines working (the player's and AI), cut and fill measured live | Incremental volume integrals from terrain deltas |
| **CA4** | **A year's skip:** sleep through a winter with 20 machines on site and 3 hires running | Closed-form advance of fleet and contracts; stop-at-event logic |

### 10.2 Budgets (owner's Mac, release build)

| Item | Budget |
| --- | --- |
| Career logic on the main thread, average | `≤ 0.05 ms` a frame |
| One measure evaluation | `≤ 20 µs`, at the measure's own rate (1 to 10 Hz) |
| Hourly generation pass (CA2 burst) | `≤ 5 ms` on a worker, taken up at a tick boundary |
| Earthworks volume update (CA3) | `≤ 0.05 ms` a step amortised (per changed cell, never a full rescan) |
| Year skip (CA4) | `≤ 2 s` with a progress view, cancellable |
| CA1 offline | `≤ 60 s` within the job cap (3 jobs, low priority) |
| Career state in memory | `≤ 16 MB` for a ten-year career |
| Company save section | `≤ 2 MB` |

---

## 11. Validation summary

Full definitions are in each sub-file. `CAR-01`–`CAR-19`: contracts; `CAR-20`–`CAR-29`: economy; `CAR-30`–`CAR-39`:
workshop and progression; `CAR-40`–`CAR-44`: performance, determinism and saves.

| ID | Case | Tier |
| --- | --- | --- |
| `CAR-01` | A template naming no world cause or a non-`Measure` objective is refused | CI |
| `CAR-02` | Every offer on a seeded world traces to a live `CauseRef` | CI |
| `CAR-03` | A tripped recloser on the fixture grid produces the outage need, and reclosing withdraws it | CI |
| `CAR-04` | Generation is identical from the same facts and seed | CI |
| `CAR-05`–`CAR-19` | One case per measure kind against a hand value (`career-contracts.md` §7) | CI |
| `CAR-20`–`CAR-29` | Ledger, prices, remaining value, hire, insurance, loans, arbitrage, bankruptcy floor (`career-economy.md` §10) | CI / Balance |
| `CAR-30` | First-hour run with zero unasked readouts | Gate |
| `CAR-31`–`CAR-39` | Bay limits, Quick Service billing, tests, logbook, skips, machines left on site (`career-workshop.md` §6, `career-progression.md` §8) | CI / Gate |
| `CAR-40` | CA2 within budget | Gate |
| `CAR-41` | CA3 and CA4 within budget | Gate |
| `CAR-42` | Generation, evaluation and the simulator identical on 1 and 10 threads | CI |
| `CAR-43` | Save, load, continue gives identical simulation and ledger hashes | CI |
| `CAR-44` | Agent-player runs AP-C1 to AP-C8 clean | Gate |

---

## 12. Phased plan

Career is Phase 6 in the roadmap. Earlier phases need only small, real pieces of it.

| Step | Phase | What | Exit |
| --- | --- | --- | --- |
| **CA0** | 3 (vertical slice) | `kn-career-core` (`Money`, calendar, `CauseRef`), `kn-contract` with the `CargoDelivered` and `FaultCleared` measures and one template, a minimal ledger, fuel bought by the dispenser's measured flow, parts bought at a counter for the slice's repair, the phone with one offer, the company save section | The slice's "one job" (plan §10) is a real contract with a cause and a measure; the agent player completes it; zero unasked readouts |
| **CA1** | 4 (world at scale) | `WorldFacts` from the grid, inventories, traffic breakdowns and work sites; need collection; the office computer and map pins; unclaimed-work completion out of sight | `CAR-02`–`CAR-04`; storms on the region produce outage needs |
| **CA2** | 5 (breadth) | Measures for lifting, earthworks, power and farming as each machine lands; plant hire; used-machine histories | Each new ready-built has at least one contract kind that uses it, completed by the agent player |
| **CA3** | 6 | The full economy: prices for all families, land and buildings, insurance, loans, rates; `kn-career-sim` and the milestone curve | `CAR-20`–`CAR-29`; balance report within targets |
| **CA4** | 6 | Workshops, hangars and docks with bay limits; workshop jobs and maker orders; licences and tests; reputation | `CAR-31`–`CAR-39` |
| **CA5** | 6 | Special contracts: the airport blackout and its kin; lessons in career; engineering deliverables | AP-C6; deliverables exported |
| **CA6** | 6 → 7 | Balance polish from the owner's play; mod interface for templates and tests documented | The owner plays a career evening and signs off; AP-C1 to AP-C8 clean |

**What Phase 3 needs from the career, and no more:** one contract kind built on the real contract model (cause,
measures, price, deadline), money as integer minor units with a ledger, fuel and parts that cost money, the phone, and
the save section. No reputation, licences, land or economy balance yet. Building it on the final model now means the
slice's job is not throwaway.

---

## 13. Risks

1. **Real time and real rates make progress slow.** *Mitigation:* value-of-delay pricing for urgent work, plant hire
   for access, a milestone curve tested offline, earning-rate parity between lines (`career-economy.md` §8). If the
   curve cannot be met honestly, the owner chooses the starting position (§14.2 Q1), never a hidden multiplier.
2. **Generated work feels repetitive.** *Mitigation:* work comes from the world's real variety (each trench is where a
   real service needs it, each outage where the storm put it); place schedules differ; special contracts are authored.
3. **Measures too strict or too loose.** *Mitigation:* tolerances from real specifications; the plain layer shows
   progress and a margin; remedy is always allowed before failure; the agent player's AP runs report near-misses.
4. **Unclaimed work done "by others" breaks immersion when seen.** *Mitigation:* only out of sight and only with the
   real end state; never on a site the player holds; owner question §14.2 Q2.
5. **Skips miss an event.** *Mitigation:* the skip computes the first predicted event (fuel low, a scheduled load step,
   a forecast storm, a deadline) and stops before it; closed forms are tested against live ticks (`CAR-36`).
6. **Exploits found after release.** *Mitigation:* the arbitrage check over every price pair, the exploit probes of
   AP-C7, and data-only prices so a fix needs no code.
7. **The career's code reaches into solvers.** *Mitigation:* the `career` group uses only the foundation, checked by
   `kn-guard`; all solver access is in `kn-couple-career`.
8. **Save size over long careers.** *Mitigation:* ledger folding; world deltas follow their owners' rules
   (`terrain.md` §10 risk 5).

---

## 14. Technical choices and open questions

### 14.1 Technical and balance choices (decided here)

| # | Choice | Why |
| --- | --- | --- |
| T1 | Contracts are data: a cause, measures, a price model, a deadline source; no scripted objectives | No fake objectives (C1); mods add missions (plan §12.2) |
| T2 | Generation is a pure function of world facts and a counter-based seed, run hourly and on events | Deterministic, testable headless, cheap |
| T3 | Authored special contracts inject causes through solvers' public events, never effects | The world stays one simulation |
| T4 | Integer double-entry ledger; prices rounded once | Determinism; books that always balance |
| T5 | Routine work priced cost-plus; urgent work priced by the customer's real cost of delay (lost load, demurrage, crop loss, road closure) | Real pricing methods; big paydays have real reasons |
| T6 | Plant hire exists for every machine class | Access to every line of work without capital; real practice |
| T7 | No game over: the base bay and the Pickup are never repossessed | Never a dead end (C6) |
| T8 | Time skips earn nothing by themselves and stop at the first predicted event | No pay-to-skip; honest closed forms |
| T9 | Fixed prices per region in data; no inflation; no interest on savings | Stability; no speculation or idle income |
| T10 | Licences are in-world tests on the same measures as contracts; no XP, levels or skill points | Skill shown by doing (plan brief; §22.5) |
| T11 | Contracts that need a licence need it to be accepted; operating one's own machine on one's own land never does | Real; never blocks play |
| T12 | The phone is the contract board, with the office computer and the map | Diegetic, keyboard and mouse friendly, matches the first-person view |
| T13 | Prices shown in the world's regional currency from world data (euro-level prices if the owner keeps `world.md` Q1 (a)) | Real price data maps directly |
| T14 | Insurance: third-party liability compulsory for road vehicles; damage cover optional | Real; a choice with consequences |
| T15 | No theft or vandalism of machines left on site | Not real enough to be fair, and not fun; weather and fuel still act |
| T16 | Telemetry local only | Privacy; nothing outward-facing |
| T17 | Career follows the flow view always being available (`flow-view.md` §10.2 Q3, taken as recommended) and recommends real-rate wear with used machines as the main source of worn machines (`damage-wear.md` §9.3 Q1) | Consistent answers across designs |

### 14.2 Questions (decided)

All five are decided as recommended, under the owner's delegation (2026-12-11): the player chooses a start, with the
small start as the default; other firms fix routine faults out of sight after real repair times, with a switch so the
region depends on you; rescue covers vehicles, property, stranded but unhurt people and supplies, with no injuries; three
special contracts after the airport blackout; a road truck (tipper, and a tractor unit with a low-loader), a roller and a
seed drill join the catalogue in Phase 5. Saves follow PLAN §13.1: formats change freely until the Pickup slice, then
saves and vehicle files are versioned and upgraded automatically. The original questions follow.


Already decided and not reopened: the eight lines of work, doing the work yourself, buying land, workshops and parts,
bay size limiting builds, real time with sleep and paid fast travel between owned places, storms breaking the grid,
real by default with assists as devices, keyboard and mouse, the first-person view, sandbox with everything open,
building in an owned workshop with hand tools on foot.

1. **Q1, the starting position of a new career.**
   - (a) **Small start:** the used Pickup, the base's first bay, hand tools and a little cash;
   - (b) **Choice at creation:** (a), or "established" (a yard with a used backhoe loader, a small set and a trailer,
     and a loan to repay), or "inheritance" (more machines, no loan, an old workshop full of faults to fix);
   - (c) one established start for everyone.

   *Recommendation:* (b), with (a) as the default. It answers "slow progress" honestly, by where you start, not by
   inflated pay.
2. **Q2, work the player does not take.**
   - (a) other firms do routine work out of sight after real restoration times, through the real end state; special
     contracts wait for the player;
   - (b) the world stays broken until the player fixes it (streets dark for days if the player is away);
   - (c) as (a), but the player can switch it off for a "the region depends on you" career.

   *Recommendation:* (c) with (a) as the default: a living world by default, and the harder feel for those who want it.
3. **Q3, rescue content.** Rescue is a decided line of work. Does it include people?
   - (a) vehicles, machines, property, stranded but unhurt people, and supplies; no injuries or medical scenes;
   - (b) (a) plus injured people carried to hospital by road or helicopter, shown without gore;
   - (c) vehicles and property only.

   *Recommendation:* (a): it keeps the tone of a working-machines game and avoids a medical model the game does not
   have.
4. **Q4, special contracts beyond the airport blackout.** The design supports authored special contracts as data.
   Which come first after the blackout?
   - (a) power and lifting set pieces (a hospital on generators through a storm; a bridge beam lift at night with a road
     closure; a substation transformer delivery and set-down);
   - (b) one per line of work;
   - (c) the blackout only, until the owner has played it.

   *Recommendation:* (a), in line with plan §23's heart; three more after the blackout.
5. **Q5, machines the lines of work need that the catalogue does not plan.** The 21 planned vehicles and machines
   (`docs/catalogue/README.md`) leave gaps in the decided lines of work: no road truck for heavy haulage and for moving
   machines that cannot drive on roads (a rigid tipper and a tractor unit with a low-loader); no seed drill or combine
   for sowing and grain harvest; no roller for compaction; no line-work truck for the grid.
   - (a) add a road truck (tipper and tractor unit with a low-loader trailer) and a roller in Phase 5, and a seed drill
     with the tractor's implements; leave the combine and the line-work truck for later;
   - (b) add all five;
   - (c) add none: those tasks are done by other firms out of sight, and contracts use only the planned machines.

   *Recommendation:* (a): the truck is what haulage and paid vehicle moves most need, the roller completes earthworks,
   and the drill completes the farming year with the tractor already planned; all are built from catalogue families with
   no special parts.

Career gave its input to two weather questions, now answered by the owner as recommended (`PLAN.md` §25: realistic storms,
a short adjustable year):
`weather.md` §9.3 Q1 (storm frequency: career works with either; storm contracts are the best-paid work, so option A
keeps them special) and Q4 (season length: with real-time days, a 365-day year puts planting and harvest months of
real life apart, so the career's farming line works best with option B).

---

## 15. References

Domain references are in each sub-file. Cross-cutting:
- `docs/PLAN.md` §§10, 11, 12, 13.3, 17.4, 19.2, 22.5, 23, 24; `docs/agent-player.md`; `docs/catalogue/README.md`,
  `coverage.md`, `coverage-heavy.md`, `coverage-machines.md`.
- Design documents: `world.md`, `world-places-validator.md`, `world-buildings-vegetation.md`, `damage-wear.md`,
  `damage-wear-wear-faults.md`, `weather.md`, `lod.md`, `lod-systems.md`, `builder.md`, `builder-editor.md`,
  `builder-kits.md`, `machines.md`, `person.md`, `computers.md`, `flow-view.md`.
- Adams, E., Dormans, J. *Game Mechanics: Advanced Game Design.* New Riders, 2012 (internal economies, sources and
  sinks, feedback loops).
- Lehdonvirta, V., Castronova, E. *Virtual Economies: Design and Analysis.* MIT Press, 2014.
- Hunicke, R., LeBlanc, M., Zubek, R. "MDA: A formal approach to game design and game research." AAAI Workshop on
  Challenges in Game AI, 2004.
- Schell, J. *The Art of Game Design: A Book of Lenses* (3rd ed.). CRC Press, 2019.
- Csikszentmihalyi, M. *Flow: The Psychology of Optimal Experience.* Harper & Row, 1990.
- Steele, G. L., Lea, D., Flood, C. H. "Fast splittable pseudorandom number generators." OOPSLA 2014.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` S10, the check's §5 item 17): the hardware line
names the 4.0 P-units and one substep; §14.2's questions recorded as decided as recommended, under the owner's
delegation.
