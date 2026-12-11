# Career: the workshop

Domain specification for the company's workshops, hangars and docks, their tools and benches, and the inspection,
diagnosis, repair, service and building loop in career. Part of the career design; the master is
[`career.md`](career.md). The physics of faults and wear is in [`damage-wear.md`](damage-wear.md) and
[`damage-wear-wear-faults.md`](damage-wear-wear-faults.md) §4; building is in [`builder.md`](builder.md) and its
sub-files; kits in [`builder-kits.md`](builder-kits.md). This file says how the career uses them. Crates:
`kn-company` (bays, stock, jobs) and the builder's career limits in `kn-builder`.

---

## 1. Buildings and bays

### 1.1 What a bay limits

A bay is the working volume of an owned building where the builder may add, remove and move parts (plan §12.2;
`builder-editor.md` career limits). Its limits are real properties of the building, given to the builder as
`BayLimits` (`kn-career-core`):

| Limit | Real property | What it refuses |
| --- | --- | --- |
| Floor | The clear floor polygon | A part placed outside it |
| Door | The roller door's clear width and height | A finished machine wider or taller than the door cannot leave; the builder warns before it is built |
| Clear height | Under the roof structure, and under the crane's hook | A part above it |
| Floor load | The slab's point and distributed capacity | A machine whose axle or outrigger load exceeds it |
| Lifting | The bay's bridge crane, engine hoist or forklift: capacity and hook coverage | Placing or removing a module heavier than the lifting gear in reach can carry |
| Services | The bay's power (kVA), compressed air and water as real connections | Bench tests beyond them (a 300 kW load bank test needs the supply or a set) |

The lifting limit is the one players feel most: a 4 t engine needs a crane that can lift it, as in a real shop. The
builder shows why a placement is refused ("The bay crane lifts 2 t; this engine is 4 t") and what would allow it.

### 1.2 The company's buildings

| Building | Typical size (data per building) | Fits |
| --- | --- | --- |
| **Base, first bay** (owned at start) | About 15 × 7.5 m, door 4.5 × 4.5 m, inspection pit, engine hoist 1 t | Pickup, SUV, trailers, small sets, tractor, backhoe loader, telehandler, the towed compressor, implements |
| **Base, second bay** (bought) | About 20 × 9 m, door 5.5 × 5.0 m, 10 t bridge crane | The above, the 250 kVA set, the wheel loader, engines and gearboxes out of machines |
| **Heavy workshop** (built on owned land) | About 30 × 12 m, door 6 × 6 m, 32 t bridge crane, heavy slab | The five-axle crane, the crawler excavator, the dozer, the articulated dump truck, the 1 MW container set |
| **Hangar** | About 30 × 25 m, door 30 m wide | The piston helicopter, the light aircraft |
| **Dock and slipway** | A covered berth with a slipway winch or a lifting gantry | The boat out of the water |
| **Rail shed** | A pit road on an owned siding | The locomotive and wagons |

The base's bays are the authored base of `world-places-validator.md` §1.1; other buildings are bought as catalogue
buildings and placed on owned land (`career-economy.md` §6). Sizes come from each building's data, not from this table.

### 1.3 Building and repairing: where each is allowed

- **Building** (the builder: adding, removing and moving parts, routing, shaping) happens only inside a bay.
- **On-foot repair and service** (swapping a module with hand tools, replacing an insert, topping up, bleeding) happens
  anywhere, as field service does in reality, limited only by what the player can carry and lift by hand
  (`person-motion-interaction.md`) and by the tools they brought.
- **Sandbox:** no bay limits; build anywhere (plan §12.2).

---

## 2. The workshop loop

### 2.1 Intake

A machine arrives: the player's own, one recovered on a contract, or a customer's brought in by its owner (an AI
person drives it to the yard). A customer's job comes with their complaint in plain words, never a diagnosis: "It
pulls left when I brake", "The boom creeps down overnight", "It won't start on cold mornings".

### 2.2 Inspect and diagnose

As `damage-wear-wear-faults.md` §4.2: walk round with a torch, use the multimeter, clamp meter, insulation tester,
pressure and flow test kit, diagnostic tool, tyre tools and a pry bar. In the plain layer, pointing at a part or opening
the clipboard turns symptoms into plain words; in the engineering layer, the measured values. The flow view and explain
mode are tools here like any other (`flow-view.md`). Every fault is a real state on a real part; there is no health bar
to read.

### 2.3 Quote, repair and test

1. **Quote:** for a customer, the player's quote (parts at list, labour hours) goes to the customer, who accepts or
   declines. The plain layer drafts the quote from the diagnosis; the player may change it.
2. **Repair by modules** (plan §18.1a): unbolt and swap the faulty module on foot, or in the builder in a bay; weld a
   crack on steel; replace an insert.
3. **Test:** a road test or a function test (the boom held for ten minutes, a cold start after a night outside), read by
   the `FaultCleared` measure (`career-contracts.md` §4).
4. **Invoice:** diagnosis, parts at list and labour at the shop rate for the game time spent. A part replaced that was
   not faulty is not paid for; charging it anyway is seen by the customer and costs reputation.

On the company's own machines the loop is the same without the quote and invoice; the costs go to the ledger against
that machine, so the engineering layer can show its cost per hour.

### 2.4 Service and Quick Service

- **Service reminders** come from each machine's own hour meter or odometer and its families' service intervals (oil
  and filters at so many hours, brake fluid by age), shown in plain words on the clipboard and the phone ("The backhoe
  is due its 500-hour service").
- **Quick Service** at an owned bay carries out the same real operations in one step (drain and refill fluids, replace
  inserts past their limits, grease, inflate tyres) as `damage-wear-wear-faults.md` §4.2 defines, and **bills exactly
  the parts and fluids it used** at their prices, line by line (`CAR-32`). It never repairs damage, bends or broken
  modules; those stay listed.
- **Neglect has real consequences:** a missed service lets the real wear run on (dirty oil, a clogged filter's bypass,
  dry pins), and the failure it causes is the real one.

### 2.5 Building and modifying

- **The builder in a bay** with `BayLimits` (§1.1) and prices on every part card (`builder-editor.md`).
- **Parts come from stock:** placing a part draws it from the company's stock. A part not in stock is bought at its
  price as it is placed:
  - families the dealer stocks (the great majority) are on the bench at once, the player deemed to have collected them,
    with a small delivery charge;
  - large modules the family's data marks as made to order (big engines, booms, transformers) arrive after their lead
    time; until then they show as a ghost and the build goes on around them.
- **Undo before the session ends refunds in full** (the part never left the shelf); removing a part later returns it to
  stock with its wear.
- **The bill of materials** of a design is priced before building, so a design from the sandbox or another player shows
  its cost first (`career.md` §8).
- **Modifying** the company's machines is the same: fit a larger alternator, add work lights, change a gearbox, build a
  service body on the Pickup.

### 2.6 On-site work

A service vehicle the player fits out (the Pickup with a toolbox, a small compressor and a parts rack is the obvious
first build) carries tools and spares to machines on site. What it carries is real inventory: a filter not on board
cannot be fitted there.

---

## 3. Parts supply and salvage

- **Stock** is real inventory, shown on the workshop's racks as the parts themselves. It is an asset in the ledger at
  cost.
- **Lead times** for made-to-order modules come from family data (days of game time); an express option costs more.
  Deliveries arrive by the route layer's delivery vehicles at the owned place.
- **Salvage:** every part removed keeps its wear and faults. Good used parts return to stock or sell at their used
  value; worn or broken ones sell as scrap at material value (`career-economy.md` §4.3).
- **Ownership is tracked per part:** a hired machine's parts stay the hire firm's (`career-economy.md` §5.4).

---

## 4. Workshop jobs from the world

Customers' faults come from the world's real machines: AI vehicles with real wear and failures (`lod-systems.md`), the
farms' tractors and implements at their service hours, the quarry's loaders, the town's sets. The faults are the real
fault catalogue of `damage-wear-wear-faults.md` §4.1, and the jobs grow with the workshop's reputation:

| Early | Middle | Later |
| --- | --- | --- |
| Blown fuse, flat battery, corroded earth, worn pads, weeping hose, clogged filter | Failed alternator, worn pin bushes, a leaking cylinder seal, a sticking relay, a tyre with a slow leak | A load-sensing pump not holding its margin, an intermittent CAN fault, a motor with failing insulation, a set that will not share load, a fatigue crack on a boom |

- **Fleet contracts:** a farm or the quarry may contract the company to service its machines at their intervals for a
  season, a steady income for a workshop-minded player.
- **Maker orders** (`career-contracts.md` §3.10): customers order the maker projects (a workshop's wiring, an off-grid
  solar set, a log splitter, a compressor with air lines, a trailer's brakes and lights). The player designs or follows
  a kit, builds in the bay or installs on site, tests, and in the engineering layer hands over the certificate and
  parts list a real maker would need.

---

## 5. Kits and benches in career

- **Kits** (`builder-kits.md`) are sold by the machine dealer as boxed parts with their manuals, priced as their parts
  plus a small margin; lesson kits cost little. A kit's reward in career (`KitDef.reward`) may be a discount, a
  customer's introduction or a tool; never money for nothing.
- **Kits as work:** some maker orders and workshop jobs are a kit to build and install for a customer.
- **Benches:** the electrical, hydraulic and pneumatic test benches, the engine test stand and the load bank are
  workshop fixtures bought as world families. Any sub-assembly can be bench-tested before it goes on a machine (plan
  §23.3, §24.2), and bench results export as test reports in the engineering layer.

---

## 6. Validation cases

| ID | Case | Expected | Tier |
| --- | --- | --- | --- |
| `CAR-31` | Build the five-axle crane in the base's first bay; lift a 4 t engine with its 1 t hoist | Both refused with the limit named; allowed in the heavy workshop | CI |
| `CAR-32` | Quick Service on the Pickup with worn pads, dirty oil and a bent wing | Pads and oil replaced and billed line by line at catalogue prices; the wing untouched and still listed | CI |
| `CAR-33` | A customer job where the player also replaces a good alternator | The alternator is not paid; reputation with that customer falls | CI |
| `CAR-34` | Fit a part from a hired backhoe to an owned tractor | Refused with the reason | CI |
| `CAR-35` | Order a made-to-order engine; build around its ghost; delivery after the lead time | Ghost until delivery; the engine fits on arrival; the ledger shows one purchase | CI |

---

## 7. References

- Kinetic designs: `damage-wear.md` §4, `damage-wear-wear-faults.md` §4 and §5.3, `builder.md` §4 and §5,
  `builder-editor.md` (career limits, part card, bench), `builder-kits.md`, `person-motion-interaction.md` (carrying,
  hand tools), `lod-systems.md` §3 (AI vehicle faults), `world-places-validator.md` §1.1 (the base).
- `docs/catalogue/tools.md` (hand tools and instruments), `docs/catalogue/world.md` (buildings, fixtures),
  `docs/catalogue/coverage-machines.md` (maker projects).
- IEC 60364-6:2016. *Low-voltage electrical installations — Part 6: Verification* (installation certificates).
- ISO 8528-6:2005. *Generating sets — Test methods* (load bank tests).
