# Career: the company and its economy

Domain specification for money, the ledger, prices, new and used machines, running costs, land and buildings,
insurance, loans and the balance model that keeps the career fair. Part of the career design; the master is
[`career.md`](career.md). Crates: `kn-econ` and `kn-company` (headless, group `career`), and the offline simulator
`kn-career-sim`.

**Sources:** Peurifoy et al. (2018) on owning and operating costs and own-versus-rent; ASABE D497.7 and EP496.3 on
farm machinery costs and remaining value; Lucko (2003) on construction equipment residual value; Williams (1947) on
cost scaling with capacity; Adams & Dormans (2012) and Lehdonvirta & Castronova (2014) on game and virtual economies;
Cormen et al. on negative-cycle detection; ISO 9223 for the climate a used machine lived in. Full list in §11.

---

## 1. Principles

1. **Real prices, real costs.** Goods cost what their real class costs, at the price level of the world's region.
   Fuel, energy, hire and insurance follow real practice.
2. **Real reasons for big pay.** Routine work pays what a contractor would charge for it. Urgent work pays more
   because the customer's delay costs them real money (`career-contracts.md` §5.1).
3. **Access before ownership.** Every machine class can be hired, so every line of work is open as soon as the player
   has the licence, whatever the bank balance.
4. **No grind.** Progress comes from varied work, each kind paying within a band of the others; no single repeated job
   is the best way forward (§8.3).
5. **No pay-to-skip.** There are no real-money purchases, and no in-game way to buy time: a skip earns only what
   running work really pays (`career.md` T8).
6. **No dead end.** The company can go broke and recover; it never loses its base bay or the Pickup (§7.5).
7. **One tuning surface, inside real ranges.** Every balance parameter lives in one data file, each with the real range
   it must stay within (§8.4).

---

## 2. Money and the ledger

- **`Money(i64)` in minor units** (cents), in `kn-career-core`. No floating point holds money.
- **Double entry:** every transaction is a set of postings to accounts that sum to zero (the method every real company
  keeps; any financial accounting text). Accounts:

| Group | Accounts |
| --- | --- |
| Assets | Cash; fleet (per vehicle); property (per parcel and building); parts stock; hire deposits |
| Liabilities | Loans (per loan); amounts owed (fines, damages pending) |
| Income | Contract revenue per sector; sales of machines, parts and scrap; insurance settlements |
| Costs | Fuel; energy; parts and consumables; hire; insurance premiums; rates; interest; fines and damages; licences and tests; transport (paid vehicle moves) |

- **Asset values** are carried at the market value the used-machine model gives (§4.3), recomputed on the first day of
  each game month, so the balance sheet shows what the company is really worth.
- **Folding:** itemised entries older than one game year fold into monthly totals per account (`career.md` §8).
- **The plain layer** shows the balance, the last few payments and a monthly summary in words ("A good month: the storm
  work paid for the new set"). The engineering layer shows the ledger, cost per machine hour and margin per contract.

---

## 3. Prices from the catalogue

### 3.1 A part's price

Every family carries a price model in its data, written in the families' unit-checked expression language
(`builder-families.md`), evaluated per preset and per stretched size:

```ron
price: PriceModel(
    // a hydraulic cylinder: scales with bore and stroke
    base: eur(85.0),
    terms: [ Scaled(param: "bore", ref: mm(50.0), at_ref: eur(120.0), exponent: 1.6),
             PerLength(param: "stroke", per_m: eur(160.0)) ],
    references: [ "public list prices of tie-rod cylinders, 40–125 mm bore, 2026; see prices/cylinder.md" ],
)
```

Price models come in four shapes, chosen per family:

| Shape | Used for | Rule |
| --- | --- | --- |
| **Material and process** | Structural members, plates, fabrications, panels | Mass from geometry × the material's cost per kilogram (the material library's `cost`, `docs/catalogue/README.md`) × a process factor (cut, bent, welded, cast, machined) |
| **Capacity-scaled** | Engines, alternators, motors, pumps, compressors, transformers, sets | `price = price_ref × (capacity / capacity_ref)^n` with `n` near 0.6 (Williams 1947), fitted per family to reference prices |
| **Per length or area** | Cables, hoses, tubes, glazing | Conductor or wall material per metre plus a fitting charge |
| **Catalogue item** | Small bought-in parts (fuses, relays, bulbs, filters, fasteners) | A fixed preset price |

- **Reference prices** are public list prices of real classes of goods, recorded with their date and source in
  `data/prices/` and checked by test: each fitted model passes within ± 15 % of its references (`CAR-21`). No maker's
  price list is copied into the game; references calibrate the model and stay out of the shipped data.
- **Service inserts** (pads, filters, bulbs, teeth, shear bolts) carry their own preset prices, so a service costs its
  real parts.
- **Fluids** are priced per litre (engine oil, hydraulic oil, coolant, brake fluid, diesel exhaust fluid).

### 3.2 A machine's new price

A machine's new price is the sum of its parts' prices plus assembly labour (the parts count and the routing length ×
shop rates). For each planned ready-built, the computed price must land within ± 30 % of the real class's public new
price (`CAR-22`); a miss means a family's price model is wrong, and is fixed there, never by a vehicle-only correction
(plan §18.1).

### 3.3 Where things are bought

| Seller | Sells | Notes |
| --- | --- | --- |
| Parts counter (town dealer) | Every family preset, service inserts, fluids, tools | Common items in stock; large modules delivered after a lead time (`career-workshop.md` §3) |
| Machine dealer | New ready-builts, and kits | New price; delivery to an owned place |
| Used market | Used machines, trailers, implements, sets | Listings with real histories (§4); dealers and private sellers |
| Plant-hire depot | Every machine class on hire | §5.4 |
| Land agent | Parcels | §6 |
| Fuel station, bulk supplier | Fuel by the litre; bulk deliveries to an owned tank | §5.1 |

---

## 4. New and used machines

### 4.1 A used machine is a real machine with a real past

A used listing is a real assembly (a ready-built, or a design the market holds) whose wear and faults are the result
of a synthesised history, computed with the same closed forms the wear models use for time skips
(`damage-wear-wear-faults.md` §5.3):

1. **The history** (seeded per listing): age, annual hours, a duty profile for the class (a crane's lift spectrum, a
   tractor's draft and PTO hours, a set's load factor), the climate it lived in (ISO 9223 corrosivity class of a coastal
   or inland yard), and its owner's care (service intervals kept or stretched).
2. **The wear,** advanced in closed form: brake and clutch energy (Archard), bearing revolutions under load (ISO 281),
   filter loading, oil age and soot, hose impulse cycles, pin and bush wear, corrosion over the years (ISO 9224),
   fatigue damage from the duty spectrum at the hot spots (Miner's rule), tyre or track wear.
3. **Faults** that such a history would leave, as real states: a weeping hose, a worn bush, a dim lamp from a corroded
   earth, an alternator with worn brushes. Their probability rises with poor care; each is a real fault on a real part.

So a used backhoe loader with 6,000 hours behaves like one: its pins knock, its pump is a little tired, its filters are
what its last owner left. Nothing on it is a hidden condition number.

### 4.2 Inspection before buying

The player may inspect a listing before buying, with their own tools (walk round, start it, read its controller's hour
meter and fault log, test pressures, look under it, drive it). The plain layer's clipboard translates what they find
into plain words (`damage-wear-wear-faults.md` §4.2). What they do not find, they buy.

### 4.3 What it is worth

- **Remaining value** by class and age and hours:
  - farm machinery from the ASABE D497.7 remaining-value equation, `RV = 100 [C1 − C2 √age − C3 √(hours per year)]²`
    (per cent of new list), with the standard's coefficients per machine class transcribed into data with their
    citation;
  - construction equipment from published residual-value models (Lucko 2003), as curves per class;
  - vehicles, sets, aircraft and boats from declining-balance curves per class, fitted to public used-price surveys.
- **Condition adjustment:** minus the repair cost of the faults a buyer would see on a walk-round (priced from the
  catalogue), plus or minus the service state (fresh fluids and filters, or overdue).
- **Dealer spread:** dealers buy below value and sell above it (a spread in the real range of 10 to 25 %); private
  sales have a smaller spread but take days to find a buyer.
- **The player's own designs** sell at their parts value depreciated by age and hours, less a bespoke discount (real
  markets pay less for one-off machines).
- **Scrap:** a machine or part sold as scrap fetches its material masses × scrap prices per material, always below the
  part's used value (`CAR-25`).

### 4.4 Machines with a story

Some listings are authored as small stories inside the same rules (a barn-find tractor that has stood for ten years:
seized brakes, flat batteries, old fuel), because they are good workshop projects. They are still real states from a
history, never special parts.

---

## 5. Running costs

### 5.1 Fuel

- **At the pump:** bought by the real volume the dispenser's meter measured into the tank, at the station's price.
- **In bulk:** an owned tank (`tank_stationary`) filled by a delivery at the lower bulk price; the player fuels from it
  with a pump; its contents are real and can be contaminated or run dry.
- **Prices** are fixed per region in data (`career.md` T9): no speculation on fuel.

### 5.2 Energy

An owned building's supply is real: either a grid connection (applied for, with a lead time and a connection charge,
then billed by its meter at a commercial tariff plus a standing charge), or the player's own generation (a set, a
solar array and batteries, the off-grid maker project). The workshop's welder, compressor and bench draw real power,
and the bill shows it.

### 5.3 Parts, fluids and consumables

Every service, repair and build is billed at the parts' prices (§3.1). Quick Service bills exactly the inserts and
fluids it replaces (`career-workshop.md` §2.4).

### 5.4 Plant hire

- **Dry hire** (machine only, the player operates, as the company has no staff) of every machine class from the
  plant-hire depot, by the day and the week, with a minimum of one day.
- **Rates** from the class's owning and operating cost (depreciation, interest, insurance, repairs) plus the hire
  firm's margin, checked against public hire price lists of the class (`CAR-23`).
- **Delivery** by the depot (out of sight, a charge by distance, with a lead time) or collected by the player.
- **Return:** fuelled as delivered, and inspected: wear and damage beyond the hire's normal use (compared with the
  states recorded at delivery) are charged at repair cost.
- **Own or hire:** the break-even between owning and hiring follows Peurifoy's own-versus-rent analysis, so a machine
  used most weeks is cheaper to own and one used now and then is cheaper to hire, as in real business.
- **Hired machines are never the company's:** they cannot be sold, scrapped, used as loan security, or stripped for
  parts (every part carries its owner in the registry).

---

## 6. Land, buildings, workshops, hangars and docks

- **Parcels** for sale come from the world's parcels (`world-buildings-vegetation.md`), priced per square metre by
  zoning and distance from town, in real ranges for the region (farmland well below industrial land). Buying and
  selling carry conveyancing costs, so land is no trade loop.
- **Buildings and infrastructure** from the catalogue (plan §12.4): workshop sheds, hangars, docks and slipways, fuel
  tanks, power lines and poles, fences, hard standing. Each costs its parts plus its foundation, and **the player may do
  the groundwork themselves** with their own machines (the earthworks are real, so are the savings).
- **Placement** goes through the world's incremental pipeline (`world.md` §2.4) and its checks, shown to the player as
  warnings ("The door opens onto the ditch").
- **Bays** of workshops, hangars and docks limit what the builder can do in them (`career-workshop.md` §1).
- **Rates:** an annual tax on owned land and buildings, a real sink in the region's real range.
- **Paid vehicle moves** (fast travel between owned places, plan §12.3): priced as the real move — a low-loader's rate
  per kilometre for a machine that cannot drive on roads, a driver's time and fuel for one that can — and the game time
  of the journey passes for the player (`career-progression.md` §7.6).

---

## 7. Insurance, liability, fines, loans and the floor

### 7.1 Insurance

- **Third-party liability** is compulsory for every road vehicle the company uses on public roads, as in real law. An
  uninsured road vehicle cannot be taken on the road (a refusal with a plain reason).
- **Damage cover** for owned machines is optional. Premiums are a percentage of insured value per year in real ranges,
  with an excess per claim, and rise after claims (a no-claims discount falls).
- **Claims** are assessed from the real damage state: repair cost from catalogue prices, less the excess. A machine
  whose repair costs more than its market value is a total loss: the insurer pays market value and takes the wreck, or
  the player keeps the wreck for a lower payment and repairs it module by module (career's input to
  `damage-wear.md` §9.3 Q3).
- **Deliberate damage does not pay:** excess plus the premium rise exceeds any payout for wrecking a machine on
  purpose (`CAR-26`, `AP-C7`).

### 7.2 Liability

Damage the company does to others' property (a struck main, a car hit, a fence through) costs its real repair price
and any supply lost, through the liability cover if held, otherwise from cash.

### 7.3 Fines

Overloads at weighbridges, machines left blocking public roads, flying outside VMC, spraying in wind above the limit.
Amounts in data per region.

### 7.4 Loans

- **Amortising business loans** at a rate in the region's real range, secured on an asset, up to a loan-to-value limit
  on that asset.
- **Missed payments** lead to the secured asset's repossession and sale at auction value; the remainder is cleared or
  carried.
- No unsecured or short-term high-interest credit.

### 7.5 The floor

If cash stays below zero for 30 game days with nothing the player chooses to sell, the bank sells assets at auction
value, largest loans first, until cash is back at zero. The base's first bay, its hand tools and the Pickup are never
sold. A broke company can always take small jobs with the Pickup and hired machines and climb back (`CAR-27`).

---

## 8. The balance model

### 8.1 Sources, sinks and converters

The career's economy is a small internal economy of the kind Adams and Dormans (2012) describe, and the virtual-economy
literature warns about (Lehdonvirta and Castronova 2014): if sources outrun sinks, money loses meaning; if sinks
dominate, play becomes grind.

| Role | Here |
| --- | --- |
| **Sources** | Contract payments; sales of machines, parts and scrap; insurance settlements |
| **Sinks** | Fuel, energy, parts and fluids, hire, insurance premiums, rates, interest, fines, damages, tests, transport |
| **Converters** | Purchases (money into machines, land, buildings, tools); repairs (money and time into working machines) |
| **Traders** | Buying and selling, always at a spread |
| **Feedback** | Reputation opens bigger work (positive); wear and running costs grow with the fleet (negative) |

The negative loop matters: a larger fleet costs more to keep, so the company grows to the size the player can use, not
without bound.

### 8.2 The milestone curve

Targets for a median player in the default start, in hours of play (balance choices, checked offline in §9):

| Milestone | Target hours |
| --- | --- |
| First tool bought; first contract choice | under 1 |
| First used heavy machine (backhoe loader or tractor) | 5 to 10 |
| Second bay with its bridge crane | 10 to 20 |
| A 250 kVA set owned | 20 to 35 |
| Crane certificate passed; first owned crane (used) | 50 to 80 |
| Commercial pilot licence; first owned aircraft | 80 to 130 |
| The 1 MW set, a hangar and a rail siding | 150 to 250 |

Hire makes every line of work reachable long before ownership, so these targets are about owning, not about access.
The curve passes when the simulator's median lands within ± 25 % of each target and the 10th–90th percentile band is
no wider than a factor of three (`CAR-24`).

### 8.3 Parity and variety

- **Earning-rate parity:** at each stage of the curve, the net money per hour of play of each line of work open to the
  company stays within 0.5× to 2× of the median across lines. A line outside the band means its prices or production
  rates are wrong, found and fixed in data.
- **Variety:** in the simulator's best-earning strategy, no single contract kind takes more than 25 % of play hours.
- **Emergencies are highlights, not a farm:** they pay most because they are rare (driven by real weather), so a
  player cannot repeat them at will.

### 8.4 The tuning surface

All balance parameters live in one file, `data/career/balance.ron`, each with the real range it may take:

| Parameter | Real range | Used in |
| --- | --- | --- |
| Overhead and profit markup | 10 to 25 % | Cost-plus pricing |
| Share of avoided loss | 10 to 50 % | Value-of-delay pricing |
| Call-out multiplier | 1.5 to 2.0 | Out-of-hours labour |
| Dealer spread | 10 to 25 % | Used market |
| Hire margin over owning and operating cost | 20 to 60 % | Plant hire |
| Insurance premium | 1 to 5 % of value a year | Damage cover |
| Loan rate | the region's business lending range | Loans |
| Rates | the region's range | Land and buildings |

A value outside its range fails CI (`CAR-28`). So the economy can be tuned, but never out of realism.

### 8.5 Exploits closed by rule

| Exploit | Rule that closes it |
| --- | --- |
| Buy and sell the same thing for profit | Every buy and sell pair has a positive spread; checked as a cycle (§8.6) |
| Strip a hired machine for parts | Parts carry their owner; hired parts cannot be sold or fitted to owned machines |
| Crash an insured machine for the payout | Excess plus premium rise above any payout |
| Accept, cancel and retake a contract for a better price | Withdrawal costs abortive costs and reputation; the same need is not re-offered to the company for a cooling period |
| Skip time for money | Skips earn only what running work pays at its real rate; hires and supplies have durations set by their need |
| Import a sandbox build for free | Career builds pay for every part on the bill of materials |
| Scrap new parts for more than they cost | Scrap price below part price for every material |
| Land flipping | Conveyancing costs on every sale |

### 8.6 Arbitrage check

Prices define a graph: nodes are goods (money, each preset new, used and scrap, fuel, land by zone), edges are every
buy, sell, scrap, hire and conversion the game allows, weighted by the exchange rate. A cycle whose rates multiply to
more than one is an arbitrage. Taking `−log(rate)` as the weight, such a cycle is a negative cycle, found by
Bellman–Ford (Cormen et al., 4th ed., ch. 22). `kn-career-cli price-check` runs it over the price data in CI; any negative cycle
fails (`CAR-25`).

---

## 9. The offline economy simulator

`kn-career-sim` runs the career's pure core over a statistical world, headless, many careers at once within the job
cap.

- **World facts:** streams recorded from headless runs of the world at LOD3 (a year of needs per seed), or drawn from
  the generators' distributions when the world is not ready (Phases 4–5).
- **Task durations and outcomes:** at first from the published production rates behind the cost-plus estimates; later
  from the agent player's and the owner's local play logs (time per contract kind, remedy rates, failures), so the model
  follows how people really play.
- **Strategies:** specialist (one line), generalist, borrower (loans early), sleeper (skips often), careful (insures
  everything), reckless (damage and fines), exploiter (tries every loop in §8.5).
- **Outputs:** the milestone curve with percentiles, the parity matrix by stage, money supply over time, bankruptcies
  and recoveries, and any strategy that gains from a loop. A balance report in Markdown and CSV.
- **Where it runs:** `just balance`, by hand and at Phase 6 gates; never in `just ci`.

---

## 10. Validation cases

| ID | Case | Reference | Tier |
| --- | --- | --- | --- |
| `CAR-20` | Ledger: 10,000 random transactions keep the trial balance at zero; folding preserves every account's total | Double entry | CI |
| `CAR-21` | Each family's price model within ± 15 % of its references | `data/prices/` | CI |
| `CAR-22` | Each planned ready-built's computed new price within ± 30 % of its class's public new price | Public prices | CI |
| `CAR-23` | Hire rates within the public hire price range of each class; own-versus-rent break-even at a realistic utilisation | Peurifoy | CI |
| `CAR-24` | Milestone curve and parity bands met by the simulator | §8.2, §8.3 | Balance |
| `CAR-25` | No negative cycle in the price graph; scrap below part price for every material | §8.6 | CI |
| `CAR-26` | Deliberate damage to an insured machine never nets money over a year of premiums | §7.1 | CI |
| `CAR-27` | A company driven to −50,000 recovers to a positive balance with the Pickup and hire only | §7.5 | Balance |
| `CAR-28` | Every balance parameter inside its real range | §8.4 | CI |
| `CAR-29` | A used listing's wear from closed-form history equals the wear from simulating the same duty live (sampled) | `damage-wear-wear-faults.md` §5.3 | CI |

---

## 11. References

- Peurifoy, R. L., Schexnayder, C. J., Schmitt, R. L., Shapira, A. *Construction Planning, Equipment, and Methods*
  (9th ed.). McGraw-Hill, 2018 (owning and operating costs, own versus rent, production rates).
- ASABE D497.7 (2011). *Agricultural Machinery Management Data* (remaining value, repair and maintenance, fuel).
- ASABE EP496.3. *Agricultural Machinery Management.*
- Lucko, G. *A Statistical Analysis and Model of the Residual Value of Different Types of Heavy Construction Equipment.*
  PhD thesis, Virginia Polytechnic Institute and State University, 2003.
- Williams, R. "Six-tenths factor aids in approximating costs." *Chemical Engineering* 54(12), 1947.
- Adams, E., Dormans, J. *Game Mechanics: Advanced Game Design.* New Riders, 2012.
- Lehdonvirta, V., Castronova, E. *Virtual Economies: Design and Analysis.* MIT Press, 2014.
- Cormen, T. H., Leiserson, C. E., Rivest, R. L., Stein, C. *Introduction to Algorithms* (4th ed.). MIT Press, 2022
  (single-source shortest paths, negative-weight cycles).
- ISO 9223:2012 and ISO 9224:2012. *Corrosion of metals and alloys — Corrosivity of atmospheres.*
- ISO 281:2007. *Rolling bearings — Dynamic load ratings and rating life.*
- Kinetic designs: `damage-wear.md`, `damage-wear-wear-faults.md`, `builder-families.md`, `world.md`,
  `world-buildings-vegetation.md`.
