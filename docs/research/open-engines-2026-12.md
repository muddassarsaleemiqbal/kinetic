# What the open engines do better, and what we already have (2026-12)

Read on 2026-12-24 for roadmap step [1.45](../roadmap/phase-1.md#145-what-the-open-engines-do-better), at the owner's
ask: search deeply on open-source projects related to physics, and take inspiration from them for speed and for the
physics itself. Some 90 projects were found and about 75 fetched. Of those, 27 were read in source where they touch what we do
and some 30 more were opened. The list with licences is at the end.

**The rules it was read under.** Ideas and published methods only: whoever tries one writes our own code from this page,
the paper and our own files, not from the project's source. That matters most for the GPL projects (Rigs of Rods, Open
Rails, Hopsan's GPL half, Stonefish, SynxFlow, asv_wave_sim, soil_dynamics_cpp), whose code must not come in at all.
Nothing was built or run, so **every figure of another project is its own, on its own machine**, and says nothing about
ours until step 1.46 puts them side by side. No package is proposed here as a dependency.

**How sure each gain is.** *Counted* means counted or timed on a scratch copy here (an Intel Xeon cloud machine), not in
the scene. *Sampled* means the share of the scene it touches was measured by a session. *Guess* means neither.
**Same bits** means the scene's hash must not move, by the argument given; the hash is checked all the same. **New hash**
means the answer moves, usually in its last digits, and the change is written in `decisions.md`.

**When an idea is tried,** its line gets the outcome: what it bought, or why it was turned down. The owner of the scene
decides. The live claims are in the sessions' shared notes; the numbers S1 to S29 are rows of the speed work list.

---

## 1. The short answer

1. **No open project does what Kinetic does.** Project Chrono comes nearest (vehicles, tyres, tracks, soil that gives,
   structures), with no electrical, hydraulic, engine, weather, wear or person models beside them. Each of our parts has a
   specialist that is its equal or better in that one thing.
2. **Where we are slow, it is mostly not the method.** In the scenes furthest over budget we ask one question many times,
   do one after another what could be done side by side, or rebuild what could be kept. Of the 38 ideas below, 22 leave every
   number the same to the last bit.
3. **For piles of loose bodies the measure is Box3D** (MIT, June 2026, still called an alpha): solver in single precision, four or eight
   numbers at a time, contacts coloured, small substeps. We have each of those except single precision, which we turned down for
   accuracy. By that reckoning we should end within a factor of two or so of it. Step 1.46 finds out.
4. **What others model and we do not** is short (section 4). Two of them are worth doing before the gate.

---

## 2. Ideas for speed, ranked

Ranked by what the scene gains, how sure that is, and how little it risks. "Us" is how Kinetic did it at 22424ac6.

### 2.1 Same bits: try these first

| # | Idea | Us, now | Gain, how sure | Scenes, owner |
|---|---|---|---|---|
| 1 | **Ask for a tyre's sinkage alone.** The sinkage comes from a closed form; the 60 halvings after it find a deflection that neither caller reads | `kn-tyre` `soft/contact.rs` `sink`, called by `kn-couple-traction` `rut.rs` and `far.rs` | About 2,000 `pow` a call fall to one. The halvings are 18 % of M4 (sampled) | S20, every tyre on soil. Session 6. **On main 2026-12-25 (§1589), and by then it bought nothing in a scene:** `SoftTyre::sinkage` stops at the closed form, the same bits. Since §1429 the tyres of M4 and C4 stand on their lugs and ask for the smooth tread's sinkage as rigid wheels, so the halvings ran for none of them (17,000 of 88 million instructions a frame). A tyre that stands flat on soft ground is spared some 2,000 powers a step |
| 2 | **Step side by side what only reads.** 1,000 engines and 200 battery packs step in a plain loop; read the shafts, step them on every thread, put the torques on in order | `kn-stress` `machines/scenes/fleet.rs`, `yard.rs` | On four threads: M1's machines 38 to 10–12 ms, M5's packs 18 to 5–6 (guess from 1.0 and 1.4 busy threads, sampled) | S16, S23. Session 6. **On main:** the engines burn side by side (§1463, M1's own share 30.2 to 9.6 ms) and so do their drive lines (§1466, 7.6 to 5.1). The packs side by side bought nothing, two on two threads, and a pack's cells side by side were two and a half times slower: the calls are tiny and many. Calm packs look at their cells sixty times a second instead (§1468), 55 to 14 million instructions a frame |
| 3 | **Stop asking every shaft for the fastest one.** Each clutch and gear pack that settles goes over the whole driveline, so M1's cost grows with the square of its machines | `kn-drivetrain` `line/part.rs` `Motion::fastest` | 50–75 of M1's 505–529 ms a frame (sampled, a tenth of self time) | S16. Session 6. **On main (§1414):** found once a step, the same bits; M1's whole frame 540 to 431 ms (20 %) |
| 4 | **Solve the wheel-rail ellipse once.** Its shape depends on curvature alone; we find it twice a touch, each halving works out the same integral twice, and the means run on after they have met | `kn-rail` `hertz.rs`, `hertz/elliptic.rs`; `kn-couple-traction` `rail_rows/prepare.rs` | 2,880 inner steps to 384, no bit different in 1,500 patches (counted). 19 % of M5 (sampled) | S14, S23. Session 6, main build. **On main (§1413):** the shape once for a wheel's two loads and the means once a halving, the same bits; M5's own share 36.9 to 28.0 ms (24 %) |
| 5 | **Ask only the pairs a cut parts.** Two bodies on the same side of a broken weld are still one piece; only (one side) × (the other) can newly touch, and the box test should come before the tree walk | `kn-physics` `World::let_part` | About 1.9 million pairs to 46,000 in G's worst step (counted by a session's trace). NVIDIA Blast splits a piece by its own graph too | S1. Collapse. **Done, §1367 and §1450**: the box test first, then only the pairs across the cut; G's first frame 7,250 ms to 81, its worst 1,763 to 553, the hash kept |
| 6 | **Keep a contact point's eigen-directions for the pass.** The friction solve finds them at every visit from a matrix that does not change in the pass | `kn-constraint` `solve/disk.rs` `disk_block` | Part of 15–22 % of G (sampled) | S1. Collapse. **Turned down, 2026-12-24**: measured on scene G, bit for bit the same answer, and the gain was inside the machine's run-to-run spread; the pass has to work the directions out for four lanes of every point, slid or stuck, which costs what the sweeps save |
| 7 | **Solve four friction points at once, branches by masks.** The normal rows already run four wide; the friction rows go one by one. Box2D v3 and Box3D blend instead of branching everywhere | `kn-constraint` `lone/solve/patch.rs` `apply_sliding` | Up to 3 times on that share (guess) | S1, S2. Collapse. **Turned down, 2026-12-24**: written and proved bit-identical on a quarter of a million random points, then 8 % SLOWER on scene G, because the one-point answer leaves early at the sticking test while the four-wide one carries every lane through; 1.9 of 4 lanes slide |
| 8 | **Move an inertia with crosses, not matrix products.** The skew matrix is mostly zeros and changes sign when transposed, so five 3×3 products become three sparse ones (Pinocchio does it so; Featherstone's book, appendix A) | `kn-body` `spatial.rs` `Si::shift` | 26.3 to 15.9 ns, 0 of 3,600,000 entries different (counted) | S9, S11, every machine. Session 7, 4. **Done, §1371**: with 9, a quarter of the articulated pass's instructions, same bits. S9 and S11 have the implicit solver: there it shows in setting the scene up only |
| 9 | **Treat a one-way joint as one-way.** Three columns are multiplied where the joint has one; a 3×3 inverse is taken of one number; a zero offset is multiplied through | `kn-articulation` `dynamics.rs` `reduce`; `Si::rigid` | `reduce` is 14 % of A-monster (counted by session 7) | S9, S11. Session 7. **Done, §1371**, with 8 |
| 10 | **Read the sea once a corner.** Pressure, drag and slamming each ask for the water's height at each corner of each triangle; a corner shared by six is asked eighteen times. Then clip once for all three | `kn-hydro` `wet.rs`, `drag.rs`, `slam.rs` | 20–40 % of AW1 (guess) | AW1, AW2. Session 9. **On main, §1404**: with the slams read there too (§1406), AW1 464 to 253 million instructions a frame, with 11, 24 and §1405 |
| 11 | **Keep the transform's sines.** Every line of every grid makes its table afresh | `kn-math` `fft.rs` | One line 3.1 to 2.0 ms (counted) | AW3, all with a sea. Session 9. **On main, §1404 and §1405**: a frame of the sea 5.1 to 2.6 ms, four transforms for seven fields besides |
| 12 | **Work out a pressure ratio once.** `psi` takes up to four powers, two of them of constants; the turbine calls it twice at one ratio and then takes a fifth. The exhaust step has the same pattern | `kn-engine` `gas.rs`, `air/turbine.rs`, `air/path.rs`, `combustion/closed.rs` | 15–25 % of an engine's step (guess from a count of `pow`) | S16. Session 6. **On main (§1422):** one power where the gas does not choke, two where it does, in place of three; M1's own share 34.5 to 30.5 ms. Powers by tables (§1465) made each one cheaper after |
| 13 | **Work out a cell's impedance once a step,** not three times | `kn-storage` `cell/state.rs` | About 20 exponentials a cell to 10 (counted by reading) | S23. Session 6. **On main,** and then the cells themselves are asked sixty times a second and not 240 (§1468) |
| 14 | **Keep the list of wet cells** until one wets or dries, instead of listing, sorting and looking them up every substep (LISFLOOD-FP's papers, for a like change: 4–8 times, their code, Xeon E5-2670) | `kn-water-surface` `runoff/sheet.rs`, `runoff/step.rs` | Surface water is a quarter of G1 (sampled) | G1, W scenes. Session 8. **On main in another form (`decisions.md` §1313): a bit a cell, found 64 at a time, so dry cells are never visited and nothing is listed, sorted or looked up; with the bands and four lanes 105 to 13 ms a frame of G1** |
| 15 | **Cave only where it was shaken.** A patch marked unstable is looked at whole, and so are its neighbours: keep the box of cells touched. Chrono's terrain does the same with its moving patches | `kn-terrain-world` `cave/pass.rs`, `store.rs` | 9 × 1,024 cells to some 300 for one dig (counted by reading) | S15, S26, S28. Main build. **On main, §1272**: the look for a bank about to cave 40 % less; with the rest of §1272, T5 45 to 9 ms a frame. **§1470** keeps what changed by the cell, on the eight lines a crest looks along, and passes over faces too low to fall: T2's look 17.4 to 1.9 ms a pass |
| 16 | **Spread a region's missed weather.** A region that comes back runs all it missed in one step | `kn-terrain` `step/stream.rs` `catch_up` | Probably T5's 2.2 s frame (guess; one sample settles it) | S21. Main build. **On main, §1272 and §1275**: each patch takes its weather in a turn of its own within the second, and what a region missed runs over five seconds; T5's worst frame was the step ten regions came back in, 262 to 60 ms on a busy machine |
| 17 | **Look a ground column up by its place.** One dense table a region, laid out so that neighbours in the world are neighbours in memory, in place of a hash. Chrono measured 80–94 ns a look falling to 3.2–6.7 at 900,000 nodes, on its own machine | `kn-terrain-world`; the main build's new `Directory` table is half of this | Unknown on top of `Directory` | Terrain and traction. Main build. **On main, §1271 to §1273**: `Directory`, and a tyre or shoe keeps the ground it stands over; a tyre's look 54 % less |
| 18 | **Keep the order threads wait in,** and give each thread its own padded count. Box3D reuses one count a block through its substeps, Rapier one a thread | `kn-constraint` `lone/order.rs`, `lone/stages.rs` | Unknown. G ran slower on four threads than on three (measured by collapse) | S1, S2. Collapse. **Turned down, 2026-12-24**: four ways tried on G and all put back, each bit-identical: a readiness cursor (1.02), the threads capped by the order's width (0.97, and pointless since the width is already the cap), rayon's scope in place of its broadcast (486 ms against 457), and the done flags padded to a cache line (1.035). The four-against-three riddle was none of these: a world under 4,000 awake links runs on HALF the machine's threads (\`world/pool.rs\`), which is two of four, and with a floor of four G reads 259 ms against 380 |
| 19 | **Carry a straight element's stamp from the solve to the commit** instead of making it again (DPsim keeps the parts of a network that do not bend outside its loop) | `kn-net-core` `component.rs` `newton`. §1364 and §1401 did two thirds of it | 1.2 times on E's networks (guess). **Nothing left: since §1364 and §1401 the commit's check is 0.006 to 0.02 ms of a frame of 10 to 130 ms (M1, W1, W2, E, 2026-12-25)** | S4. Session 9 |
| 20 | **Load craft and vehicles side by side,** writing down their loads and putting them on in order | Session 9's `Notebook` does it for craft; tyres and machines can use it | As many times as there are threads, on that part | G1, AW, S20. Each owner |
| 21 | **Keep a contact block's factor when one row leaves or joins it** (MuJoCo changes its factor by one row; Davis and Hager, *SIAM J. Matrix Anal. Appl.* 20, 1999). Kept free sets give the same bits; changed factors do not | `kn-constraint` `block.rs` | 44 of G1's 108 million physics instructions a step (counted by session 5) | G1, S9. Session 5. **On main, §1354 and §1513**, by kept free sets and not by changing a factor: a block keeps the last four sets of each of three matrices, and nearly every solve after the first turn finds its own there. The scene of all systems moves in 56 million instructions a substep from 101 |
| 22 | **Build the shipped game with a recorded profile** (profile-guided optimisation). The compiler lays the code out by how the scenes ran. Nothing in the maths changes, and no decision has looked at it | `Cargo.toml` `dist` has one unit and full linking, no profile | 5–15 % is usual for such programs (guess) | All, after the rest. Last step of the speed phase |

### 2.2 New hash: the answer moves in its last digits

| # | Idea | Us, now | Gain, how sure, what it costs | Scenes, owner |
|---|---|---|---|---|
| 23 | **Linearise an orifice at the flow, not at the pressure.** Flow goes as the root of the pressure drop, so a step taken at the pressure overshoots; at the flow the last solve gave, it does not. EPANET's method (Todini and Pilati 1988; Todini and Rossman, *J. Hydraul. Eng.* 139, 2013). Our diodes already do it (`Limit::Junction`) | `kn-net-fluid` `orifice.rs`, half steps by §615 | On a scratch model with valves switching: 7.7–8.0 stamps a step to 6.2–6.4, the worst solve from 38–54 rounds to 7, answers within 0.004 Pa (counted). The worst frames gain most | S4, the cranes, F. Session 9. **Turned down, §1407**: our worst solves hang on chambers leaving their cavity, not on orifices, and mending those shortened no frame |
| 24 | **Solve the wings once and turn them six ways.** The damping is taken from twelve more whole solves; the wings' own matrix at the solution gives all six directions from one factor (MachUpX; OpenAeroStruct) | `kn-couple-air-water` `body.rs` `load_with` | Perhaps 5 times on the wings (guess). More exact than differences | AW5. Session 9. **On main, §1402 and §1403**: the wings solved as one, their slopes from the same factors and by hand; AW5 161 to 8 ms |
| 25 | **Put a person's muscle drives into the body's own inertia.** A drive is a spring and a damper known at the step's start, so it can sit on the joint's diagonal in the inward pass and need no row. MuJoCo's implicit integrator and Drake's joint controllers do so. `prevalidate-person.md` §4.1 planned it; §345 built rows | `kn-couple-person` `rig.rs`; §497 counts some 30 rows and 16 block solves a person a step | 3–6 times on a person's step (guess). A drive at its limit needs a second look; watch §106 | P scenes, G1. Session 4 and the person session. **On main, §1370 and §1382**: P1 48.8 to 17.0 ms a frame with §1384 and §1386, P5 46.0 to 21.0 |
| 26 | **Sweep only as finely as the next pass needs.** Every pass sweeps to 1e-9 m/s, up to 32 sweeps, also the two that the next one overwrites. An inner solve need only be, say, a hundred times better than what its neighbours changed since the last visit (Dembo, Eisenstat and Steihaug, *SIAM J. Numer. Anal.* 19, 1982). The last pass stays at 1e-9 | `kn-constraint` `lone/solve.rs` | **Measured 2026-12-25 and struck through: the window is empty.** Tried as the citation has it, a biased sweep counting as settled once it moves the impulses `FORCING` times less than its first sweep did, the relaxing pass keeping 1e-9. At a hundredfold and at a thousandfold the ladder of `pour::a_ladder_its_foot_friction_holds_does_not_creep` creeps 56 µm where 10 are allowed; at ten-thousandfold every one of the 367 tests passes and the sweeps do not fall (11,563 a step biased against the same before, 37.1 ms a step against 37.1). The entry's work is the wrong measure of how exact a contact must be: the ladder's foot sees gravel land on it every step, so its entry work is large while it is the one contact that must converge absolutely. The test to watch was #90's sliding weld; the ladder spoke first | S1, S2. Collapse |
| 27 | **Start the friction disk's Newton at its lower bound,** k₂(\|t\|/r − 1), and not at zero (Moré and Sorensen, *SIAM J. Sci. Stat. Comput.* 4, 1983) | `disk_block` | 3.7–4.0 steps to 3.3–3.5 (counted). Small; do it with 6 and 7 | S1. Collapse. **Turned down, 2026-12-24**: the Newton loop is 6.6 % of scene G's working stacks, so a ninth off it is three parts in a thousand of the frame, and it moves the hash; ideas 6 and 7 were both measured and dropped (bit-identical, no gain and 8 % slower) |
| 28 | **Halve with a slope.** Some 20 files halve an interval 30 to 60 times. The ITP method (Oliveira and Takahashi, *ACM Trans. Math. Softw.* 47, 2020) is never worse than halving and usually takes 5 to 9 | Shoe settling (`kn-couple-terrain` `shoe/soil.rs`), compartment levels (`kn-flood` `sounding.rs`), and others | 37 % of C2's press is one of them (sampled); 61 clips a compartment to about 5 | S25, AW4, others. Each owner. **Done with the same bits, §1274**: `kn_math::halved_by` finds the place by secants and looks only at the middles near it, a third of the looks; a wheel's ellipse 7.5 to 2.2 µs. The shoe's settling is 1 to 2 % of T2 since §1273, so it stays |
| 29 | **Even out a tyre's 33 samples.** The pressure under a rolling wheel is steep at one end; with z = z₀(1 − s²) and Gauss's points, a few samples do what 33 do | `kn-tyre` `soft/contact.rs` | 36 to 3.7 µs with idea 1 (counted). Smaller error than now | S20. Session 6. **Turned down 2026-12-25 (§1589):** with idea 1 no wheel in the game asks for the deflection the 33 samples find, only the flat-belt bench and the tests, which want them as they are |
| 30 | **Take a cable's heating out of the electrical solve.** Heat moves in seconds and current at once; the last step's temperature is good enough inside one step (GridLAB-D keeps them apart) | `kn-net-dc` `cable.rs` | 1.2–1.3 times on C (guess). **It is so already: a cable's resistance and heat are the last step's, and its temperature is a tree of its own in the radial solver, joined to nothing electrical (2026-12-25)** | S10. Session 9 |
| 31 | **Drop waves much shorter than the hull** when loading it (Crest, "minimum spatial length"). A ripple under a ship pushes both ways | `kn-water-surface` `ocean/frame.rs` | Two of three bands for a ship (guess). Slightly less slam on small parts. **Turned down: reading the sea is 7 % of the ship's scene (AW2) for both bands, there being two and not three; AW1's boats are 10 m long and the short band's waves up to 8 m, which they feel. What the short band costs is its transform, and that takes half the time now (§1572)** | AW1. Session 9 |
| 32 | **Settle on fewer points.** Box3D and Jolt keep 4 points a face, we keep up to 8 (`MAX_POINTS`). §51 left this untried | `kn-contact` | **Counted 2026-12-25 and turned down (§1519).** A pile of 10,000 boxes has no pair past four points; in the collapse, 4 s in, 6.6 % of the points are past four. Dropping them loses a face's support at its edge, and with it the arch of row R3 | S1, S2. Session 5 |
| 33 | **Solve ground contacts last in a sweep,** as Box3D does, since the ground cannot give | `kn-constraint` colouring | Unknown; a day's trial. Better footing in tall stacks at the same sweeps | S1, S2. Collapse. **Measured 2026-12-25, and it splits the two scenes**: a contact on something still given the highest free colour instead of the lowest takes H-pile from 1.472 to 1.264 ms a step and its worst step from 39.6 to 30.0, and takes G-collapse from 419.7 to 579.2 ms a frame. Not an overflow spill (G uses 26 to 37 of 48 colours, none overflowing). A tidy stack wants the immovable ground solved last; rubble wants the support it is looking for early. Left with H-pile's owner |
| 34 | **Fold a pressing wheel into its axle's own 6×6** when it neither slips nor lifts (Drake, Pinocchio) | `kn-couple-traction` `rail_rows` | Unknown | S14. Main build. **STILL OPEN, CEILING MEASURED 2026-12-25 (§1528): worth going for.** Each wheelset adds fourteen external rows, twelve of them the four contact patches' normal, along and across (`wheelset.rs`); C3's train is 172 wheelsets, so 2,408 rows of which 2,064 are patch rows. Callgrind inside `Train::step`: the implicit solver is 67.6 % of the step and its KKT passes 38.1 %, against some 1,800 degrees of freedom for the bodies, so the patch rows are about half the system's unknowns. Folding the bilateral ones would take about half the rows out of the half of the step that solves them. What is NOT measured is how often the fold applies: a rail contact always creeps, so the along and across pair is bilateral only while the creep is unsaturated, and C3 is an emergency stop, where braked wheels slide. The normal row is bilateral whenever the wheel presses, whatever the creep, so four of the twelve could fold always. Next step for whoever takes it: count the patch-steps that are pressing and unsaturated before writing any solver code. |
| 35 | **Shallow water steps by place:** deep fast cells in small steps, thin slow ones in large (GeoClaw) | `kn-water-surface` | Large only where depths differ much; the bookkeeping at the seams is hard | G1, W. Session 8, later |

### 2.3 Larger bets

| # | Idea | Why it may pay | Why it may not |
|---|---|---|---|
| 36 | **Augmented vertex block descent** (Giles, Diaz and Yuksel, *ACM Trans. Graph.* 44, 2025; demo MIT). Each body is solved against all its contacts together as one 6×6 system, and the constraints remember their force | §125 takes twice the steps for a light body pressed between heavy ones because each contact is solved alone. §101, §112 and §115 say an exact solve of the light body's contacts together is what is missing. This is one | Written in single precision; how well it settles on hard friction is not shown. A new hash and a week. Try it on §125's bodies alone and not as the solver |
| 37 | **Ask a network's inverse only at the ports that moved** (power-grid-model works out only the entries of an inverse that it needs) | `linearise_ports` is a good part of a coupled network's step, and §1401 already asks for eight ports at once | Our latency rule already skips quiet groups. **On main 2026-12-25 (§1582, §1584), as far as it goes:** what a port's oil holds back of each ram's push needs one entry of the inverse a pair of nodes, and one sweep up the factor finds them all, in place of a whole solve a port. I-vehicle 101.6 to 89.8 million instructions a step (12 %), A-monster 7 %, A-machine 3 %. Groups in which no port moved are still passed over whole |
| 38 | **Large bodies of rubble as one.** `rubble` steps broken pieces on the graphics card | — | The deterministic simulation stays off the graphics card (`gpu-compute.md`). Not for us; noted so that nobody proposes it again. **Turned down for good:** the deterministic simulation stays off the graphics card |

---

## 3. Where Kinetic is already as good or better

Said plainly, so that nobody spends a day on it.

- **Contacts and stacking.** Substeps with soft constraints (Box2D v3), pairs that keep their contact points while they barely
  move (Jolt), colours, wide lanes, sleeping islands: all built. Our friction is Coulomb's disk solved exactly; Box3D and
  Jolt clamp one averaged friction point a face, which we turned down because it lets a face hold more than Coulomb's law allows
  (`lone/solve/patch.rs` says how, §31).
- **Determinism.** Box3D, Jolt and Rapier's strict build give the same result on any 64-bit machine and any number of
  threads, and Box3D checks it on every change. We do too, by the same means (no fused operations, our own functions). No
  networks, soil or fluid project we read promises it. Ours covers the whole mix.
- **Saving and going back.** Box3D cannot return to an earlier state and go on with the same bits, by its own FAQ. We can.
- **Hydraulic and electrical networks.** Partial refactorisation, parts that wait while nothing changes, tree solves for
  branches: what KLU, DPsim and the power-flow programs do, we do. Our oil is conserved to its last digit
  through cavitation, and a tank has a port for each line. EPANET, DPsim and KLU are still better than ours in one thing each: ideas 19, 23 and 37.
- **Soil.** Whole numbers of soil that never lose a grain, and ruts, piles, water and frost in one ground. Chrono's
  deformable terrain can heap pressed soil beside a rut but keeps no account of it. Landlab and SoilMachine do parts of it, at
  landscape scale.
- **Structures.** Weld checks, plastic hinges, buckling and fatigue on one machine: OpenSees goes deeper in each and is no
  game engine; no engine we read has all four.
- **Water.** Buoyancy from the clipped hull, wave memory from two-state filters (Capytaine and WEC-Sim need a
  frequency table and a convolution), shallow water that keeps a still lake still.
- **Tyres, soil and driveline in one solve.** Chrono steps them in turn and passes forces, with small steps to keep it
  stable.

**Already looked at and turned down here, whatever others do:** single precision in the core; pinning threads to cores
(slower, §8); four-lane sweeps in the crane solver (slower, §52); a fixed matrix through a network step (§36); integral
action on pressed rows alone (§98); the simulation on the graphics card; joints kept as soft constraints in place of
articulated trees (§1).

---

## 4. Physics that others have and we do not

| What | Who has it | What a player would see | When |
|---|---|---|---|
| **A weld that gives way inside the step** that breaks it. Ours carries its full load to the step's end, then lets go (§105, §109) | rubble; our own notes | A ram goes through a thin plate without first being stopped for 4 ms | **Before the gate** |
| **A crush curve held against measured cars.** IMP-02 holds the energy, the time and the peak; the force along the crush is not held against anything | NHTSA's public crash tests (its own data, not a project's) | Fronts that fold as real ones do, soft first and then hard | **Before the gate** |
| **Iron that fills up** in permanent-magnet, induction and synchronous machines (our brushed motors have it) | motulator (MIT) | A motor's pull flattens at overload | Next, with the machines' owner |
| **Stall that lags** when the angle changes fast | OpenFAST (Apache-2.0), Beddoes and Leishman's model | Helicopter blades and gusts: more lift for a moment, then a sharper drop | Next |
| **Soil pressed below the surface,** so that a second pass sinks less for the right reason | AGX Dynamics' published papers; Chrono in part | Haul roads that harden from below | Next |
| **Waves' steady push** on a moored ship | Capytaine, WEC-Sim (Apache-2.0) | A moored ship leans steadily downwind of the swell | After Phase 1 |
| **A mooring line that moves:** ours hangs as a still chain | MoorDyn (BSD-3) | Snatch loads in a storm | After Phase 1 |
| **Ropes that lie on the ground and over edges,** and wind on them | PyElastica (MIT), a winding demo (BSD-3) | A dropped hoist rope heaps up | After Phase 1 (§149 says why) |
| **Concrete and masonry with their steel,** that crack and break | OpenSees (own licence) | Buildings and bridges that fail | With the buildings, not before |
| **Oil's inertia in long lines,** cells in parallel that share unevenly, engines that differ from stroke to stroke, unbalanced three-phase lines | Hopsan, liionpack, engine-sim, DPsim | Little | Not planned; say so in R7's list |
| **Earthquakes** | OpenSees | A rare event | Not planned |

The first two are small and close a gap that a player can find. The rest are listed so that the choice is made and not
forgotten; `decisions.md` §1411 records it.

---

## 5. Others' own figures, for step 1.46

Not comparable with ours as they stand: other machines, single precision, their own scenes. They are here so that when we
build the same scene we can tell whether we built it fairly.

**Box3D's benchmarks** (in its repository, whole runs at 4 substeps, 4 threads):

| Scene | Steps | MacBook Air M2 | AMD 7950X, AVX2 |
|---|---|---|---|
| Pile of 5,120 mixed hulls | 500 | 4,297 ms (8.6 a step) | 1,439 ms |
| Large pyramid | 200 | 564 ms | 303 ms |
| Grid of jointed bodies | 100 | 309 ms | 352 ms |
| Junkyard | 500 | 4,254 ms | 3,148 ms |
| Many small pyramids | 100 | 621 ms | — |

**A comparison by the makers of Godot's Rapier plugin** (their blog, version 0.35, no machine named), ms a frame: pyramid
Rapier 14.6, Jolt 26.9, Box3D 13.5; pile 11.3, 13.7, 9.7. On the grid of joints they report Rapier at 8.9, Jolt never
finishing and Box3D unstable. The authors ship one of the three.

**Tests worth sharing.** The leggedrobotics group's SimBenchmark (rolling, bouncing, 666 balls, energy and momentum drift)
and the scenes of LODOS-v2 (arXiv 2611.08868: a stone arch of 25 blocks, a house of cards) ask what rows R2 and R3 of the
gate ask. R3's arch is the same test.

---

## 6. What was read

Read: the parts that touch ours, in source. Opened: its documents, papers or a few files. Listed: licence and purpose only.

| Area | Read | Opened | Listed |
|---|---|---|---|
| Bodies and contacts | Box3D, Box2D, Jolt, avbd-demo3d (MIT); Rapier, Parry, MuJoCo, Simbody (Apache-2.0); Pinocchio (BSD-2); Drake (BSD-3) | PhysX and Blast (BSD-3); Newton (Apache-2.0); Bullet (zlib) | Crocoddyl (BSD-3), OpenSim (Apache-2.0), Exudyn (own terms) |
| Vehicles, trains, structures | Project Chrono (BSD-3); Rigs of Rods (GPL-3) | OpenSees (own terms); Open Rails (GPL-3); Open-Car-Dynamics (Apache-2.0); PyElastica (MIT); rubble (no licence file, so nothing taken) | MaSzyna (MPL-2.0), RRS (GPL-2), OwnWar (AGPL-3), Simulated Project (its art is closed) |
| Networks and engines | EPANET, ACME.jl, LiveSPICE, engine-sim (MIT); DPsim, power-grid-model (MPL-2.0); SLIDE (BSD-3); Hopsan (Apache-2.0 or GPL-3); KLU (LGPL-2.1+); AMD (BSD-3) | faer, motulator, liionpack (MIT); lightsim2grid (MPL-2.0); ngspice, ThermofluidStream (BSD-3); ParaEMT (BSD-style); CKTSO (programs only, no source) | Xyce (GPL-3), HELICS, PyBaMM (BSD-3), GridLAB-D, ANDES, Cantera, OpenWAM |
| Soil | soil_dynamics_cpp (GPL-3); Chrono's terrain | Landlab (MIT) | DEM-Engine (BSD-3), taichi_mpm (MIT), SoilMachine and SimpleHydrology (no licence file), wgsparkl (Apache-2.0 or MIT) |
| Water and air | asv_wave_sim (GPL-3); Crest, MachUpX (MIT); OpenAeroStruct (Apache-2.0) | OpenFAST, WEC-Sim, Capytaine, uuv_simulator, ANUGA (Apache-2.0); GeoClaw, MoorDyn (BSD-3); HydroChrono (MIT); SynxFlow, Stonefish (GPL-3); JSBSim (LGPL-2.1) | SPlisHSPlasH, AeroSandbox (MIT); DualSPHysics (LGPL-2.1); Salva, Nexus, Gazebo, VRX (Apache-2.0); Boat Attack (Unity's own terms) |

## 7. What this page cannot say

- **No idea here has been timed in a scene.** The gains marked *counted* are from scratch copies of single functions.
- **Nothing of theirs was run,** so who is faster is open until step 1.46.
- **Closed engines** (AGX Dynamics, BeamNG.drive, Havok) could only be known by what they publish.
- **Not reached:** YADE and MercuryDPM (grains) would not download; OpenRadioss is said to be closed since, with a fork
  that was not read; OpenDSS, Dynawo, MBDyn, FlightGear, TORCS and Speed Dreams were not opened. One paper on splitting
  contact rows for speed (arXiv 2201.09212) could not be fetched twice.
- **Skipped on purpose:** one project whose licence grants some readers no rights.

## Where the ideas stand, 2026-12-25 (gate row F5's first half)

Row F5 asks that every idea here have its outcome beside it. 34 of the 38 do, in the convention this file already
uses: the outcome appended in bold to the idea's own row. **Four do not**, and they are listed here by whose scenes
they belong to, so that each owner can see what is left rather than read the whole table. Filling one in is a line in
its row, not a document: what was tried, what it measured, and whether it is on main, turned down or still open.

| Owner | Ideas with no outcome yet |
|---|---|
| Person session | 25 (a person's rig rows) |
| Each owner | 20 (load craft and vehicles side by side) |
| Nobody, by design | 22 (all, after the rest: the last step of the speed phase), 36 (the larger bet) |
