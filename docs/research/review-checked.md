# The reviews themselves checked (quality gate row W4)

One crate in ten, drawn by `random.Random(20261225).sample(sorted(crates), 11)` from the 110 of 2026-12-25: kn-constraint, kn-contact, kn-couple-person, kn-engine, kn-geom, kn-lab-air-water, kn-lab-person, kn-person, kn-physics,
kn-terrain-contact and kn-terrain-tool. Each is read again by somebody who neither wrote it nor reviewed it before. A wrong answer that the first review missed sends that review's whole group back.

| Crate | First read by | Read again by | Found |
| --- | --- | --- | --- |
| kn-geom | the collapse session | session 5 | nothing |
| kn-engine | the main build, session 6 in part | session 5 | four faults, one of them large |
| kn-contact | the main build | session 5 | two faults, both large |
| kn-terrain-contact, kn-terrain-tool | session 5 | the collapse session, taken | — |
| kn-person | session 5 | session 9 | nothing; a blind spot in the check of its scenes (decision 1543) |
| kn-lab-person, kn-lab-air-water | session 5 | session 9 | three faults of the labs, none of the physics |
| kn-constraint | session 5 | session 9 | four faults, small in most scenes |
| kn-physics | session 5 | session 9 | six faults |
| kn-guard | session 5 | session 9 | nothing |
| kn-look-check | session 5 | session 9 | sheets drawn from both sides were overlooked (decision 1578) |
| kn-lab-stress, -flicker, -lod, -physics, -terrain, -damage, -networks, -weather, -traction, -machines | session 5 | session 9 | some twenty faults in what they show, none of the physics (decision 1578) |
| kn-couple-person | session 5 (eighth round) | the person session | eleven faults, three of them large |

## kn-engine

1. **Fault: a flat engine's pistons all went the same way.** `spec/layout.rs` laid a boxer out as a 180° vee and fired it evenly, left and right in turn, which puts all four throws of a flat four at one angle: its pistons went left together and right together, and the block took four
   pistons' forces where a real boxer's cancel. Opposite pistons now have throws of their own across the crank, and fire a turn apart.
2. **Fault: a V6's and a V10's pins were split the wrong way.** With no order of its own such an engine fired its left bank first, while the crank comes by the right one first: the partners' pins stood 150° apart in a 90° V6 where the real ones stand 30°. Torque and sound were right, the
   rocking couple was not.
3. **Fault, small: past the speed its valves float at**, the air path drew what the cylinders no longer trapped.
4. **Fault, small: exhaust let back in behind a throttle** mixed with the air before the throttle too, and so came through late.

Read whole: the gas's laws, the closed cycle and its books, the end gas and knock, the delay, the exchange, friction, oil, bearings, the crank's sensor and tables, the balance, the compressor, turbine, blower, runners and air path with its surge, the governor and its weights, the turboshaft, every fault an engine can
have, the exhaust from the formation of its smoke to its steam, its filter, its catalysts and the cap on its stack. The rest agrees with its sources.

## kn-contact

1. **Fault: faces laid together at no distance at all** were found by one corner, along whichever way the distance search ended. Five of the twenty-one joints of a stone arch began so, with nothing to hold them until they had fallen 2 mm (decision 1514).
2. **Fault: equal faces square on one another lost a corner** in one pair of ten, however they were turned and at any distance: of 3,000 pairs of equal crates 281 were found by three corners and 3 by two; of equal wedges one in four had a corner twice (decision 1514).

## kn-person

Read whole: the balance and its falls, the gait, the reach, the body and its joints, the physiology of heat, work, breath and drowning. It agrees with its sources. One check of its scenes saw less than it said: whether a scene goes the same on one thread as on ten was judged by its bodies' motion and a few counts, so a
difference in anything else it saves would have passed. The check reads the whole save now, and found one such difference at once, in the train (decision 1543).

## kn-lab-person, kn-lab-air-water

What is shown agrees with what is solved. Three faults of the labs (decision 1570): on five benches the panel said that nobody was there; a second rain on a worker was not heeded; a craft that started again was out of the picture until the next beat.

## kn-constraint

1. **Fault: a grip with give that may hold nothing stayed bent** (`series.rs`). With no load on it a tyre's or a track's grip was kept at whatever the wheel had moved since, and pushed the wrong way for a step when the load came back (decision 1544).
2. **Fault: the same for one whose limit goes by its load.** The two threw a wagon with a burnt-off axle clear of its rails from each of 12 starts, where three of its axles should stay on (decision 1544).
3. **Fault: a ball joint's dry friction was held about each of three axes for itself**, up to 1.73 times the torque it has, and held a spinning ball against a push across its spin (`turning.rs`, `rows.rs`; decision 1571).
4. **Fault: a row that its joints hold already could be given 1e17 N·s** beside sliding tyres or tracks, where a block's friction pairs are settled whole (`block/slides.rs`): `fallback.rs` had passed such rows over since decision 866, and this did not (decision 1573).

Read whole besides: the rows and what holds them, the blocks with their active sets, reductions, pieces and halves, the contacts' matrix and what the joints answer in it, the projection and its replay, the packed solver with its colours, stages and finer substeps, the ropes. Nothing wrong there. A crate slid across
its friction's axes goes as far as along them, within 0.1 mm of 1.35 m.

## kn-physics

1. **Fault: a machine's arm could go into what stood in its way** where its oil or wiring was solved beside the contact search: 15 mm in the test. The search was made before the drives were known and not again (`step.rs`; decision 1574).
2. **Fault: a load once held was remembered in the air**, so the next blow counted as held (`loaded.rs`; decision 1575).
3. **Fault: the same memory was left behind when one world took in another** (`absorb.rs`; decision 1575).
4. **Fault: a concrete or cast iron tie parted by a blow stopped what struck it for the whole step** when its joint's axis ran back along it (`struck.rs`; decision 1576).
5. **Fault: a joint lost what it had been given** when its part was cut off its body or came back into the world: a locked hinge was a weld from then on, and a pin's bearing, a ball's stops, a folding radius and mounts were gone (`reshape.rs`, `swap.rs`; decision 1577).
6. **Fault, small: a play refused to a locked joint let it go** (`loosened.rs`; decision 1577).

Read whole besides: the step and its substeps, the search and its margins, sleep and waking, contacts' anchors and friction, joints made, broken, coupled, bent and teleported, composites and their welds, cargo, ropes and their nodes, external rows, loads and their shares, saves, and the machine solver's side of the world. Nothing
wrong there. `many.rs` and most of `machine/` were written by this reader and are left for another.

## kn-couple-person

Read whole. The person session writes in this crate too, so what it wrote itself is read here a second time and not by a stranger; most of these stood in parts of others.

1. **Fault: nobody could go anywhere on ground that moves.** Where a foot was to land, the hands' places and the way of the body were kept in the world: on a boat at 2 m/s or in a lift people walked off their own steps and fell (decision 1509).
2. **Fault: in any wind nobody took a step to the side.** Whether the ground keeps still was read off an acceleration with the wind's lean in it (decision 1593).
3. **Fault: on ice against 10 m/s all of 96 walkers fell within half a minute**, for the rear foot slid from under a step that went on, and a step out of time was finished all the same. The tests ended after ten seconds (decision 1593).
4. **Fault: a blow on what already lies against something was not counted**: a stone dropped on a head on the ground did nothing. A blow was also read twice where two postures were asked for in one step (decision 1508).
5. **Fault: a sleeve caught by a shaft or a rope that is then gone** stayed caught in the air (decision 1508).
6. **Fault: a jump asked for off one's feet was kept** and made on landing, and one asked for in the walk was lost (decision 1590).
7. **Fault: the wind had hold of what is under water** (decision 1591).
8. **Fault: an edge climbed over was kept in the world**, so nobody hauled out onto a barge that drifts (decision 1592).
9. **Fault: the arms pushed a short person straight up**, and 35 of 80 at 1.55 m did not get up again (decision 1594).
10. **Fault, small:** a doc comment stood on the wrong item.
11. **Fault, small: people put back upright in a full wind** fall before they lean into it. Open: only a bench does that to anybody.

Seen and left: the holds of a scramble and the plane of a slope are kept in the world, on ground that does not move; what is carried counts its weight for a step after its body is gone; breath is not stepped in a climb; a pull at 1 m/s² from the side can still topple.

By the row's rule the eighth round of `review-small-crates.md` goes back: what others wrote of kn-couple-terrain and kn-couple-traction. 

### kn-couple-traction

Read whole by the person session, but for the tyre's life, rim and ground (decision 1595).

1. **Fault: a locomotive's gear made energy when its motor braked.** The motor got all the power its wheelset gave and the gear's loss came to the wheelset as a gift: 3 % of the braking power.
2. **Fault: a derailed wheel past some 16 m/s met whole again the sleeper it had just cut through**, and was thrown up by it.
3. **Fault, small: a wheelset whose left wheel met nothing for a step stood still**, for its right wheel's creep and for all that goes by how far it rolled.

The couplers, buffers and stops, the brakes of trains, trucks, cars and trailers, the wheelsets and their switches, crossings, flats, joints, welds and hot boxes, the springs and the steering, the tyres' rows, the belts and the link chain agree with their sources and give back what they take.

### kn-couple-terrain

Read whole by the person session, but for the soft wheel and the shoe (decision 1596).

1. **Fault: a tilted blade, bucket or tine cut the ground level** at the height of its middle, so a grader could cut no slope; and a blade with only a corner in the ground met nothing.
2. **Fault: a mudflow or an avalanche went through a wall thinner than 250 mm** and never pushed it. What stood turned from the map's axes was pushed on up to twice its front, and what lay down was lifted as though it stood.
3. **Fault: rain filled a clay bank a third too slowly**, for the water under its curved table was counted as though it stood level.

## What went back

A fault that the first reading missed sends that reader's group back. The main build's two groups with these crates in them were read again whole by session 5: kn-aero-surface, kn-aero-rotor, kn-net-fluid; kn-body, kn-articulation, kn-couple-impact and kn-couple-damage. Ten faults, in four of the seven (decision 1515).

The ninth round of session 5's small crates, which kn-constraint and kn-physics were in, went back too. kn-guard, kn-look-check and the labs are read (decision 1578); kn-libm, mostly this second reader's own, waits for another.

### kn-body, kn-couple-impact, kn-couple-damage

Nothing in what they compute.

### kn-articulation

1. **Fault: a crane under water was dragged by the speed it had once had.** A machine of more than 512 joints steps its branches side by side, and that way never cleared the joint speeds from which the damping of its links in water is reckoned at a step's start: every later step was damped by
   the first one's. With water on one link in five the two ways of stepping now agree to the bit; they did not in the first step.
2. **Fault: a bushing stiffer about one axis than another made energy.** Its moment was taken as its stiffness times the turn, which is only right where the turn is about one of its axes or the three stiffnesses are equal. An engine mount turned in a cone went between 78 and 112 % of its own energy within a minute; with
   the energy's true slope it keeps it within 0.05 %.

### kn-net-fluid

3. **Fault: a pipe's water that parted left no gap.** Where a surge falls to the vapour's pressure the column comes apart; the head was held there but the gap had no size, so water was made and lost, nothing ran together again and the second blow, which can pass the first, never came. The gap has a volume now: in a 200 m main at 2 m/s it stands for 1.26 s, 0.93 of what the
   reservoir's head takes to turn the column round, and the blow when it shuts is 36 bar after a first of 32.
4. **Fault, small: an iced air line's flow** was solved with a slope that left the ice out: more Newton steps, the same answer.

### kn-aero-surface

5. **Fault: a flap's hinge moment ran on past the stall and jumped at half a turn.** It went by the attached flow's slope at any angle, so a parked aircraft's rudder in a tail wind was thrown from side to side by 3.5 times the wind's pressure as the wind passed from one side of dead astern to the other. It is a stalled plate's past the stall and a nose flap's from behind.
6. **Fault, small: how much of each panel the wind reaches was blended wrongly** between the 26 directions it is worked out for: straight along a face's diagonal, one of the 26, only 57 % of the answer was that direction's own. It is exact on all of them now, and quicker.

### kn-aero-rotor

7. **Fault: a hovering helicopter was jolted when its drift turned round.** The unevenness of the inflow over the disc is kept along the wind and across it, and was not turned when the wind was: a centimetre a second one way and then the other moved a stiff rotor's hub moment from 4.6 to 8.1 kN m in one step.
8. **Fault: a blade broken off a hinge out from the shaft** was a rod from the shaft in one place and from its hinge in another: the pull that shakes the hub was a sixth too small at a twentieth of the radius out, and what the stub kept too large.
9. **Fault: a broken blade went on swinging whole on its drag hinge**, and a blade that was gone still pulled.
10. **Fault, small: the leaf that carries the rotor lost the piece's inertia about its hinge**, not about the shaft.
