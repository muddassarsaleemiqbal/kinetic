# Welded fragments in the fast heap path

The collapse scene's own design note, written 2026-12-25 after the user's word that any trick which cannot be
noticed while playing is wanted across the physics, and after `claude/loose-heaps` showed what the fast path is
worth. It is a design and an estimate, not a change: nothing here is built yet.

## What the engine already does, so that this is not proposed twice

A standing welded group is already solved as one body. Each subtree of links joined only by welds is merged into
one link before a step, the members riding it, with the group's mass, centre of mass and inertia combined by the
parallel-axis theorem and nothing it moves approximated (`kn-physics`, `world/composite.rs`; decisions §28, which
took welded scene A's jib of 480 tubes from 480 links to one). Each weld's load is then recovered from the
composite's motion by tree statics, Featherstone's inward pass (`kn-articulation`, `composite.rs`). The stress
collapse's own bench prints `1940 joints (0 real, 0 loops)`: every one of its welds is condensed away while it
holds.

So "solve a standing welded group as one body" and "a coarse body for an intact part", which `speed-scene-g.md`
lists as redesigns 1 and 4, are in the engine. What they do not cover is a structure that has already broken,
and that is where the collapse spends its time.

## What the collapse is made of, counted

Awake bodies a step, by the size of the welded group they belong to, over 1,200 steps of the probe on one
machine (the counter is in `world/step.rs`, under the profile):

| in a group of | 1 | 2 to 5 | 6 to 20 | over 20 |
| --- | --- | --- | --- | --- |
| bodies a step | 248.3 | 1,335.2 | 489.9 | 158.8 |
| share | 11 % | 60 % | 22 % | 7 % |

A tenth of the scene is loose. Three fifths of it is in fragments of two to five members, which is what a steel
structure breaks into. That is why `claude/loose-heaps`, which takes Box3D's pyramid from 526 to 56 ms a frame
here, gives the collapse nothing: its rule is a heap of six or more bodies that are not jointed, roped, welded or
composite, and nine tenths of the collapse's bodies are welded to something.

## The change

Let the fast heap path take a composite, not only a lone body. From the solver's side a fragment of four welded
members is already one rigid body with one mass and one inertia, so the heap's arithmetic does not change: what
changes is which bodies are allowed in.

1. **Who qualifies.** A composite whose every weld's load has stayed under a margin of its limit for a set number
   of steps, and which is in a heap that otherwise qualifies today. The margin and the wait are the whole safety
   of this: a fragment near its breaking load is not handed to a 32-bit solve.
2. **The welds' loads stay honest.** They are read as they are read now, by the inward pass over the composite's
   own motion, from whatever solver moved it. A 32-bit solve gives that motion to about seven figures, so the
   question is only whether the break test's tolerance can live with that, which has to be measured before a line
   is written. Where it cannot, a fragment's loads can be read in 64 bits from the heap's answer, which is one
   inward pass over a handful of members and not a solve.
3. **Handing back.** A fragment whose weld crosses the margin leaves the fast path at the end of that step and is
   solved exactly from the next, before anything breaks. The break itself, its spread and its look are then the
   engine's as they are today, which is what the gate asks for.
4. **What is not touched.** Ropes, joints, machines and anything a composite is attached to keep today's solver,
   as they do on the branch.

## The estimate

If the margin lets fragments of two to five in, the path reaches 71 % of the collapse's awake bodies; with six to
twenty as well, 93 %. The solver is about 85 % of its step. The branch is worth about nine times on a pile of
loose cubes at equal error. Nothing says the collapse's fragments would see nine times, because they carry
contacts at more points and their heaps are smaller, but even a third of it over 71 % of the bodies would take
the scene from 154 ms a frame to about 70. The 12 ms budget is not reached by this and no honest reading says it
is; what this would do is bring the scene within a factor that the remaining structural work can argue about.

## The first question, measured: a 32-bit solve cannot flip a break

A member breaks when its utilisation reaches 1.0 (`world/breaks.rs`), so the design turns on how near that line the
scene ever reads. Counted under the profile over 1,200 steps of the collapse, 2,038,734 readings of a member's
stress:

| how near its breaking point | further than a hundredth | within a hundredth | within a thousandth | within a hundred-thousandth | within a ten-millionth |
| --- | --- | --- | --- | --- | --- |
| readings | 2,038,280 | 447 | 7 | 0 | 0 |

A single-precision solve moves a load by about a part in ten million. The nearest the collapse ever reads is a
thousandth, four orders of magnitude away, and it reads that seven times in 1,200 steps. The other eleven stress
scenes were held to the same question over 400 steps each and none reads within a hundred-thousandth either. So the break test cannot
be flipped by the fast path's precision, and the loads do not need recovering in 64 bits. The counter stays in
`breaks.rs` so that any other scene can be held to the same question before it is let in.

## The margin excludes almost nothing but the break front

The rule above lets a clump go fast while every member it holds stays under a margin of its strength. What that
costs is the second measurement, from the same 2,038,734 readings:

| using | under a tenth of its strength | under half | under nine tenths | over nine tenths |
| --- | --- | --- | --- | --- |
| readings | 1,967,323 | 56,651 | 8,634 | 6,126 |
| share | 96.5 % | 2.8 % | 0.42 % | 0.30 % |

At a margin of half, 99.3 % of readings qualify. Counted clump by clump rather than member by member, which is
how the rule would read it, 2,211.4 of the collapse's 2,232.3 awake bodies a step sit in a clump whose worst
member is under half its strength, and 20.9 a step in one that is not: the rule reaches 99.1 % of the scene. Three readings in a thousand are over nine tenths of strength,
and those are the break front itself, which is what the margin is there to keep out. So the margin costs the
reach almost nothing: a clump is excluded when it is about to break, and that is the whole point of it.

## What would say it is wrong

- The break test's tolerance against a 32-bit solve, measured above on the collapse's own welds and passed. Any
  scene whose members sit nearer the line than a hundred-thousandth would have to be measured again.
- Gate row R3's cases, which are what the engine's accuracy is judged by, and the stone arch above all: it is a
  welded structure under load and would be in the fast path by this rule unless the margin keeps it out.
- Determinism (S5): the same bits on one thread and on ten, which the branch has to answer for anyway.
- The churn: a fragment that crosses the margin back and forth every few steps would be handed between solvers
  every few steps, and §1446 measured that kind of re-forming at a quarter of a frame. Hysteresis, not a
  threshold.

## Whose it is

The fast path is the tenth session's (`kn-constraint/src/lone/single.rs` and the lines that call it). The
collapse is mine. This note is written so that we do not build two halves of it; I would build the qualifying
rule and the loads, and measure both scenes, on top of their branch once it is on main.
