# How aephysics is built

aephysics is Box3D's design written in Aether: the same data layout, the
same step, the same solver, checked against Box3D's own tests and timed
against Box3D on the same machine. This document is the map: the modules
and what each ports, how a step runs, how the data is laid out, how the
work goes over threads and SIMD lanes, and why the results are the same
everywhere. The [guide](guide.md) is the user's view;
[testing.md](testing.md) says how all of it is checked.

## Why an implementation and not a binding

An Aether program could call Box3D through externs. The engine is written
in Aether instead so that Aether's programs, and the people and agents who
write them, can read, test and change the physics in the language, and so
that the library stands alone (`ae build --emit=lib`). Box3D and Jolt are
fetched unmodified beside it as the baseline: the engine is right when it
agrees with Box3D's tests and fast when it keeps up with Box3D's
benchmarks. Which design to follow was itself decided by measurement: on
identical scenes Box3D's solver was both stiffer and faster than Jolt's
([the bake-off](../bench/RESULTS.md#the-bake-off)).

## The modules

Aether modules cannot import each other in a cycle, and Box3D's world is
one mutually recursive body of C (body.c, contact.c, joint.c, island.c,
solver_set.c, constraint_graph.c, sensor.c and half of physics_world.c call
each other). So the geometry and the solvers are modules of their own, and
the world's bookkeeping is one module, `dynamics`. From the bottom up:

| layer | module | ports | holds |
|---|---|---|---|
| foundation | `math` | math_functions | vectors, quaternions, transforms, 3x3 matrices, boxes, the deterministic atan2/cos/sin, single-precision twins (`Vec3f`, `Quatf`, `Matrix3f`) |
| | `basics` | core.c, bitset, id_pool, table, container, arena | bit sets, id pools, hash sets, arrays, the stack and arena allocators, the host's hooks, the content hash, the name cache, the SIMD width |
| | `native` | (C) | the one C file: a worker index per thread, atomics on an int in place, a semaphore, the processor count |
| | `parallel` | scheduler.c, parallel_for.c | worker threads made once that wait on a semaphore, tasks claimed by compare-and-swap, ranges in blocks |
| geometry | `dynamic_tree` | dynamic_tree.c | the bounding volume hierarchy: SAH insertion, rotations, refit, rebuild, box, ray and swept queries, save and load |
| | `hull` | hull.c, quickhull | quickhull with face merging, the half-edge hull, its mass, box/cylinder/cone/rock hulls, single-precision rows for the wide SAT |
| | `distance` | distance.c | GJK with its simplex cache, the shape cast, the time of impact |
| | `sat` | convex_manifold_wide.inl | the separating axis test between hulls, eight lanes wide |
| | `manifold` | manifold.c, convex_manifold.c | contact manifolds for every convex pairing: clipping, feature ids, reduction to four points |
| | `triangle_manifold` | triangle_manifold.c | one mesh triangle against a convex shape |
| | `mesh`, `height_field` | mesh.c, height_field.c | triangle meshes under a BVH, height fields on a grid, their queries |
| | `sphere`, `capsule`, `compound` | sphere.c, capsule.c, compound.c | the primitives' mass, bounds and casts; the baked compound under a static tree |
| | `shape` | shape.c (geometry half) | any shape kind under a transform: bounds, mass, casts, overlap, filters |
| | `material`, `files`, `mover` | material.h, file I/O, mover.c | surface materials; trees and height fields on disk; the character mover's plane solver |
| collision | `broad_phase` | broad_phase.c | a tree per body type and one for aggregates' members, the moved proxies, pair finding against the pair set; aggregates (PhysX's PxAggregate): one box a group, member pairs kept per pair of aggregates |
| | `mesh_contact` | mesh_contact.c | a convex shape against a mesh: the triangle cache and its proven empty room (#388; kept in the world for a fixed, unrotated mesh, #406; in a moving mesh's own frame, #407), the ghost-collision rules, clusters; a contact whose refreshed cache holds no triangle skips the rest (#400); a field mesh against a surface's triangles, PhysX's sdfMeshCollision (#415) |
| | `mesh_seam` | (PhysX cooking's active edges, across meshes) | seams between static meshes and height fields: each surface's border edges, matched against the others' through a dynamic tree, flagged flat or concave as one mesh's inner edges would be (#412); the world rematches only when its static surfaces change |
| | `articulation` | (PhysX's reduced-coordinate articulations; Featherstone) | trees of links in joint coordinates: the articulated-body algorithm, the explicit midpoint and implicit steps, a link's impulse response, joint limits, drives, friction and armature, mimic joints (deferred joint impulses), inverse dynamics (RNEA, CRBA, Jacobians) |
| world | `dynamics` | body.c, shape.c, contact.c, joint.c, island.c, solver_set.c, constraint_graph.c, sensor.c, world.c | worlds, bodies, shapes, contacts, joints, islands, solver sets, the constraint graph, sensors, events |
| solving | `contact_solver` | contact_solver.c (scalar) | contact constraints one at a time: meshes and the overflow colour |
| | `contact_solver_wide` | contact_solver.c (SIMD) | a colour's convex contacts eight at a time |
| | `joint_solver` | joint.c and the nine joint files | each joint kind's prepare, warm start, solve and accessors |
| | `solver` | solver.c | the Soft Step stages over as many workers as the step's work pays for (#403), each stage timed into the profile (#404); small islands solved whole on one task each, through every sub-step (#410); the continuous sweeps, a fast shape's own part taken once for every surface (#406) |
| face | `physics_world` | physics_world.c | the step, settings, events, queries, explosions, counters, drawing |
| | `character` | (PhysX's PxCapsuleController) | a character's move over the world's queries: planes from `collide_mover`, a sweep only where a plane may be met, the climb only when stopped (#506) |
| | `cloth` | (PhysX's PxDeformableSurface, which needs a GPU; Baraff and Witkin 1998) | sheets of particles in implicit sub-steps: folds by a constant matrix factored once, edges and touches together by a factorization each sub-step, then what is left of the touches one by one; its own layers found by a box tree and held in the same sums, by conjugate gradients on that factorization; a large one shared by the world's workers, by subtrees of the factorization and parts of the box tree; bodies pushed by a force for the world's next step (#508) |
| | `soft`, `cells` | (PhysX's PxDeformableVolume, which needs a GPU; Wilson et al. 1973, Müller et al. 2016) | solids of cube cells: a cell's stiffness with its bending modes, the turn it is strained from, and the strain it keeps once its stress has passed a limit; a solid is a cloth whose cells weigh and hold and whose skin only touches, and the bodies on it are solved for with it, with all the solids they touch: each reduces itself to what it holds them by, which adds up; a finer mesh to draw is bound to the cells and carried by them (#515); solids that meet each other are joined by springs between their skins, a vertex at a face or an outer edge across one (#531), of one solid too where it is folded (#533), whose forces are found by conjugate gradients over each one's own factors, with the bodies on them in every round (#527); a cloth at a solid is one more of them, its rounds eased by its own factor with the solids as springs in it (Woodbury 1950), as it gives a thousand times what they do (#535); a seam is one that holds every way and is not let go (#536); cloths that hold each other are factored as one matrix with their contacts in it, and which contacts press is found by Newton's method with an exact line search, those near found in a tree over each mesh at rest whose boxes are fitted anew (#537) |
| | `grains` | (PhysX's granular particles, PxPBDParticleSystem, which needs a GPU) | balls of one size in contact by the solver's soft steps, with friction and rolling held back by a lever; sorted by place into blocks of 4 x 4 x 4 cells, solved in eight turns by whether a block's places are odd, so no two workers have one grain and the bits do not depend on their number; blocks sleep; in a world, a grain is held to the planes of the shapes near it, found again once it has gone half a radius by them, and what it gives a body is a force in the world's next step, as a cloth's (#551). A liquid is another kind of them: its pressure is that of the points of a grid, a spacing and a half apart, that each drop shares its volume out to by quadratic B-splines; no point may hold more than its cell does, one soft constraint each, solved in turn with its pressure kept from step to step, where PhysX puts places right by a sum over each drop's neighbours, which bears a load as a solid does (#553). What stands still takes up its share of the points. Beside something thinner than a point's reach, 1.5 cells, the room about the point falls in two: which cells are on which side is worked out once for each block, and once a step the side with no drops counts as taken and bodies on it are left out, or a tank's water would make room for the air behind its walls (#598). A body that moves is points with a volume each, so it gets the weight of what it displaces whatever its shape. How fast a point fills is judged as from the liquid that goes by, or the grid would hold back what flows through it, the finer the drops the more. The grid is too coarse to see how drops lie in a cell, so those that nearly touch are held apart, and moved apart where they are sheared. Only blocks of the grid near drops are there, solved in the same eight turns. A body that moves is in many of them, so in each turn every block pushes a copy of its own, with its share of the mass, and the copies are added up in order after (mass splitting, Tonge et al. 2012): one worker or eight, the bits are the same (#561). Grains stepped with it share their volume out to the same points, each with its own weight, and are held back at them by the law of a ball in a flow; what they do to each other their bed solves after, in the same sub-step (#552). Its surface tension is a stress along the surface at the points, from the slope of how full they are, and reaches the drops by the slopes of their shares, so no momentum is lost by it; the slope and the stress are each spread over the points beside, or the drops are driven round for good (#552) |
| | `volume` | | how much of space a shape takes up: of the cells of a small grid, by rays through their middles for a solid and by the nearest triangle for a surface, and where each cuts the lines between them, or as points with a volume each for what moves; a liquid's pressure is by it (#553) |
| | `surface` | (Yu and Turk 2013; surface nets, Gibson 1998) | a liquid's surface as a closed mesh: each drop a kernel stretched as its neighbours lie, by the inverse of their covariance with no eigenvectors found; summed over blocks of 8 x 8 x 8 cells near drops, each block by one worker from its drops in one order, so blocks agree on the points they share; a vertex in each cell it goes through, moved onto it along the slope (#556) |
| | `fronts`, `fronts_wide` | (Duff and Reid 1983) | a sparse symmetric matrix of 3 x 3 blocks factored and solved by dense fronts; the dense part four doubles at a time, built plain and for AVX2 with the same bits |
| tools | `debug_draw` | debug_draw | the host's drawing callbacks and colours |
| | `snapshot` | world_snapshot.c | a world as bytes and back |
| | `recording` | recording.c, recording_replay.c | every call recorded, and a player that replays and seeks |
| | `human` | shared/human.c | the ragdoll |
| vehicles | `tyre` | (Pacejka, Tyre and Vehicle Dynamics; PAC2002) | tyre forces and aligning moment from slip and load behind a model interface; the Magic Formula |
| | `vehicle` | (Jolt's VehicleConstraint) | wheels found by rays, suspension, anti-roll bars, tyres, engine, clutch, gearbox, open or limited-slip differential, brakes, aero, as a custom joint, on a body or an articulation link |

The naming follows Box3D: where a function is the same thing it has
Box3D's name without the prefix, in snake case, so a reader can hold a
Box3D source file next to its port.

## The data

**Worlds and ids.** Worlds live in a fixed table of 128. Every object is
reached through an id that carries its slot and the slot's generation, so
an id kept past its object's life fails validation instead of reaching the
next occupant.

**Solver sets.** A body's simulation state lives in one of the world's
solver sets: the static set, the disabled set, the awake set, or one set
per sleeping island. The awake set is the only one a step touches; it holds
each body's `BodySim` (transform, centre, mass, forces) and `BodyState`
(the velocities and deltas the solver reads and writes, kept small and
dense). Sleeping and waking move whole islands between sets.

**Islands.** Touching contacts and joints link bodies into islands, merged
as links appear and split by union-find when they go. An island that has
rested long enough goes to sleep as a unit.

**The constraint graph.** Awake contacts and joints are coloured so that
no two constraints of a colour share a dynamic body: 24 colours, the
first 20 for pairs of dynamic bodies, pairs with a static body taken from
the back, and an overflow colour for what does not fit. Within a colour
every constraint can be solved at the same time, which is what makes both
the lanes and the threads safe, and the result independent of their
number.

**Contacts.** A contact keeps its manifold (up to four points with their
impulses for warm starting), its bodies' sim indices (refreshed whenever a
sim moves, so the collide pass never walks from shape to body to set), and
its shapes' fat boxes in a dense array by shape id.

## A step

`physics_world.step(world, dt, sub_steps)` runs Box3D's step:

1. **Pairs.** The broad phase walks the proxies that moved since the last
   step through the trees (one per body type), checks candidate pairs
   against the pair set in batches with their slots prefetched, and new
   pairs become contacts. Aggregates are tested as one box each, and
   their members only where those boxes overlap something: only the
   members that moved, and only pairs that are new or were reset are
   passed to the pair set. The walks and the aggregates' tests are one
   list, spread over the workers when it is long enough. The trees are
   refitted every step something moved in them, and rebuilt over six of
   those, a share of the sorting each beside the contacts, so that no one
   step pays for it (`dynamic_tree.tree_renew`). A tree of fewer than 256
   shapes is rebuilt whole in the sixth, and one whose order broke, because
   a shape came or was put elsewhere, at once.
2. **Collide.** The narrow phase computes every awake contact's manifold
   in parallel: convex pairs through `manifold` and `sat`, meshes and
   height fields through `mesh_contact`, compounds child by child. Contacts
   that begin or stop touching are flagged per worker and applied after,
   in contact order.
3. **Solve.** The Soft Step: the joints and contacts are prepared (anchors,
   effective masses, softness); then for each sub-step the velocities are
   integrated (gravity, damping, the gyroscopic torque), the constraints
   warm started and solved with a soft bias, the positions integrated, and
   the constraints relaxed without bias. Restitution runs after the
   sub-steps, and the impulses are stored for the next step's warm start.
4. **Finalize.** Bodies get their new transforms, sleep velocities and move
   events; fast bodies are swept for continuous collision, bullets against
   dynamic bodies too; the trees are refit, joint and hit events gathered,
   sensors updated, and resting islands put to sleep.

Within the solve, joints come before contacts in each colour and the
overflow colour comes first. The wide stages take a colour's convex
contacts eight at a time; mesh contacts and the overflow are solved by the
scalar `contact_solver`. Each of its points needs the speeds the last one left,
so lanes do not help it and the work a point takes is what counts: the normal
is turned back into both bodies once a manifold, where turning the levers would
be twice a point, and the warm start gives a body the sum of its pushes once.

An articulation in a world steps inside the sub-steps: its velocities
after the bodies' velocities are integrated, its poses after theirs, and
its links' bodies written from it. Contacts that touch a link go to the
overflow colour and are moved to its tail, so the plain passes run over
the same contacts as before; the tail is solved against each link's 6x6
response in the tree, from the tree's Omegas taken once per pose
(`articulation.link_omegas`, in places `place_link_omegas` gives each tree
for the step). The trees of one island and the contacts on their links are
a group (`plan_trees`), and the groups are the blocks of stages of their
own, taken by any worker (#478): no two islands move one body, and a group
keeps the overflow's order, so the bits do not depend on the workers. The
joints on links stay with the main thread. A
contact's impulse is gathered up its link's path and every tree touched
is flushed once at the end of each pass (#271, PhysX's deferred
impulses); a joint's goes into the tree at once.
Joints on links go to the overflow too, where they stay in place; its
serial passes send each to its kind's articulated solve, the kind's own
blocks against the sides' responses. When both sides are links of one
tree (self-collision, a loop), each side also carries the other's cross
response, so every impulse moves both, and their responses are taken
again after the sub-step's positions, before the relax pass: a joint's at
once, a contact's when it is about to push (`take_fresh`, #324), since most
contacts of a figure with itself are of links side by side that only stay
near. A contact that holds no impulse and whose points stay open
(`stays_unloaded`) is left after its velocities are read, and passes the
tree nothing. Their
contact rows carry PhysX's link force mixing, and each step
starts with every link held to the world's speeds and given its body's
damping, as forces in the tree's articulated-body pass. A tree's joint
rows (limits, drives, friction) are solved after its contacts in each
pass, in joint space: a joint impulse enters the articulated-body
algorithm's backward pass at the joint, so it moves the tree and leaves
its momentum. A pass is one depth-first sweep, exact Gauss-Seidel, on
responses taken down the tree from each parent's in O(n).

A tree is one island (#269). Nothing in the constraint graph joins its
links, so `add_articulation` merges their bodies' islands and the island
split unions each link body with its tree's root body. The island sleeps
as any other, when its slowest link has been under its threshold for the
time to sleep; the tree's rates are zeroed as it falls asleep, and the
solver's articulation passes skip a tree whose root body is not awake. An
articulation's setters cannot see the world, so a change through one sets
a wake request that the step reads at its start (PhysX's autowake), and
the step clears what its own passes set at its end.

An articulation's state is its struct and its arrays (links, drag, rows
and sweep) as bytes, pointers cleared (#270). A snapshot keeps each
tree's slot, its links' body ids and that state; a load makes trees the
world owns (`WorldArticulation.owned`), and a restore in place refills the
articulations the world held. A recording keeps add, remove,
self-collision and wake as calls, and the state of a tree the host
changed between steps (compared against the copy the last step left)
before the step's own record.

## Precision

Positions are double: a body's transform and centre of mass, the geometry,
and every query, so a world far from the origin behaves as one at it.
Box3D keeps double positions only in its large-world build.

Box3D's single precision is kept wherever its speed comes from the bytes
moved: the solver's body states (velocities and the step's deltas, one
cache line a body), a body's inertias, forces and dampings, the stored
manifolds and the contacts' cached values, the wide contact records, the
broad-phase tree's boxes (rounded outward from the doubles, as Box3D's
large-world build rounds them), and the hulls' rows for the separating
axis test. The narrow phase computes in double and narrows once as it
stores; the scalar solvers widen to double for their arithmetic.

## SIMD

Aether has SIMD types of its own (`f32x4`, `f32x8`, std.lanes), so the wide
paths are Aether, not C. `contact_solver_wide` keeps a colour's convex
contacts as one single-precision record per eight contacts and solves them
in `f32x8` lanes; the bodies are gathered into lanes and scattered back
through 8x8 register transposes, as Box3D's `b3GatherBodies` and
`b3ScatterBodies` do. `sat` runs Box3D's wide separating axis test, its
support search keeping the vertex index in the low mantissa bits so one
horizontal minimum finds it.

Both modules are imported twice: plain, and with `@target("avx2")`, which
compiles a second copy for AVX2 inside the same program. A world picks its
copy when it is created (`basics.get_simd_width`: 8 where the CPU has AVX2,
4 otherwise, and `basics.set_simd_width` to choose), so one binary runs
eight lanes to a register on AVX2 and two four-lane halves elsewhere. The
two copies give the same bits; `test_determinism` steps every scene at
both widths in one process to hold them to that.

## Threads

`aephysics.parallel` is Box3D's scheduler: worker threads made with the
world, parked on a semaphore between steps, tasks in slots claimed by
compare-and-swap, the calling thread working as worker 0 while it waits.
The narrow phase, the bodies' finalize and the bullets are parallel loops
over blocks; the solver is Box3D's stage machine, where worker 0 publishes
each stage as a sync bit and every worker claims blocks of it. Each worker
writes its own task context (contact flags, joint and hit bits, awake
islands, sensor hits) and the step merges them after, in id order.

Box3D keeps its scratch on each thread's stack. Aether has neither stack
arrays nor thread-local variables, so every module keeps a scratch block
per worker slot instead, chosen by the calling thread's index from
`native`. There are 64 slots, Box3D's own cap on workers; a world's workers
hold the world's, and any other thread claims one the first time it
queries and returns it when it exits. That is what lets queries run from
many threads at once.

## Determinism

A step gives the same bits on every platform, at any worker count and
either SIMD width, because:

- the order of every floating-point sum is fixed: colours are solved in
  order, workers' results are merged in id order, and lane reductions run
  in a fixed order;
- the C compiler never fuses a multiply and an add (`-ffp-contract=off`);
  GCC and Clang do by default wherever the target has FMA, and arm64 parted
  from Linux on the first step until the flag was set;
- the trigonometry is the engine's own (Box3D's approximations), and the
  square root is std.math's, exact at every optimization level (MinGW's
  library square root rounds twice at `-O0`).

`tests/golden/determinism_trace.txt` holds every body's checksum after
every step of five scenes, and CI diffs it on Linux, Linux with AVX2 and
FMA, macOS arm64, and Windows optimized and not.

## Memory

Every block the engine allocates goes through `basics`, which counts it and
hands it to the host's allocator when one is set. A step's temporary memory
comes from the world's stack allocator and each worker's arena, as in
Box3D. `physics_world.get_counters` reports the total; `dump_memory_stats`
breaks it down.

## The C file

`aephysics/native/aephysics_native.c` holds what Aether cannot express:
the thread-local worker index (a native TLS slot on Windows, where MinGW's
emulated TLS costs a call per read), atomics on an int in place, a
semaphore, and the processor count. `aephysics.native` names it with
`@source`, so `ae` builds it into every program that imports the engine.
The contact lanes lived in that file as GCC vector code until Aether had
lanes of its own; nothing else ever did.

## Where it departs from Box3D

The user-visible additions (travel and kinematic speculation, the
kinematic-static softness, elliptical and off-axis cones, hulls that come
to rest on an edge) are in the [guide](guide.md#where-aephysics-goes-past-box3d).
Inside, the differences are of form, not of result:

- A hull shape holds the world's copy of its hull (Box3D's hull database),
  so a caller frees its own at once.
- The name cache gives a second name that collides on Box3D's 32-bit hash
  the next free id, where Box3D shares the first name.
- A host's debug drawable for a shape is released when its geometry
  changes or its world goes, where Box3D keeps a stale one or leaves it to
  the host.
- Bad input is refused and the world left as it was, where Box3D asserts.
- A mesh query has no 256-triangle cap, and since #415 neither has a mesh
  contact (that one changed results; see the guide's past-Box3D list).

## What it is the ground for

aephysics exists for [ae3d](https://github.com/aether-lang-dev/ae3d) and
the games built on it, and above all for active ragdolls: characters that
are simulated bodies driven toward an animation, the line NaturalMotion's
Euphoria made famous in Grand Theft Auto IV and V and Red Dead Redemption.
Euphoria's behaviours are unpublished; the research around them is
public: Reil and Husbands on evolved central pattern generators (2002),
SIMBICON's balance feedback (Yin, Loken and van de Panne, 2007), the
survey by Geijtenbeek and Pronost (2012), and for locomotion, motion
matching (Clavet, 2016) and learned motion matching (Holden et al., 2020).

What an active ragdoll needs from the physics is what Box3D's dynamics
gives: articulated bodies on joints with limits, springs and motors, a
solver that holds a chain of a dozen bodies stable under those motors,
and determinism, so a behaviour's tests can pin outcomes. `aephysics.human`
provides the figure, its pose drive and its anchors (see
[the guide](guide.md#ragdolls)); the behaviours themselves (balance,
protective reflexes, stepping to recover) are ae3d's.
