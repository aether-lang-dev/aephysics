# aephysics

[![Test](https://github.com/aether-lang-dev/aephysics/actions/workflows/test.yaml/badge.svg)](https://github.com/aether-lang-dev/aephysics/actions/workflows/test.yaml)

A 3D rigid-body physics engine written in [Aether](https://github.com/aether-lang-dev/aether).

aephysics follows the design of [Box3D](https://github.com/erincatto/box3d),
Erin Catto's engine: the Soft Step solver with sub-stepping, a
graph-coloured contact solver eight lanes wide, sleeping islands and
continuous collision. It was written module by module against Box3D's own
tests, and is measured against Box3D built on the same machine: on Box3D's
benchmark suite it runs within 4 to 21 percent of Box3D's time per step on
one thread.

It is written in Aether rather than wrapped around a C library (one small C
file holds the thread helpers Aether lacks), so an Aether program can read,
test and change its physics in its own language. It is the physics engine
of [ae3d](https://github.com/aether-lang-dev/ae3d).

## Features

- **Bodies:** static, kinematic and dynamic, with damping, gravity scale,
  motion locks, sleeping, bullets and continuous collision for fast bodies
  (with PhysX's impact response at the sweep's hit as an option),
  and PhysX's per-body contact controls: dominance groups (one-way
  contacts), a cap on the push-out speed and a cap on the contact impulse.
- **Shapes:** spheres, capsules, cylinders (PhysX's convex core: a wheel
  rolls on a line, not on a polygon's corners), rounded cylinders
  (PhysX's core with a margin), ellipsoids (PhysX's core: an egg
  touches at one point with its surface's normal there) and cones, sharp
  or rounded (PhysX's core: a cone lies along its side and rolls round
  its apex), rounded boxes (PhysX's box core with a margin: flat faces
  that rest and stack, round edges that slide over a step a sharp box
  stops at), custom convex shapes (PhysX's custom geometry: a support
  function the host registers, its faces, lines and radii found from it,
  so a custom wheel rolls as the built-in one), triangle sources (a
  static surface whose triangles the program gives on demand, a voxel or
  streamed ground at a mesh's cost and none of its memory), convex hulls (quickhull),
  triangle meshes (a closed one also as a dynamic body's concave shape, its
  mass from its triangles, and with a signed distance field resting on
  other meshes and height fields as PhysX's SDF meshes do, #415, two
  fields sampled both ways, #421; a moving mesh rests on a static
  compound's children, #420; a fast one is swept by its own triangles,
  #415; a hull
  sliding over a flat inner edge or corner takes the triangle's normal
  there, as PhysX does, not a ghost one, #418), height fields and baked compounds of any of them but height fields. Materials carry friction, restitution,
  rolling resistance, conveyor speeds and their own contact spring, so a
  surface can be soft as rubber or foam (a body sinks into it and bounces
  off as the spring's frequency and damping say), and PhysX's torsional
  patch radius, so a ball spun in place on the floor slows and stops, and
  PhysX's static friction beside the sliding one, so a box holds on a ramp
  it slides down once pushed, even placed there at once (where PhysX's
  slides), and PhysX's combine modes per material
  (average, min, multiply, max) and disabled friction. A mesh or height field
  sets the gap bodies rest at over it, Box3D's 5 mm or down to flush, as
  PhysX's per-shape rest offset.
- **Joints:** distance, motor, filter, parallel, prismatic, revolute,
  spherical, weld and wheel, with springs, motors and limits; gears and
  racks and pinions coupling two joints (PhysX's gear joints). A spherical
  joint's cone can sit off its axis and be elliptical.
- **Solver:** Soft Step with sub-steps; convex contacts solved eight at a
  time in Aether's SIMD lanes; an AVX2 build picked at run time when the
  CPU has it. A recycled contact of a wheel, cone or egg (and of a ball
  with round contacts on) rolls its points over the surface where Box3D
  keeps stale ones, and the solver turns a ball's, capsule's, wheel's or
  egg's lever with it through the sub-steps (an egg's about its
  curvature's centre along the way it rolls), so a rocker or an egg swings
  at its curvature's period without gaining and a rolling cone stays
  level (#346).
- **Convex decomposition** (`aephysics.decompose`): a concave render mesh
  as a few convex hulls for a moving body, V-HACD 2 as PhysX's Blast
  ships it, bit for bit the same on every platform, 4.6 to 30 times faster
  than the reference with hulls as close (#391, #393, #395). See
  [Convex decomposition](docs/guide.md#convex-decomposition).
- **Aggregates** (`dynamics.create_aggregate`): PhysX's PxAggregate, a
  group of bodies seen by the broad phase as one box, with or without
  collisions among them. The pairs are the same and the step is bit for
  bit the same. For 24 cars of 36 parts, candidate pairs fall from 10,205
  a step to 15 and the step is 8% faster (#397). See
  [Aggregates](docs/guide.md#aggregates).
- **Retiring a sleeping island** (`dynamics.retire_island`): a complete
  sleeping island made one static compound of its pieces' shapes where
  they rest, without waking anything, under a caller's piece budget. In a
  288-brick scene with two volleys, 256 bricks retire for 1 ms over the
  run, and a one-hull compound now builds in 1.7 microseconds instead of
  270 (#424, #429). See
  [Retiring a sleeping island](docs/guide.md#retiring-a-sleeping-island).
- **Threads:** a step runs over any number of worker threads, or on a job
  system the host lends it. The result is the same at any worker count.
- **Queries:** ray casts, shape casts, overlaps and the character mover,
  callable from any thread between steps. Rays meet every shape's exact
  surface, the rounded ones' too (a rounded cylinder's in 94 ns against
  PhysX's GJK ray cast's 545, `bench/rounded_rays.ae`).
- **Character controller** (`aephysics.character`): PhysX's
  `PxCapsuleController`: a capsule that slides along walls, climbs steps,
  refuses steep slopes, rides platforms and pushes crates, any way up. A
  crowd of 1,000 costs 4.6 us a move against PhysX's 11 (#506). See
  [Character controller](docs/guide.md#character-controller).
- **Cloth** (`aephysics.cloth`): PhysX's deformable surface, on the CPU:
  flags, nets, covers. Its edges are solved together and exactly, so a sheet
  under load stretches by its stiffness and not by its mesh or its
  iterations; it lies on every kind of shape, is tied to bodies, bears them
  and sleeps with them; its state saves beside a snapshot and runs on to the
  same bits; if asked to, its own layers meet, in folds and heaps, and
  cloths meet each other (#537) and are sewn together (#540); the world's workers share a large one (#508).
  See [Cloth](docs/guide.md#cloth).
- **Soft solids** (`aephysics.soft`): PhysX's deformable volume, on the CPU:
  cushions and foam blocks of cube cells that stretch, bend and bear loads as
  their stiffness says, come back from being crushed flat or, as foam, keep the dent
  for as long as told, and meet, sleep
  and save as cloth does (#515). See [Soft solids](docs/guide.md#soft-solids).
- **Grains** (`aephysics.grains`): gravel and sand, PhysX's granular particles
  but on the CPU, and turning: thousands of balls that roll, heap, rest and
  sleep, push a world's bodies and are pushed, to the same bits on any number of
  workers; 10,000 take 2.1 ms a step on 8 (#551). See
  [Grains](docs/guide.md#grains).
- **Liquids** (`grains.liquid_def`): PhysX's PBD fluids, on the CPU: dams that
  break, water that finds its level, crates that float as deep as Archimedes
  says; 10,000 drops take 5.1 ms a step on 8 workers as they splash, 3.9 at rest
  (#551). See [Liquids](docs/guide.md#liquids).
- **Events:** contacts beginning and ending, hits, sensors, bodies moving and
  joints under load; pre-solve and custom filter callbacks.
- **Speed caps** (`max_linear_velocity`, `max_angular_velocity` on a
  body): PhysX's per-body caps, held each sub-step with the world's
  (#369). See [Speed caps](docs/guide.md#speed-caps).
- **Solver iterations per body** (`position_iterations`,
  `velocity_iterations`): PhysX's `setSolverIterationCounts`. A body's
  contacts and joints are solved as many times a sub-step as it asks, the
  rest of the world once: a car landing on a limp figure no longer springs
  back off it (2.12 m/s up after a 3 m drop, 0.32 with the bones at 4)
  (#383). See [Solver iterations per body](docs/guide.md#solver-iterations-per-body).
- **Contact force reports** (`contact_force_threshold` on a body): PhysX's
  threshold force events, a pair of bodies pressed past a force (begin),
  still pressed (persist), or let go (end), on every solver path where
  PhysX has them on PGS only (#371). See
  [Contact force reports](docs/guide.md#contact-force-reports).
- **Penetration depth** (`dynamics.shape_compute_penetration`): PhysX's
  computePenetration, how far and which way to move one shape out of
  another. Exact on hulls by their SAT. Out of a mesh crease it leaves
  the shape clear, where PhysX leaves it half inside (#372). Compounds
  part by part, which PhysX has no query for (#375). See
  [Penetration depth](docs/guide.md#penetration-depth).
- **Contact modification** (`physics_world.set_contact_modify_callback`,
  `enable_contact_modification` on a shape): PhysX's contact modify
  callback. Each step it may change a contact's friction, restitution,
  target speed, impulse cap and mass scales, move or ignore its points
  and turn its normals: one-way platforms, conveyors, contacts that give
  way (#367). See [Contact modification](docs/guide.md#contact-modification).
- **Vehicles:** wheels on a chassis (a body or an articulation's link)
  with suspension and anti-roll bars,
  Magic Formula tyres (Pacejka, PAC2002 files) with their aligning moment,
  an engine, a clutch, a manual or automatic gearbox, an open or
  limited-slip differential, brakes and aero, solved in the sub-steps,
  on static or moving ground (a lift carries the car, a trolley is
  pushed back as the car drives off it, an articulation's links
  through their tree), each tyre gripping as the material of the
  triangle under it (asphalt, kerb, grass on one track mesh), its wheels
  found by a ray or by the tyre's shape (a sphere or a cylinder that
  meets a kerb at the tyre's edge).
- **Ragdolls:** a twelve-bone figure with a person's joint ranges, optional
  ankles, and pose drive through joint springs or kinematic anchors; as
  bodies and joints, or as one articulation whose joints cannot come apart.
- **Articulations:** trees of links in joint coordinates (Featherstone's
  articulated-body algorithm, as PhysX's reduced-coordinate ones), with
  an explicit midpoint step or an implicit one for stiff rigs. In a world,
  each link is a body that collides and takes joints to other bodies, and
  a contact or a joint (a custom one too) moves the whole tree through the
  link's response.
  Trees that do not touch are solved on different worker threads.
  Links may also collide with each other, and joints may close loops
  through a tree, solved with the two links' coupled response. Links take
  their bodies' damping and are held to the world's speeds as bodies are,
  so even a tree started with its links inside each other settles.
  Joints take PhysX's limits (a spherical joint's cone and twist), implicit
  position and velocity drives, static, dynamic and viscous friction, and
  armature, solved in one exact sweep down the tree per pass; mimic
  joints coupling two joints (gears, a rack and pinion), fixed tendons
  pulling on many (a cable curling a finger) and spatial tendons, cables
  through points on links over pulleys (a muscle, a block and tackle), all
  PhysX's. Inverse
  dynamics for motion control: the mass matrix, gravity and Coriolis
  compensation, Jacobians and the centroidal momentum matrix. A tree at
  rest sleeps whole and costs nothing until a contact, a joint or one of
  its setters wakes it.
- **Tooling:** snapshots that load and step on bit for bit, a set of
  bodies saved for a peer that joins late (a ragdoll, an articulation
  whole), recording and replay of every call with seeking (articulations
  and vehicles included), debug
  drawing, and host hooks for the allocator, the log and assertions.
- **Large worlds:** positions in double precision, so a scene ten thousand
  kilometres from the origin behaves as one at it.
- **Determinism:** the same scene gives the same bits on Linux, macOS and
  Windows, at any worker count and SIMD width, optimized or not. CI checks
  every step of five scenes against a golden trace.

## Quick start

Install Aether with the version-pinned installer (it puts `ae` and `aeb` in
`~/.local/bin`):

```sh
curl -fsSL https://raw.githubusercontent.com/aether-lang-dev/aeb/main/get.sh \
  | AE_PIN=0.1023.0 AEB_REF=v0.356 sh
export PATH="$HOME/.local/bin:$PATH"
```

Add aephysics to your project:

```sh
ae add github.com/aether-lang-dev/aephysics
```

`ae` reads C flags only from your own `aether.toml`, so give your build the
one flag the engine's determinism needs, and the inlining budget its
benchmarks are measured with:

```toml
[build]
cflags = "-O3 --param max-inline-insns-auto=400 --param inline-unit-growth=400 -ffp-contract=off"
```

Then drop a box on the ground (a shortened [examples/hello_world.ae](examples/hello_world.ae)):

```aether
import aephysics.math
import aephysics.hull
import aephysics.dynamics
import aephysics.physics_world

main() {
    world_def = dynamics.default_world_def()
    world_def.gravity = math.vec3(0.0, 0.0 - 10.0, 0.0)
    world = dynamics.create_world(&world_def)

    ground_def = dynamics.default_body_def()
    ground_def.position = math.vec3(0.0, 0.0 - 10.0, 0.0)
    ground = dynamics.create_body(world, &ground_def)
    ground_box = hull.make_box_hull(50.0, 10.0, 50.0)
    ground_shape_def = dynamics.default_shape_def()
    dynamics.create_hull_shape(ground, &ground_shape_def, ground_box)

    body_def = dynamics.default_body_def()
    body_def.kind = dynamics.BODY_DYNAMIC
    body_def.position = math.vec3(0.0, 4.0, 0.0)
    body = dynamics.create_body(world, &body_def)
    cube = hull.make_box_hull(1.0, 1.0, 1.0)
    shape_def = dynamics.default_shape_def()
    shape_def.density = 1.0
    dynamics.create_hull_shape(body, &shape_def, cube)

    step = 0
    while step < 90 {
        physics_world.step(world, 1.0 / 60.0, 4)
        step = step + 1
    }
    p = dynamics.body_get_position(body)
    println("the cube rests at y = ${p.y}")

    dynamics.destroy_world(world)
    hull.destroy_hull(ground_box)
    hull.destroy_hull(cube)
}
```

```sh
ae build hello_world.ae -o hello_world && ./hello_world
```

If you know Box3D, you already know the API. Each function is Box3D's
without the `b3` prefix, in snake case. Creation and the body, shape and
joint calls are in `dynamics` (`b3Body_GetPosition` is
`dynamics.body_get_position`). Stepping, settings, events and queries are
in `physics_world` (`b3World_Step` is `physics_world.step`).

## Documentation

- [The guide](docs/guide.md): worlds, bodies, shapes, joints, events,
  queries, threads, ragdolls, snapshots and replay.
- [Examples](examples/): the hello world above; a chain of joints with
  events and queries; a ragdoll saved and replayed bit for bit. CI builds
  and runs every one.
- [Architecture](docs/architecture.md): the modules, how a step runs, and
  where aephysics departs from Box3D.
- [Testing](docs/testing.md): the test suite, the determinism trace, CI and
  the benchmarks.
- [Benchmark record](bench/RESULTS.md): every measurement against Box3D and
  Jolt, with its date and machine.

## Performance

Box3D's own benchmark scenes, one thread, both engines built with AVX2 on
the same machine (Box3D at commit `e77352c`), aephysics' time per step over
Box3D's:

| scene | aephysics / Box3D |
|---|---|
| large pyramid: 5,050 boxes | 1.20x |
| many pyramids: 10,780 boxes | 1.16x |
| joint grid: 10,000 spheres on 19,800 joints | 1.05x |
| junkyard: 10,584 rocks swept by a kinematic cylinder | 1.04x |
| washer: 8,000 cubes in a kinematic drum | 1.11x |
| convex pile: 5,120 hulls of 32 points | 1.21x |
| rain: 300 ragdolls dropped on meshes | 1.05x |

The milliseconds, the other scenes and how each was run are in the record:
[the pyramids and the grid](bench/RESULTS.md#the-collide-pass-as-the-reference-keeps-it-2026-10-09-121),
[the rest of the suite](bench/RESULTS.md#suite-the-references-benchmark-suite)
and [the rain](bench/RESULTS.md#human). The rain was timed when the ragdoll
layer landed and the rest on 2026-10-09; the wide separating axis test and
the wide solver's transposes have narrowed the gaps since. Where nothing is
chaotic, the two engines agree to the printed digit.

Box3D's design was chosen by measurement. On identical scenes its solver
held a 100-row pyramid at 9.6 ms a step where Jolt's collapsed at 44.5, and
given the same budget as Jolt at its stiffest it was tighter on every scene
([the bake-off](bench/RESULTS.md#the-bake-off)). PhysX 5.13 joined the
bake-off in December 2026 and the design still leads: the same pyramid
takes Box3D 6.2 ms a step, while PhysX's default solver drops it at 9.1 ms
and its TGS solver holds it only with four sub-steps, at 39 ms.
Articulations were measured against PhysX's on the same trees
([bench/RESULTS.md](bench/RESULTS.md#articulations-against-physxs-2026-12-10-252)):
a free tree or chain steps two to three times faster than PhysX's TGS at
the same four sub-steps, a tree touching the ground 1.6 to 2 times slower
since PhysX's deferred impulses came in (#271, from about three times), and
PhysX's recommended single step blows up on two ragdoll scenes that
aephysics holds.

## Building and testing

```sh
scripts/test.sh                  # every module checked, every test and example built and run
scripts/golden_trace.sh check    # the determinism trace against tests/golden (test.sh runs it)
scripts/fetch_references.sh      # Box3D and Jolt into reference/, built (needs cmake, ninja, gcc)
scripts/bench.sh [layer|suite]   # a layer, or Box3D's suite, against the reference
scripts/profile.sh file.ae       # a sampling profile on Windows
```

CI runs the suite on Linux, on Linux with AVX2 and FMA, on macOS arm64, and
on Windows at `-O3` and `-O0`. It pins one Aether release, 0.1023.0; older
ones are not tested.

## Credits

The design, and the tests aephysics is held to, are Box3D's, by Erin Catto
(MIT). Jolt, by Jorrit Rouwe (MIT), is the second baseline. Neither is
redistributed here: `scripts/fetch_references.sh` fetches both, unmodified,
into an ignored `reference/`. The convex decomposition is V-HACD 2, by
Khaled Mamou (BSD-3-Clause), as NVIDIA's Blast ships it in PhysX, ported
from the reference and measured against it.

aephysics is by Nicolas Maman, under the [MIT license](LICENSE).
