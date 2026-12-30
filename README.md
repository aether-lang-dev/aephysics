<h1 align="center">aephysics</h1>

<p align="center">
  <b>A deterministic 3D physics engine, written from scratch in <a href="https://github.com/aether-lang-dev/aether">Aether</a>.</b><br>
  Rigid bodies, articulations, vehicles, cloth, soft solids, grains and liquids, in one world, on the CPU.
</p>

<p align="center">
  <a href="https://github.com/aether-lang-dev/aephysics/actions/workflows/test.yaml"><img alt="Tests" src="https://github.com/aether-lang-dev/aephysics/actions/workflows/test.yaml/badge.svg"></a>
  <a href="LICENSE"><img alt="License: MIT" src="https://img.shields.io/badge/license-MIT-blue.svg"></a>
  <img alt="Linux, macOS and Windows" src="https://img.shields.io/badge/platforms-Linux%20%7C%20macOS%20%7C%20Windows-lightgrey.svg">
</p>

<p align="center">
  <img src="docs/images/tower.webp" width="960" alt="A steel ball goes through a round tower of 1,020 bricks, which falls in on itself into a heap">
</p>

<p align="center">
  <sub>1,020 bricks and a steel ball. aephysics drew this too: every pixel is a few of its own ray casts into the
  simulated world, with no graphics library (<a href="tools/picture.ae">tools/picture.ae</a>).</sub>
</p>

<p align="center">
  <a href="#quick-start">Quick start</a> ·
  <a href="#what-it-simulates">Features</a> ·
  <a href="#performance">Performance</a> ·
  <a href="#how-it-is-verified">Verification</a> ·
  <a href="#limits">Limits</a> ·
  <a href="docs/guide.md">Guide</a>
</p>

## Why aephysics

- **The same bits everywhere.** One scene gives one result on Linux, macOS and
  Windows, on x86-64 and arm64, on any number of threads, at either SIMD width,
  optimized or not. CI compares every step of its determinism scenes with a
  golden trace. Lockstep networking, replays and bug reports can rely on it.
- **Close to the state of the art, and measured against it.** The solver follows
  [Box3D](https://github.com/erincatto/box3d), Erin Catto's engine, and takes 1.04
  to 1.21 times its time on its own benchmark scenes. PhysX 5.13 and Jolt are
  timed on the same machine, and the record keeps the rows where they win.
- **More than rigid bodies.** Much of what makes PhysX broad is here, on the CPU:
  reduced-coordinate articulations, tyre-model vehicles, a character controller,
  cloth, soft solids, granular matter and liquids. They push the same bodies.
- **Readable to the bottom.** The engine is Aether source, not a binding: apart
  from one small C file for threads and atomics, you can step into all of it,
  test it and change it.

## Quick start

Install Aether, with the version CI pins:

```sh
curl -fsSL https://raw.githubusercontent.com/aether-lang-dev/aeb/main/get.sh \
  | AE_PIN=0.1043.0 AEB_REF=v0.356 sh
export PATH="$HOME/.local/bin:$PATH"
```

Add aephysics to your project:

```sh
ae add github.com/aether-lang-dev/aephysics
```

and give your own `aether.toml` the C flags it needs. Without
`-ffp-contract=off` it runs, but its results may differ from one machine to
another:

```toml
[build]
cflags = "-O3 -ffp-contract=off"
```

Then drop a box on the ground:

```aether
import aephysics.math
import aephysics.hull
import aephysics.dynamics
import aephysics.physics_world

main() {
    world_def = dynamics.default_world_def()
    world_def.gravity = math.vec3(0.0, 0.0 - 10.0, 0.0)
    world = dynamics.create_world(&world_def)

    // The ground: a static body, its top at y = 0.
    ground_def = dynamics.default_body_def()
    ground_def.position = math.vec3(0.0, 0.0 - 10.0, 0.0)
    ground = dynamics.create_body(world, &ground_def)
    ground_shape = dynamics.default_shape_def()
    slab = hull.make_box_hull(50.0, 10.0, 50.0)
    dynamics.create_hull_shape(ground, &ground_shape, slab)

    // A 2 m cube, let go 4 m up.
    body_def = dynamics.default_body_def()
    body_def.kind = dynamics.BODY_DYNAMIC
    body_def.position = math.vec3(0.0, 4.0, 0.0)
    body = dynamics.create_body(world, &body_def)
    body_shape = dynamics.default_shape_def()
    body_shape.density = 1.0
    cube = hull.make_box_hull(1.0, 1.0, 1.0)
    dynamics.create_hull_shape(body, &body_shape, cube)

    step = 0
    while step < 90 {
        physics_world.step(world, 1.0 / 60.0, 4)   // a 60 Hz step of 4 sub-steps
        step = step + 1
    }
    println("the cube rests at y = ${dynamics.body_get_position(body).y}")

    dynamics.destroy_world(world)
    hull.destroy_hull(slab)
    hull.destroy_hull(cube)
}
```

```sh
ae build hello_world.ae -o hello_world && ./hello_world
```

**Coming from Box3D?** You know the API: drop the `b3` and write it in snake case.
`b3Body_GetPosition` is `dynamics.body_get_position`, and `b3World_Step` is
`physics_world.step`. More programs are in [examples](examples/), and CI builds
and runs each of them.

## What it simulates

<table>
  <tr>
    <td width="50%"><img src="docs/images/water.webp" alt="A block of water collapses, curls over and carries nine crates against a wall"></td>
    <td width="50%"><img src="docs/images/stairs.webp" alt="Forty-two ragdolls fall down a flight of stairs"></td>
  </tr>
  <tr>
    <td align="center"><sub><b>Liquids.</b> A dam of 237,600 drops breaks onto nine crates.</sub></td>
    <td align="center"><sub><b>Ragdolls.</b> 42 figures with a person's joint ranges.</sub></td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/images/gravel.webp" alt="A column of gravel falls to a heap and a steel ball drops into it"></td>
    <td width="50%"><img src="docs/images/cloth.webp" alt="A red sheet falls in folds over a ball and a box"></td>
  </tr>
  <tr>
    <td align="center"><sub><b>Grains.</b> A column of gravel falls to a heap, and a steel ball into it.</sub></td>
    <td align="center"><sub><b>Cloth.</b> A sheet of 8,100 vertices over a ball and a box.</sub></td>
  </tr>
  <tr>
    <td colspan="2"><img src="docs/images/crash.webp" width="960" alt="Eighteen cars pile up against a wall, some riding up over the ones in front"></td>
  </tr>
  <tr>
    <td colspan="2" align="center"><sub><b>Crashes.</b> 18 cars, each one body of 72 pieces, whose contacts are solved side by side on every core.</sub></td>
  </tr>
</table>

| area | what you get |
|---|---|
| **[Bodies](docs/guide.md#bodies)** | static, kinematic and dynamic; sleeping islands; continuous collision; per-body speed caps, iterations, dominance and contact limits; [square hits that stay square](docs/guide.md#a-pairs-pushes-at-once) |
| **[Shapes](docs/guide.md#shapes)** | spheres, capsules, boxes, convex hulls; exact cylinders, cones and ellipsoids that roll as round things do; meshes, also on moving bodies; height fields; compounds; your own convex shapes and triangle sources |
| **[Materials](docs/guide.md#materials-and-filtering)** | static, sliding, rolling and torsional friction; restitution; soft surfaces with their own spring; conveyors; combine modes |
| **[Joints](docs/guide.md#joints)** | distance, revolute, prismatic, spherical, weld, wheel, motor and parallel, with springs, motors and limits; gears, racks and pinions; joints that break |
| **[Articulations](docs/guide.md#articulations)** | trees of links by Featherstone's algorithm, so joints cannot come apart; limits, drives, tendons, mimic joints, loops; inverse dynamics, mass matrix and Jacobians for control |
| **[Vehicles](docs/guide.md#vehicles)** | Pacejka tyres, PAC2002 files included; suspension and anti-roll bars; engine, clutch, gearbox, differentials, brakes, aero; grip by the surface under each tyre |
| **[Ragdolls](docs/guide.md#ragdolls)** and **[characters](docs/guide.md#character-controller)** | an anatomical figure with pose drives; a capsule controller for steps, slopes and moving platforms |
| **[Cloth](docs/guide.md#cloth)** | tears off its ties, is sewn, folds on itself, takes the wind; its stretch is the material's, not the mesh's |
| **[Soft solids](docs/guide.md#soft-solids)** | cushions, rubber and foam that bear loads as their stiffness says, and can keep a dent |
| **[Grains](docs/guide.md#grains)** and **[liquids](docs/guide.md#liquids)** | gravel and sand that heap; water that finds its level and floats things, with a [surface to draw](docs/guide.md#a-liquids-surface) |
| **[Queries](docs/guide.md#queries)** | ray and shape casts, overlaps and penetration depth, from any thread between steps |
| **[Events and callbacks](docs/guide.md#events)** | contacts, hits, sensors, contact forces, breaking joints; [contacts you can change](docs/guide.md#contact-modification) before they are solved |
| **[State](docs/guide.md#snapshots-recording-and-replay)** | snapshots that resume bit for bit; recording and replay with seeking; double-precision positions for worlds thousands of kilometres wide |
| **[Embedding](docs/guide.md#fitting-into-a-host-engine)** | your allocator, your job system, your log; debug drawing; [convex decomposition](docs/guide.md#convex-decomposition) of concave meshes |

## Performance

**Against Box3D**, on scenes of its own benchmark suite. One thread, both built
with AVX2, the same machine (Core i7-13700K), Box3D at `e77352c`:

| scene | time per step, aephysics / Box3D |
|---|---:|
| junkyard: 10,584 rocks swept by a cylinder | **1.04x** |
| joint grid: 10,000 spheres on 19,800 joints | **1.05x** |
| washer: 8,000 cubes in a turning drum | **1.11x** |
| many pyramids: 10,780 boxes | **1.16x** |
| large pyramid: 5,050 boxes | **1.20x** |
| convex pile: 5,120 hulls of 32 points | **1.21x** |

**Against PhysX 5.13**, like for like where the two have the same feature. Lower is
better, and the better one is in bold:

| | aephysics | PhysX |
|---|---:|---:|
| articulation, 25 links in free fall, 4 sub-steps | **0.031 ms** | 0.090 ms |
| articulation, 100-link chain, 4 sub-steps | **0.090 ms** | 0.187 ms |
| articulation lying on the ground, 4 sub-steps | 0.158 ms | **0.139 ms** |
| inverse dynamics, 78 degrees of freedom | **1.21 us** | 2.25 us |
| character controller, a move in a crowd of 1,000 | **4.6 us** | 10.5 us |
| character controller, a move alone | 2.6 us | **1.7 us** |

**Particles**, on 8 threads, for a 60 Hz step of 4 sub-steps: 10,164 grains at rest but
awake take 2.1 ms, and as many drops 7.2 ms as they splash. Asleep they cost next to
nothing.

**Why this solver.** The design was chosen by a bake-off. At its recommended setting
each engine had to hold a pyramid 100 boxes high: Box3D's Soft Step held it at 6.2 ms a
step, Jolt's (51.8 ms) and PhysX's default (9.1 ms) let it fall. PhysX's TGS solver
with four sub-steps holds it more stiffly than any, at 39 ms.

Every figure, its date, machine, flags and the program that produced it are in the
[benchmark record](bench/RESULTS.md).

## How it is verified

- **Box3D's own tests**, ported at their own tolerances for every layer that has them.
- **Theory and experiment**: rolling, sliding and stacking against closed forms,
  grains and dam breaks against published experiments, floating against Archimedes.
- **Brute force**: hull collisions against an exhaustive oracle over thousands of
  random pairs, casts and queries against linear scans.
- **The golden trace**: every step of the determinism scenes, compared bit for bit.
- **Three platforms on every pull request**: Linux (also with AVX2 and FMA), Windows
  (also at `-O0`) and macOS on arm64.

What each test holds the engine to is listed in [testing.md](docs/testing.md).

## Limits

- It runs on the CPU only. PhysX's particles on a GPU reach counts this will not.
- Results are the same across machines, not across versions of the engine. A change
  that alters them says so and renews the golden trace.
- A liquid does not mix with another liquid
  ([#552](https://github.com/aether-lang-dev/aephysics/issues/552)). What
  moves through it slowly is held back too much
  ([#560](https://github.com/aether-lang-dev/aephysics/issues/560)).
- Contacts are soft, as Box3D's are: the lowest boxes of a deep pile sink about 2 mm
  in, unless you ask for stiffer contacts and more sub-steps.
- Aether is a young language, and one of its releases is supported at a time: the
  one pinned above.

## Documentation

| document | what is in it |
|---|---|
| [Guide](docs/guide.md) | every feature, with its calls, units and defaults |
| [Architecture](docs/architecture.md) | the modules, how a step runs, threads, SIMD, and why the bits agree |
| [Testing](docs/testing.md) | what each test proves, the golden trace, CI |
| [Benchmark record](bench/RESULTS.md) | every measurement, and how to repeat it |

## Working on it

```sh
scripts/test.sh                  # check every module, build and run every test and example
scripts/golden_trace.sh check    # the determinism trace alone
scripts/fetch_references.sh      # Box3D and Jolt, built into reference/ (cmake, ninja, gcc)
scripts/bench.sh [layer|suite]   # one layer, or the whole suite, against the reference
```

Bug reports are welcome as [issues](https://github.com/aether-lang-dev/aephysics/issues).
Since a scene gives the same bits everywhere, a
[recording](docs/guide.md#snapshots-recording-and-replay) of a problem reproduces it.

## Credits

The core design, and many of the tests it is held to, are those of
[Box3D](https://github.com/erincatto/box3d) by Erin Catto (MIT).
[Jolt](https://github.com/jrouwe/JoltPhysics) by Jorrit Rouwe (MIT) and
[PhysX](https://github.com/NVIDIA-Omniverse/PhysX) by NVIDIA (BSD-3-Clause) are what it
is compared with, and PhysX is where many of its features come from. Convex decomposition
is a port of V-HACD 2 by Khaled Mamou (BSD-3-Clause). None of them is redistributed here.

aephysics is by Nicolas Maman, under the [MIT license](LICENSE). It is the physics engine
of [ae3d](https://github.com/aether-lang-dev/ae3d).
