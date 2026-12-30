# Benchmark record

Every measurement aephysics has been held to, in the order it was taken,
each with its date, machine and builds. A section is a record of its day,
and is not rewritten when later work changes the numbers; a later section
says what moved. Read a ratio within one table: a table comes from one
session, and the machine's speed wanders between sessions while the ratios
do not. [docs/testing.md](../docs/testing.md#benchmarks) says how to run
each pair.

## Where it stands

Box3D's own benchmark scenes, one thread, both engines built with AVX2 on
the same machine, aephysics' time per step over Box3D's (`e77352c`):

| scene | aephysics / Box3D | from |
|---|---|---|
| large pyramid: 5,050 boxes | 1.04x | [2026-11-20](#hot-and-cold-paths-and-the-layout-2026-11-20) |
| many pyramids: 10,780 boxes | 1.16x | [2026-10-09](#the-collide-pass-as-the-reference-keeps-it-2026-10-09-121) |
| joint grid: 10,000 spheres on 19,800 joints | 0.84x | [2026-11-20](#hot-and-cold-paths-and-the-layout-2026-11-20) |
| junkyard, washer, spinner, sleep, trees, large world | 0.95x to 1.26x (the spinner 1.08x after #463, trees100 the widest) | [2026-12-21](#rooms-only-off-the-mesh-and-the-suite-again-2026-12-21-463) |
| convex pile: 5,120 hulls | 1.04x | [2026-12-21](#rooms-only-off-the-mesh-and-the-suite-again-2026-12-21-463) |
| rain: 300 ragdolls on meshes | 0.89x (was 1.05x before the joint and body lanes) | [human](#human) |

Vehicles have no Box3D counterpart; against Jolt's VehicleConstraint at
its recommended one collision step (the like-for-like setting: ours casts
once a step and sub-steps its solve four times), 64 cars cost 1.33x Jolt,
16 cars 1.00x and one car 0.20x ([vehicles](#vehicles-2026-12-05-245)).

## Contents

- [The bake-off](#the-bake-off): Box3D, Jolt and PhysX 5.13 on identical
  scenes, and why aephysics follows Box3D.
- [Articulations against PhysX's](#articulations-against-physxs-2026-12-10-252):
  bench/articulation.ae's scenes on PhysX's reduced-coordinate
  articulations.
- [Layer by layer](#layer-by-layer): each module against the same code in
  Box3D: [dynamic_tree](#dynamic_tree), [hull](#hull),
  [distance](#distance), [lanes](#lanes), [manifold](#manifold),
  [triangle_manifold](#triangle_manifold), [mesh](#mesh),
  [height_field](#height_field), [shape](#shape), [compound](#compound),
  [mover](#mover), [broad_phase](#broad_phase),
  [mesh_contact](#mesh_contact),
  [dynamics](#dynamics-bookkeeping-contacts-joints-sensors),
  [contact_solver](#contact_solver), [joint_solver](#joint_solver),
  [solver](#solver).
- [physics_world](#physics_world): the whole step against Box3D's
  benchmark scenes, and every round of work on it, dated.
- [parallel](#parallel): the step by worker count against Box3D's scaling.
- [human](#human): the ragdoll rain.
- [soak](#soak-a-mixed-pile): a mixed pile, both engines on the same dice.
- [suite](#suite-the-references-benchmark-suite): the rest of Box3D's
  benchmark suite and its separating axis runs, with the rounds after.
- [Build flags](#build-flags-inlining): why `-O3` and the inlining budget.
- [Vehicles](#vehicles-2026-12-05-245): cars against Jolt's
  VehicleConstraint.

# The bake-off

The reference engines on identical scenes, on one machine, one thread, each
at its own recommended settings for a game's 60 Hz step. What decided
which design this engine follows.

**Machine:** Intel Core i7-13700K, Windows 11, GCC 14 (msys2 ucrt64),
2026-09-19. The GPU was busy with a game at the time; these are CPU numbers.

**Builds:** Box3D `f555ee4` (Release, SSE2, validation off); Jolt `v5.3.0`
(Distribution: LTO, AVX2/FMA, no profiler, no debug renderer -- its
shipping configuration). Box3D's build here has neither AVX nor LTO, so
if anything the table favours Jolt.

**Settings:** a 1/60 s step. Each engine at its own recommended setting
first -- Box3D: 4 sub-steps (its own benchmark setting); Jolt: 1 collision
step, 10 velocity + 2 position iterations (its defaults) -- and then each at
the other's budget: Jolt at 4 collision steps, Box3D at 16 sub-steps.
Sleeping off on both, so every body is simulated every step. Timing
excludes the first step (the structures are built there). The machine was
also running a game, so the times wander by about 20% between runs; the
ratios do not.

### Each at its recommended setting

| scene | bodies | Box3D 4 sub-steps | Jolt 1 step | how it held |
|---|---|---|---|---|
| pyramid, 100 rows of unit boxes | 5,050 | **9.6 ms/step** | 44.5 | Box3D: worst drift 0.79 m after 300 steps, 0.72 m after 1,000 (the top wobbles, the stack stands). Jolt: 17.5 m after 300, 102 m after 1,000 -- the pyramid collapses. |
| pile, 20 x 25 x 20 unit boxes dropped 2 m | 10,000 | **10.2** | 42.5 | lowest box after 300 steps: Box3D 0.498 m (2 mm into the ground), Jolt 0.473 m (27 mm) |
| chain, a 100 x 100 grid of spheres on point joints, hung from its top row | 10,000 bodies, 19,800 joints | **11.1** | 11.3 | sag of the bottom corner below a taut 99-link chain: Box3D 0.94 m, Jolt 1.97 m |

### Each given the other's budget

| scene | Jolt 4 steps | Box3D 16 sub-steps | how it held |
|---|---|---|---|
| pyramid | 157 ms/step | **28.2** | Jolt now stands: drift 0.05 m. Box3D 0.68 m (its contacts are soft, 30 Hz by default; see below). |
| pile | 60.8 | **24.4** | Jolt 0.4995 m (0.5 mm in), Box3D 0.498 m (2 mm) |
| chain | 42.8 | **39.1** | Jolt 0.094 m. Box3D 0.79 m at its default 60 Hz joints; **0.047 m** with the joints set to 240 Hz (`BAKE_JOINT_HERTZ=240`), same 39 ms. |

`scripts/bake.sh 300` reproduces both tables; `bench/bake_box3d.c` and
`bench/bake_jolt.cpp` are the scenes.

## Reading it

- At its recommended setting Box3D's Soft Step solver is four times faster
  than Jolt's sequential impulse solver on the contact-heavy scenes, and it
  is the one that holds a tall stack at that speed: sub-stepping with soft
  constraints converges where iterating a single step does not.
- Given four times the collision steps Jolt holds everything too, at four
  to sixteen times Box3D's cost. Box3D at sixteen sub-steps -- about a
  third to two-thirds of Jolt's 4-step time -- matches or beats it on every
  scene.
- The residual drift and sag in Box3D are its soft constraints, not a
  convergence limit: the joint stiffness is a per-joint hertz (default
  60 Hz, capped at a quarter of the sub-step rate), and raising it with the
  sub-step count took the chain's sag from 0.79 m to 0.047 m at no extra
  cost. The same knob exists for contacts (`contactHertz`, 30 Hz). This is
  the design working as intended: stiffness is a choice made per scene,
  bounded by the sub-step rate, rather than an iteration count.
- Both scale across threads (Box3D's own records show 7x at 8 threads on a
  7950X; Jolt is known to scale); the port is single-threaded first, so
  the single-thread numbers are the ones that matter for it.

### PhysX 5.13 joins (2026-12-09)

PhysX 5.13 (`f87feb8`, NVIDIA, BSD-3) on the same three scenes, built
CPU-only with its supported Windows toolchain, MSVC 2022 `/O2`, static
libraries, PCM contacts and its default broad phase. Box3D and Jolt were
rerun beside it, so all rows are from one sitting on an idle machine (the
i7-13700K above). PhysX's recommended game setting is one `simulate` a
frame with its default PGS solver at 4 position and 1 velocity iterations;
TGS is its newer solver, the default for articulations. Note the compiler
differs: MSVC for PhysX, GCC for the other two.

| scene | Box3D 4 sub-steps | Jolt 1 step | PhysX PGS 1 step | PhysX TGS 1 step | PhysX TGS 4 sub-steps |
|---|---|---|---|---|---|
| pyramid, ms/step | **6.2** | 51.8 | 9.1 | 10.1 | 39.2 |
| how it held | drift 0.79 m | 17.5 m, falls | 57 m, falls | 11.9 m, falls | **0.13 m** |
| pile, ms/step | **8.0** | 40.6 | 24.2 | 13.4 | 23.8 |
| lowest box (0.5 rests flush) | 0.498 | 0.473 | 0.475 | 0.4994 | **0.5000** |
| chain, ms/step | 10.7 | 11.7 | **6.6** | 10.6 | 42.6 |
| sag of the bottom corner | 0.94 m | 1.97 m | 6.3 m | 0.77 m | **0.15 m** |

What it says:

- At each engine's recommended setting, Box3D's design (this engine's)
  is still the fastest that holds every scene. PhysX's PGS is quick but
  drops the pyramid and lets the chain sag 6 m; its TGS at one step also
  drops the pyramid.
- PhysX TGS is the closest rival. On the pile it is 1.7 times Box3D's
  cost and has no penetration where Box3D's soft contacts leave 2 mm. On
  the chain it costs the same as Box3D and sags 0.77 m against 0.94 m:
  Box3D's joints are capped at a quarter of the sub-step rate (60 Hz at 4
  sub-steps), TGS's are rigid.
- Given four sub-steps TGS holds everything stiffly, at 3 to 6 times
  Box3D's cost. Box3D at 16 sub-steps (15 to 41 ms) is comparable.
- The PhysX features worth having are not in its rigid solver's speed:
  reduced-coordinate articulations, per-material compliant contacts and
  D6 drives. They are filed as issues.

`scripts/build_physx.sh` builds PhysX and `bench/bake_physx.cpp`;
`scripts/bake.sh 300` then runs it beside the other two.

### Articulations against PhysX's (2026-12-10, #252)

`bench/articulation_physx.cpp` builds `bench/articulation.ae`'s scenes on
PhysX 5.13's reduced-coordinate articulations, link for link: the same
masses, inertias, joint frames, limits, drives and starting joint rates,
the same capsules and torso box on the ground. PhysX's per-link defaults
that aephysics has no counterpart for (0.05 linear and angular damping, a
100 m/s and 50 rad/s cap, from `Sc::BodyCore`) are switched off; with them
on, the free-falling tree ended 73 m higher than aephysics's after 10 s,
and with them off both end within 0.1 m (-498.1 m). Both run one thread,
600 steps of 1/60 s, best of three alternating runs on the i7-13700K;
PhysX is MSVC `/O2`, aephysics GCC `-O3`. aephysics takes four sub-steps
of one iteration each, so `articulation_physx 4 tgs 1 1` is the
like-for-like budget; PhysX's recommended setting for articulations is
TGS, one `simulate` a frame, 4 position and 1 velocity iterations.

| scene, ms per step | aephysics, 4 sub-steps | PhysX TGS, 4 sub-steps 1/1 | PhysX TGS, 1 step 4/1 (its recommended) |
|---|---|---|---|
| chain: 100 revolute links | **0.090** | 0.187 | 0.079 |
| tree: 25 links, ball joints, floating root | **0.031** | 0.090 | 0.033 |
| tree, driven and limited | 0.135; **0.072** at 1 iteration a pass | 0.101 | 0.041 |
| chain, every joint limited | 0.269; **0.159** at 1 iteration a pass | 0.191 | 0.083 |
| heavy chain: 40 links, 100 kg tip | **0.671** (implicit) | 0.084, does not hold (#315) | 0.034, does not hold |
| tree on the ground (torso box, capsule limbs) | 0.158 (0.376 before #271) | **0.139** | blew up at step 200 |
| tree spread, colliding with itself | 0.205 (0.557 before #271, 0.258 before #324) | **0.152** | blew up at step 78 |
| tree on the ground, driven and limited | 0.237; 0.175 at 1 iteration a pass (0.391 before #271) | **0.148** | 0.058 |

| query on the tree (78 dofs), us a call | aephysics | PhysX |
|---|---|---|
| inverse dynamics (RNEA; `computeJointForce`) | **1.21** | 2.25 |
| mass matrix (CRBA; `computeMassMatrix`) | **3.29** (5.38 before #317) | 3.44 |
| Jacobian (`computeDenseJacobian`) | **4.85** | 4.95 |
| gravity compensation | 0.90 | 0.87 |
| Coriolis compensation | (inside RNEA) | 2.86 |

What it says:

- The tree in joint coordinates is the fast part of aephysics: free of
  limits and contacts, a sub-step costs 0.2 to 0.3 us a link, two to three
  times less than PhysX's TGS sub-step and level with PhysX's whole
  recommended frame.
- Limits and drives: at PhysX's like-for-like budget, one iteration a
  pass, aephysics is faster than PhysX's TGS on both scenes (0.072
  against 0.101 ms, 0.159 against 0.191 ms; #316). Its default is four
  iterations a pass, four solve and four relax sweeps a sub-step against
  PhysX's one position and one velocity iteration, which is most of what
  the rows cost at the default (2.4 and 1.8 times the free tree's step
  at one iteration, 4.5 and 3.0 times at four).
- In a world aephysics was 2.7 to 3.7 times PhysX: each contact with a
  link took that link's impulse response down and up the tree, where
  PhysX computes a link's response once a sub-step and shares it among
  its contacts. #271 took that, and at the like-for-like budget it is now
  0.95 to 1.16 times (#324, measured again 2026-12-22, at the end of this
  file; the driven tree at one iteration a pass, as for the tree alone).
- The heavy chain needs aephysics's implicit step (the explicit one gains
  energy at a 100 kg tip on 0.1 kg links). PhysX does not hold it at all
  (#315, below): its poses stay bounded only because its joints' speed
  is capped at 100 rad/s by default, and it gains half a million joules.
- PhysX's recommended one-step setting is not stable on these ragdolls:
  the tree on the ground blows up at step 200 (2 kg capsule links, light
  about their axes) and the self-colliding tree at step 78. With the
  starting joint rates zeroed they still blow up (steps 156 and 24), and
  at 16 position iterations (steps 131 and 6); given four sub-steps both
  hold. With PhysX's link damping and caps on, as it ships, the tree on
  the ground goes sooner, at step 59. aephysics's four sub-steps hold
  every scene.
- The inverse dynamics are level or ahead. The mass matrix was 1.6 times
  PhysX's until #317 (below) took it in one frame.

`scripts/build_physx.sh` builds it into `target/articulation_physx.exe`;
run it with no arguments for PhysX's recommended setting, or
`4 tgs 1 1` for aephysics's budget.

### The mass matrix in one frame (2026-12-11, #317)

The composite rigid-body algorithm took each link's composite inertia
into its parent's frame (a 6x6 congruence a link) and carried each
column's force F = Ic S up its path one transform a level, and looked up
each ancestor's degree-of-freedom offset by walking the links before it.
PhysX's (`calculateHFixBase`) works in world axes about each link, so a
level is a translation. aephysics now goes one step further: everything
about one point, the first link's origin, in world axes. There a
subtree's inertia is the plain sum of its links' (ten numbers: the
inertia about the point, the first moment, the mass) and M_ij = S_j . F_i
with no carrying at all; each degree of freedom's motion is taken into
that frame once a call, the offsets once. The matrices agree with the
old ones to 1e-13 relative on fixed and floating trees of every joint
kind, posed and moving.

| tree (78 dofs), us a call, best of three alternating | before | after | PhysX |
|---|---|---|---|
| mass matrix (`computeMassMatrix`) | 5.41 | **3.29** | 3.44 |

### A world's trees take their inertias once a pose (2026-12-11, #320)

A world took the articulated-body algorithm whole at its step's start
and then twice each sub-step: in the velocities' half and after the
positions' half. The velocities' half of a sub-step runs at the pose the
positions' half before it (or the step's start) took the inertias at, so
that half now passes only the biases up, as PhysX's sub-steps reuse the
step's. The inertias are the same numbers: the world state's hash after
600 steps of each scene is unchanged, bit for bit. Best of three
alternating runs, ms per step:

| scene | before | after | PhysX TGS, 4 sub-steps 1/1 |
|---|---|---|---|
| tree in a world, on the ground | 0.194 | **0.173** | 0.137 |
| tree in a world, colliding with itself | 0.281 | **0.261** | 0.152 |
| tree in a world, driven and limited | 0.265 | **0.249** | 0.147 |
| tree in a world, damped joints, sleeping | 0.091 | **0.082** | |
| tree in a world, under 64 boxes | 0.413 | **0.399** | |

### Energy: what holds and what is only bounded (2026-12-11, #315)

Both benches now print each standalone tree's energy gained between step
100 and step 600 (kinetic and potential, every link). PhysX's runs keep
its joints' default speed cap of 100 rad/s, as it ships; the table
above had zeroed its link damping and link speed caps but not this one.
Energy gained, J:

| scene | aephysics, 4 sub-steps | PhysX TGS, 4 sub-steps 1/1 | PhysX TGS, 1 step 4/1 |
|---|---|---|---|
| chain: 100 revolute links | 16 | 42 | 64,270 |
| tree: 25 links, ball joints, floating root | -101 | -108 | 58 |
| heavy chain: 40 links, 100 kg tip | -179 (implicit) | 490,843 | 2,025,000 |
| tree, driven and limited | -96 | -104 | -105 |
| chain, every joint limited | -148 (-100 since, below; -248 at 1 iteration a pass) | -206 | 17,246 |

The heavy chain's tip weighs 981 N, so half a million joules is not a
chain being simulated. With the cap lifted PhysX's chain goes to infinite
energy within 200 steps, and its tree on the ground blows up at step 51
(it held with the cap). aephysics has the same cap (100 rad/s by
default); its explicit step on the heavy chain gains 3,700 J over the
500 steps and stays finite, at 0.038 ms; the implicit step loses 179 J,
at 1.5 ms (0.67 ms since, below).

### The twist limit along its angle's gradient (2026-12-11, #329)

A limp ragdoll (the bench's tree, a 1 rad cone and a 0.5 rad twist on
every ball joint, no drive, its joints spinning at the start) blew up on
its limits: NaN at step 160 alone, 122 in a world in free fall, 43
landing on the ground. The twist row pushed along the child's z, which is
the twist angle's gradient only while the joint is not swung; it is now
along t = (qx qz - qw qy, qw qx + qy qz, qw^2 + qz^2) / (qw^2 + qz^2),
taken with the cone's axis each sub-step. Measured on the same tree:

| case | before | after: worst cone / twist overshoot |
|---|---|---|
| alone, 1 joint iteration | NaN at step 160 | 0.020 rad cone |
| alone, 4 joint iterations | NaN at step 232 | 0.008 rad cone |
| in a world, free fall | NaN at step 122 | 0.013 / 0.013 rad |
| in a world, landing, 1 iteration | NaN at step 43 | 0.20 / 0.41 rad (the impact) |
| in a world, landing, 4 iterations | NaN at step 40 | 0.15 / 0.23 rad (the impact) |

Every scene of the articulation bench gives the same checksums (their
drives keep their joints off their limits), at the same cost. The
landing rows are why a tree's joint rows keep four iterations a pass in
a world by default where the world's contacts take one: on impact the
limits hold about twice as tight (0.23 against 0.41 rad of twist) for
35% of the driven tree's step (0.237 against 0.175 ms).

### A link's response from its Omega in closed form (2026-12-11, #324)

Each contact or joint side on a link takes the link's world response
(four 3x3 blocks about its centre of mass) from its Omega every sub-step.
It took six test columns, each rotated into the link, shifted to its
origin, through the 6x6 and back. With R the link's rotation and
C = [com]x, the blocks are R A R^T, R (A C + B) R^T, R (L - C A) R^T and
R (L C + D - C (A C + B)) R^T of Omega's [A B; L D]: twelve 3x3
products. The responses agree with six test impulses within 1e-9
(tests/test_articulation_dynamics.ae, as before); the world scenes' tips
after 600 steps move by 0.3 um at most, the pile of 64 boxes (chaotic)
by 0.6 mm.

Best of five alternating runs, ms per step:

| scene | before | after |
|---|---|---|
| tree in a world, on the ground | 0.165 | **0.158** |
| tree in a world, colliding with itself | 0.213 | **0.205** |
| tree in a world, under 64 boxes | 0.373 | **0.350** |
| tree in a world, driven and limited, 1 iteration | 0.176 | 0.175 |

### The floating root's solve factored once a pose (2026-12-11, #324)

A floating root's acceleration and every impulse through the tree solve
its 6x6 articulated inertia (by its Schur complement): six times for its
Omega, once a flush of the deferred impulses, once for the rows'
responses, each inverting the angular block and the Schur complement
again. The inertia changes only where the articulated-body algorithm
takes it, so its factors (the angular block's inverse, the Schur
complement's cofactors and inverse determinant, as math.solve3 takes
them) are taken there and kept in the tree; each solve is the products
alone, the same to the bit. Every checksum of the articulation bench and
the golden trace are unchanged.

Best of five alternating runs, ms per step:

| scene | before | after |
|---|---|---|
| tree (floating, 25 links) | 0.0295 | **0.0265** |
| tree, implicit | 1.234 | **1.150** |
| tree, driven and limited, 1 iteration | 0.0709 | **0.0673** |
| tree in a world, on the ground | 0.175 | **0.164** |
| tree in a world, colliding with itself | 0.223 | **0.210** |
| tree in a world, driven and limited, 1 iteration | 0.183 | **0.175** |
| tree in a world, under 64 boxes | 0.371 | **0.354** |
| fixed-root chains and trains | | unchanged |

### Coupled contacts taken once a pose (2026-12-11, #324)

A contact between two links of one tree takes its responses again after
each sub-step's positions (#267), and took them once more at the next
sub-step's velocities' half with every other contact on a link, at the
same pose and inertias. The velocities' half now takes the uncoupled
ones alone; the joints on links likewise. Bit-identical (every checksum
of the articulation bench, the golden trace). The bench gains the world's
driven tree at one iteration a pass, PhysX's like-for-like budget, as
#316 gave the tree alone.

Best of three alternating runs, ms per step:

| scene | before | after | PhysX TGS 4 sub-steps 1/1 |
|---|---|---|---|
| tree in a world, colliding with itself | 0.236 | **0.219** | 0.152 |
| tree in a world, under 64 boxes | 0.370 | **0.360** | |
| tree in a world, driven and limited, 1 iteration | | 0.181 | 0.148 |

### Omegas and link responses kept while the poses hold (2026-12-11, #324)

The trees' Omegas (each link's response to an impulse on it, one pass
over the tree at a pose, #271) were given up at both halves of every
sub-step. The velocities' half moves neither the poses nor the
articulated inertias since #320, so only the positions' half gives them
up now: with a contact between two links of one tree, the Omegas its
positions' half took for the coupled refresh serve the next sub-step's
responses too. Each link's response in world space, taken from its
Omega, is kept beside it for the link's other contacts and joints.
Every checksum of the articulation bench and the golden trace are the
same to the bit.

Best of three alternating runs, ms per step:

| scene | before | after |
|---|---|---|
| tree in a world, colliding with itself | 0.258 | **0.239** |
| tree in a world, under 64 boxes | 0.385 | **0.373** |
| tree in a world, on the ground | 0.172 | 0.174 |
| tree in a world, driven and limited | 0.244 | 0.246 |

### The implicit step's two full passes a sub-step (2026-12-11, #315)

The implicit step took two full passes of the articulated-body algorithm
every sub-step, around its n dF/dv probes: one for f at the start and
one after the solve for the accelerations it leaves readable. Neither
moves the poses. The kinematics are current on entry, and in a world
(`articulation_integrate_velocities_placed`) the articulated inertias
are too, so f's pass now passes only the biases up there. The pass after
the solve is a bias pass on every held sub-step; on the first, dF/dq's
probes leave the inertias at their last pose, and it stays a full one.
The numbers are the same to the bit (tip and energy, every row of the
articulation bench, the golden trace); a new test holds the accelerations
left after a held sub-step to a full pass's, exactly.

Best of three alternating runs, ms per step:

| scene | before | after |
|---|---|---|
| heavy chain, implicit (40 dofs) | 0.685 | **0.661** |
| tree, implicit (78 dofs) | 1.268 | 1.256 |

Profile of the implicit tree after it: the dense LU and the right side's
products 30%, the n dF/dv probes (bias passes) about 35%, dF/dq's n full
passes once a step most of the rest. Holding dF/dv and the factored
matrix for the step as well takes the heavy chain to 0.41 ms (energy
-179.163 against -179.165 J) but leaves a tree resting on the ground
0.17 J from rest: a contact's impulse changes the velocities between
sub-steps, so dF/dv stays per sub-step. What remains is structural: in
generalized forces, M - h dQ/dv - h^2 dQ/dq has the tree's branch-induced
sparsity (two limbs couple only through their common ancestors), which a
factorization from the leaves up solves with no fill-in, and each probe
touches only its subtree and its path to the root. Nothing in ae3d or
Paddock turns the implicit step on today.

### The implicit step's dF/dq once a step; the rows' responses once a step (2026-12-11, #315, #316)

The implicit step took dF/dq (the joint forces' change with the pose,
n passes of the articulated-body algorithm by finite differences) every
sub-step. It depends on the pose alone, which a step moves little, so it
is now taken at a step's first sub-step and held to the step's end, as
PhysX takes its articulated inertias once a step for its TGS sub-steps.
dF/dv is still taken every sub-step, since a contact's impulse changes
the velocities (holding it too, 0.45 ms, left a tree in a world 0.17 J
from rest). A tree whose halves are driven with no step begun takes
both every sub-step, as before. Held against taken every sub-step: the
heavy chain's energy 0.097 J apart over 300 steps, its tip 0.2 mm.

`articulation_step` took the joint rows' responses (the articulated
response recursion) every sub-step; a world takes them once a step, as
PhysX does (`computeArticulatedResponseMatrix` and
`setupInternalConstraints` once a step), and now `articulation_step`
does too. What the rows read from the pose (a cone's axis, a tendon's
length, a spatial tendon's segments) is taken every sub-step, in a world
too: a world had taken a tendon's length once a step, so its sub-steps
after the first pulled from a stale length. A wheel on a tendon spring in
a world was 0.87 rad from the same wheel stepped alone; it is now the
same, bit for bit.

Best of three alternating runs, ms per step:

| scene | before | after | energy gained after step 100, J, before / after |
|---|---|---|---|
| heavy chain, implicit | 1.486 | **0.671** | -179.06 / -179.17 |
| tree, implicit | 2.562 | **1.249** | -102.57 / -102.57 |
| tree, driven and limited | 0.152 | **0.135** | -95.76 / -95.76 |
| chain, every joint limited | 0.298 | **0.269** | -147.8 / -99.7 |
| block and tackle (32 spatial tendons) | 0.119 | **0.098** | |
| gear train (31 mimic joints) | 0.081 | 0.078 | |
| the world scenes | | unchanged | |

What is left of #315 is the O(n^2) dense solve and the n dF/dv probes a
sub-step; PhysX's heavy chain does not hold at any cost.

### Contacts on links: deferred impulses and Omegas (2026-12-10, #271)

Two changes from the table above, both PhysX's. First, a pass over the
contacts on links gathers each impulse up its link's path to the root and
flushes every tree once at the pass's end (PhysX's deferred Z). It had
taken each impulse through the whole tree and rewritten every link body.
Second, the contacts' and joints' responses come from every link's Omega,
taken in one pass over the tree at each pose. Each side had taken six test
impulses along its path every sub-step. Both reproduce the old values to
1e-9 on trees of every joint kind (tests/test_articulation_dynamics.ae).
The world scenes' tips after 600 steps agree with main's to within
1e-6 m (the sums run in another order), except the new pile of boxes,
which is chaotic and ends 0.4 mm apart.

bench/articulation.ae, main (`3824a5e`) against the branch, best of six
alternating runs, one sitting, ms per step:

| scene | main | #271 | ratio |
|---|---|---|---|
| tree on the ground | 0.440 | 0.214 | 0.49 |
| tree colliding with itself | 0.676 | 0.327 | 0.48 |
| tree on the ground, driven and limited | 0.440 | 0.314 | 0.71 |
| tree on the ground, sleeping (sleep on) | 0.191 | 0.092 | 0.48 |
| tree under 64 boxes (new: many contacts a link) | 1.10 | 0.46 | 0.42 |
| scenes without contacts | unchanged | unchanged | 1.0 |

Against PhysX TGS at four sub-steps, in a second sitting (best of three):
the tree on the ground 0.230 against 0.141 ms (1.6 times, from 2.7), the
tree colliding with itself 0.324 against 0.203 (1.6 times, from 3.7), the
driven tree on the ground 0.313 against 0.158 (2.0 times, from 2.7). What
is left of the gap: each contact still reads its link's velocity down the
path and the joints' rows still sweep the whole tree a pass, and the
world's own step (the broad phase and the collide pass for 25 bodies) is
in the time too.

### Mimic joints against PhysX's (2026-12-10, #290)

A gear train: 32 wheels of 0.5 kg m^2 on a fixed carrier, each meshed with
the next by a mimic joint (gear 1), a torque of 1 N m on the first, 600
steps of 1/60 (bench/articulation.ae and bench/articulation_physx.cpp,
the same scene). The train turns as one inertia of 16 kg m^2: the first
wheel's angle after 1 s against the closed form 0.03125 rad, the worst
coupling over the run, ms per step.

| | ms per step | first wheel at 1 s | worst coupling |
|---|---|---|---|
| aephysics, each impulse through the whole tree | 0.76 | 0.0316665 | 2.75e-5 |
| aephysics, deferred (#290 as merged) | 0.080 | 0.0316665 | 2.75e-5 |
| PhysX TGS, 1 sub-step, 4/1 iterations (its default) | 0.032 | 0.031809 | 3.86e-5 |
| PhysX TGS, 4 sub-steps, 1/1 | 0.080 | 0.031778 | 3.86e-5 |
| PhysX TGS, 4 sub-steps, 4/1 | 0.129 | 0.031306 | 2.62e-6 |

Both libraries are 1.3% to 1.8% past the closed form at 4 sub-steps (the
semi-implicit step's t (t + h) / 2 is 0.4% of it). Deferring the
impulses (each gathered up its joints' paths, the next one's rates read
through them, one forward pass a pass) takes the train 9.5 times faster
with the same bits. At the same sub-steps aephysics matches PhysX's cost
at 1/1 iterations while doing 4 and 4 (its default: 4 with the push, 4
relaxed), with the coupling held 1.4 times tighter.

### Fixed tendons against PhysX's (2026-12-11, #252 part F)

The gear train with a fixed tendon for each mimic joint: 32 wheels of
0.5 kg m^2, each pair tied by a tendon L = q_k + q_k+1 pulled to 0 by a
spring of 10000 N m/rad, critically damped for two wheels, a torque of
1 N m on the first, 600 steps of 1/60 (bench/articulation.ae and
bench/articulation_physx.cpp, the same scene). The first tendon carries
31/32 of the torque, so its static deflection is 9.69e-5 rad. Worst |L|
over the run, the first wheel's angle after 1 s (closed form for a rigid
train 0.03125 rad; the springs' give puts the first wheel ahead of it),
ms per step.

| | ms per step | first wheel at 1 s | worst \|L\| | worst \|L\| / static deflection |
|---|---|---|---|---|
| aephysics, 4 sub-steps, 4/4 iterations | 0.087 | 0.0323277 | 1.00e-4 | 1.03 |
| PhysX TGS, 1 sub-step, 4/1 (its default) | 0.034 | 0.034624 | 2.67e-4 | 2.75 |
| PhysX TGS, 4 sub-steps, 1/1 | 0.098 | 0.033033 | 1.79e-4 | 1.85 |
| PhysX TGS, 4 sub-steps, 4/1 | 0.154 | 0.033491 | 1.81e-4 | 1.87 |

At the same sub-steps aephysics is 1.1 times faster than PhysX at 1/1
iterations and 1.8 times faster at 4/1, while doing 4 and 4. The
tendon holds its stiffness: the worst stretch is the static deflection
plus 3% of dynamic overshoot. PhysX's comes out near twice it: PhysX
averages the length error over a tendon's joints and gives each joint
its own row, so with two joints each feels about half the spring. Here a
tendon is one row along J = c, and k means the same thing whatever the
number of joints. Against the mimic joints on the same train, a tendon
costs 0.087 against 0.080 ms per step, 0.23 us more per tendon a step.

The branch against main on the other articulation scenes, best of 3
(the tendons add a branch to the joint rows' solve): the chain 0.0889
against 0.0887 ms, the tree 0.0295 against 0.0298, the 100-link chain
with every joint limited 0.295 against 0.300, the gear train 0.0799
against 0.0798: the same within the run-to-run noise, and every
checksum (tip heights, the gear train's angles and coupling) the same
to the bit.

### Spatial tendons against PhysX's (2026-12-11, #252 part F)

A block and tackle: 32 weights of 1 kg on vertical sliders, each hung on
its own spatial tendon from a point on the frame 1 m to its side over a
pulley 3 m above it, the last segment's coefficient 2, a spring of
1000 N/m and rest length 4, the slider's drive damping it critically, 600
steps of 1/60 (bench/articulation.ae and bench/articulation_physx.cpp,
the same scene). At rest each weight feels twice the tension, so
L = 4 + m g / (2 k) = 4.005. The worst |L - 4.005| over the weights at
the end, and ms per step.

| | ms per step | worst error at rest |
|---|---|---|
| aephysics, 4 sub-steps, 4/4 iterations | 0.109 | 8.9e-16 m |
| PhysX TGS, 1 sub-step, 4/1 (its default) | 0.034 | 3.07e-3 m |
| PhysX TGS, 4 sub-steps, 1/1 | 0.086 | 4.24e-5 m |
| PhysX TGS, 4 sub-steps, 4/1 | 0.138 | 3.01e-3 m |

aephysics holds the length the spring gives to round-off; PhysX ends
3 mm (60% of the spring's 5 mm stretch) off at its default and at 4/1
iterations, and 0.04 mm off at 1/1 (not traced). Here each leaf is one row
along the gradient of its length over every segment, where PhysX's row
runs from the root's link to the leaf's along the last segment. At the
same sub-steps aephysics is 1.3 times faster than PhysX at 4/1 and 0.8
times its speed at 1/1, while doing 4 and 4.

The branch against main on the other articulation scenes, best of 3 (the
standalone step now refreshes the links' velocities after the joint rates
each sub-step when a tree has rows, as a world's sub-step already did):
the 100-link chain with every joint limited 0.301 against 0.298 ms, the
tree driven and limited 0.136 against 0.134, the gear train 0.0809
against 0.0805, the fixed tendon train 0.0887 against 0.0884: within the
run-to-run noise (about 1%), and every checksum the same to the bit.

### Gear joints against PhysX's (2026-12-13, #335)

The gear train again, as free bodies: 32 wheels of mass 1 and 0.5 kg m^2,
each on a revolute joint to the world, each geared to the next by a gear
joint (aephysics ratio -1, PhysX's PxGearJoint ratio +1 with its hinges
set: both turn neighbours opposite ways), a torque of 1 N m on the first,
600 steps of 1/60 (bench/articulation.ae and bench/articulation_physx.cpp,
the same scene). Angles unwound outside the timing; ms per step is the
step alone, best and worst of 2 to 3 runs.

| | ms per step | first wheel at 1 s | worst coupling |
|---|---|---|---|
| aephysics gear joints, 4 sub-steps, 4/4 iterations | 0.037 to 0.040 | 0.031667 | 2.8e-5 |
| aephysics mimic joints in a tree (above, same run) | 0.090 to 0.094 | 0.0316665 | 2.75e-5 |
| PhysX TGS, 1 sub-step, 4/1 (its default) | 0.040 to 0.043 | 0.032153 | 1.54e-3 |
| PhysX TGS, 4 sub-steps, 1/1 | 0.140 to 0.144 | 0.031727 | 1.54e-3 |
| PhysX TGS, 4 sub-steps, 4/1 | 0.172 to 0.175 | 0.031319 | 1.69e-3 |

At the same sub-steps aephysics's gear joints are 3.5 to 4.4 times faster
than PhysX's, and as fast as PhysX at its one sub-step default, with the
coupling held 55 times tighter (PhysX's 1.5e-3 rad is the same at every
setting, so it is in the joint's own error, not the iterations: not
traced). Against the same train as mimic joints in one articulation, free
bodies on gear joints cost 0.42 times as much here: the mimic rows go
through the tree's factorisation, the gear rows touch two bodies each.
A tree still wins where the wheels carry other loads the tree must keep
exact (#290's scene); a gear between two free hinges is now one row.

Not measured: Bullet (an older sequential-impulse design without sub-stepping, the
collision library under GTA IV/V's RAGE -- Euphoria sat on it, but the
solver is not where the field is today). Rapier is Rust and its idioms
would port worst.

## The decision

The engine follows **Box3D's design**: Soft Step (sub-stepped, soft
constraints, relax iterations, restitution pass), graph-coloured
constraint islands, speculative contacts with continuous collision,
island-based sleep, convex hulls / capsules / spheres / triangle meshes /
height fields, a dynamic-tree broad phase, and cross-platform determinism.
Jolt stays as the second baseline in this table.

# Layer by layer

Each layer of aephysics against the same code in the reference, on this
machine, one thread. `scripts/bench.sh` builds and runs every pair.

## dynamic_tree

`bench/tree.ae` and `bench/tree_box3d.c`: 10,000 boxes (1 m, in a 200 m
cube) inserted one by one, 100 full rebuilds, 100,000 box queries (2 m),
10,000 ray casts (up to 200 m), then ten rounds of enlarging every proxy
by a random metre and a partial rebuild. The same random sequence on both.

| phase | aephysics | Box3D |
|---|---|---|
| insert 10,000 | **5.0 ms** | 9.4 |
| 100 full rebuilds | 46 | **42** |
| 100,000 box queries | 12.5 | **11.9** |
| 10,000 ray casts | **6.9** (13.4 before the slab test) | 7.2 |
| 10 x enlarge all | **2.5** | 2.9 |
| 10 x partial rebuild | 5.9 | **5.0** |

Both report 3,965 query hits, 1,950 ray hits, height 17 and area ratio
63.45: the trees are the same tree. The ray cast was 1.9x here while it
tested each node as the reference does -- the segment's box, then the
three edge axes -- in scalar doubles against the reference's SSE2. It now
takes the slab test (`math.slab_overlap`) against the ray's inverse
direction, worked out once per ray: one pass, exact as the pair it
replaces, with the near and far faces picked by the ray's signs so a
tree's empty sibling box is still missed. 13.6 ms to 6.9 on the same
run (aephysics#11), at the reference's figure; the box cast takes the
same test on the node boxes grown by the cast box.

## hull

`bench/hull.ae` and `bench/hull_box3d.c`: 200 hulls of 64 points on a
sphere capped at 32 vertices, 20 hulls of 4,096 points inside a cube with
the corners stamped last (every interior point through the conflict lists,
most cone faces merged out), and 2,000 box hulls. The same random sequence
on both.

| phase | aephysics | Box3D |
|---|---|---|
| 200 sphere hulls, 64 points to 32 | 4.7 ms | **2.9** |
| 20 cube hulls, 4,096 points to 8 | 5.2 | **2.5** |
| 2,000 box hulls | 0.62 (2.0 before #108) | **0.17** |

Both produce 6,554 vertices and 12,106 faces in total: the same hulls.
The builder runs at 1.6-2x the reference's time (doubles, indices in
place of pointers, structs passed by value). Hull construction is a
load-time cost, not a per-step one.

The box hulls were not the allocation (#108, 2026-10-05). The box's
topology came from helpers holding their table as a local array, so each
call copied the whole table onto the stack, 96 times a box. And the block
hash ran every word through one chain of multiplies. Now the topology is
written out and the hash runs four lanes: 2.9 ms to 0.62 ms for the 2,000
boxes. The faster hash also took about 10% off the mesh and height field
builds (median mesh 234-260 to 207-224 ms, height field 172-181 to
152-161). The hash now reads its words through `memcpy`
(`native.load_word`). Read through an integer pointer, as before, GCC
moved the reads ahead of the writes once the hash was inlined, and the
compound benchmark's material table found 253 materials instead of 2.

## distance

`bench/distance.ae` and `bench/distance_box3d.c`: two boxes (1 x 0.5 x
0.75 and 0.6 x 0.8 x 0.4) over 100,000 poses along a sweep that passes
through overlap, each pose a GJK query from a cold cache and then from a
cache warmed by the pose before; 10,000 shape casts of the second box at
the first; 10,000 times of impact of the second box falling and turning
onto a slab.

| phase | aephysics | Box3D |
|---|---|---|
| 100,000 GJK queries, cold cache | 22.9 ms | **17.3** |
| 100,000 GJK queries, warm cache | 18.2 | **11.9** |
| 10,000 shape casts | 5.0 | **3.5** |
| 10,000 times of impact | 13.8 | **9.4** |

The sums of the results agree to the precision of the reference's floats
(distances 26,291.3 on both, cast fractions 2,780.06, impact fractions
5,523.1) and the GJK iteration counts within 0.01% (335,952 against
335,990): the same algorithm taking the same paths. The port runs at
1.3-1.5x the reference's time; the simplex is passed by value here
where the reference works on it in place.

## lanes

`bench/lanes.ae` and `bench/lanes_native.c`: the contact solve's
per-point body, four contacts to a pass -- rotate both anchors by the
bodies' delta rotations, the separation and its bias, the relative
normal velocity, the clamped impulse and the two bodies' velocity
updates -- over the same flat block of floats, once in Aether's
`std.lanes` and once in C with GCC's vector extensions, the way
`aephysics/native/aephysics_native.c` writes its own. Same layout, same
operations, same order, same compiler flags. 4,096 bundles x 4 points x
200 passes.

| | time |
|---|---|
| C, GCC vector extensions | 54-55 ms |
| Aether, `std.lanes` | 55-56 ms |

Within two percent, and the same sum of impulses to the last digit
(37,201,532). A lane operation in Aether costs what the same lane
operation costs in C, which is what the native file's vector code was
waiting on: the wide contact solver -- prepare, warm start, solve,
restitution, and the pack and unpack that exist only because the
module's constraints are doubles and the solve's are floats -- can come
back into the module in Aether without paying for it (#46).

## manifold

`bench/manifold.ae` and `bench/manifold_box3d.c`: 20,000 hull-hull
collisions of two boxes (1 x 0.5 x 0.75 and 0.6 x 0.8 x 0.4) along a sweep
through overlap with a cold SAT cache each time; the same 20,000 with the
cache carried from pose to pose (a stack's steady state); 20,000
hull-capsule and 20,000 hull-sphere collisions along a sweep.

| phase | aephysics | Box3D |
|---|---|---|
| 20,000 hull-hull, cold cache | 11.2 ms | **9.2** |
| 20,000 hull-hull, warm cache | **3.2** | 3.6 |
| 20,000 hull-capsule | **4.8** | 4.9 |
| 20,000 hull-sphere | **2.4** | 2.5 |

The same manifolds come out: 52,386 / 52,074 / 23,482 / 11,500 contact
points, 19,706 cache hits, and equal separation sums on every phase. With
the cache warm -- the state a resting stack is in -- and on capsules and
spheres, the port is at or past the reference; the cold separating axis
test is 1.4x.

The cold test was 13.2 ms until the edge-pair loop stopped reading A's
edges through the half-edge structure. Every edge of A is tested against
every edge of B -- a hundred and forty-four pairs for two boxes -- and
each test read a face index into the planes and an origin index into the
points, a pointer chase per pair; they are gathered once into a flat
array of directions, normals and tolerances before the loop, in single
precision, since a separating axis is a direction and the reference
finds it in floats (#42). That took it to 12.7.

It is 11.2 since the gather became thirteen flat arrays and the loop
reads four of A's edges at a time (`std.lanes`, Aether 0.706): the whole
first test -- four dot products, a maximum and four comparisons -- is one
pass of lane arithmetic, and only a lane that survives it takes the
double path. The reference does the same thing with intrinsics; this is
the first place the port answers its SIMD in Aether rather than in the
native file. Every manifold is unchanged (52,386 cold points, the same
separation sums): each lane computes what the edge computed on its own,
in the same order, and the reduction keeps the lowest index among equal
values, so the axis a pair chooses is the axis it chose before.

The same treatment of the face tests does not pay and is not in: the
support search over the other hull's vertices, gathered into lanes the
same way, took the cold test from 11.2 to 11.8 ms. A box has eight
vertices, so a search is two lane steps and the reduction across four
lanes costs more than the eight dot products it replaces. It is worth
measuring again on hulls with vertices in the dozens.

## triangle_manifold

`bench/triangle.ae` and `bench/triangle_box3d.c`: 20,000 triangle-hull
collisions of a box at a hundred attitudes sinking onto a big triangle
with a cold SAT cache each time; 20,000 of a box resting on a creeping
triangle with the cache carried; 20,000 triangle-capsule collisions of a
capsule swung across a triangle and its edge; 20,000 triangle-sphere
collisions of a sphere swept over the triangle and off it.

| phase | aephysics | Box3D |
|---|---|---|
| 20,000 triangle-hull, cold cache | 2.8 ms | **2.6** |
| 20,000 triangle-hull, warm cache | 2.6 | **2.4** |
| 20,000 triangle-capsule | 5.1 | **3.8** |
| 20,000 triangle-sphere | **0.32** | 0.61 |

The same manifolds come out: 39,536 / 80,000 / 29,778 / 6,422 contact
points, 19,999 cache hits, equal separation sums. Triangle against hull
is within 10% of the reference both cold and warm; the capsule is 1.35x
(its GJK); the sphere, which is the closest point on a triangle and
nothing else, is faster here.

## mesh

`bench/mesh.ae` and `bench/mesh_box3d.c`: a 200 x 200 wave mesh of
80,000 triangles built ten times with the median split and ten with the
binned SAH, edges identified each time; 100,000 rays cast down onto it;
100,000 box queries over it; 10,000 sphere shape casts onto it.

| phase | aephysics | Box3D |
|---|---|---|
| 10 builds, median split (80,000 triangles) | 221 ms | **129** |
| 10 builds, binned SAH | 335 | **256** |
| 100,000 ray casts | 20.8 | **10.2** |
| 100,000 box queries | 70.4 | **39.5** |
| 10,000 shape casts | 24.7 | **14.3** |

The same trees come out: 43,135 nodes of height 16 from the median
split and 48,063 of height 16 from the SAH on both; every ray and cast
hits on both with equal sums; the box query reports 2,218,859 triangles
here against 2,218,676 there (0.008% more, boundary cases of the
reference's SIMD box-triangle test against the scalar one -- false
positives the query permits). The build is 1.2-1.5x, with the welding
map and the edge map through core's LongMap; the traversals are 1.7-2x,
the reference's SIMD box tests against scalar ones on 48-byte double
boxes, the same gap the dynamic tree's ray cast showed. With the slab
test in the traversal (aephysics#11) the 100,000 rays went from 11.7 ms
to 8.9 in one run on the current toolchain (the table's 20.8 is from an
older one; the reference was not run again), the same hits and sum. The
sphere shape casts take a closed form for a triangle against a point
(Real-Time Collision Detection 5.1.5) in place of GJK since then: 22.4 ms
to 11.6, under the reference's 14.3, the same hits and sum.

The builds since (2026-10-05): the tree's recursion carried each child's
height back in a 4-byte heap block, two a node, and the binned SAH
allocated its bins on every call; the heights now come back with the
node index and the bins are made once a build. The SAH bins all three
axes in one pass over the primitives rather than one pass an axis. And
the edge identification pairs edges by bucketing them under their lower
vertex (a vertex has a handful) where it hashed 240,000 keys into a
LongMap twice each: 8 ms of a 27 ms build to 4.5. The ten median builds
went from 212-232 ms to 156-186 (the reference: 129-134), the ten SAH
builds from 323-344 to 239-256 (the reference: 256-258), and every
mesh's block, hash included, is the same byte for byte.

## height_field

`bench/height_field.ae` and `bench/height_field_box3d.c`: a 512 x 512
wave field of 522,242 triangles with a hole every sixteenth cell, built
ten times; 100,000 rays cast down onto it at slight angles; 100,000 box
queries over it; 10,000 sphere shape casts onto it; 10,000 sphere
overlaps at its surface.

| phase | aephysics | Box3D |
|---|---|---|
| 10 builds (522,242 triangles) | 200 ms | **131** |
| 100,000 ray casts | 16.0 | **11.3** |
| 100,000 box queries | **8.3** | 9.0 |
| 10,000 shape casts | 49.5 | **23.5** |
| 10,000 overlaps | 3.7 | **2.0** |

The same fields come out: every ray hits on both (94,058, the sum of hit
heights within 0.1%, the quantised heights held as doubles here and
floats there), every shape cast hits on both with equal fraction sums,
the overlaps agree (3,160), the box query reports 2,171,942 triangles
here against 2,171,914 there (0.001% more, boundary cases of the cell
bounds test). The build is 1.5x, the quantisation and the edge flags of
half a million triangles; the ray walk 1.4x; the box query at parity
(no SIMD in the reference's); the shape cast 2.1x, the GJK cast per
straddled cell on top of distance's 1.3-1.5x; the overlap 1.85x.

The field now packs as the reference's does (2026-10-05): a 16-bit
quantum per grid point, read through `native.load_u16`, and a byte per
cell for its material and per triangle for its edge flags (Aether's
`byte[]`). 4,182,176 bytes became 1,307,808 (the reference: 1,307,760),
with the same hits and sums. The 10 builds went from 148-158 ms to
140-146. Rays and queries are unchanged once the quantum is a single
16-bit load: read as two bytes and a shift, the queries were 6% slower.
`HEIGHT_FIELD_VERSION` moved with the layout. Meshes keep 32-bit
material indices, which go past the reference's 255.

The shape casts and overlaps meet each straddled cell's triangles with a
sphere's centre, and that pair takes a closed form (Real-Time Collision
Detection 5.1.5) in place of GJK since: on the current toolchain the
10,000 casts went from 42.3 ms to 20.1 (the reference's 23.5) and the
overlaps from 3.5 to 2.0 (its 2.0), the same hits and sums.

## shape

`bench/shape.ae` and `bench/shape_box3d.c`: 1,000,000 rays at a unit
sphere and 1,000,000 at a capsule from a fan of origins, a third of them
missing; 100,000 casts of a sphere at a capsule under a transform;
100,000 overlaps of a sphere with it; 100,000 mover planes against it;
100,000 capsule masses.

| phase | aephysics | Box3D |
|---|---|---|
| 1,000,000 sphere ray casts | 33.2 ms | **31.5** |
| 1,000,000 capsule ray casts | **41.0** | 49.7 |
| 100,000 shape casts | 44.6 | **18.0** |
| 100,000 overlaps | 12.2 | **5.9** |
| 100,000 mover planes | 6.9 | **4.8** |
| 100,000 capsule masses | 4.5 | **4.3** |

The same answers: the ray hits agree to one boundary case in a million
(349,452 sphere hits here against 349,451, the same 595,654 on the
capsule) with equal fraction sums, the casts hit the same 89,582 times
with equal sums, the overlaps (51,518), the mover's planes (45,071) and
the masses agree. The sphere ray and the masses are at parity, the
capsule ray is 0.8x (the reference's float division by the axis length
against our double), the mover 1.45x. The sphere-against-capsule cast
is 2.5x and the overlap 2x: both are one GJK call on proxies with
radii, where the box-against-box work of the distance layer sat at
1.3-1.5x; the radius handling in `distance.shape_cast` and
`shape_distance` is the place to profile (aephysics#9).

Since aephysics#9's fix, proxies of one or two points (spheres' centres,
capsules' segments) take a closed form (`math.segment_distance`) in place
of GJK, the cache written as GJK leaves it for the time of impact. On the
current toolchain, same run, same hits and sums: the 100,000 shape casts
went from 32.5 ms to 18.6 (the reference's 18.0) and the overlaps from
13.7 to 8.6 (1.46x the reference's 5.9). A test holds the closed form to
GJK on 2,000 pairs to 1e-6.

## compound

`bench/compound.ae` and `bench/compound_box3d.c`: a compound of 2,000
children (1,000 spheres, 500 capsules and 500 instances of one box hull
on a 20 x 10 x 10 grid, two materials) built ten times; 100,000 rays
through it; 100,000 box queries over it; 10,000 sphere shape casts down
through it; 10,000 overlaps and 10,000 mover planes under a transform.

| phase | aephysics | Box3D |
|---|---|---|
| 10 builds (2,000 children) | **9.9 ms** | 14.3 |
| 100,000 ray casts | 75.4 | **25.7** |
| 100,000 box queries | 8.7 | **6.5** |
| 10,000 shape casts | 10.7 | **5.0** |
| 10,000 overlaps | 1.5 | **0.9** |
| 10,000 mover planes | 1.2 | **0.9** |

The same answers: 50,450 ray hits with equal sums of fraction and child
index, 777,892 query visits, 5,098 cast hits, 3,278 overlaps, 5,090
mover planes with equal offset sums. The build is faster here (0.7x;
the content maps are core's LongMap on the hull's and the mesh's own
hash, the reference rehashes every block through a generic table); the
queries, overlaps and movers 1.3-1.6x; the shape cast 2.1x (issue #9's
radius GJK). The ray cast is 2.9x: a probe with a visitor that does
nothing shows the time in `dynamic_tree.tree_ray_cast` itself (77 ms
for 520,000 leaf visits), not in the children -- the tree layer showed
the same cast at 1.9x on a sparser scene, the reference's SIMD slab
test against scalar doubles. The traversal is the place to profile
(aephysics#11). On the current toolchain the rays were down to 39.5 ms,
and the slab test in the traversal takes them to 27.3 (the shape casts
7.6 to 7.0) with the same hits and sums; the reference was not run
again. The compound is 379 KB here against 231 KB there: the
tree's nodes and proxies are our wider doubles and longs, and the
block carries the traversal stack.

## mover

`bench/mover.ae` and `bench/mover_box3d.c`: 1,000,000 solves of a
target against six planes tilted around it (a floor, four walls leaning
in, a soft ceiling), each followed by a velocity clip.

| phase | aephysics | Box3D |
|---|---|---|
| 1,000,000 plane solves and clips | **64.6 ms** | 73.2 |

The same answers: equal sums of the deltas and of the clipped
velocities, 1,662,623 iterations here against 1,662,624 there (one
convergence test on the float's side of the slop). The solver runs
at 0.9x: the reference reads its planes through a pointer per pass
where the loop here indexes the array.

## broad_phase

`bench/broad_phase.ae`: 10,000 dynamic unit boxes on a jittered 25 x 16
x 25 grid at 1.4 spacing over a static ground, the first update finding
every pair, then 20 steps in which every box drifts a little and only
the new pairs come out, each update's keys adopted into the pair set.
The reference finds its pairs inside its world (broad_phase.c filters
through the shapes and creates the contacts itself), so it has no
free-standing counterpart; its pair update is measured against ours
through the world benchmarks once the world steps.

| phase | aephysics |
|---|---|
| 10,000 proxies created | 3.5 ms |
| first update (2,900 pairs) | 2.2 |
| 20 steps of 10,000 moves and an update (757 new pairs) | 91 |

A step is 4.6 ms, most of it the 10,000 proxy moves (a leaf removed and
re-inserted each); the update itself walks only the sibling pairs a
moved node touched. The test checks every update against a brute force
over the boxes.

The hash under the pair set and every map (core's `key_hash`) was
rewritten during this layer: the previous 64-bit mixer multiplied
signed longs, which is undefined in the C underneath, and gcc at -O2
made two inlined copies of it disagree, so a key stored by one copy was
not found by the other. The new mixer stays in 32-bit products; the
mesh builds above moved from 199 to 221 ms and 316 to 335 ms with it.

## mesh_contact

`bench/mesh_contact.ae`: a box, a sphere and a capsule each dragged
100,000 steps across a 100 x 100 wave mesh, riding a hundredth inside
the surface with a small move each step, the manifolds computed every
step. The reference's mesh contact lives inside its world (it needs a
contact, a worker context and the world's material callbacks), so it
has no free-standing counterpart; it is measured against ours through
the world benchmarks once the world steps.

| shape, 100,000 steps | aephysics | per step |
|---|---|---|
| box (0.8 wide): 876,526 clusters, 3.17 M points, 910,432 cache hits | 322 ms | 3.2 us |
| sphere: 127,842 clusters, 129,088 points | 69 ms | 0.7 us |
| capsule: 797,124 clusters, 1.35 M points | 371 ms | 3.7 us |

The wave's cells are half the box's width, so a box straddles several
triangles of different normals and the clusters stay many (the cluster
threshold is cos 5 degrees); the far clip points of a hull face are
kept as speculative ones, as the reference keeps them. The test checks
the seams (a sphere on an interior edge or vertex gives one point), the
cache's persistence and the cull.

## dynamics (bookkeeping, contacts, joints, sensors)

`bench/dynamics.ae` and `bench/dynamics_box3d.c`: ten rounds of a world
with 5,000 dynamic bodies (a box hull and an offset sphere each, the
mass computed from both) and 500 static ones, the mass summed, every
dynamic body's transform set once (its shapes' bounds and proxies
updated), then the world destroyed; then 5,000 cubes resting on a slab
through eleven collide passes with no solve (the reference's step with
a zero time step does exactly that: the pairs, the narrow phase, the
state changes): the first begins every contact, the rest recycle them;
then those cubes chained by 4,999 revolute joints (each created into the
constraint graph and linked into the islands, which merge into one),
then every joint destroyed; then 2,500 sensor spheres over 2,500 static
boxes through eleven sensor passes (each with the pairs and the narrow
phase before it, as the reference's zero-time step runs them).

| phase | aephysics | Box3D |
|---|---|---|
| 5,500 bodies and 10,500 shapes created, 10 rounds | **112 ms** | 120 |
| 5,000 transforms set, 10 rounds | **39** | 55 |
| the world destroyed, 10 rounds | 5.6 | **4.7** |
| first collide: 5,000 contacts begun, islands linked | 7.2 | **4.6** |
| 10 recycling collides | 4.0 | **2.5** |
| 4,999 revolute joints created, 5,000 islands merged into one | **2.9** | 5.7 |
| the joints destroyed | 0.23 | **0.11** |
| first sensor pass: 2,500 begin events | 1.4 | **1.0** |
| 10 more sensor passes | 8.7 | **7.0** |

The same mass sum (53,272.5), the same 5,000 contacts and 5,000
islands, 4,999 joints and one island, 2,500 begin events.
Creation is at parity: the reference's hull database hashes every hull
shape's bytes and refcounts them, which this layer did not do then (a hull
shape kept the pointer it was given; the database came with #147, below).
The transforms are 0.7x: the
reference's b3Body_SetTransform also walks the body's joints, which
arrive with the joint layer. The collide passes are 1.7-1.8x: each
contact is reached through its id into a 300-byte struct here where the
reference's narrow phase prefetches the next contact and packs its
state; the first pass also computes 5,000 hull-hull manifolds (the
distance layer's 1.3-1.5x) and links 5,000 islands. The wide contact
solver will read these arrays, so this is the place to come back to
with the solver's profile. Joint creation is 0.5x: the reference's
b3CreateJoint records the call for its replay and validates the joint
definition's cookie; the destruction is 2x on a tenth of a millisecond.
The sensor passes are 1.2-1.4x: each pass queries the three trees per
sensor and runs GJK on every candidate, the distance layer's gap.

With the hull database (#147, 2026-10-09, Aether 0.795.0, three runs
each, the same session): every hull shape now clones its hull into the
world on its first use and finds it by hash and bytes after, as the
reference does. Creation went from 96.2-97.4 ms to 97.0-99.2, against
the reference's 120.5-123.9: still 0.8x of its time, now for the same
work. The other phases did not move.

Re-measured on 2026-10-05 (main b47a270, Aether 0.779.0), three runs
each, the same session:

| phase | aephysics | Box3D |
|---|---|---|
| 5,500 bodies and 10,500 shapes created, 10 rounds | **106-109 ms** | 120-122 |
| 5,000 transforms set, 10 rounds | **26.5-27.3** | 54.3-54.9 |
| the world destroyed, 10 rounds | 7.9-9.0 | **5.2-5.4** |
| first collide | 4.57-5.21 | 4.61-4.65 |
| 10 recycling collides | 2.46-2.88 | **2.15-2.35** |
| 4,999 revolute joints created | **3.19-3.46** | 5.57-5.82 |
| the joints destroyed | 0.21-0.26 | **0.10-0.16** |
| first sensor pass | **0.99-1.01** | 1.03-1.27 |
| 10 more sensor passes | **5.25-5.42** | 6.99-7.49 |

The collide passes are at parity on the first pass and within 10-20% on
the recycling (#17 closed). The prefetching (#79, #83), the SAT changes
(#87, #94, #101) and #111's union of the contact's caches got them there.
The sensor passes are now ahead. The world's destruction frees 16 MB in
5,088 blocks (an island's body list each, then the large arrays); timed
section by section, it is the freeing of the double-precision records'
memory, with no one culprit.

## contact_solver

`bench/contact_solver.ae` (ours alone: the reference has no solve
without its step, which integrates too; the step's pair comes with the
world layer): 5,000 cubes resting on a slab and 1,000 stacked in pairs,
collided once, then ten steps of the passes as the solver runs them:
the colours' constraints prepared, warm started, four sub-steps of a
biased solve and four relaxes (the relax carries the friction, twist
and rolling), the restitution pass and the impulses stored.

| pass, 10 steps of 6,000 contacts | aephysics |
|---|---|
| prepare | 7.0 ms |
| warm start | 1.9 |
| 4 biased solves | 20.1 |
| 4 relaxes (with friction) | 27.6 |
| restitution | 0.13 |
| store | 2.5 |

About 85 ns per contact per biased solve and 115 ns with friction, on
one core, scalar. The reference solves its convex contacts eight at a
time in SIMD lanes (b3ContactConstraintWide); that path is the layer
to add and measure once the step exists to compare against.

## joint_solver

`bench/joint_solver.ae` (ours alone, as the contact solver's): 5,000
cubes in a row chained by 4,999 joints of one kind, the row given a
sideways velocity gradient, ten steps of the passes: prepared, warm
started, four biased sub-step solves and four relaxes.

| pass, 10 steps of 4,999 joints | revolute (limited) | spherical (cone and twist) | weld | prismatic (limited, sprung) |
|---|---|---|---|---|
| prepare | 4.1 ms | 3.9 | 2.8 | 2.9 |
| warm start | 1.0 | 1.0 | 0.9 | 1.5 |
| 4 biased solves | 24.7 | 21.5 | 22.0 | 19.2 |
| 4 relaxes | 25.2 | 21.7 | 16.0 | 13.6 |

About 0.5 to 0.6 microseconds per joint per solve, on one core. The
reference solves joints the same way (scalar, per graph colour); its
numbers come with the step's pair.

## solver

`bench/solver.ae` and `bench/solver_box3d.c`: the step end to end (the
pairs, the narrow phase, the Soft Step) against the reference's
b3World_Step, one thread, 120 steps of 1/60 with four sub-steps: 5,000
cubes dropped from a metre onto a slab in a 100 by 50 grid (they land,
slide and settle), and 100 stacks of 10 cubes (dynamic pairs in every
colour).

| scene, 120 steps | scalar | lanes in Aether | native lanes | Box3D |
|---|---|---|---|---|
| 5,000 cubes falling onto a slab | 249 ms | **162** | 162 | **161** |
| 100 stacks of 10 cubes | 50 | **35** | 36 | **28** |

The same height sums (2,499.65 and 4,983.87), every body asleep at the
end, the same contact counts (5,000 and 1,000), in every column. The
convex contacts three ways (issue #22's measure): solved one at a time
through `contact_solver` (scalar; 308 and 61 ms before the [build
flags](#build-flags-inlining)); four at a time through
`contact_solver_wide`'s lanes in Aether; and through the same lanes in
`aephysics_native.c`, GCC vector code.

The two lane columns were 230 and 187 until the module's lanes became
the language's `f32x4` (std.lanes, Aether 0.706, #46): four doubles in a
record left to the C compiler to vectorise became four floats in a
register, the constraint became one single-precision record instead of
the module's doubles and a float copy for the solve, and with it went
the pack every sub-step and the unpack before every store. The Aether
lanes are now the native ones' equal on the falling grid and their
better on the stacks, and they compute the same record bit for bit
(`tests/test_contact_solver_wide`: "native vs lanes 0"), so the wide
path is the Aether one and the native vector code goes.

On the falling grid the port is now the reference's equal. The stacks
are the solver's remaining 1.25x.

## physics_world

`bench/physics_world.ae` and `bench/physics_world_box3d.c`: the
reference's own benchmark scenes (its shared/benchmarks.c) stepped by
our world and by b3World_Step, one thread, 1/60 with four sub-steps,
sleeping off as the reference runs them.

| scene | aephysics per step | Box3D per step |
|---|---|---|
| large pyramid: 5,050 cubes on a base of 100, 200 steps | 11.5 ms | **9.5** |
| many pyramids: 196 pyramids of base 10, 10,780 cubes, 100 steps | 27.2 | **20.7** |
| joint grid: 10,000 spheres on 19,800 spherical joints, 100 steps | 13.1 | **10.8** |

The pyramids were 12.5 and 28.4 against 8.9 and 19.3 before the wide
constraint became one single-precision record in the module's own lanes
(#46): 1.40x and 1.47x to 1.22x and 1.31x.

### Against Box3D main (e77352c, 2026-10-04)

The reference pin moved from `f555ee4` to `e77352c` (#86). Upstream's
optimization commits since the old pin (#161, #168, #170) and its AVX2
dispatch (#174, picked at run time when the processor has it) make main
much faster. aephysics has ported every behaviour change and the
optimizations that measured faster here (#83-#94).

All three engines ran back to back, one thread, all three scenes in one
process each, two rounds. That mode inflates the later scenes for every
engine compared with running each scene alone, so read across the rows,
not against the table above:

| scene | aephysics | Box3D `f555ee4` | Box3D `e77352c` |
|---|---|---|---|
| large pyramid | 9.84-10.23 ms | 9.09-9.34 | **5.38-5.69** |
| many pyramids | 32.2-37.4 | 27.2-29.6 | **12.5-13.3** |
| joint grid | 27.1-30.6 | 21.0-21.6 | **14.4-15.5** |

Box3D's large pyramid stage by stage, old pin against main. The gain is
the eight-wide (AVX2) contact stages:

| stage | `f555ee4` | `e77352c` |
|---|---|---|
| collide | 1.06 ms | 0.80 |
| prepare | 1.26 | 0.60 |
| warm start | 1.17 | 0.55 |
| solve | 1.76 | 0.92 |
| relax | 2.24 | 1.02 |
| store | 0.48 | 0.38 |

Matching that needs eight float lanes: Aether 0.788 has them (aether#2428),
and the solver uses them (below, "Eight lanes").

### Eight lanes (2026-10-07, #96)

Aether 0.788 has `f32x8` (aether#2428) and the wide contact solver is
written in it: eight contacts to a slot, one 256-bit register a lane
group when built with AVX2 (`AETHER_AEPHYSICS_CFLAGS=-mavx2`), two
four-lane halves otherwise. Every lane computes what it computed at four,
so the checksums are the same bits at either width and either build.

The reference's three scenes, interleaved, one thread, the reference at
`e77352c` (its AVX2 path picked at run time):

| scene | Box3D `e77352c` | aephysics, four lanes | aephysics, eight lanes, AVX2 |
|---|---|---|---|
| large pyramid | 5.86-6.45 ms | 10.76-11.57 | 9.73-9.93 |
| many pyramids | 15.1-17.7 | 26.5-28.1 | 23.8-25.3 |
| joint grid | 11.1-11.3 | 12.5-13.3 | 12.2-12.7 |

Without AVX2 the eight-lane build steps as the four-lane one did, as the
lanes promise. With it the large pyramid's contact stages, against the
reference's:

| stage | four lanes | eight lanes, AVX2 | Box3D `e77352c` |
|---|---|---|---|
| prepare | 1.28 ms | 1.17 | 0.64 |
| warm start | 1.04 | 1.06 | 0.60 |
| solve | 1.97 | 1.52 | 0.98 |
| relax | 2.39 | 1.63 | 1.06 |
| store | 0.66 | 0.70 | 0.43 |

The solve and relax gain a quarter and a third; the warm start, nearly all
gather and scatter, nothing. What is left is the bodies' states: ours are
doubles, converted lane by lane into the floats the lanes hold and back,
where the reference's are floats it loads and transposes (#95).

On Windows, before Aether 0.793, the AVX2 build needed GCC 16: MinGW GCC
15.2 spilled 256-bit values with aligned moves to a stack it could not
align to 32 bytes, and the program faulted (aether#2476). Aether 0.793
fixes that; MinGW GCC 15.2 now builds and runs it with the same checksums.

### Body states in float (2026-10-07, #95)

The solver's body states (velocities, the step's change of position and
rotation) are single precision now, laid out as the reference's
`b3BodyState`: 64 bytes a body, one cache line, where the doubles took
136 over three. The lanes gather them without a conversion and scatter
them back the same way; the scalar solvers and the integration widen to
double for their arithmetic and narrow on the store, as the reference
computes in float throughout. Positions stay double.

Interleaved, one thread, the same machine minutes apart:

| scene, ms per step | doubles, AVX2 | floats, AVX2 | doubles | floats |
|---|---|---|---|---|
| large pyramid | 8.18-8.69 | 7.71-8.00 | 8.78-8.99 | 8.24-8.76 |
| many pyramids | 19.9-20.9 | 18.8-19.7 | 22.0-24.3 | 20.0-22.3 |
| joint grid (pinned, best of 8) | 16.59 | 16.57 | 17.48 | 17.13 |

The large pyramid's stages in AVX2: warm start 0.91-1.00 to 0.76-0.78 ms,
solve 1.43-1.46 to 1.20-1.22, relax 1.57-1.62 to 1.30-1.34. The joint grid
is level: its joints widen what they read and narrow what they write.

The results change, as rounding a velocity to float each sub-step must:
the falling ragdolls sleep at step 298 (307 in doubles), the soak's
fastest body and overlaps are unchanged to the printed digits, and every
check holds. `tests/golden/determinism_trace.txt` is the new record (#125).

### Manifolds and contacts in float (2026-10-07, #121, #37)

The stored manifold and the contact's cached values are single precision
now, the reference's `b3ManifoldPoint` and `b3Manifold` byte for byte
(56 and 268 bytes, from 104 and 504) and its cached rotations, relative
pose, friction, restitution, rolling resistance and tangent velocity
(the contact 344 bytes to 256; the reference's is 216). The narrow phase
still computes in double and narrows once as it stores; the recycling,
the prepare and the store, which read and write these records for every
contact every step, move half the bytes, and the lanes load them with no
conversion.

Interleaved, AVX2 builds, one thread, ms per step (a noisy machine; read
across a row):

| scene | main (float states) | + float manifolds | + float contacts |
|---|---|---|---|
| large pyramid | 9.83-10.43 | 8.60-11.40 | 8.76-10.36 |
| many pyramids | 25.1-26.3 | 22.1-23.7 | 21.1-22.7 |
| collide, many pyramids | 5.71-6.38 | 4.59-4.94 | 4.04-4.47 |
| prepare, many pyramids | 3.64-3.81 | 2.75-2.87 | 2.45-2.84 |
| store, many pyramids | 1.68-1.86 | 1.25-1.38 | 1.23-1.38 |
| joint grid (pinned, best of 8) | 12.25 | 12.19 | -- |

The collide phase on the many pyramids is a quarter shorter, the
prepare a quarter, the store a quarter; the joint grid, which has no
contacts, is level. The soak test against the reference stays as close
as it was (seed 1's farthest body 6.89911 m against 6.89907), and the
determinism golden is regenerated for the new rounding.

### Body sims in float (2026-10-07, #121, #37)

`BodySim` keeps its world positions in double (the origin's transform,
the centre of mass and the time of impact's start centre) and the rest
in single precision as the reference's `b3BodySim` does: the inverse
inertias, the local centre, the extents, the forces, the dampings and the
start rotation. It shrinks from 424 bytes to 272 (the reference's is 216,
its positions in float), and what the recycling and the prepares read
comes first.

A quiet machine, AVX2 builds, interleaved, ms per step:

| scene | main | float body sims | Box3D `e77352c` |
|---|---|---|---|
| large pyramid | 7.29-7.37 | 7.04-7.13 | 5.54-5.74 |
| many pyramids | 16.5-16.9 | 16.1-16.3 (15.6 best) | 13.0-13.8 |
| joint grid | 11.66-11.77 | 11.68-11.98 | 10.63-10.76 |

Collide is 7% shorter and the prepare 10%; the velocity integration a
few percent longer (it widens the inertias for the gyroscopic solve, the
reference's algorithm in double). After this morning's #124, #126, #127
and this, the reference's three scenes stand at 1.25x, 1.2x and 1.1x its
AVX2 build, from 1.8x, 1.8x and 1.2x.

### The collide pass as the reference keeps it (2026-10-09, #121)

Two pieces of `e77352c`'s collide pass were not ported until now, and
both are about what a contact reaches without going through anything
else:

- A contact keeps its bodies' sims as indices (the reference's
  `encodedBodySimA/B`): the awake set's index for an awake body,
  -(index + 2) for a static one, `NULL_INDEX` for any other. They are
  kept current wherever a sim moves: a contact made or put into the
  graph, a body woken or put to sleep, a sim swapped into the place of a
  destroyed or transferred body's. The collide pass and the contact
  prepares read them where they used to go from the shape to the body,
  its solver set and its sim, and rewrite the indices every step. A
  sleeping body's sim, which a non-touching contact may still need, is
  found through the body, as the reference's `b3ResolveContactBodySim`
  does. `validate_solver_sets` checks every contact's indices against its
  bodies (the reference's `b3ValidateSolverSets`), and
  `test_encoded_sims` in `tests/test_edge_cases.ae` runs every path that
  moves a sim with that check after each step: leaving out the refresh
  on a destroy, or on a wake, fails it.
- The shapes' fat boxes live in the world's `fat_aabbs`, by shape id (the
  reference's `fatAABBs`), not in the shapes: the first test of every
  contact, whether its proxies still overlap, reads two entries of a
  dense array instead of two shapes, and a recycled contact never
  touches its shapes at all.

Nothing is computed differently: the golden trace and every checksum are
the same. A quiet machine, pinned to one core, 5 runs each rotated, ms per
step (range and median):

| scene | main | this change | Box3D `e77352c`, AVX2 |
|---|---|---|---|
| large pyramid | 6.50-7.29 (6.81) | 6.27-8.85 (6.47) | 5.28-5.80 (5.39) |
| collide | 1.00-1.08 | 0.81-0.85 | 0.81-0.94 |
| many pyramids | 14.66-17.10 (14.86) | 13.43-15.02 (14.34) | 11.73-13.83 (12.40) |
| collide | 2.49-2.97 | 1.81-1.97 | 1.97-2.36 |
| joint grid | 10.62-10.91 | 10.76-11.00 | 10.25-10.39 |

The collide pass is level with the reference's on the large pyramid and
ahead of it on the many pyramids. The mixed pile (`bench/soak.ae`, awake,
6 runs): 2.58-2.64 ms per step to 2.52-2.55 against the reference's
1.99-2.02, its collide 0.59-0.60 to 0.52-0.53 against 0.42-0.43; more of
that pile's contacts compute their manifolds afresh every step, and the
narrow phase of its mixed pairings is in double. The scenes now stand at
1.2x, 1.15x and 1.05x the reference, the mixed pile at 1.26x. What is left
is in the lanes (warm start, solve, relax: the transpose of aether#2550),
the prepare, and the pairs (the tree in double, kept for large worlds).

### The joint grid's warm start (2026-10-08, #121)

The joint grid's solve and relax were already ahead of the reference's;
its gap was the warm start and the prepare. Two changes, neither of which
moves a bit of any result:

- `JointSim` keeps the bodies' world inertias in float, as the body sims
  hold them, and the joint solvers widen them where they read them. They
  were floats widened at the prepare, so nothing rounds differently, and
  the record shrinks from 912 bytes to 840.
- The spherical joint's warm start adds its angular impulses (the
  spring's, the motor's, the cone's and the twist limits') only when one
  of those parts is on. Each is zeroed when its part is off, so the sum
  it skips is exactly zero; a plain point joint, the grid's, no longer
  reads the 120 bytes of impulses and axes behind it.

Pinned to one core, 8 runs each interleaved, ms per step:

| | min | median |
|---|---|---|
| main | 11.23 | 11.91 |
| this change | 10.78 | 10.90 |
| Box3D `e77352c`, AVX2 | 10.21 | 10.34 |

Stage by stage, three rounds:

| stage | main | this change | Box3D |
|---|---|---|---|
| prepare joints | 1.10-1.23 | 0.93-0.95 | 0.51-0.58 |
| integrate velocities | 1.21-1.25 | 1.20-1.22 | 1.09 |
| warm start | 1.97-2.23 | 1.37-1.40 | 1.17-1.26 |
| solve | 3.23-3.48 | 3.14-3.19 | 3.32-3.34 |
| integrate positions | 0.30-0.31 | 0.30-0.31 | 0.20 |
| relax | 3.12-3.36 | 3.06-3.11 | 3.22-3.23 |

The grid stands at 1.05x the reference, from 1.1x. Two more things were
tried and dropped. Keeping the spherical joint's frames, impulses, axes
and masses in float, as the reference does (a 664-byte record), took the
warm start only to 1.5-1.6 ms and cost the solve and the relax 0.3 ms
each: the solve is bound by its chain from the impulse to the
velocities, and that chain gains a narrowing and a widening every
iteration. Computing the limits' axes only for a joint with a limit
gained nothing, since GCC already sinks them. What remains (the prepare,
the two integrations, a fifth of the warm start) is the arithmetic in
double over float records, each read widened and each store narrowed,
where the reference computes in float throughout; a line-level sample
of the warm start puts a fifth of it in those conversions.

### The joint grid, stage by stage (2026-10-05)

The joint grid has no contacts, so the eight-wide lanes don't explain its
gap. It is the scalar spherical joint, the same code as the reference's.
Each scene run alone (`AEPHYSICS_BENCH_SCENE=grid`), one thread:

| stage | aephysics before | aephysics after | Box3D `e77352c` |
|---|---|---|---|
| prepare joints | 1.21-1.42 ms | 1.27-1.49 | 0.61 |
| integrate velocities | 1.25 | 1.25 | 1.15 |
| warm start | 2.09-2.95 | 2.04-2.39 | 1.31 |
| solve | 4.36-4.98 | 3.90-4.14 | 3.33 |
| relax | 4.21-4.88 | 3.88-4.14 | 3.22 |
| step | 14.4-17.0 | 13.6-14.7 | 10.4-10.6 |

"After" is #107's layout. The solve and relax were reading about eleven
cache lines per joint, because what they need was spread through the
records. `JointSim` kept the local frames (read only by the prepare)
between its header and the masses, and `SphericalJoint` kept the enable
flags, tested first, 536 bytes in. `JointSim` now puts the solve's fields
first: kind, masses, inertias, softness and the joint event thresholds.
The kind's data comes next, and the frames and settings go last.
`SphericalJoint` puts its flags, body indices, impulse, frames and centre
delta first, then what the warm start reads. The arithmetic is unchanged
and the height sum is the same.

`BodySim` now starts with what every constraint prepare reads: the
transform, centres, inverse mass and world inertia, in three lines
instead of five. That took the joint prepare from 1.43-1.49 to 1.26-1.37 ms
and the many pyramids' wide prepare from 3.53-3.60 to 3.38-3.49. The
large pyramid was about even.

Then #108: the profile put a sixth of the joint grid in
`point_mass_matrix`, a real call (GCC didn't inline it) forming
`skew(r) i skew(r)` through two full 3x3 products per body. It now leaves
out the products with skew's zeros. Every surviving term is the one
`mul_mm` forms, added in the same order, and adding an exact zero product
changes nothing, so the matrix is the same to the bit
(`tests/test_joint_solver.ae` checks 2,000 random cases). Joint grid,
interleaved, 4 rounds:

| stage | before | after | Box3D `e77352c` |
|---|---|---|---|
| solve | 3.87-4.23 ms | 3.09-3.38 | 3.33 |
| relax | 3.87-4.22 | 3.01-3.22 | 3.22 |
| step | 13.6-14.5 | 11.5-12.7 | 10.4-10.6 |

The joint solve and relax are now level with the reference's. The warm
start (1.9-2.2 ms against 1.31) and the prepare (1.2-1.4 against 0.61)
are what's left.

What's left of the gap is the records' size in double precision. Our
`JointSim` is about 900 bytes, against the reference's float union. A
`BodyState` is 112 bytes against 64.

Before #107, `AEPHYSICS_STAGES` never reset its clocks between scenes. A
benchmark's second and third scenes reported averages over every step
since the start, so the joint grid showed a wide prepare and a store
although it has no contacts. Stage figures for the many pyramids and the
joint grid from before then (in this file and on the issues) carry the
earlier scenes' stages. The large pyramid, which runs first, was right.

### Stage by stage

`AEPHYSICS_STAGES=1` times every stage a worker runs and prints the
per-step averages; the world's own profile carries the phases around them,
and `bench/physics_world_box3d.c` prints the reference's `b3Profile`, which
names the same stages. So the two columns are the same run, stage for
stage, rather than two totals. The large pyramid, one thread:

| stage | aephysics | Box3D | difference |
|---|---|---|---|
| pairs (broad phase) | 0.32 ms | 0.22 | +0.10 |
| **collide (narrow phase and recycling)** | **2.17** | **1.04** | **+1.13** |
| **prepare constraints** | **2.07** | **1.26** | **+0.82** |
| integrate velocities | 0.57 | 0.58 | 0.00 |
| warm start | 1.13 | 1.15 | -0.02 |
| solve (biased) | 1.92 | 1.75 | +0.17 |
| integrate positions | 0.11 | 0.11 | 0.00 |
| relax (no bias) | 2.43 | 2.24 | +0.20 |
| restitution | 0.01 | 0.01 | 0.00 |
| store impulses | 0.76 | 0.44 | +0.31 |
| step | 11.9 | 9.1 | +2.8 |

### Manifolds from blocks

The line profile of the collide pass (`scripts/profile.sh` samples mapped to
source lines with `addr2line`) put 72% of the recycling's samples on two
lines: the first read of a contact's manifold and the first read of its
points. The arithmetic is the reference's, operation for operation; the
difference was where the manifolds were. The port allocated each contact's
manifolds from the heap one by one, so the manifolds of neighbouring
contacts were anywhere, and every pass that walks the contacts -- the
collide, the prepare, the store -- missed the cache on each. The reference
hands them out of a block allocator per manifold count
(`b3AllocateManifolds`), and so does the port now
(`basics.BlockAllocator`, a port of `block_allocator.c`, held by the world
behind a spinlock since the narrow phase runs on every worker).

The large pyramid, the two builds run in turn, four rounds:

| | ms per step |
|---|---|
| manifolds from the heap | 11.57, 11.34, 11.36, 11.65 |
| manifolds from blocks | **11.17, 11.19, 11.36, 11.23** |

and stage by stage, collide 1.94-2.02 to 1.55-1.72 ms, prepare 1.87-1.95
to 1.75-1.81, store 0.64-0.68 to 0.60-0.64. The same height sum; the
suite passes.

A probe that never reused a freed manifold -- every allocation the next
slot of one long run, in the order the contacts were made -- measured 10.7
to 11.3 in the same rounds, so the layout has more in it than the
allocator gives: a freed slot is reused last-in first-out, which is the
reference's behaviour and scatters the order a little. The reference's own
note on the contact (`todo embed single manifold`) points at the rest: a
contact with one manifold carrying it inline, where the pass is already
reading.

Two stages are seven tenths of the whole difference: the **collide pass**
(#17) and the **prepare**. Everything the lanes touch -- warm start, solve,
relax, restitution, integrate -- is within two tenths of a millisecond of
the reference, and the warm start is ahead of it. That is what #48 bought
and where the port stands: the solve is the reference's equal, and what is
left is the narrow phase and the work of filling the constraints.

The same height sums (167,556, 37,695 and -496,893), contact counts
(14,950 and 28,420) and joint count. One run of the pair, on a machine
whose other work moves both columns by 10-20% between runs (the joint
grid has measured 11.1 to 14.1 ms, the reference 9.1 to 11.8): the
ratios hold, 1.1x on the joint grid (no contacts: single against
double precision and what the emitted C still loses) and 1.4-1.5x on
the pyramids (14.1 and 31.6 before the native prepare, 1.6x; 24.5 and
53.0 before the wide path and the flags, 2.2-2.4x; 17.1 and 41.5
before the parallel layer's stack allocator stopped zeroing).
`AEPHYSICS_BENCH_SCENE=pyramid scripts/profile.sh bench/physics_world.ae`
on the large pyramid alone, and the reference's benchmark under the
same sampler (`tools/sampler.c` linked into its C), ms per step:

| stage | aephysics | Box3D |
|---|---|---|
| contact solve (with the gather and scatter) | 4.8 | 4.5 |
| contact prepare | 2.1 | 1.3 |
| narrow phase and recycling | 2.0 | 1.2 |
| warm start | 1.0 | 0.7 |
| unpack | 0.3 | -- |
| the solver's own stages (integrate, finalize, blocks) | 1.7 | 1.0 |
| store | 0.3 | 0.5 |
| step | 12.5 | 9.7 |

The solve is at parity: the same lanes, the same precision. The
prepare is the native file's now (issue #37): the module used to write
a lane at a time into its double block and the file packed the block
to floats, a millisecond a step of packing on this scene; the prepare
writes the floats itself, reading the module's structures through the
field offsets the module measures at start, and computes in doubles as
the module did, operation for operation, so the lanes are the same to
the bit (test_contact_solver_wide's native-against-lanes figure is
unchanged, 3.87e-5, and the determinism traces are). What is left is
the prepare's own writes (a lane at a time, as the reference's), the
narrow phase in doubles (issue #17) and the solver's stages.

## parallel

`bench/parallel.ae` and `bench/parallel_box3d.c`: the three scenes
above by worker count, ours through `WorldDef.worker_count` and the
reference's through `b3WorldDef.workerCount` on its built-in
scheduler, sleeping off, ms per step; 1, 2, 4 and 8 workers and the
machine's 24 processors. The height sums are the same at every count
on both sides.

| scene | workers | aephysics | Box3D |
|---|---|---|---|
| large pyramid | 1 | 13.3 | **9.1** |
| | 2 | 8.0 | **4.8** |
| | 4 | 4.6 | **2.9** |
| | 8 | 3.3 | **2.0** |
| | 24 | 2.9 | **1.8** |
| many pyramids | 1 | 32.0 | **20.6** |
| | 2 | 17.6 | **10.4** |
| | 4 | 10.8 | **5.3** |
| | 8 | 6.8 | **3.5** |
| | 24 | 5.6 | **2.8** |
| joint grid | 1 | 12.2 | **11.4** |
| | 2 | 6.2 | **5.6** |
| | 4 | 3.8 | **3.3** |
| | 8 | 2.4 | **2.1** |
| | 24 | 2.2 | **1.6** |

The scaling is the reference's (4.0x, 4.7x and 5.1x at eight workers
against its 4.4x, 5.8x and 5.4x) and the ratio between the columns at
eight workers is the single-thread one, so what is left is the
per-thread work, not the layer. The profile the world keeps
(`physics_world.get_profile`, the reference's b3Profile) says where
the step goes at eight workers on the large pyramid: constraints 2.2
ms (the stages), collide 0.5, pairs 0.3 (the broad phase, serial here
and a task in the reference), transforms 0.14, setup 0.01.

Two things the layer found on the way. A task on a fresh thread
(std.worker's run_detached spawns one per call) costs 180 us a round
of seven; the scheduler now makes its threads once and they wait on a
semaphore, and a round is 8 us. And the stack allocator zeroed every
allocation -- the constraint blocks are tens of megabytes a step --
where the reference's does not: a millisecond a step on the pyramids,
gone, with the memory poisoned under the determinism scenes to show
nothing reads it before writing.

## human

`bench/human.ae` and `bench/human_box3d.c`: the reference's "rain"
benchmark (shared/benchmarks.c, its shared library linked for the
figure and the scene): a ten by ten grid of cells, each a grid mesh with
a torus on it; every 48 steps a column of cells gets three ragdolls
(twelve capsule bones, eleven joints with limits, springs and motors)
dropped from twenty metres, the columns recycled once full. 400 steps
of 1/60 with four sub-steps, one thread.

| | aephysics | Box3D |
|---|---|---|
| 400 steps, 3,700 bodies and 4,200 joints at the end | 4.61 ms per step | **4.40** |
| 2026-12-21, with #409's joint lanes (56f4964) | 4.26 | 4.60 |
| 2026-12-21, and #443's body lanes | **4.07** | 4.60 |

On 2026-12-21 the rain was measured again, pinned to one core at high
priority, best of five rounds, interleaved with the same Box3D binary
(built 2026-10-05). The machine was slower that day, so Box3D's own time
is 4.60 there against 4.40 above; the ratios are what compare. A
graph colour's motor, revolute and spherical joints solved four at a
time in double lanes (#409) brought aephysics to 0.93x, and the awake
bodies integrated eight at a time in float lanes (#443) to 0.89x. Both
are bit for bit with the scalar paths. Medians: 4.47, 4.42 and 4.67.

At first it was 1.05x, the closest pair yet: the step is joints and capsule contacts,
which the flags of PR #24 and the lanes of PR #25 brought to parity,
and the meshes' contacts, the bookkeeping of 300 figures created and
destroyed in turn. Both build the same 3,700 bodies and 4,200 joints
on the same steps; the resting state differs (7,208 contacts and 2,892
awake against 6,831 and 3,144, the moved bodies' height sum 24,019
against 24,187): eight figures tumbling for six seconds is chaotic,
and single against double precision parts them, where the resting
pyramids of physics_world agree to six digits.

Checked again on 2026-10-05, when the rain ended at 6,062 contacts
against 6,831. Traced every 10 steps, the counts agree within 1% through
the fall and part at the first landing (step 120: 1,700 against 1,805),
when the figures hit the top of the tori. One figure dropped on one cell
follows Box3D to four digits until it lands. From there, both engines
split between staying on the torus and sliding off it with the drop
point: over eleven offsets, Box3D stays on top three times and
aephysics four. Groups of three, dropped at sixteen offsets, end with
34 to 93 contacts in Box3D and 47 to 138 here, and ours has the
larger sum (1,373 against 1,074). No figure falls through a mesh in
either engine. The rain's total is chaos, not a contact difference.

## soak (a mixed pile)

`bench/soak.ae` against `bench/soak_box3d.c` (2026-10-07, i7-13700K, one
thread, Box3D `e77352c` with its AVX2 dispatch): 2,048 bodies of every
convex kind -- boxes, spheres, capsules, hulls of twelve random points,
restitution up to 0.6, a little rolling resistance -- thrown spinning
from eight layers into a walled pen, 600 steps, the same dice drawn in
the same order in both. The reference's own benchmarks are cubes; this is
the pile a game throws.

| | Box3D `e77352c` | aephysics (eight lanes, AVX2) |
|---|---|---|
| sleeping, ms per step | 1.25-1.48 | 2.33-2.39 |
| awake throughout, ms per step | 2.26-2.43 | 3.49-3.93 |
| pairs | 0.08 | 0.12 |
| collide | 0.53-0.58 | 0.89-0.93 |
| solve (constraints) | 1.64-1.76 (1.42-1.52) | 2.49-2.88 (2.22-2.61) |
| transforms | 0.21-0.23 | 0.25 |
| height sum, contacts | 618.6, 9,061 | 621.9, 8,927 |

Awake, the like-for-like cost, we are 1.5-1.7x the reference, the gap in
every phase: the solve's share is the body states' gather and scatter in
doubles (#95), the pairs, the narrow phase of the mixed pairings and the
transforms are their own (#121).

Both piles are asleep by step 500 now. Before #134, a random hull resting
on an edge could rock between two faces for good, in the reference as in
ours (replayed from the same state, both cycle every 400 steps to five
digits): when the floor's manifold flipped to the other incident face, the
corner coming down was not among the old manifold's points and was found
up to 2.5 cm deep, the soft contact pushed it out, lifting the body, and
it fell back the other way, the energy the impact took given back as
height. Which body in a pile ended up so was chaos, so the reference's
pile slept at step 500 and ours at 1,150, then 800. The face contact now
takes the hull's vertices already within the speculative distance over
the reference face, the corner lands speculatively, and our pile sleeps at
step 500 as the reference's does; the benchmark checksums are unchanged.

`tests/test_soak.ae` holds the small version to account on four seeds
(64 bodies, 900 steps), and the reference's port on the same dice agrees
with it nearly to the digit: the same starting energies to the joule,
none ever gained, the fastest body 11.3546 m/s on seed 1 in both, the
deepest overlap in the fall 0.160931 m against our 0.160922 (dynamic
bodies have no continuous collision in either, so a body meeting another
at 9 m/s is a step's 15 cm in before its contact exists), the farthest
body 6.8991 m against 6.8992, at rest 0.8-4.7 mm against our 0.6-5.0,
every body asleep at the end in both.

## suite (the reference's benchmark suite)

The rest of the reference's `benchmark/main.c` (#141): its nine other
scenes, built by its own functions (`shared/benchmarks.c`, `e77352c`, the
release sizes) in `bench/suite_box3d.c` and by their port in
`bench/suite.ae`, each run as the reference's runner runs it: the scene's
own step before every step, the first step untimed. One thread, pinned to
a core, the better of two runs, ms per step:

| scene | aephysics | Box3D `e77352c`, AVX2 | | height sum, contacts (ours / reference) |
|---|---|---|---|---|
| convex_pile: 5,120 of PEEL's 32-point convexes | 11.89 | 9.84 | 1.21x | 37,935 / 37,950; 51,767 / 51,706 |
| junkyard: 10,584 rocks swept by a kinematic cylinder | 22.69 | 21.80 | 1.04x | 85,925 / 90,716; 195,896 / 193,126 |
| large_world: a million static boxes, 100 spheres dropped | 0.0109 | 0.009 | 1.21x | 76.189 / 76.189; 380 / 380 |
| sleep: ten pyramids, one woken each step | 2.18 | 1.80 | 1.21x | 14,322.8 / 14,322.8; 5,890 / 5,890 |
| spinner: 1,500 spheres churned in a cylinder mesh | 3.46 | 3.17 | 1.09x | 19,206 / 19,059; 7,496 / 7,564 |
| trees25 | 1.45 | 1.25 | 1.16x | 43.99 / 44.48; 1,112 / 1,103 |
| trees50 | 0.543 | 0.513 | 1.06x | 45.59 / 45.60; 1,106 / 1,100 |
| trees100 | 0.310 | 0.299 | 1.04x | 45.20 / 45.33; 1,100 / 1,100 |
| washer: 8,000 cubes in a kinematic drum | 16.87 | 15.14 | 1.11x | 91,422 / 85,532; 41,649 / 43,736 |

Where nothing is chaotic the two agree: the large world and the sleep
scene to the printed digit, the spinner's motor angle after 800 steps to
five (-0.157365 against -0.157361). The piles that tumble (the junkyard,
the washer, the spinner's spheres) part at the rounding of the first
collisions and end in different heaps of the same size. The reference's
trees25 warns that a mesh query filled its 256-triangle buffer; ours has
no such cap, hence its nine more contacts.

The SAT runs (`shared/sat_benchmark.c`): 1,000 pairs of each hull pairing
placed half the speculative distance apart, the best of four runs of
twenty repeats, microseconds a query, ours / the reference's:

| pair | GJK cold | GJK warm | SAT | SAT, no inscribed-sphere bound |
|---|---|---|---|---|
| complex/complex | 0.654 / 0.618 | 0.212 / 0.196 | 1.78 / 0.954 | 16.3 / 6.08 |
| complex/rock | 0.433 / 0.411 | 0.139 / 0.129 | 1.02 / 0.645 | 5.63 / 2.76 |
| complex/cylinder | 1.13 / 1.09 | 0.380 / 0.361 | 2.78 / 1.07 | 14.9 / 6.00 |
| rock/rock | 0.240 / 0.225 | 0.080 / 0.073 | 0.560 / 0.379 | 1.99 / 1.18 |
| rock/cylinder | 0.944 / 0.842 | 0.296 / 0.273 | 1.58 / 0.738 | 5.18 / 3.02 |
| cylinder/cylinder | 1.45 / 1.41 | 0.485 / 0.474 | 4.77 / 1.41 | 13.3 / 7.48 |

GJK is within 3-12% of the reference's. The separating axis test is
1.5-3.4x: the reference's is the wide one of `convex_manifold_wide.inl`
(the hull's vertices as eight-lane rows, the edge candidates filtered and
sorted before any is tested), ours the four-lane edge pass of an earlier
reference. That is the convex pile's gap, and #150. Across the scenes the
pairs phase is 1.4-1.6x the reference's (2.59 against 1.63 ms on the
convex pile): the broad phase's boxes are double, where the reference
keeps float boxes rounded outward even in its large-world build (#151).
Both are taken up below.

### The pairs phase and the wide separating axis test (2026-10-09, #151, #150)

The tree's boxes are single precision now, rounded outward from double
as the reference's large-world build rounds them: 32-byte nodes, the
world's fat boxes in float, the insertion costs and the rays measured on
the widened boxes. Measured alone, that did not move the pairs phase
(main 1.64-1.82 ms on the convex pile, the float boxes 1.68-1.77). The
profile said why: two thirds of the walk's samples were the pair set's
probe, a cache miss on every candidate in a table larger than the
caches. The reference batches its candidates and prefetches every slot
before it probes any (b3FlushCandidatePairs); so do we now, 32 at a
time, and the walk reads a leaf's shape index from the node instead of
the proxy array. The pairs phase, ms per step, the better of two pinned
runs, Box3D `e77352c` AVX2 and ours AVX2 alternating, one session:

| scene | Box3D | before | after |
|---|---|---|---|
| convex_pile | 1.24 | 1.82 | 1.44 |
| junkyard | 2.00 | 2.88 | 2.21 |
| washer | 1.83 | 2.65 | 2.21 |
| spinner | 0.284 | 0.403 | 0.353 |

The separating axis test reads the hulls' new single-precision rows:
support searches eight vertices a pass (a hull of 16 vertices or fewer
is searched one vertex at a time in double, where the lanes' reduction
cost more than it saved), edge candidates culled with the stored
cosines and again by the best faces' probe points, edge pairs eight a
pass with the axis and separation in lanes. Every winner is measured
again in double, so the golden trace did not change. The SAT runs,
microseconds a query, before / after / the reference:

| pair | SAT | SAT, no inscribed-sphere bound |
|---|---|---|
| complex/complex | 1.76 / 1.60 / 0.95 | 16.2 / 12.9 / 6.01 |
| complex/rock | 1.00 / 1.04 / 0.63 | 5.57 / 5.11 / 2.73 |
| complex/cylinder | 2.77 / 2.02 / 1.06 | 14.8 / 12.8 / 5.98 |
| rock/rock | 0.545 / 0.600 / 0.375 | 1.91 / 1.93 / 1.17 |
| rock/cylinder | 1.51 / 1.34 / 0.74 | 4.88 / 4.80 / 3.01 |
| cylinder/cylinder | 4.73 / 2.58 / 1.41 | 13.0 / 10.2 / 7.42 |

(The rock rows were measured before the small-hull search went back to
double; the rocks have ten vertices and take that path now.) The rest of
the gap is the work around the lanes that the reference does in lanes
too: the face dots, B taken into A's frame, A's edges gathered, and the
reduction of a support search's lanes, which std.lanes cannot do in one
step yet (aether#2603, aether#2550). #150 stays open for it.

The whole step with all of it, ms per step, the better of two runs, ours
before and after (that session was noisier for both engines, so the
ratio to the reference is from the table above): convex_pile 11.84 to
11.26, junkyard 28.3 to 25.0, washer 17.6 to 16.7, spinner 4.31 to 4.08,
sleep 2.40 to 2.33, large_world 0.0114 to 0.0111, trees25 1.589 to 1.587,
trees50 0.573 to 0.590, trees100 0.334 to 0.334. The trees scenes pay for
the outward rounding: their fast shapes leave their fat boxes every
step, and each new box is rounded (the inline, branch-free bit step of
nextafterf); a tree query no longer rounds at all, the double box
compared against the widened nodes.

### The reference's wide SAT, the lanes transposed, the width at run time (2026-10-20, #150, #121, #156)

Aether 0.835.0 brought what the last section waited on: lane moves
(aether#2550), bit casts and a horizontal minimum (#2603), and a module
imported a second time at `@target("avx2")` (#2607).

The separating axis test is now Box3D's wide one line for line
(`aephysics.sat`, after `convex_manifold_wide.inl`), in single precision
from the hulls' rows. The support search keeps the vertex index in the low
seven mantissa bits, so one horizontal minimum gives the vertex, for every
hull size. The face dots and B's frame are taken in lanes, the edge pairs
eight at a time, and the improving lanes are reduced in order. The double
recompute is gone, which is what changed the golden trace (the wave pile
now sleeps at step 320, where it slept at 326; Box3D's own sleeps at 314).
Microseconds a query, ours before (2026-10-20, the old test) / ours after /
the reference in the same run as after, AVX2:

| pair | SAT | SAT, no early return |
|---|---|---|
| complex/complex | 1.83 / 1.32 / 0.95 | 15.6 / 7.43 / 6.15 |
| complex/rock | 1.18 / 0.89 / 0.65 | 5.63 / 3.44 / 2.75 |
| complex/cylinder | 2.33 / 1.56 / 1.06 | 15.1 / 7.34 / 6.14 |
| rock/rock | 0.61 / 0.52 / 0.39 | 2.17 / 1.53 / 1.23 |
| rock/cylinder | 1.55 / 1.06 / 0.76 | 5.92 / 3.64 / 3.05 |
| cylinder/cylinder | 2.98 / 2.02 / 1.41 | 11.6 / 8.47 / 7.62 |

The convex pile (5,120 hulls), ms per step, the best of three alternated
pairs: collide 7.65 to 7.07, step 11.32 to 10.74. Box3D in the same
period: collide 5.81-5.88, step 8.94-9.07, so the collide pass went from
1.31x to 1.20x. What is left in the SAT is the scalar work around the
lanes (the candidate edges' inscribed-sphere tests, a face's bias). The
slice indexing the arrays go through costs nothing: GCC folds every bounds
test once the views inline, and the profile samples on aether_slice.h's
line are skid from the element loads, which a raw pointer pays too
(aether#3020, measured by the Aether session).

The wide contact stages gather and scatter their bodies through 8x8
register transposes (Box3D's b3GatherBodies, b3ScatterBodies). The second
tangent is computed where it is used, not stored. Large pyramid, -mavx2,
medians of alternated runs: step 7.69 to 6.80 ms; warm start 0.91 to 0.72,
solve 1.36 to 1.15, relax 1.49 to 1.25. The bits did not change.

One binary now runs both widths: the solver and the SAT each have a copy
compiled for AVX2, chosen by `basics.set_simd_width` (0 asks the CPU). In
a default build (no -mavx2), large pyramid, best of four: width 4 runs
8.18 ms a step and width 8 runs 6.77 (solve 1.57 to 1.15, relax 1.79 to
1.23), the speed of the -mavx2 build. test_determinism steps every scene
at both widths in one process, bit for bit.

### std.math's square root (2026-10-20, #184)

At -O0 every `sqrt` is a library call, and MinGW's library `sqrt` is the
x87 one at the 64-bit precision a MinGW main thread runs with. It rounds
twice: 253 of 1,000,000 random inputs come out one ulp off the
instruction, so the -O0 trace left the golden one at step 10 of the wave
pile. The engine's double square root is now std.math's, which runs in
Aether's optimized runtime as the instruction. It is a call that GCC
cannot inline into the solvers, where libm's became one `sqrtsd`. The
default build, ms a step, three alternated runs each:

| scene | libm `sqrt`, inlined | std.math `sqrt`, called |
|---|---|---|
| large pyramid | 6.00 / 6.03 / 6.34 | 6.16 / 6.00 / 6.50 |
| many pyramids | 13.55 / 13.16 / 14.93 | 14.35 / 12.67 / 14.44 |
| joint grid | 11.38 / 12.26 / 12.05 | 11.33 / 11.86 / 11.95 |

Within the runs' own spread (the machine was in use), and the best of
each is the same or better with the call. The bits are the same. libm's
`sqrtf` stays: its 64-bit x87 result rounds to a float once, and no
float of 304 million differs from `sqrtss`.

### Hot and cold paths, and the layout (2026-11-20)

i7-13700K, one thread, `bench/physics_world.ae` and `bench/human.ae` against
`*_box3d.c`, AVX2 lanes on both. The machine was running a game: each
figure is the least of five alternated runs, and a ratio is read within one
table. Line-level samples come from `scripts/profile.sh` with `addr2line -i`
on the sampler's addresses, each charged to the joint or contact function it
was inlined into.

**Joint grid** (19,800 ball joints, no limits). Half the samples were the
spherical solve, a sixth its warm start. A plain ball joint's solve built
both frames' rotations and their relative rotation (only the spring, the
limits and the lock read them), and its prepare inverted the inertia sum and
made the spring's softness (only the spring and the motor read those). Each
is now made only for a joint that reads it; the bits are the same.

| stage, ms per step | before | after | Box3D |
|---|---|---|---|
| prepare joints | 1.71 | 1.54 | 1.13 |
| warm start | 2.47 | 2.38 | 2.39 |
| solve | 4.31 | 3.90 | 5.38 |
| relax | 4.13 | 3.75 | 5.20 |
| step | 15.34 | 14.33 | 16.99 |

The prepare's remaining gap is in reading the bodies and frames in double
(`widen3` and `widen_quat` together are a sixth of all samples, much of it the
first touch of a body state).

**A cold path that cost the hot one.** #214 put a load stiffness lane block
in every wide contact point and wrote it each step, sized or not: the large
pyramid went from 7.90 to 8.27 ms a step with the option off (the prepare,
solve, relax and store each streaming the bigger points). The stiffness now
lives beside the constraints in a block the step allocates only when
contacts are sized to their load (`StepContext.wide_loads`); the pyramid is
back to 8.32 against 8.35 before #214, and the sized contacts' results are
the same to the bit.

**Ragdolls** (the rain). Each spherical solve rebuilt two of the joint's
constants up to five times, each with a square root: the turn from frame A's
z onto the cone's centre and the ellipse's major axis. They are kept on the
joint now (`SphericalJoint.centre_turn`, `major_dir`, refreshed when the
cone is set; the joint data block grows from 608 to 664 bytes): the rain
6.05 to 5.92 ms a step, the grid unchanged (15.69 and 15.65 in that
session's runs). Box3D's own rain, 5.21 ms against our 5.50 in an earlier
quiet round, is no longer the same scene: our figure's ranges and frames
differ (5,017 contacts and 3,444 awake bodies against 6,855 and 3,096).

**Layout.** A body state is 64 bytes, one line. A `JointSim` is 968 bytes:
its base (masses, inertias, softnesses, the event thresholds) is 160 and all
of it hot, the solve reading the thresholds for its events (moving them past
the data made the solve 20% slower). A plain ball joint's warm start and
solve touch its first 350 bytes; the rest of the data block, sized for the
largest kind, is never read for it. Padding `JointSim` to a whole number of
lines would save a twentieth of the lines a pass reads and cost a twentieth
more memory: not taken.

### Cache-line storage, and the inlining budget again (2026-11-20)

Same machine and method as the round above, least of five alternated runs.

**Alignment.** A body state is 64 bytes, one cache line, but the buffers it
lives in came from `calloc`, which promises 16 bytes on Windows. Printing
where the awake set's states began: the large pyramid's array happened to
start on a line (0 mod 64), and the joint grid's at 48 mod 64, so every
state there spanned two lines. The buffers the step streams (bodies,
contacts, joints) and the step's stack now come from `basics.alloc_lines`, on
a 64-byte line: from the host's allocator when one is set, else
`native.alloc_aligned` (`_aligned_malloc` or `posix_memalign`), the shape of
Aether's `alloc.raw_aligned` (aether#3778) until that lands. Blocks a caller
may free itself stay `calloc`'s. Since Aether 0.931.0 the blocks come from
`alloc.raw_aligned` over the system allocator, rounded up to whole lines and
zeroed to the last line's end as before, and the native stand-in is gone.

| scene | before | after |
|---|---|---|
| joint grid, ms a step | 10.78 | 10.42 (warm start 1.52 to 1.42) |
| large pyramid | 5.87 | 5.92 |
| rain | 4.31 | 4.28 |

The gain is the guarantee: where an array lands no longer decides whether
its states share lines.

**The inlining budget** (`--param max-inline-insns-auto=400 --param
inline-unit-growth=400`), measured again now that Aether emits small leaf
functions `static inline` (aether#2123). Without it: joint grid 10.78 to
14.89 ms (+38%), large pyramid 6.12 to 7.05 (+15%), rain 4.38 to 5.41 (+23%);
the executable 1.54 MB with it, 1.18 without; the same bits either way.
Sampled without it, `rotate_vector`, `solve3`, `mul_quat` and
`point_mass_matrix` stay calls although each is emitted `static inline`:
GCC's -O3 heuristics decline them (they take a 72-byte matrix or a
32-byte quaternion by value, and grow as their own callees inline). The
budget stays; the case is with the Aether session.

### Single precision where the reference keeps it (2026-11-24, #236)

The suite now prints the solve's own stages under `AEPHYSICS_STAGES=1`,
and `bench/suite_box3d.c` the reference's beside them (`box3d solve
ms/step`). `AEPHYSICS_BENCH_NO_SLEEP=1` keeps every body awake in both,
so a long profile of a scene with few moving bodies (the large world)
keeps sampling their steps. Ours times every block and the reference
every stage, so our small stages read high by the clocks.

On the sleep scene two stages stood out beside the contact solver:
integrating the positions (0.068 ms against 0.044) and finalizing the
bodies (0.134 against 0.098). Both widened the float velocities and
motions to double, worked in double, and narrowed back, where the
reference works in float throughout: a body's sleep velocity took five
square roots of std.math (an out-of-line call, aether#3852), its world
inertia two double 3x3 products. Now the positions are integrated, the
sleep velocity estimated and the world inertia rotated (at all four
places it is made) in single precision, the reference's own sums; the
pose itself still moves in double. The sweep's reach is worked out only
for a body that sweeps, and the stored friction impulse is a float sum.

Pinned to one core, best of five, ms per step (before, after, Box3D):

| Scene | before | after | Box3D |
|---|---|---|---|
| sleep | 1.948 | 1.917 | 1.767 |
| large world | 0.0110 | 0.0107 | 0.0089 |
| convex pile | 9.63 | 9.49 | 8.57 |
| washer | 15.23 | 15.08 | 14.36 |

The results move (the golden trace and the figures' hashes in
test_human): the falling ragdolls sleep at step 256 where they slept at
271 (the reference's own builds: 273 and 274). That is the pile's chaos,
not the estimate: the sleep estimate alone back in double still sleeps
at 256, the inertia alone back in double at 264.

## cylinder (#305)

`bench/cylinder.ae`: 256 wheels (radius 0.33 m, 0.24 m wide) in a 16 by 16
grid rolling at 10 m/s on a box, 600 steps of 1/60 s in 4 sub-steps, sleep
off; then the same spinning against the road at 148 rad/s, a torn wheel's
spin, then lying on their sides at rest, as torn wheels end. "Off the ground" is a wheel's lowest point from the road over the
last 300 steps. The 16-sided hull is what a game made its wheels of before
the cylinder. `bench/cylinder_physx.cpp` is the scene on PhysX 5.13's
convex core cylinder (MSVC, one thread). Measured 2026-12-11, AVX2:

| | ms per step | off the ground, mean / worst | up at most |
|---|---|---|---|
| aephysics cylinder, rolling | 0.465 | 0.051 / 0.051 mm | 0 m/s |
| aephysics 16-sided hull, rolling | 0.275 | 2.96 / 17.1 mm | 0.59 m/s |
| aephysics cylinder, spinning | 0.444 | 0.051 / 0.051 mm | 0 m/s |
| aephysics 16-sided hull, spinning | 0.217 | 2.73 / 13.6 mm | 0.57 m/s |
| aephysics cylinder, lying on its side | 0.192 | 0.077 / 0.077 mm | 0 m/s |
| aephysics 16-sided hull, lying on its side | 0.104 | 0.097 / 0.097 mm | 0 m/s |
| PhysX cylinder on the box, rolling (TGS 4/1) | 0.283 | 70 m / 502 m | 1.80 m/s |
| PhysX cylinder on the box, spinning (TGS 4/1) | 0.299 | 52 m / 601 m | 11.1 m/s |
| PhysX cylinder on a plane, rolling (TGS 4/1) | 0.148 | 0.003 / 0.011 mm | 0 m/s |
| PhysX cylinder on a plane, rolling (4 sub-steps, 1/1) | 0.457 | 0.009 / 0.013 mm | 0 m/s |

The cylinder rides on a line of two points under its axle; the hull
strikes with its corners and hops. On the box PhysX's wheels hop and most
fall through: its convex core welds support points closer than 1% of a
shape's widest extent (4 m on this box, twice its thickness; aephysics
takes the thinnest), and on a box 20 m thick, where fewer fall through,
wheels are still thrown up at 1435 m/s, so its weld is not the whole
cause. On a plane, at aephysics's budget (4 sub-steps of one iteration),
PhysX takes 0.46 ms to aephysics's 0.50 ms on the box.

The cylinder costs 1.6 times the hull rolling and 2.1 times spinning
(2.4 and 3.1 before #307; 1.8 rolling before GJK stopped at a stall,
below). Measured per part, the cost was not GJK's
supports (7 ns each) but EPA: a body rests a little into what holds it
(the soft contact gives, 0.05 mm here), so the cores overlapped at rest
and every wheel ran EPA on top of GJK, 24 supports and 1590 ns a contact
(GJK 474 ns, EPA 726 ns, the patch 280 ns). Now GJK runs on the cylinder
rounded inside itself (its radius and half length less the linear slop or
a quarter of the thinner, which it gets back as a margin), which a resting
overlap leaves apart;
the rounded shapes' distance bounds the cylinder's from above, the
separation along GJK's axis from the exact supports bounds it from below,
and when the two meet within GJK's own tolerance (a side or a cap on a
face) that is the distance EPA would find, so EPA runs on 1% of the
contacts; a tilted rim still goes to EPA. GJK then starts from where the
pair's last one ended (the directions of its simplex, in the contact's
unused convex cache), 8 supports instead of 12, and the cylinder's
support takes one square root, not two. A contact in the
microbenchmark: 913 ns before, 532 ns after.

| per step, 256 wheels, best of 5 | main | #307 | hull |
|---|---|---|---|
| cylinder, rolling | 0.675 | 0.498 | 0.278 |
| cylinder, spinning against the road | 0.678 | 0.444 | 0.217 |

What is left of the 1.5 times #307 asked for: the patch (about 230 ns,
PhysX's clipNxN on a two-point face against the box's four), and the
solver, which holds the cylinder's two points where the hull's corner
mostly holds one (0.262 ms against 0.162 spinning, more than the hull's
whole step).

Then GJK itself stalled. When the point it adds brings the simplex no
closer, the point is dropped, and the next pass has the same simplex, the
same direction and the same support: it adds and drops that point until
its iteration cap (100), and stops where it stood. PhysX's RefGjkEpa does
the same. It now stops at the first drop, which is where the cap would
have left it, bit for bit (the golden trace unchanged). A flat contact
stalls like this, short of its tolerance, so it was not proven and also
ran EPA: 2.6% of the rolling wheels' contacts, 9.3 us each in a
microbenchmark of a wheel on its side on a 2 m box, 0.82 us now. Each
face's own normal is then tried as the axis: the separation along any
axis bounds the distance from below, and a face's normal is the exact
axis of a flat contact, so every such contact is proven (a test of 512
flat poses on a 10 m ground, the ground A or B).

| per step, 256 wheels, best of 3 of 7 alternated | main | GJK stops | hull |
|---|---|---|---|
| cylinder, rolling | 0.506 | 0.465 | 0.283 |
| cylinder, spinning against the road | 0.452 | 0.467 | 0.218 |
| cylinder, lying on its side | 0.191 | 0.192 | 0.104 |

Rolling gains 8%; spinning (6 stalled contacts in 600 steps) and lying (none)
are the same within the noise.

### The box's face (2026-12-11, #331)

The patch's face search on the box was the point cloud's (PhysX's
contactFace for ePOINTS): rank every corner along the axis, find the plane
of the three deepest, then reduce the face's corners into a polygon one
at a time. PhysX gives a box its own core and face (contactFace for eBOX),
the face from the axis's largest component in three compares. A hull's
eight points that are the corners of a box along its frame's axes now take
that face; any other point cloud keeps the search. The patches are the
same: 1200 random contacts of cylinders and capsules on an off-centre
box's faces and edges, either way round, give the search's points, depths
and normals within 1e-9 (`tests/test_convex_core.ae`, which breaking a
face corner or an edge end fails, 48 and 32 of 1200), and the bench's
heights, hops and rising speeds are the same to every digit printed.

A sampling profile of 200000 contacts of a cylinder rolled through 64
angles on a box (a microbenchmark, no GJK seed):

| | samples in the face search | ns a contact (est.) |
|---|---|---|
| point search | 82 of 520 | 205 |
| box face | 33 of 383 | 82 |

In the bench (256 wheels, median of 5 alternated runs, ms per step) the
saving is within its noise, as a face search's share of a step predicts:

| per step | main | box face |
|---|---|---|
| cylinder, rolling | 0.506 | 0.491 |
| cylinder, spinning against the road | 0.483 | 0.458 |
| cylinder, lying on its side | 0.200 | 0.196 |

### Rounded cylinders (2026-12-13, #341)

The same wheels with their rims rounded by 2 cm (`create_rounded_cylinder_shape`,
PhysX's cylinder core with a margin), in `bench/cylinder.ae` beside the
sharp ones. Median of 5 alternated runs, ms per step:

| | main | #341 | off the ground, mean / worst | up at most |
|---|---|---|---|---|
| cylinder, rolling | 0.479 | 0.469 | 0.051 / 0.051 mm | 0 m/s |
| rounded cylinder, rolling | | 0.465 | 0.046 / 0.046 mm | 0 m/s |
| cylinder, spinning against the road | 0.465 | 0.467 | 0.051 / 0.051 mm | 0 m/s |
| rounded cylinder, spinning against the road | | 0.452 | 0.046 / 0.046 mm | 0 m/s |
| cylinder, lying on its side | 0.197 | 0.200 | 0.077 / 0.077 mm | 0 m/s |
| rounded cylinder, lying on its side | | 0.202 | 0.071 / 0.071 mm | 0 m/s |

The sharp cylinder is the same to every digit printed and within the
noise in time. The rounded wheel first cost 1.27 times the sharp one
rolling (0.89 to 0.94 against 0.70 to 0.72 ms in one run of the build).
Its contacts did the same work: every one proven without EPA, GJK one
iteration a call, two points. A sampling profile put the difference in
Box3D's GJK on proxies (`shape_distance`, 414 samples against 162):
the continuous sweep. A wheel is fast at 10 m/s, so it is swept every
step against the ground. The sharp wheel's prism starts in the ground (a
resting body is 0.05 mm into it) and the sweep ends at once; the rounded
wheel's prism is its core's, a rounding off the ground with the rounding
as its radius, outside the sweep's target (the radius less the linear
slop), so the sweep ran its whole root search every step and found
nothing, the cost a rolling sphere pays in Box3D. The cost grew with the
rounding up to about 2 cm. A cylinder now sweeps as its sharp outline's
prism even when rounded: it holds the rounded solid, so the sweep stops
no later than the shape would, and the contacts that follow are the
rounded ones. A rounded puck thrown at 120 m/s at a 2 cm wall stops at
it (`tests/test_rounded_cylinder.ae`; with continuous off it ends at
x = 30 m).

## Impact response (2026-12-13, #343)

`bench/impact.ae`: a box (0.2 x 0.6 x 0.6 m, 500 kg/m^3) thrown at a
static wall 2 cm thick (near face at x = 3), no gravity, no restitution,
40 steps of 1/60 s; where it ends, x / vx. `bench/impact_box3d.c` is the
scene on Box3D (single precision), `bench/impact_physx.cpp` on PhysX 5.13
(TGS; 4 position and 1 velocity iterations a frame, or 4 frames of a
quarter step at 1/1, aephysics's budget).

| speed, sub-steps | aephysics | Box3D | aephysics, impact response | PhysX sweep CCD | PhysX speculative CCD |
|---|---|---|---|---|---|
| 10 m/s, 4 | 2.841 / -0.163 | 2.841 / -0.163 | 2.895 / 0 | 2.863 / -0.103 | 2.885 / -0.042 |
| 30 m/s, 4 | 2.400 / -0.893 | 2.400 / -0.893 | 2.895 / 0 | 2.709 / -0.357 | 2.865 / -0.063 |
| 60 m/s, 4 | 1.236 / -2.732 | 1.236 / -2.732 | 2.895 / 0 | 2.900 / 0 | 2.698 / -0.348 |
| 120 m/s, 4 | -2.524 / -8.670 | -2.524 / -8.670 | 2.895 / 0 | 2.900 / 0 | 2.636 / -0.441 |
| 240 m/s, 4 | -10.65 / -21.11 | -10.65 / -21.11 | 2.895 / 0 | 2.900 / 0 | 2.338 / -0.958 |
| 10 m/s, 1 | 2.777 / -0.371 | 2.777 / -0.371 | 2.895 / 0 | 2.900 / 0 | 2.862 / -0.105 |
| 30 m/s, 1 | 4.021 / 1.779 (through) | 4.030 / 1.779 (through) | 2.895 / 0 | 2.900 / 0 | 2.754 / -0.271 |
| 60 m/s, 1 | 5.130 / 3.236 (through) | 5.130 / 3.236 (through) | 2.895 / 0 | 2.900 / 0 | 2.755 / -0.248 |
| 120 m/s, 1 | 8.378 / 7.963 (through) | 8.378 / 7.963 (through) | 2.895 / 0 | 2.900 / 0 | 4.293 / 1.866 (through) |
| 240 m/s, 1 | 15.22 / 17.67 (through) | 15.22 / 17.67 (through) | 2.895 / 0 | 2.900 / 0 | 12.38 / 14.12 (through) |

Box3D and aephysics agree to the digits shown. The sweep stops the body at
the wall and keeps its velocity; the next step's speculative contact stops
it rigidly in one sub-step, and the next warm-starts that whole impulse
into a soft contact that one pass over four corners cannot take back (a
rebound of 3% of the speed at 30 m/s, 7% at 120); with one sub-step a
single pass over the four coupled corners takes only 4033 of the 4309 N s
needed at 120 m/s, and the box integrates through the wall. PhysX's sweep
CCD resolves the impact at the hit and leaves the box at rest (with no CCD
on 1 sub-step it lets the box through from 60 m/s, and 4 sub-steps at 1/1
from 60 m/s too). The impact response does what PhysX's sweep CCD does,
at the time of impact the sweep already finds: at rest at the wall at
every speed and budget. (The 10 and 30 m/s rows of PhysX's sweep CCD
with 4 frames are its contacts, not its sweep: the box is not fast enough
for one there.) The response runs once per hit, off the per-step path.

## Ellipsoid (2026-12-14, #342)

`bench/ellipsoid.ae`: 256 eggs of radii 0.3, 0.2 and 0.2 m (500 kg/m^3) in
a 16 by 16 grid on a box ground, 600 steps of 1/60 s in 4 sub-steps, sleep
off. Rolling: lying along x, rolling along z at 3 m/s about their long axis;
the egg's lowest point from the ground over the last 300 steps. Resting:
lying still. Pile: four layers dropped 0.5 m apart, each egg turned, 1024 in
all; the lowest centre (0.2 is lying on the ground). Against the 42-cornered
hull of the same egg (the ellipsoid's sweep polytope brought back onto its
surface), and `bench/ellipsoid_physx.cpp` on PhysX 5.13's convex core
ellipsoid (TGS, single thread; 4 position and 1 velocity iterations a frame,
or 4 frames of a quarter step at 1/1, aephysics's budget; on a plane, as its
eggs fall through the 800 m box, the convex core weld of
`bench/cylinder_physx.cpp`). MSVC builds PhysX, GCC aephysics.

| scene | ellipsoid | 42-cornered hull | PhysX, default | PhysX, 4 x 1/1 |
|---|---|---|---|---|
| rolling, ms per step | 0.459 | 0.114 | 0.144 | 0.415 |
| rolling, off the ground | 0.44 mm | 11.4 mm (stopped on a facet) | 0.000 mm | 0.000 mm |
| resting, ms per step | 0.555 | 0.720 | 0.130 | 0.402 |
| pile of 1024, ms per step | 1.64 | 1.24 | 9.31 | 40.1 |
| pile, lowest centre | 0.199 m | 0.162 m | 0.199 m | 0.200 m |

The hull egg does not roll: it stops on a facet within the first steps and
slides to rest, so its rolling run is a resting run (cheaper). The
ellipsoid rolls the whole run on its circle, 0.44 mm in the ground (the
soft contact's sag at the round contact's prediction). At rest it is 23%
cheaper than the hull: one contact point proven by the rolling ball
against four clipped from facets. In the pile it is 32% dearer than the
hull (one point a pair, but GJK on two curved supports where the hull's
SAT is cached) and 5.7 times quicker than PhysX at its defaults, 24 times
on the same budget; the hull pile settles 4 cm into the facets' flats,
lower than an egg can lie.

## Cone (2026-12-14, #350)

`bench/cone.ae`: 256 cones of height 0.4 m and base radius 0.2 m (500
kg/m^3) in a 16 by 16 grid 1 m apart on a box ground, 600 steps of 1/60 s
in 4 sub-steps, sleep off. Rolling: lying on their sides and spun at
6 rad/s about the line they touch along, so each rolls round its apex;
the energy left at the end (kinetic and height's, against the start), how
far a cone went round its apex, how far its apex wandered, and how much its
base's centre went up and down over the last 300 steps. Standing: on their
bases; the base's distance from the ground. Pile: four layers dropped 0.5 m
apart, each cone turned, 1024 in all; the lowest base centre. Against a
16-sided hull cone of the same size (its rim's points on the circle), and
`bench/cone_physx.cpp` on PhysX 5.13's convex core cone (TGS, single
thread; 4 position and 1 velocity iterations a frame, or 4 frames of a
quarter step at 1/1, aephysics's budget; on a plane, as
`bench/ellipsoid_physx.cpp`). MSVC builds PhysX, GCC aephysics.

| scene | cone | 16-sided hull | PhysX, default | PhysX, 4 x 1/1 |
|---|---|---|---|---|
| rolling, ms per step | 0.292 | 0.108 | 0.168 | 0.463 |
| rolling, energy left after 10 s | 89.5% | 69.9% (stopped) | 83.1% | 87.8% |
| rolling, went round its apex | 26.5 rad | 1.66 rad | 24.2 rad | 26.2 rad |
| rolling, apex wandered | 6.8 mm | 7.6 mm | 1.6 mm | 2.4 mm |
| rolling, base centre up and down | 0.71 mm (1.04 at worst) | 0.00 mm (at rest) | 0.05 mm | 0.02 mm |
| standing, ms per step | 0.169 | 0.180 | 0.178 | 0.575 |
| standing, base off the ground | 0.076 mm | 0.080 mm | 0.016 mm | 0.018 mm |
| pile of 1024, ms per step | 1.46 | 1.18 | 9.02 | 34.9 |
| pile, lowest base centre | -0.29 mm | -0.30 mm | -0.1 mm | -0.1 mm |

The hull cone does not roll: it goes a quarter of the way round, bumps
over its base's edges and stops, so its rolling run is a resting run
(cheaper). The cone rolls the whole run, 4.2 turns, and keeps more of its
energy than PhysX's at either budget. Its solver round points matter:
along the side, where the patch is a line from the apex to the rim, the
points move back along the normal by the side's radius of curvature at
their centre (0.112 m here). Left on the surface (no round), the solver
predicts the rim lifting as the cone turns while the cone rolls on, and
the same rolling cones gained energy: 133% after 10 s, going round 36.6
rad. Moved back each by its own radius (0 at the apex, 0.224 m at the
rim) they gained too, 132 to 137% in a probe on the scalar solver: the
soft step's push-out against velocity friction (#346) takes energy in
from a line contact whose ends are predicted apart. One length at the
centre, where the friction acts, cancels the ends to first order. Standing,
both shapes cost the same (four base points); in the pile the cone is 24%
dearer than the hull (GJK on its support where the hull's SAT is cached)
and 6.2 times quicker than PhysX at its defaults, 24 times on the same
budget.

## Build flags (inlining)

Since Aether 0.937.0 (aether#3779) `ae build` gives an optimising build
`--param inline-unit-growth=100` unless the project names its own, and
`aether.toml` names none: pinned to one core, best of 3 alternated runs
(ms per step), on 0.937.0 with our 400s, with Aether's alone, and with
only `max-inline-insns-auto=400` on top of it:

| scene | 0.936.0, ours | 0.937.0, ours | 0.937.0, Aether's | Aether's + auto=400 |
|---|---|---|---|---|
| joint grid | 11.52 | 11.48 | 11.23 | 11.37 |
| large pyramid | 6.75 | 6.67 | 6.69 | 7.03 |
| convex pile | 10.12 | 9.97 | 9.95 | 10.41 |
| washer | 17.12 | 16.71 | 16.91 | 17.30 |
| trees25 | 1.54 | 1.39 | 1.42 | 1.43 |

Aether's budget is level with ours, within the noise; trees25's 10%
over 0.936.0 is 0.937.0's returned views (aether#3787). What follows is
how the budget came to be needed.


The generated C of every Aether function is a plain `static` function,
never `static inline`, and gcc's -O2 keeps the small maths (a 3x3
product, a rotation, a quaternion product) out of line: a sampling
profile of the joint grid at -O2 had `math_mul_mm` at 15%,
`math_rotate_vector` at 8%, `math_solve3`, `math_mul_quat` and
`math_inv_mul_quat` at 4-6% each, all as calls, where the reference's
`static inline` headers vanish into the joint solve. Marking the math
module's functions `static inline` by hand in the emitted C took the
joint grid from 18.9 to 11.9 ms per step; the same effect from the
outside is gcc's inlining budget, so `aether.toml` builds this repo
with

    -O3 --param max-inline-insns-auto=400 --param inline-unit-growth=400

(`ae build` reads it for the tests and the benchmarks; a program that
uses aephysics as a library sets its own). Measured on the joint grid,
one run each, ms per step: -O2 18.9; -O3 16.9; -O3 -march=native 16.2;
-O2 with the inline parameters at 200: 12.5; -O3 with them at 400:
11.2; the hand-inlined C at -O2: 11.9. The pyramids gain 10% from the
same flags (their time is the contact solver's loops, already inlined).
The compile is a third slower and the executable 1.7x larger. Turning
every double into a float in the emitted C (an experiment, not a
change) made the grid slower, 26 ms, so precision is not where the time
goes at present. An emitter-side `static inline` for small leaf
functions is asked of Aether in aether-lang-dev/aether#2123.

# Vehicles (2026-12-05, #245)

`bench/vehicle.ae` against `bench/vehicle_jolt.cpp` (`scripts/bench.sh
vehicle`), i7-13700K, one thread, Aether 0.967.0, Jolt v5.3.0 at its
bake-off flags. N cars drive circles from rest on a flat ground, 600
steps of 1/60: test_vehicle's car (Paddock's 505 kg chassis, four wheels
by rays, 3 Hz springs at damping ratio 0.3, the engine curve, six gears,
an automatic box, an open differential to the rear). Jolt's
WheeledVehicleController carries the same chassis, centre of mass,
inertia, wheels, springs, engine curve (its point at 0 rpm the curve's
first torque, as ours holds it), gears, shift time (0.1 s, no clutch
release or latency after), brakes (no handbrake) and an open differential
(`mLimitedSlipRatio` FLT_MAX; Jolt's default, 1.4, is a limited slip).
Both may sleep. The tyres differ: Jolt's is its friction curves on
velocity impulses, ours the PAC2002 Magic Formula with relaxation and the
aligning moment, so the cars do not drive the same lines (ours went 6892
m in all at 64 cars, Jolt's 3681) and the comparison is a car's cost.

Jolt at one collision step is the like-for-like figure. A Jolt collision
step is a whole step: the wheels cast again and the solver runs its
iterations again. Ours casts once a step and sub-steps its solve. Jolt
at four collision steps is shown for reference only.

| cars | ours, 4 sub-steps | Jolt, 1 collision step | ours / Jolt | Jolt, 4 collision steps |
|---|---|---|---|---|
| 1 | 14.11 us per car-step | 72.32 | 0.20x | 110.86 |
| 16 | 14.08 | 14.04 | 1.00x | 42.83 |
| 64 | 14.49 | 10.87 | 1.33x | 40.66 |

One Magic Formula call (combined slip, both forces, the aligning moment)
costs 415 ns. A wheel takes two a sub-step: F_x and its slope (the
longitudinal part alone) at the sub-step's start, all of it at the end.
The first version, at 44 us per car-step, made four full calls (the slope
by differencing) and computed the lateral terms twice; the model's own
analytic dF_x/dkappa (checked against differences to 1.6e-10 of the slip
stiffness), the longitudinal-only call and exact identities for cos(atan
x) and sin(2 atan x) took it to 13.5. The review's correctness fixes then
cost about 1 (13.5 to 14.5 at 64 cars, one run each): the bump stop
solved always (speculatively, as Box3D's limits), the driveline solved
again for a tyre whose linearised force passed its peak, and the sleep
test. The arithmetic functions cost 4 to 7 ns each (atan 7.4, against
libm's 2.5); a call makes about 28.

The first run also found that the world's step listeners were capped at
16, so cars past the sixteenth never cast their wheels; the listeners are
now the world's own, as many as are added.

## Rounded box (2026-12-14, #351)

`bench/rounded_box.ae`: boxes of half extents 0.3, 0.2 and 0.15 m (500
kg/m^3) on a box ground, 600 steps of 1/60 s in 4 sub-steps, sleep off.
Step: 256 boxes in a 16 by 16 grid 2 m apart, each slid at 3 m/s along x
with friction 0.05 at its own static slab 3 mm high 1 m ahead; how many
rode up onto it. Stacks: 64 columns of four; how far the top box wandered
from over its column's bottom and how far its height is from seven half
heights. Pile: four layers of 256 dropped 0.6 m apart, each box turned;
the lowest centre. The rounded box (rounding 4 cm), the sharp box on the
same core (rounding 0) and the 8-point hull box, against
`bench/rounded_box_physx.cpp` on PhysX 5.13 (TGS, single thread; 4
position and 1 velocity iterations a frame, or 4 frames of a quarter step
at 1/1, aephysics's budget; on a plane, as `bench/ellipsoid_physx.cpp`):
its box convex core with a 4 cm margin and its `PxBoxGeometry`. MSVC
builds PhysX, GCC aephysics.

| scene | rounded box | sharp box | hull box | PhysX core + margin, default | PhysX core + margin, 4 x 1/1 | PxBoxGeometry, default | PxBoxGeometry, 4 x 1/1 |
|---|---|---|---|---|---|---|---|
| step, ms per step | 0.288 | 0.184 | 0.158 | 0.358 | 1.23 | 0.139 | 0.418 |
| step, rode up onto 3 mm | 256 of 256 | 0 | 0 | 256 of 256 | 256 of 256 | 0 | 0 |
| stacks, ms per step | 0.156 | 0.155 | 0.105 | 0.241 | 0.930 | 0.144 | 0.508 |
| stacks, top wandered | 0.10 mm | 0.19 mm | 0.15 mm | 1.93 mm | 0.57 mm | 2.36 mm | 2.27 mm |
| stacks, top's height off | 2.92 mm | 3.80 mm | 3.80 mm | 1.93 mm | 1.95 mm | 2.18 mm | 2.29 mm |
| pile of 1024, ms per step | 1.05 | 0.91 | 0.66 | 3.40 | 11.9 | 1.35 | 3.66 |
| pile, lowest centre | 149.6 mm | 149.5 mm | 149.3 mm | 149.9 mm | 149.9 mm | 149.6 mm | 149.6 mm |

Every rounded box rides up the step: its front edge meets the slab's edge
on its round, the normal 22 degrees from straight up (the edge's centre
37 mm over the slab's corner and 15 mm back), where a sharp box's face
meets the slab's side square on and stops dead, as PhysX's two do. At
rest the rounded box costs what the sharp one does (the stacks), two
thirds of PhysX's box core at its default budget; in the pile, where
every box turns and tumbles, 1.6 times the hull box's and a third of
PhysX's core. The tops sink as far as Box3D's contact slop lets four
contacts sink (0.7 to 1 mm each) and wander a tenth as far as PhysX's.

The rounded box's rays are exact: the faces' slabs, the edges' cylinders
and the corners' balls in closed form, the first hit of any of them, within
3e-15 m of marching the solid (`tests/test_rounded_box.ae`). Sphere
tracing, which the rounded cylinder and cone used until #355, stops 64
steps short on a ray that grazes the solid: a grid of 90,000 parallel rays
saw the rounded box's shadow 0.33% small that way, and 0.03% off exactly
(see "Rounded rays" below).

## Rounded rays (2026-12-14, #355)

`bench/rounded_rays.ae`: 100,000 rays at each of a puck (radius 0.3 m,
half length 0.1 m, rims rounded by 5 cm), a cone (height 0.4 m, radius
0.2 m, rounded by 3 cm) and a box (half extents 0.3, 0.2 and 0.15 m,
rounded by 4 cm), each from a point on a ball of radius 1 m around the
shape at a point inside 70% of its bounds, to twice that; and their
sharp forms. Against `bench/rounded_rays_physx.cpp` on PhysX 5.13, whose
`PxGeometryQuery::raycast` casts a convex core by GJK
(`PxGjkQuery::raycast`) with or without a margin, and its `PxBoxGeometry`
in closed form. Nanoseconds a ray (MSVC against GCC), the rays that hit,
and the hits' fractions summed.

| shape | aephysics before (sphere tracing) | aephysics exact | PhysX core |
|---|---|---|---|
| rounded cylinder, ns | 2215 | 94 | 545 |
| rounded cylinder, hits | 99,819 | 100,000 | 100,000 |
| rounded cylinder, fractions | 40470.8 | 40536.4 | 40528.6 |
| rounded cone, ns | 2399 | 85 | 566 |
| rounded cone, hits | 71,665 | 72,673 | 72,731 |
| rounded cone, fractions | 31783 | 32280.4 | 32302.1 |
| rounded box, ns | 119 | 60 | 295 |
| sharp cylinder, ns | 24 | 24 | 594 |
| sharp cone, ns | 26 | 26 | 655 |
| sharp box, ns | 33 | 33 | 277 (35 as `PxBoxGeometry`) |

The rounded cylinder's and cone's rays are exact now: the pieces of the
solid in closed form (the caps or base, the side or the band, the core's
side moved out by the rounding), and only when none of those takes the
ray (they bound the solid, so a hit on them is the first) the rims' tori,
each a quartic solved on its monotone pieces (Newton's steps kept inside
the bracket), and the cone's apex ball. Within 5e-16 m (cylinder) and
4e-15 m (cone) of marching the solid, where sphere tracing was 6.3e-6 and
3.0e-6 m off and missed 181 and 1,008 of the rays outright (each grazing
a rim, and out of steps); a ray grazing a rim or the apex a micrometre
inside the outline hits and a micrometre outside misses. A grid of
90,000 rays sees the rounded cylinder's shadow 0.026% off the closed form
and the cone's 0.048% (sphere tracing: 0.6% and 1.1% small). The rounded
box skips its edges and corners when a face takes the ray, for the same
reason: half the time a ray. PhysX's GJK ray cast is 5.8, 6.7 and 4.9
times slower on the rounded shapes, ends 0.1 mm short of the surface on
average (its fractions 2e-4 under these), and counts 58 cone rays as hits
that pass within its tolerance of it.

## Static friction (2026-12-14, #360)

A unit box (half extents 0.5 m, 1000 kg) on a floor, gravity (10 m/s^2)
tilted to make it a ramp, both materials sliding friction 0.4 and static
0.6 (atan 0.6 is 31.0 degrees, atan 0.4 is 21.8), 60 Hz and 4 sub-steps,
against `bench/static_friction_physx.cpp` on PhysX 5.13 (TGS, 4 position
and 1 velocity iterations, the same box and floor). How far the box moved
in 2 s after the tilt, the tilt at once or over half a second:

| case | aephysics hull floor | PhysX |
|---|---|---|
| 25 degrees at once, static 0.6 | 0.0003 m (holds) | 1.183 m |
| 25 degrees at once, one coefficient 0.4 | 1.221 m | 1.203 m |
| 28 degrees at once, static 0.6 | 2.340 m | 2.330 m |
| 28 degrees at once, one coefficient 0.4 | 2.345 m | 2.329 m |
| 28 degrees over 0.5 s, static 0.6 | 0.0000 m (holds) | 2.371 m |

Sliding, the rates match each other and the closed form g (sin - mu cos):

| case | aephysics hull (wide) | aephysics mesh (scalar) | PhysX | closed form |
|---|---|---|---|---|
| 28 degrees, one coefficient, m/s^2 | 1.16345 | 1.16335 | 1.16292 | 1.16293 |
| 35 degrees, static 0.6, m/s^2 | 2.45966 | 2.45934 | 2.45917 | 2.45916 |
| back to 15 degrees, slowing, m/s^2 | 1.27492 | | 1.27553 | 1.27551 |

Both stop and stay once tilted back (aephysics creeps 1e-10 m in 2 s,
PhysX 0). A load that comes on at once unloads the soft contact for a few
sub-steps while it springs back from the flat floor's deeper rest, the
friction asked passes the static limit there, and the box slides on at
the sliding rate: PhysX's contact does the same, at a lower angle. With
static friction 0 on both materials, the default, the golden trace is bit
for bit.

### The load at once (#361)

The cause was not the soft contact's spring-back. Traced a sub-step at a
time, the normal impulse holds at 0.98 to 1.03 of m g cos h from the
first sub-step. The friction acts at the contact's centre, 0.5 m below
the box's centre of mass, so its effective mass takes in the box's
tipping, k = 1/m + r^2/I = 2.5/m. One relax iteration from a cold start
gives only 0.23, then 0.45, of N, against the 0.51 needed. The box
picks up a slip of 0.016 m/s while the friction converges. At the third
sub-step the friction asked takes in removing that slip, which passes
0.6 N. The clamp then dropped to the sliding 0.4 N, and the box never
stuck again.

Now a contact is sliding only once the impulse that would stop its slip,
|tangent mass x slip|, passes the static limit. Until then the friction
is held at the static limit. The slip that counts scales with the
sub-step (the normal impulse does), so the rule tends to Coulomb's as h
goes to 0, with no tuning constant. With one coefficient both limits are
the same, so it is Box3D's clamp, bit for bit. It holds in the wide
solver, the scalar one and on an articulation's links.

How far the box moved in 2 s at 60 Hz, before and after, on the hull
floor (the mesh floor and a one-link articulation match within 0.05 mm):

| case | before | after | closed form |
|---|---|---|---|
| placed at rest at 25 degrees | 0.0003 m | 0.0002 m | holds |
| placed at rest at 26 degrees | 0.022 m | 0.0002 m | holds |
| placed at rest at 27 degrees | 1.965 m | 0.0002 m | holds |
| placed at rest at 28 degrees | 2.338 m | 0.0003 m | holds |
| placed at rest at 30 degrees | 3.081 m | 0.0006 m | holds |
| tilted at once to 28 degrees | 2.340 m | 0.0003 m | holds |
| placed at 28 degrees, 1 sub-step | 2.383 m | 0.0044 m | holds |
| placed at 30 degrees, 1 sub-step | 3.118 m | 0.0100 m | holds |
| placed at 28 degrees, 8 sub-steps | | 0.0001 m | holds |
| placed at 31.5 degrees | | 2.526 m | slides, 3.629 m |
| placed at 33 degrees | | 3.901 m | slides, 4.183 m |
| placed at 35 degrees | | 4.787 m | slides, 4.918 m |

PhysX 5.13 slides 2.33 m tilted at once to 28 degrees, and 1.18 m at 25.

Just past the static limit the box breaks loose late. Its slip has to
pass the sub-step's threshold before it counts as sliding, and meanwhile
the static friction holds it back. At 31.5 degrees it covers 2.53 m of
the closed form's 3.63 at 4 sub-steps, and 0.78 m at 1 sub-step. At 8
sub-steps it covers 3.06 m. The rates once sliding are unchanged (the
tables above).

A box dropped 1 cm onto a 24 degree ramp still slides on, 0.92 m (0.95
before). It lands slipping faster than the static friction can catch,
and past atan 0.4 = 21.8 degrees the sliding friction cannot stop it, as
with a real box. Dropped 1 cm at 22 degrees, it lands slipping slowly
enough to be caught and holds; before, it crept 0.12 m.

## Contact modification (2026-12-14, #367)

`bench/contact_modify.ae` against `bench/contact_modify_physx.cpp` on
PhysX 5.13 (CPU, one thread): `bench/rounded_box.ae`'s pile of 1024
rounded boxes, 600 steps of 1/60 s with sleep off, aephysics in 4
sub-steps. Each run: no callback; every box flagged and a callback that
changes nothing; and one that sets each contact's friction to 0.6, the
value its materials already give (so the same pile, through the
prepares' modified path). Best of three, ms per step:

| run | aephysics | contacts handed over a step | PhysX TGS 1 sub-step 4/1 | PhysX TGS 4 sub-steps 1/1 |
|---|---|---|---|---|
| no callback | 0.926 | 0 | 3.175 | 11.420 |
| a callback that changes nothing | 1.040 (+0.114) | 1835 | 3.310 (+0.136, 2294 pairs) | 11.819 (+0.399, 8532 pairs) |
| a callback that sets the friction | 1.111 (+0.185) | 1835 | 3.345 (+0.171) | 11.543 (+0.122) |

Handing a contact over costs aephysics 62 ns (the record, a copy of its
manifolds and the call), and a changed contact 39 ns more in the
prepares. A contact the callback leaves as it was is solved as its own,
with no modified path. aephysics hands each contact over once a step,
before the sub-steps; PhysX once a `simulate()`, so at the same budget it
hands over four times as many. The lowest centre is the same in all
three runs of each engine (0.1496 m and 0.1499 m); PhysX's runs at 4
sub-steps vary by about 0.3 ms between runs. With no callback, the
rounded box bench against main (944318d), best of three: rounded pile
0.924 against 0.925 ms, sharp 0.883 against 0.885, hull 0.662 against
0.658, the same lowest centres; the golden trace is bit for bit.

## Speed caps (2026-12-14, #369)

`bench/max_velocity.ae` against `bench/max_velocity_physx.cpp` on PhysX
5.13 (TGS, one `simulate()` a frame, 4/1 iterations; aephysics 4
sub-steps), 60 Hz:

| scene | aephysics | PhysX | closed form |
|---|---|---|---|
| ball spun at 300 rad/s, capped at 50, after 10 steps | 50 rad/s | 50 rad/s | 50 |
| falling under 10 m/s^2 capped at 3 m/s: speed after 1 s | 3 m/s | 3.167 m/s | 3 |
| the same: fall in 1 s | 2.556 m | 2.629 m | 2.55 |
| 65.4 kg pushed by 1000 N capped at 2 m/s: speed after 2 s | 2 m/s | 2.255 m/s | 2 |

PhysX clamps in its unconstrained velocity, before the solve, so the
step's acceleration lands on top of the cap (g/60 = 0.167 m/s, F/m/60 =
0.255 m/s). aephysics clamps after the solve, each sub-step, where the
world's `maximum_linear_speed` is clamped, so the cap holds as set.

The cost, on the pile of 1024 rounded boxes (600 steps, best of three,
ms per step): no caps 0.925, every box capped at 100 m/s and 100 rad/s
(never reached, the same pile, the same lowest centre) 0.939; PhysX
3.301 and 3.309. With no caps the golden trace is bit for bit.

## Contact force reports (2026-12-14, #371)

`bench/contact_force.ae` against `bench/contact_force_physx.cpp` on PhysX
5.13 (PGS, one `simulate()` a frame, 4/1 iterations; aephysics 4
sub-steps), 60 Hz. PGS, as PhysX gives threshold reports only there:
on TGS its writeback has none and the same scenes report nothing.

| scene | aephysics | PhysX | closed form |
|---|---|---|---|
| 1000 kg box at rest, threshold 9 kN: events in 1 s | 1 begin, 59 persists | 1 begin, 59 persists | |
| the same: its force | 10000 N | 9999.94 N | 10000 |
| pressed 5 kN/s harder, threshold 15 kN: the begin | step 60, 15000 N | step 61, 15083 N | step 60 |

The cost, on the pile of 1024 rounded boxes (600 steps, ms per step):
no thresholds 0.919, every box at 1 N (1716 pairs a step) 1.133 to
1.148; PhysX on PGS 2.826 and 3.024 (1944 pairs). The report is about
0.21 ms in both. Of aephysics's, the sort of the pairs into (A, B) order
is 0.05 ms and the points 0.02; the rest is walking the flagged bodies'
contacts. With no threshold the golden trace is bit for bit.

## Penetration depth (2026-12-14, #372)

`bench/penetration.ae` against `bench/penetration_physx.cpp`, PhysX 5.13's
`PxGeometryQuery::computePenetration`. Each pose's answer, and the time of
a query (the best of 5 runs of 100000):

| pose | aephysics | PhysX | closed form |
|---|---|---|---|
| unit cube 0.1 m into a slab | 0.1 up, 291 ns | 0.1 up, 146 ns | 0.1 up |
| cube on its edge 0.05 m into a slab | 0.05 up, 302 ns | 0.05 up, 164 ns | 0.05 up |
| ball (r 0.5) 0.3 m into a cube's face | 0.3 out, 90 to 117 ns | 0.3 out, 46 ns | 0.3 out |
| capsule lying 0.2 m into a slab | 0.2 up, 204 to 215 ns | 0.2 up, 69 ns | 0.2 up |
| cube 0.1 m into a mesh floor (200 triangles) | 0.1 up, 2345 ns | 0.1 up, 2002 ns | 0.1 up |
| ball 0.3 m down into a 90 degree crease | 0.3 up, 496 ns | 0.15 up, 174 ns | 0.3 up |

PhysX's crease answer leaves the ball 0.106 m inside both slopes. aephysics
moves it out of the deeper one, predicts each point under that move, and
takes a second pass for the other.

Two hulls take the SAT's axis of least penetration and skip the clipping
a contact needs: 322 to 291 ns. On meshes, three changes:
- **Scratch:** a worker's arena and mesh cache are kept from one query
  to the next.
- **Prediction:** a face's points are predicted exactly under the move,
  so a cube on a floor needs no second pass.
- **Result:** 6018 to 2345 ns, crease 956 to 496.

PhysX's cube and slab are `PxBoxGeometry` with a box-specific test;
aephysics's are general hulls.

### Compounds (#375)

PhysX has no compound geometry, so these have no PhysX column: a PhysX
caller loops over an actor's shapes and combines the answers.

| pose | aephysics | closed form |
|---|---|---|
| two cubes, one 0.15 m into a slab | 0.15 up, 875 ns | 0.15 up |
| cube 0.1 into a compound's floor, 0.2 into its wall | 0.2236 along (0.894, 0.447), 1121 ns | the same |

A pair is asked again after a move unless the move proves it clear. A
first version kept every pair's answer and asked none again once every
answer was moved past. That took 748 ns for the cubes, but it was wrong
in two ways that the tests now catch:
- A move can push A into a part it was clear of.
- A mesh pair's answer sums several moves, so moving past it does not
  clear it.

Asking again costs 128 ns on the cubes.

## Rolling contacts (2026-12-14, #346)

A rocker (#346): a light ball of radius 0.45 m whose centre sits 0.25
above a heavy ball, which is the centre of mass. It rests on a slab,
settled upright, tipped 3 degrees (0.0524 rad) with sleep off, and runs
for 10 s at 4 sub-steps, with round contacts on (`enable_round_contacts`:
a sphere's and a capsule's points roll only with it, so that Box3D's
scenes keep Box3D's results; off, the rocker is main's bit for bit). The
egg is an ellipsoid of radii 0.3, 0.2, 0.2 lying on its side, tipped the
same way; the shapes aephysics adds always roll.

The table gives the peak angle in the 1st, 5th and 10th second (rad). A
conservative rocker keeps 0.0524.

| case | main | recycling off | rolled recycling |
|---|---|---|---|
| rocker, 60 Hz | 0.121, 0.300, 0.403 | 0.0556, 0.105, 0.195 | 0.0556, 0.105, 0.195 |
| rocker, 480 Hz | 0.134, 0.360, 0.508 | 0.0522, 0.0561, 0.0628 | 0.0522, 0.0561, 0.0628 |
| rocker, frictionless, 60 Hz | 0.135, 0.138, 0.252 | 0.136, 0.136, 0.151 | 0.136, 0.136, 0.151 |
| egg, 60 Hz | 0.108, 0.370, 0.610 | 0.0582, 0.0892, 0.160 | 0.0582, 0.0890, 0.159 |
| egg, frictionless, 60 Hz | 0.145, 0.454, 0.658 | 0.0694, 0.205, 0.496 | 0.0694, 0.204, 0.495 |
| egg, 480 Hz | 0.094, 0.339, 0.574 | | 0.0526, 0.0558, 0.0602 |

Swing period of the rocker at 480 Hz, against the linear theory's 0.815 s:
0.906 s on main, 0.8165 s rolled.

Most of the pump was the recycling. Box3D's persistent-manifold shortcut
keeps a manifold's points as material points and moves only their
separations. On a rolling ball, a kept point turns up off the ground, and
the lever it gives the solver lags behind the true contact.

Rolled recycling moves each curved side's point back over its surface by
its principal radii of curvature. On every shape it gives what the narrow
phase gives, to three or four digits:
- The rocker matches it with a radius the same in every direction.
- The egg needs its directional radii. With the single radius the solver
  uses (#342, the geometric mean, 0.3 where the rolling plane's is 0.45)
  it reached 0.51 rad.
- A cone needs each point's own radius. With one radius for the whole line
  its base bumped 1.8 mm.

What remained at 60 Hz (0.19 rad after 10 s) was the solver's levers,
below.

`bench/cone.ae` (256 cones rolling round their apexes, 1024 in a pile),
best of 2 runs:

| scene | main | rolled |
|---|---|---|
| rolling, ms per step | 0.294 | 0.276 |
| rolling, energy left after 10 s | 89.5% | 90.5% |
| rolling, base centre up and down | 0.71 mm (1.04 at worst) | 0.117 mm (0.118 at worst) |
| standing, ms per step | 0.167 | 0.132 |
| pile of 1024, ms per step | 1.49 | 1.76 |
| pile, collide ms per step | 0.79 | 1.06 |
| pile, lowest base centre | -0.29 mm | -0.26 mm |

The pile recycles as many contacts as before: 4.21 M against 4.23 M over
600 steps. Rolling them costs about 38 ns each against Box3D's update, and
nearly every contact in the pile is a cone on a cone, curved on both
sides.

Refusing to recycle a curved contact once it turned was tried first and
dropped. It made the same rockers, but the pile's micro-jitter then
refused most contacts: 5.92 ms a step with a 0.05 mm bound, 1.82 with a
5 mm one, and at 5 mm the rockers pumped again (0.29 rad).

Box3D's suite (`bench/suite.ae`) is bit for bit: its spheres and capsules
roll only with round contacts on, and its spinner's height sum is main's
(18761.2), at the same time.

### Turned levers (#346, part 2)

A round contact's point is predicted from its side's core (#305), and that
core turns with the body through the sub-steps. The lever the normal row
pushes at was held where the step began. Where the core is a point of the
body (a ball's centre, a capsule's segment, a cylinder's axis under its
side) the solver now turns that lever with the body too, in the normal
rows, the warm start and restitution, on the scalar, wide and articulated
paths. The friction centre stays: turning it changed nothing measurable.

Peak angle in the 1st, 5th and 10th second (rad), round contacts on, from
0.0524:

| case | rolled points | and turned levers |
|---|---|---|
| rocker, 60 Hz | 0.0556, 0.105, 0.195 | 0.0494, 0.0486, 0.0482 |
| rocker, 60 Hz, 8 sub-steps | 0.0587, 0.128, 0.264 | 0.0505, 0.0500, 0.0503 |
| rocker, 480 Hz | 0.0522, 0.0561, 0.0628 | 0.0522, 0.0504, 0.0508 |
| rocker, frictionless, 60 Hz | 0.136, 0.136, 0.151 | 0.0510, 0.0403, 0.0327 |
| wheel rocker, 60 Hz (10th s) | 0.217 | 0.0483 |
| capsule rocker, 60 Hz (10th s) | 0.212 | 0.0494 |
| egg, 60 Hz | 0.0582, 0.0890, 0.159 | the same |

The frictionless rocker's loss shrinks with the step (0.0446 at 240 Hz,
0.0479 at 480 Hz after 10 s): the soft contact's damping, not a pump. The
scalar path gives the wide one's to 6 digits, and round contacts off leave
the rocker bit for bit.

A cone's side and a face keep their levers. A cone's core is one length
for a line, not a point of the body, and turning it was worse: a rolling
cone kept 105.7% of its energy after 10 s (90.5% held). An ellipsoid
turned with its geometric mean bounced (0.034 m/s); turned about its
curvature's centre along the way it rolls, it is the next section.

### The egg (#346, part 3)

An ellipsoid's round part was one radius, its curvature's geometric mean,
and its lever stayed where the step began. While it rolls, its round is
now the normal curvature's radius along the way its point moves (Euler's:
1 / (|Rn| tᵀR⁻²t), the tangent t from the bodies' spin across the normal),
and its lever turns with the body about that centre, which at an egg's
end holds still to first order. While the bodies barely turn
(0.001 rad/s), a side keeps the round it was last steered to, so a
rocker's turning points do not flip it. The narrow phase steers it on a
fresh collide and on a recycled one.

The egg (radii 0.3, 0.2, 0.2 on its side, tipped 3 degrees), peak angle in
the 1st, 5th and 10th second (rad), from 0.0524:

| case | main | steered |
|---|---|---|
| egg, 60 Hz | 0.0582, 0.0890, 0.159 | 0.0521, 0.0520, 0.0519 |
| egg, frictionless, 60 Hz | 0.0694, 0.204, 0.495 | 0.0522, 0.0520, 0.0517 |
| egg, 480 Hz | 0.0526, 0.0558, 0.0602 | 0.0523, 0.0522, 0.0522 |

The radius alone (0.45 in the rolling plane, the lever held) changed
nothing (0.159); the lever turned about it is what holds the egg.

An egg (500 kg/m^3) resting on flat ground, then given a spin, its total energy
(kinetic and potential) after 10 s as a fraction of the start, 60 Hz:

| spin (rad/s) | main | steered |
|---|---|---|
| (2, 3, 1.5) | 1.025 | 0.985 |
| (2, 3, 1.5), frictionless | 1.150 | 1.020 |
| (0, 0, 4), about the vertical | 1.059 | 0.941 |
| (6, 0, 0), along its long axis | 0.910 | 0.910 |
| (2, 3, 1.5), 240 Hz | 0.987 | 0.983 |

`bench/ellipsoid.ae`, best of 2 to 3:

| scene | main | steered |
|---|---|---|
| 256 eggs rolling along their long axis, off the ground | 0.443 mm | 0.0704 mm (as at rest, 0.0703) |
| rolling, ms per step | 0.462 | 0.470 |
| resting, ms per step | 0.558 | 0.562 |
| pile of 1024, ms per step | 1.93 to 2.03 | 2.06 to 2.19 |
| pile, lowest centre | 0.1975 m | 0.1989 m |

The pile's time is its motion, not the steering: a build that looks up
the spins and steers nothing runs as main (2.21 to 2.31 ms against 2.41 on
a loaded run, the steered one 2.75). Steered, the eggs that roll off the
pile keep their energy, as a rolling egg should (its sum of v² and
(0.2 w)² after 20 s, 177 against main's 127), and 2% fewer contacts are
recycled. The wide solver builds a slot's turning masks once a pass.

Cost, best of 2 to 4 runs on a loaded machine:

| scene | rolled points | and turned levers |
|---|---|---|
| `bench/cylinder.ae`, 256 wheels rolling, ms per step | 0.464 | 0.468 |
| wheels spinning against the road | 0.456 | 0.450 |
| wheels rolling, off the ground | 0.0510 mm | 0.0510 mm |
| suite: convex pile | 9.94 | 9.89 |
| suite: junkyard | 20.69 | 21.00 |
| suite: spinner | 3.45 | 3.49 |
| suite: washer | 16.00 | 16.14 |

The suite's height sums, contact and awake counts are bit for bit: a
Box3D scene has no turning side unless round contacts are on. A wide
constraint carries the slot's turning sides in one int beside its limit
flag, so it is no larger.

## Mesh edges by default (2026-12-14, #380)

A box 1.4 by 0.06 by 3 m (505 kg) glides at 72 m/s, no gravity, over a
flat mesh of 0.4875 by 4 m cells, 5 lateral places by 5 gaps, at 240 Hz in
4 sub-steps (Paddock's repro, `repro/hull_over_flat_mesh.ae`, here
straight on aephysics):

| gap | edges not identified | identified (now the default) |
|---|---|---|
| 42 and 20 mm | 0 of 10 thrown | 0 of 10 |
| 15 mm | 5 of 5: up to 2.27 m/s up, down to 68.5 m/s | 0 of 5 |
| 10 mm | 5 of 5: up to 3.20 m/s up, down to 65.9 m/s | 0 of 5 |
| 5 mm | 5 of 5: up to 4.16 m/s up, down to 65.4 m/s | 0 of 5 |

The throw is one contact at the box's front corner against a lone
triangle's edge: normal (0.78, 0.62, -0.09), 19 mm off, closing at
6.8 m/s along it, 1347 N s in one step. Box3D does the same with its
default `b3MeshDef`. PhysX's cooking computes active edges unless
`eDISABLE_ACTIVE_EDGES_PRECOMPUTE` is set, and `mesh_def()` now does the
same. Box3D's grid, box and wave meshes pass the flag themselves and are
unchanged.

## Solver iterations per body (2026-12-15, #383)

PhysX's `setSolverIterationCounts`: a body's contacts and joints go to the
serial overflow and are solved as many times a sub-step as it asks, the
rest of the world once. Probe for ae3d's car against ragdolls (ae3d#982,
#1175): a limp 12-bone figure lying on a static ground and a 1380 kg box
car on four 0.33 m balls dropped onto it, 60 Hz, 4 sub-steps. The fastest
the car moves up after it lands, m/s (restitution 0):

| | 0.5 m | 1 m | 1.5 m | 2 m | 2.5 m | 3 m |
|---|---|---|---|---|---|---|
| bones at 1 and 1 (Box3D's one pass), wide | 0.24 | 0.88 | 1.00 | 1.17 | 2.01 | 2.12 |
| bones at 1 and 1, scalar | 0.29 | 0.46 | 1.15 | 1.25 | 2.05 | 2.18 |
| bones at 4 and 4, wide and scalar | 0.077 | 0.023 | 0.079 | 0.19 | 0.45 | 0.32 |

At 3 m, other passes and settings (wide):

| | car up |
|---|---|
| bones at 2 and 2 / 8 and 8 | 0.41 / 0.28 |
| bones at 4 position, 1 velocity / 1 position, 4 velocity | 0.63 / 0.037 |
| every contact in the world at 4 and 4 (an experiment) | 0.58 |
| warm starting off | 0.25 |
| push-out speed 0.5 instead of 3 | 2.01 |
| loaded contacts on | 2.22 |
| 8 sub-steps / 16 sub-steps | 0.89 / 0.17 |
| the same drop beside the figure, on bare ground | 0.000005 |

The spring back is Gauss-Seidel's convergence at a 100:1 mass ratio, not
the push-out: the impulse that stopped the car is warm-started into the
next sub-step and one pass cannot take it back through a limb pressed on
the ground. Box3D lists extreme mass ratios as a limitation
(docs/loose_ends.md).

Cost, 25 limp figures lying on the ground (325 bodies, about 1300
contacts and 350 joints), single thread, ms per step over steps 300 to
600, three runs each:

| bones | step | of it the solve |
|---|---|---|
| 1 and 1 | 0.69 to 0.92 | 0.64 |
| 2 and 2 | 1.52 to 2.14 | 1.74 |
| 4 and 4 | 2.77 to 3.72 | 3.44 |

Moving the contacts off the colours' wide lanes costs about 0.26 ms of
it, each further pass in both stages about 0.85 ms: the serial solver's
65 ns a constraint a pass. Passes are for the bodies that need them.
With no body asking, the golden trace is bit for bit.

## Continuous sweeps skip far meshes (2026-12-15, #385)

Paddock's race world (41 bodies, 401 shapes, 9 circuit-wide meshes, cars
at 40 to 80 m/s, 240 Hz, 4 sub-steps) stepped in 0.83 to 1.32 ms, 0.60 to
0.98 of it "solve", with no joints. `bench/circuit_cars.ae` reproduces it:
10 cars of a chassis and 36 small parts at 70 m/s over 9 track bands each
widened to the whole track, 3330 contacts. The solver stages take 0.003 ms;
the rest of "solve" is finalize's continuous sweep. A body is fast by its
smallest shape (a 10 cm part at 240 Hz: above about 12 m/s), so every shape
of a car is swept, and each sweep met all 9 meshes and walked their
triangle trees to find nothing. At 1 m/s the same world's solve is 0.009 ms.

Now a fast body with several shapes tries its whole sweep against each mesh
and height field once and skips the ones with no triangle in it. Single
thread, 1200 steps, ms per step; finalize is the profile's `transforms`:

| world | finalize before | after | step before | after | state hash |
|---|---|---|---|---|---|
| 36 parts, 9 meshes (quiet machine) | 0.43 | 0.080 | 0.79 | 0.46 | same |
| 36 parts, 9 meshes (loaded, 3 runs) | 0.55 to 0.73 | 0.10 to 0.12 | 1.01 to 1.35 | 0.56 to 0.71 | same |
| 36 parts and 4 wheels on the road (loaded, 3 runs) | 0.79 to 0.89 | 0.30 to 0.32 | 1.60 to 1.77 | 1.11 to 1.20 | same |
| + a wall hit at 150 m, spin 3 rad/s (quiet) | 0.234 | 0.097 | 0.59 | 0.46 | same |
| 36 parts, a wall at 60 m, spin 8, 90 m/s (quiet) | 0.249 | 0.095 | 0.65 | 0.47 | same |
| 8 parts, 4 wheels, 3 meshes, no rays (loaded, 3 runs) | 0.091 to 0.095 | 0.078 | 0.29 to 0.30 | 0.275 to 0.279 | same |
| chassis only, 9 meshes (one shape: no cull) | 0.025 to 0.028 | 0.027 to 0.030 | 0.059 to 0.063 | 0.057 to 0.062 | same |

What stays with wheels on the road is the road meshes' sweeps of every
shape, each finding its few triangles. Skipping the mesh sweeps altogether
(an experiment, not a fix) gives the floor: 0.049 ms.

## Convex decomposition (2026-12-15, #391)

`aephysics.decompose` is V-HACD 2 as Blast ships it in PhysX, against the
reference itself: `target/decompose_vhacd.exe`, built by
`scripts/build_physx.sh` from Blast's sources with MSVC /O2 as Blast
compiles them (no OpenMP, no OpenCL), V-HACD's own settings but 8 hulls.
`bench/decompose.ae` gives both the same OBJ and measures both sets of
hulls with the same code: the hull count, their vertices, their volume
(a quickhull of each one's points) over the mesh's (closed meshes only),
and how far they reach out of the mesh: every vertex and every midpoint of
two vertices of a hull, 0 inside a closed mesh, else its distance to the
surface, the worst and the mean. One thread, wall time, fastest of 3.

The meshes: a unit box; an L, a 2 x 1 foot and a 1 x 1 leg, 1 deep; a
torus, radii 1 and 0.3, 1,024 triangles; a ring, a square-section torus,
radii 0.8 and 0.2, 384 triangles; and an open shell, a 4 x 1.2 x 1.8 box
with no floor, one skin of 10 triangles (a car's panels).

| mesh, voxels | hulls (ref / ours) | volume over the mesh's | outside, worst (m) | outside, mean (mm) | time (ms) |
|---|---|---|---|---|---|
| box, 100k | 1 / 1 | 1 / 1 | 0 / 0 | 0 / 0 | 110 / 4.7 |
| L, 100k | 2 / 1 | 0.991 / 1.167 | 0.004 / 0.5 | 0.1 / 36 | 748 / 2.1 |
| torus, 100k | 7 / 6 | 1.060 / 1.075 | 0.210 / 0.195 | 2.9 / 2.5 | 680 / 297 |
| ring, 100k | 8 / 8 | 1.367 / 1.186 | 0.088 / 0.065 | 8.1 / 1.5 | 813 / 207 |
| shell, 100k | 8 / 8 | open | 0.045 / 0.025 | 12.0 / 8.4 | 1015 / 64 |
| box, 200k | 1 / 1 | 1 / 1 | 0 / 0 | 0 / 0 | 89 / 3.7 |
| L, 200k | 2 / 2 | 0.991 / 1.008 | 0.004 / 0.025 | 0.1 / 1.1 | 750 / 33 |
| torus, 200k | 8 / 8 | 0.959 / 1.021 | 0.070 / 0.068 | 1.2 / 1.0 | 1286 / 710 |
| ring, 200k | 8 / 8 | 1.163 / 1.179 | 0.070 / 0.070 | 3.4 / 1.5 | 1321 / 304 |
| shell, 200k | 8 / 8 | open | 0.034 / 0.145 | 8.9 / 9.5 | 1429 / 100 |
| box, 1M | 1 / 1 | 1.000 / 1 | 0 / 0 | 0 / 0 | 176 / 13 |
| L, 1M | 2 / 2 | 0.997 / 1.005 | 0.015 / 0.015 | 0.3 / 0.6 | 881 / 121 |
| torus, 1M | 8 / 8 | 1.005 / 1.028 | 0.081 / 0.063 | 1.0 / 1.0 | 4610 / 3004 |
| ring, 1M | 8 / 8 | 1.080 / 1.158 | 0.076 / 0.071 | 1.9 / 1.9 | 5778 / 1184 |
| shell, 1M | 8 / 8 | open | 0.015 / 0.014 | 5.3 / 5.0 | 5306 / 270 |

Three of Paddock's car parts (private meshes, not in the repo), 200k
voxels, fastest of three alternated runs of 3. Corrected with #393: the
rows first published here came from an earlier state of the module (the
sidepod's 0.234 m, the tub's 0.235 m, the wing's 0.0006 m); these are the
module as merged, so the sidepod is the one part where ours reaches
further out:

| part | hulls | volume over the mesh's | outside, worst (m) | outside, mean (mm) | time (ms) |
|---|---|---|---|---|---|
| sidepod cover, 17,958 triangles, open | 8 / 8 | open | 0.287 / 0.305 | 36 / 31 | 2716 / 575 |
| monocoque tub, 12,044 triangles, open | 8 / 8 | open | 0.260 / 0.198 | 33 / 30 | 2544 / 1187 |
| front wing, 1,748 triangles, closed | 3 / 3 | 1.011 / 0.942 | 0.0079 / 0.0026 | 0.42 / 0.003 | 704 / 150 |

What made the difference, each measured on the way:

- **The L at 100k is the reference's accident.** Its grid takes the voxel
  from the last axis when two extents tie, so an L as wide as deep got 7.5
  times the voxels asked for (778,240) and split. Ours takes the longest
  extent and gets 103,455, and a part is split only while its concavity
  beats its surface voxels' volume (21% of the L's hull at that size), so
  it stays whole. So does the reference's, on an L 1.9 tall (no tie): one
  hull, 0.477 m out. Hence the default of 200,000 voxels, not V-HACD's
  100,000.
- **Vertices to the nearest point of the mesh.** The reference moves a
  hull's vertex along the ray from the hull's centre to the hit nearest
  it, which puts a corner voxel's vertex on a face beside the mesh's
  corner. The L's hulls at 200k held 0.957 of it that way, 1.008 now; the
  ring at 100k went from 1.336 to 1.186 (the reference's 1.367).
- **Only the possible vertices to quickhull.** A voxel between two others
  on a line of the grid has its corners inside their hull, and so does a
  corner between two on a line of the corner lattice: the torus at 1M
  handed 4.5 million points to its 1,297 hulls before the voxel filter,
  2.5 million after the corner filter, with the same hulls. The time
  stayed (3.1 s of hulls): what is left is the builder walking every face
  for each vertex it adds, which a 500-vertex voxel hull pays and a shape's
  128-vertex hull does not (#393, below).
- **The cut search walks the surface voxels and counts the clipped
  volumes once a part** (an axis's layers summed from the top), where the
  reference walks every voxel for every plane: with the voxel filter
  above, the L at 1M fell from 315 to 138 ms.

The shell at 200k is the one row behind: the first cut of a box shell
costs the same concavity on any axis (the two halves' hulls always fill
the box), so the balance and symmetry terms choose, and they nearly tie
between the reference's middle z cut and our y cut at 0.31 m. Ours leaves
the top panel joined to the walls' upper strips, which no cut within the
depth left can part. At 100k and 1M ours comes out ahead.
The hulls are the same bytes at -O0 and -O3 (the test pins the torus's).

## Hull builder on large hulls (2026-12-15, #393)

Quickhull picked each next vertex by walking every face of the hull for
the farthest conflict, and found the faces a vertex deleted by walking
every face again: two whole-hull walks a vertex, nothing for a shape's
hull of a few dozen vertices, most of a decomposition's time for its
voxel hulls of several hundred (3.1 s of 3.2 s on the torus at 1M).

Past 128 faces the pick now comes from a max-heap of faces by farthest
conflict, ties to the face that joined the list first (each face is
stamped when it joins, and the list only grows at its back), so it picks
the face the walk picked. A face whose farthest conflict changes is
queued again before the next pick under a new version, and entries of
older versions are dropped when they reach the top. Below 128 faces the
walk stays: under that a walk costs less than the heap's upkeep (a
64-entry heap from the first vertex made 32-vertex hulls of 64 points 65%
slower). The deleted faces are recorded as they are marked and retired
from the record. The order they retire in only decides which free slot
is handed out next, and no slot index reaches a hull (it is packed by
walking the face list and each face's ring), so every hull is the same
bit for bit: test_hull pins a 1,024-point sphere and an all-ties lattice
shell (222 vertices) to the walk's vertices and volume, test_decompose
pins the torus's hulls, the golden trace holds, and every hash below is
unchanged.

`bench/decompose.ae`, main against the branch, fastest of 3 (time in
ms; the reference's times are in the table above):

| mesh | 100k | 200k | 1M |
|---|---|---|---|
| torus | 310 / **147** | 572 / **227** | 2950 / **823** |
| ring | 208 / **160** | 285 / **199** | 1215 / **909** |
| shell | 62.5 / 62.3 | 92 / 102 | 266 / 263 |
| L | 2.0 / 2.1 | 31.8 / 33.3 | 119 / 122 |
| box | 3.5 / 3.3 | 3.3 / 3.3 | 13.6 / 14.9 |

Paddock's parts at 200k, fastest of three alternated runs of 3: sidepod
cover 575 / **405**, monocoque tub 1187 / **491**, front wing 150 /
**129** (the reference 2716, 2544, 704). The shell, the L and the box keep
small hulls and stay where they were (the 10% on the shell at 200k is
run to run: 92 / 97 and 142 / 137 in two other runs).

`bench/hull.ae`, the hulls the engine builds, best of 5 alternated: 200
spheres of 64 points to 32 vertices 4.38 / 3.98 ms, 20 cubes of 4,096
points 5.34 / 5.38 ms, 2,000 boxes 0.831 / 0.835 ms.

What is left on the ring at 1M: adding each vertex (horizon, cone,
merges, the orphans' new faces) 24% of the samples, the cut search and
the extreme filter 19%, and 30% outside the executable (the C runtime and
the system, not broken down here).

## Hull builder memory (2026-12-15, #395)

The hull builder sized its pools for the most vertices a build may end
with, which for `point_hull` is the cloud's point count: a decomposition's
part of 2,000 voxel corners got pools for a 2,000-vertex hull, allocated
and zeroed, while its hull ends with a few hundred (the torus at 1M: 1,956
points and 483 hull vertices a build on average; the L: 867 and 9). Every
build paid for it, and a decomposition builds thousands.

The pools now start sized for a 32-vertex hull and grow, doubling, as the
hull does: before each vertex is added, to what a hull of that many
vertices can need, the bounds the full sizes came from. They grow between
vertices only, keeping every index (the face list's sentinel moved to
slot 0 and the conflict lists' sentinels follow the points, so a bigger
block is the old one copied and extended). That alone made the torus at
1M 3 to 4% slower, every build growing its pools from 32 again: with
realloc, which grows in place where it can and zeroes nothing it copies,
it was slower still.

So the memory also outlives a build. `hull.HullWorkspace` holds the
builder's pools and its scratch, `hull.point_hull_in` builds in one, and a
decomposition keeps one for its run: once its pools have grown to its
largest hull, a build allocates nothing. `point_hull` builds in a
workspace of its own, and `create_hull` is unchanged. A build writes every
slot before it reads it, so what an earlier build left in a pool is never
seen. The one field read first is a face's mark for the record of changed
faces, and no build leaves a face marked: every build ends with a pick,
which clears the record and its marks.

One finding on the way: with the vertex block allocated after the faces
and edges rather than before, `bench/hull.ae`'s 200 hulls of 64 points
capped at 32 vertices took twice as long (5.7 to 10.8 ms), with the same
work in the same sizes. The blocks are allocated in their old order.

Every hull is the same bit for bit: every hash below is unchanged, the
golden trace holds, and `test_hull` builds the large sphere, the lattice
shell, smaller clouds and a flat one in one workspace in an order where
each build finds what a different build left, each equal to a fresh
builder's, and checks that a second round allocates nothing.

`bench/decompose.ae`, #394 against this branch, fastest of two
alternated runs (each the fastest of 3), in ms. The machine was running
other work, so the times are higher than the #393 table's; the two builds
ran in turn under the same load:

| mesh | 100k | 200k | 1M |
|---|---|---|---|
| torus | 182 / **148** | 331 / **284** | 1310 / **1168** |
| ring | 201 / **155** | 280 / **238** | 1453 / **1172** |
| shell | 68 / **48** | 117 / **92** | 415 / **353** |
| L | 2.7 / 2.6 | 46 / **18** | 194 / **98** |
| box | 5.3 / 4.1 | 5.2 / 4.4 | 22.4 / 23.1 |

1.12 to 2.5 times faster, the box level (24.4 to 25.8 ms on both over six
more alternated runs at 1M). Paddock's parts at 200k: front wing 204 /
**123**, sidepod cover 616 / **475**, monocoque tub 800 / **594**.

`bench/hull.ae`, the hulls the engine builds, three alternated runs:
spheres 5.7 to 6.1 / 5.5 to 6.8 ms, cubes 7.2 to 8.0 / 5.6 to 7.8 ms,
boxes 1.16 to 1.55 / 0.83 to 1.55 ms: level.

## Aggregates (2026-12-15, #397)

PhysX's `PxAggregate` gives the broad phase one box for a group of
actors: a car's 36 parts or a ragdoll's limbs are one proxy against the
world, and their pairs among themselves are kept in the aggregate. Here a
world's aggregate holds dynamic bodies; their shapes go to a fourth tree,
the members' tree, and the aggregate tree holds each aggregate's union
box. Two aggregates whose boxes overlap test their members against each
other, a member and a static or kinematic shape meet through the
aggregate's box, and an aggregate's own members meet only when it asks
for self collision.

Each pair of aggregates (and each aggregate against a static proxy) keeps
a record: a bitset of which member pairs overlap. A member pair is tested
only when one side moved, and reported as a candidate only when it is new
or one side was refreshed (a proxy remade, a joint between them gone, a
filter changed). The candidates go through the world's pair set like any
others, so a world with aggregates steps bit for bit like one without:
every hash below is equal on both sides, and `test_aggregates` steps 6
figures, crates, a bullet and an explosion through member changes, a body
set static and back, an aggregate destroyed, a filter changed, a snapshot
and a recording, comparing each step's hash with the plain world.

On the way, two orders the world did not fix before: an explosion's
impulses are applied in shape id order, and a bullet's sweep visits the
moving shapes in shape id order. A shape in a different tree visits in a
different order, and a time of impact taken against the fraction so far,
or a body's impulses summed, depends on it. The static pass and non-bullet
bodies are unchanged, and the golden trace has neither.

`bench/circuit_cars.ae` (PARTS=36 MESHES=9 WHEELS=1 STEPS=600, each car
its own aggregate without self collision) and `bench/ragdolls.ae` (24
figures, each its own aggregate with self collision, STEPS=300), plain /
aggregates, three interleaved rounds, ms a step:

| scene | step | pairs | candidates a step |
|---|---|---|---|
| 10 cars | 1.010 to 1.019 / **0.915 to 0.932** | 0.136 to 0.139 / **0.044 to 0.048** | 4,252 / **6** |
| 24 cars | 2.416 to 2.452 / **2.225 to 2.262** | 0.281 to 0.286 / **0.108** | 10,205 / **15** |
| 24 ragdolls standing | 1.050 to 1.072 / 1.050 to 1.063 | 0.016 to 0.017 / 0.019 to 0.020 | 108 / 5.6 |
| 24 ragdolls in a heap | 1.093 to 1.107 / 1.098 to 1.120 | 0.050 to 0.051 / 0.063 to 0.066 | 430 / 35 |

Cars gain: the pairs pass 2.6 to 3 times faster and the step 8 to 9%.
Ragdolls do not: a limp body moves every limb every step, so the members'
pairs are tested anyway, and in a heap the aggregates overlap and test
member against member (about 2,400 visits an update, 36 us of the 63).
They are level standing and up to 0.015 ms slower in a heap, so the guide
recommends aggregates for rigid assemblies of many parts, not for
ragdolls. Contacts are the same either way: 872 standing, 1,898 in the
heap.

## Mesh queries skip proven empty rooms (2026-12-16, #388)

A mesh contact keeps the triangles within the shape's bounds, grown by a
5 cm margin and the speculative distance. At 70 m/s and 240 Hz a shape
moves 29 cm a step, so a fast shape leaves that box every step, and each
of its contacts walks its mesh's triangle tree again. Box3D does the
same. A circuit's meshes span the circuit, so most of these walks are
against meshes far from the car, and they find nothing.

When a walk finds no triangle, it now also proves a larger box empty: the
room. The walk prunes by the room rather than by the query box. At each
leaf and each triangle it meets apart from the query, the room shrinks to
leave that triangle out:
- by the triangle's bounds where they lie apart from the query, along the
  axis that keeps the most of the room;
- otherwise, to the query box grown by the triangle's separating reach:
  how far the box can grow on every side and still miss the triangle,
  read from the same separating axes as the query's own triangle test.

The room tried is the query box stretched 32 times as far as it moved
since the last query, plus 5 cm all round. A fast shape's next queries
lie along that stretch, and a long, narrow room meets few triangles. A
uniform room of 1 to 6 m skipped as many walks but met the road's
triangles and the neighbouring bands, and proving it cost more than the
walks it saved.

While a later query box lies strictly inside the room, the walk is
skipped: no triangle, as the walk would give. The same nodes are visited
in the same order, so the triangles and their order are the reference's.
The room is stored in the mesh's local space, its faces drawn in by a
millionth of their size, far more than any rounding. Meshes only; height
fields walk as before. A contact is 8 bytes longer, and the snapshot
format moves to version 37 (body sets to 10).

`bench/circuit_cars.ae` (PARTS=36 WHEELS=1 STEPS=600, 9 meshes unless
noted), main / this branch, three interleaved rounds, ms a step, hashes
equal:

| scene | collide | step |
|---|---|---|
| 10 cars | 0.327 to 0.332 / **0.265 to 0.271** | 0.586 to 0.591 / **0.522 to 0.530** |
| 24 cars | 0.805 to 0.813 / **0.661 to 0.664** | 1.389 to 1.396 / **1.246 to 1.248** |
| 24 cars in aggregates | 0.796 to 0.813 / **0.653 to 0.655** | 1.276 to 1.299 / **1.128 to 1.135** |
| 10 cars, no wheels | 0.280 to 0.292 / **0.218 to 0.219** | 0.408 to 0.426 / **0.349** |
| 10 cars, 1 mesh | 0.075 / 0.075 to 0.076 | 0.229 to 0.231 / 0.225 to 0.231 |

Collide is 18 to 25% cheaper and the step 10 to 16% cheaper. A bound,
wrong on purpose (a walk that found nothing never made again), gives
0.264 ms against these 0.268: the rooms take nearly all of it. The rain
(`bench/human.ae`: 5.07 to 5.16 / 5.08 to 5.19 ms) and
`bench/mesh_contact.ae` (box 320 to 329 / 320 ms) are level, with the
same checksums.

## Mesh contacts with no triangle skip the manifold pass (2026-12-16, #400)

After #388 most far mesh contacts refresh their triangle cache to
nothing, with no walk. They still ran the rest of the manifold pass
every step: the contact's dispatch, the scratch checks, the mesh
manifold call, freeing no manifold, the hit event flag, the per-point
loop. In the car scenes that pass, finding nothing, was most of collide.

A lone mesh or height field contact with no manifold now refreshes its
cache first, with the speculative distance the pass would use. With no
triangle, the pass could only free no manifold and clear the touching
and hit event flags; it does that and returns. With triangles, the pass
runs, and its own refresh keeps this one's triangles and warm starts
(the new query bounds hold the shape's). The recycle test and the cached
transforms it reads come before, as they were. A bound that skips such
contacts before the recycle test is not exact, since recycling a contact
with no manifold keeps it empty while its shape moves.

`bench/circuit_cars.ae` (PARTS=36 WHEELS=1 STEPS=600, 9 meshes unless
noted). First, one binary with the skip behind a switch, on a quiet
machine, three rounds, ms a step:

| scene | collide | step |
|---|---|---|
| 24 cars in aggregates, without / with | 0.82 to 0.88 / **0.54 to 0.57** | 1.42 to 1.51 / **1.08 to 1.14** |
| a bound, wrong on purpose (no refresh in an empty room) | 0.34 to 0.40 | 0.86 to 1.01 |

Then main / this branch, five interleaved rounds on a machine loaded by
other work (every time about 1.5 times the quiet one), medians and
ranges, hashes equal:

| scene | collide | step |
|---|---|---|
| 10 cars | 0.50 (0.49 to 0.57) / **0.35 (0.32 to 0.37)** | 0.96 / **0.80** |
| 24 cars | 1.18 (1.14 to 1.20) / **0.85 (0.80 to 0.96)** | 2.19 / **1.87** |
| 24 cars in aggregates | 1.10 (1.05 to 1.15) / **0.66 (0.59 to 0.84)** | 1.89 / **1.31** |
| 10 cars, no wheels | 0.37 (0.29 to 0.37) / **0.23 (0.17 to 0.27)** | 0.58 / **0.41** |
| 10 cars, 1 mesh | 0.128 / 0.124 | 0.378 / 0.389 |

Collide is 28 to 40% cheaper with nine meshes, level with one. The rain
(`bench/human.ae`, 8.68 / 8.90 ms median on the loaded machine, ranges
overlapping) is level, with the same height sum.

What remains of these contacts is the refresh itself (the inverse
transform and the room check), 13% of the 24-car step's samples, and
the continuous pass's transforms phase (0.65 ms of the 1.1 ms step),
mesh time of impact alone 0.25 ms.

## Stage workers scaled to the work (2026-12-16, #403)

The solver runs a step as a series of stages: the prepares, then for
each sub-step the velocities, the warm start, the solve, the positions
and the relax over each active colour, then the restitution and the
stores. Every stage ends in a barrier that all of the step's workers
meet, whatever their share of its blocks. Box3D does the same. With
four sub-steps and ten colours that is about 140 barriers a step, so
each worker adds a fixed cost, while its share of the work shrinks as
workers are added. ae3d steps on 24 threads, and in its motion scenes
the joint constraints were 87 to 92% of the step.

`bench/joint_chains.ae` stands in for those scenes: figures of
aephysics.human, each bone held by a motor joint to a swaying kinematic
anchor (the pose drive of an active ragdoll). On main, one figure took
2.7 times as long on 24 workers as on one, and past 8 workers every
size from one figure to 48 got slower. The times fit W / n + k B n on
n workers, W being the work and B the barriers, least at n = sqrt(W / (k B)).

A step's stages now run on sqrt(units / (0.25 barriers)) of the world's
workers, at least one and at most all of them. A unit is a body, a joint
or a contact constraint (four for a wide one), and the barriers are
counted from the sub-steps, the active colours and the restitution's
passes. The constant 0.25 was the best of 0.25, 0.5, 1 and 2 across 1
to 150 figures. The colours and blocks set the results, not the worker
count, so the results are the same bit for bit on any number of workers.
The other passes (pairs, collide, finalize) still spread over every
worker, and the task contexts are cleared and merged for all of them.
Jolt likewise sizes its job counts by the work.

`bench/joint_chains.ae`, 300 steps, main / this branch, three
interleaved rounds, median ms a step (ranges did not overlap except
where level), checksums equal:

| figures | workers | main | this branch |
|---|---|---|---|
| 1 | 24 | 0.108 | **0.045** |
| 6 | 24 | 0.255 | **0.190** |
| 24 | 24 | 0.576 | **0.401** |
| 48 | 24 | 0.837 | **0.598** |
| 150 | 24 | 1.527 | **1.403** |
| 1 | 4 | 0.061 | **0.043** |
| 24 | 4 | 0.427 | 0.424 |
| 150 | 4 | 2.075 | 2.075 |
| 24 | 1 | 0.899 | 0.874 |

One figure on 24 workers now costs what it does on one thread (0.036 to
0.045 on main). Large worlds and few workers are level.
The rain (`bench/human.ae`, one thread) is level, with the same height
sum.

The profile's stage times (prepare_constraints, integrate_velocities,
warm_start, solve_impulses, integrate_positions, relax_impulses,
apply_restitution, store_impulses) were declared but never set, and read
0. They are now taken on the main worker as Box3D's are (#404). On 24
figures and 24 workers: prepare 0.017 ms, warm start 0.048, solve 0.089,
relax 0.086 of 0.30 constraints.

## Fast cars over fixed meshes (2026-12-16, #406, #407)

`bench/circuit_cars.ae` with 24 cars of 36 parts (CARS=24 PARTS=36
WHEELS=1 MESHES=9 AGGREGATES=1) has 8856 contacts. Nearly all of them pair
a part with one of the nine circuit-wide meshes, and most of those meshes
have no triangle near the part.

**Rooms in the world.** A mesh contact's refresh (`refresh_cache`) runs
for each of those contacts on every step. In a step:

- 8227 refreshes ended in a proven empty room (#388), with no walk of
  the mesh's tree;
- 269 walked the tree and found nothing;
- 360 found triangles;
- 221 kept their triangles.

Each room hit still inverted the mesh's transform and moved the query
box into the mesh's frame. A fixed mesh (on a static body) with no
rotation now keeps its room in the world: the room is shifted by the
mesh's position, then taken in by 1 µm plus 2.4e-7 of the coordinates'
size, which covers the rounding of that move and of the narrowing to
floats. A query box inside it is inside the room, so the refresh returns
with no transform. A rotated mesh keeps its rooms in its own frame. An
axis-aligned box inside a tilted room, which is long and thin, holds
next to nothing: in the test a tilt of 0.12 rad left no room hits at all.

**Continuous sweeps.** 984 swept shapes a step made 1640 times of impact
against surfaces. Each call recomputed the fast shape's swept bounds,
its extent (a loop over every hull vertex, only for the smallest extent)
and its centroid. Those are now taken once per shape and per fraction,
and the bounds at fraction 1 come from the mesh culling (#385), which had
already computed them.

**Moving meshes (#407).** A mesh contact kept its triangles while the
shape's world bounds stayed inside the bounds of the last query, as
Box3D's `b3RefreshCache` does. A mesh that moved under a shape at rest
therefore kept the triangles of where it had been:

- a kinematic wall mesh at 1 m/s passed through a ball at rest;
- a static mesh moved onto a ball found no triangle.

A fixed mesh's query bounds stay in the world and are dropped when its
body is moved. A moving mesh's are kept in its own frame.

Five interleaved rounds, 1200 steps, median ms a step (machine at 40 to
60% load), hashes equal:

| | main | this branch |
|---|---|---|
| step | 1.503 | **1.331** |
| collide | 0.760 | **0.667** |
| transforms (finalize with the sweeps) | 0.534 | **0.459** |

Sampling profile, same steps (samples over the whole run):

| function | main | this branch |
|---|---|---|
| all | 4712 | **3975** |
| refresh_cache | 679 | **310** |
| compute_swept_shape_aabb | 334 | **99** |
| shape time of impact | 272 | 238 |

The default circuit (10 one-hull cars) is level with an equal hash.
Static meshes that never move give the same bits as before: the golden
trace has a new scene, eight bodies of three shapes thrown at 30 to
60 m/s over a wave mesh, a circuit-wide grid, a tilted grid wall, a
compound's grid wall and a height field. Its 180 traced steps were
written from main and are matched bit for bit. Kinematic mesh contacts
change: they now see the mesh where it is.

## Island batches (2026-12-16, #410)

After #403 the stages of a crowd of ragdolls still ended in about 100
barriers a step: seven colours, each met by every worker after each
pass of each sub-step. A colour of 24 figures holds a few constraints
for each of 24 workers, so the meetings cost more than the work, and
past 8 workers the step stopped getting faster.

PhysX's CPU solver gives each small island to one task whole (its
island batches): prepared, iterated and stored with no barrier between.
That works here because of how the colours are made. Constraints of
one colour share no moving body, and two islands share no moving body.
So an island's constraints, taken colour by colour in the graph's
order, meet every body in the same order as the colour stages do, with
the same bits.

A step now sorts its islands before the prepares:

- An island is batched when it has at most a worker's even share of the
  step's constraints (or 64), has none in the overflow colour, and the
  step has at least two such islands on more than one worker.
- Each batched island's joints and mesh contacts take places after the
  graph's in their colour's order. Its convex contacts are put in a copy
  of the colour's list, each island's run starting a wide slot. Its
  bodies take places after the graph's in the step's body order.
- The graph's stages run over the graph's part alone, sized by #403's
  rule on the graph's work.
- One parallel pass hands each batch to a task. The task prepares the
  batch, runs the velocities, warm start, solve, positions and relax of
  each sub-step, then the restitution and the stores. A batch runs the
  restitution passes only when a contact of its island bounces; a pass
  skips a contact with none, so the bits are the same.
- The lists are restored after the step.

The marks are taken from each island's own lists, in parallel past 4096
batched constraints: 0.29 ms of setup on 10,780 cubes, 0.61 marked on
one thread. With one worker it never runs. `solver.set_island_batches`
and `set_island_batch_limit` turn it off or size it, and the counters
give `island_batch_count`.

`bench/joint_chains.ae` (BATCHES=0 turns it off), 600 steps, main and
this branch interleaved, three rounds, median ms a step, checksums
equal:

| figures | workers | main | this branch |
|---|---|---|---|
| 1 | 24 | 0.036 | 0.045 |
| 6 | 24 | 0.161 | **0.101** |
| 24 | 24 | 0.358 | **0.197** |
| 48 | 24 | 0.555 | **0.299** |
| 150 | 24 | 1.351 | **0.770** |
| 1 | 4 | 0.037 | 0.040 |
| 24 | 4 | 0.372 | **0.341** |
| 150 | 4 | 1.839 | 1.877 |
| 24 | 1 | 0.756 | 0.682 |

One figure is one island and runs as before (its spread is 0.029 to
0.048 on both), and on one worker nothing is batched. On 24 figures and 24 workers the constraints fell from
0.249 ms to 0.099; on 8 workers the step went from 0.315 to 0.208.

`bench/parallel.ae`, two interleaved rounds of main and this branch
(machine at 45 to 60% load), mean ms a step, height sums equal:

| scene | workers | main step | branch step | main setup | branch setup | main constraints | branch constraints |
|---|---|---|---|---|---|---|---|
| many pyramids | 24 | 4.23 | **2.34** | 0.05 | 0.26 | 2.90 | **0.97** |
| many pyramids | 8 | 4.22 | **3.51** | 0.04 | 0.28 | 2.79 | **1.91** |
| many pyramids | 4 | 6.51 | **5.70** | 0.04 | 0.33 | 4.53 | **3.46** |
| many pyramids | 2 | 10.98 | **9.20** | 0.04 | 0.45 | 8.06 | **5.96** |
| large pyramid | 24 | 2.03 | 2.07 | | | | |
| joint grid | 24 | 2.33 | 2.36 | | | | |

The large pyramid and the joint grid are each one island and are
level. The setup grows by the sorting (0.2 to 0.4 ms on 10,780 cubes),
well under what the constraints save.

## Seams between static surfaces (2026-12-16, #412, #413)

ae3d#1547: a body sliding across the seam where two flush static meshes
meet was kicked up, where one seamless mesh gives nothing. Box3D flags
only the edges two triangles of one mesh share, so each side's border
is a convex edge and a hull or ball crossing it takes that edge's
normal. The world now matches its static meshes' and height fields'
border edges and flags those that meet another surface flat or concave
(`aephysics.mesh_seam`, `enable_mesh_seams`, on by default).

The probe is the ae3d case: a 600 kg box 1.2 x 2.8 m (or the same as 24
boxes on one body) at 47 m/s along a road, 2 m/s across a 15 cm painted
line laid as its own mesh between two asphalt meshes, 120 Hz, 4
sub-steps, friction 0.4, 2 g. The number is the most upward speed after
a quarter second of settling, in m/s.

| road | one box before | after | 24 boxes before | after |
|---|---|---|---|---|
| one mesh | 0.0006 | 0.0006 | 0.000006 | 0.000006 |
| line flush | 0.518 | 0.0005 | 0.728 | 0.000003 |
| line 3 mm lower | 0.456 | 0.0006 | 1.015 | 0.00009 |
| line 6 mm lower | 0.430 | 0.0006 | 0.991 | 0.00009 |

Paddock's road cut in rows (#412, found on this PR): each strip one cell
wide, so the triangle beside the seam reaches the road's open edge, with
rows every 1 m on both sides (a vertex on the seam every metre). The box
with its long side along the seam met each row vertex's speculative
contact from the mesh ahead. A border vertex whose border edges are all
flat seams is now marked level, and a contact on it dropped:

| speed, across, yaw | edges only | with seam vertices | one mesh |
|---|---|---|---|
| 15 m/s, 3 m/s, 0 deg | 0.652 | 0.0006 | |
| 47 m/s, 1 m/s, 0 deg | 0.303 | 0.0024 | |
| 47 m/s, 3 m/s, 0 deg | 0.718 | 0.0018 | 0.0028 |

Yawed 2 or 5 degrees it was already under 0.003 m/s.

A 0.3 m ball rolling at 8 m/s across the same line, flush or cut in a
T-junction: 1.216 m/s up before, 0 after.

Cost, on two flush meshes of 37,500 triangles each: matching takes 4.2 to
5.0 ms on the first step (0.13 to 0.16 ms without seams), then 0.0002 ms
a step either way. A static box moved every step changes the static
version but not the surfaces, so the match is skipped: 0.00036 ms a
step with seams and without (1.9 ms before the surfaces' signature).

Mirrored meshes (#413): a mesh scaled with an odd number of negative
axes took each edge's inverse-concave bit as its concave bit. A mirror
reverses the winding, which renumbers the edges and keeps concave edges
concave. On a 6 x 6 wave mesh mirrored in x, 98 of 192 shared edges
differed from the flags identified on the mirrored geometry; now none.

The determinism trace is unchanged (1341 lines): none of its scenes has
two static surfaces meeting.

## Dynamic meshes (2026-12-16, #415)

Slice 1 of PhysX's dynamic triangle meshes: a closed mesh as a dynamic
body's shape, its mass, centre and inertia from its triangles (Kallay's
sums, as a hull's), still touching only convex shapes. A box mesh gives
the box hull's mass, centre and inertia to its float vertices; a torus
of 96 by 48 segments the analytic torus's within 0.65%, the polygons'
error falling about fourfold from 48 by 24 (the test checks both).

Found on the way: a mesh contact stopped at 256 triangles under the
other shape's bounds (Box3D's `B3_MAX_MESH_CONTACT_TRIANGLES`) and
dropped the rest. A dynamic ring of 2,304 triangles lying flat has about
a thousand under the ground's bounds; held by the first 256, a quarter
of it, it sank to 0.31 m below the ground. The cap hit static meshes too:
a 4 m box hull dropped on a static grid of 10 cm cells, 3,200 triangles
under it, was held by one strip at its edge, tipped and fell to 41 m
below. The gather now grows per worker as PhysX's does; both rest, the
box level at 0.255 (its half height and the 5 mm rest offset).

Cost (bench/mesh_body.ae): 64 rings, radius 0.5 m and tube 0.1 m, in an
8 by 8 grid on a box ground, 600 steps of 1/60 s in 4 sub-steps, sleep
off, the wall time a step over the last 300, the world's default
workers. Flat: laid
on the ground; tumbling: turned about all three axes and dropped 1 m.

| ring | flat ms a step | manifolds, points a ring | tumbling ms a step | manifolds, points a ring | rests at |
|---|---|---|---|---|---|
| 16 capsules on one body | 0.197 | 16, 32 | 0.245 | 17, 31 | 0.100 |
| mesh 24 x 12 (576 triangles) | 1.278 | 20, 81 | 1.235 | 19, 74 | 0.105 |
| mesh 48 x 24 (2,304 triangles) | 4.236 | 65, 261 | 2.946 | 48, 190 | 0.105 |

A ring against the ground is then 3.1 microseconds a step as 16
capsules, 20 as a coarse mesh and 66 as a fine one: every triangle near
the ground is a triangle-against-hull test each step, and the clusters
(Box3D's, by both the contact and the triangle normal within 5 degrees)
keep a curved mesh's rings of triangles apart, 65 manifolds where one
normal would do. A mesh body is for a few concave props, not a crowd;
the capsules stay the cheap ring. Some capsule rings were still rocking
at the end of the tumbling run (the highest centre 0.24 m); every mesh
ring lay flat.

The determinism trace is unchanged (1341 lines): none of its scenes has
a mesh with more than 256 triangles under a shape.

## Mesh against mesh through a signed distance field (2026-12-16, #415)

PhysX 5.13 collides a triangle mesh with another mesh only when one
carries a signed distance field (`contactMeshMesh`; mesh against height
field is GPU only). Here a closed mesh cooks a dense field
(`MeshDef.sdf_spacing`, `mesh.add_mesh_sdf`) in its block, and the other
surface's triangles (a static or moving mesh, or a height field) are
searched for their deepest point in it, as `sdfMeshCollision` does with
one field. Before, two surfaces never collided: a dynamic mesh fell
through a track mesh or terrain.

The field (tests/test_mesh_sdf.ae): a box mesh's is the box's own signed
distance at every grid point within 1e-5 (its float vertices); a torus
mesh's (96 by 48) the torus's within its tessellation (0.00283 against
the polygons' 0.00281), signed right at every point off the surface,
and between grid points within that and a twentieth of a cell. Cooking
the 2,304-triangle ring of the bench (unoptimised build):

| cell | grid | bytes | time |
|---|---|---|---|
| 4 cm | 36 x 36 x 10 | 50 KB | 63 ms |
| 2 cm | 66 x 66 x 15 | 255 KB | 314 ms |
| 1 cm | 126 x 126 x 25 | 1,550 KB | 1,750 ms |

The contact (tests/test_sdf_contact.ae): a box mesh with a field rests on
a grid mesh of 10 cm cells where a box hull does, level, and dropped on
an edge settles flat; a ring with a 2 cm field rests flat on the grid
and on a height field at 0.105 (its tube's radius and the 5 mm rest
offset); two field boxes stack. Reducing each patch by its widest points
alone (as a convex shape's clusters are) let the ring sink to 0.067: on a
curved surface the widest contacts are the shallow ones at the tube's
sides. PhysX keeps the deepest of each quarter of a patch, and so does
this.

Cost (bench/mesh_body.ae, the same 64 rings, one run, the machine
busier than for the table above, so read the rows against each other):

| ring | ground | flat ms a step | manifolds, points a ring | tumbling ms a step |
|---|---|---|---|---|
| 16 capsules | box hull | 0.289 | 16, 32 | 0.331 |
| mesh 48 x 24 | box hull | 4.856 | 65, 261 | 3.716 |
| 16 capsules | grid mesh | 1.455 | 16, 64 | 1.387 |
| mesh 48 x 24, 2 cm field | grid mesh | 0.161 | 1, 4 | 0.457 |

On the grid the field ring is the cheapest: its contacts with the
ground's triangles fold into one patch of four points lying flat, where
each capsule against the grid is a mesh contact of its own. Tumbling, a
ring touching on its side spreads over several patches (10 manifolds).

Fail checks: 13 mutants of the field, the contact and the pairing, each
caught by the two tests (a face normal for every feature, inside out not
turned, no rounding tolerance, a NaN let through, no inverse scale, the
distance not scaled, no splitting, the split normal not turned, no field
pairs, a gradient ignoring y, the widest-points cull, no descent, fields
pairing any two surfaces).

The determinism trace is unchanged (1341 lines): no scene of it has two
surfaces meeting.

## No ghosts at a flat inner edge or corner (2026-12-16, #418)

A car's floor (44 convex pieces whose edges turn up
in arcs and whose diffuser's tunnels rise), was thrown up crossing a
flush seam that a plain box crosses cleanly (#412). Taken apart, the
seams were not the cause: the same kick came over one mesh holding the
three strips, and over one mesh with a single inner edge along the way
(0.36 m/s). Two of Box3D's triangle against hull contacts were ghosts
where the surface runs on flat past the triangle's feature:

- the hull's face nearest the triangle as the axis: a 20 degree face of
  the arcs over the line's flat border was held off along its own slope
  (normal 0.34, 0.94), and as the floor slid on, the border's point sank
  under the face's plane and the floor rose;
- the GJK fallback beside a triangle's corner: the asphalt's corner at
  the seam pushed a piece 7 cm away almost straight back (normal 0.20,
  0.06, -0.98), 19,724 N s in one step, and a car at 47 m/s stopped.

PhysX 5.13 gives a convex face's contacts on a mesh the triangle's normal
and tests only active edges. Here a hull face, edge pair or GJK contact
at a flat feature (an edge flat within 5 degrees, a corner both of whose
edges are, or a seam) more than 5 degrees off the triangle's normal takes
that normal, each point's separation its height over the plane, and only
the points within the speculative distance (Box3D keeps a face's far clip
points, which stood up to 1.9 m over the plane and could cost the cull
the touching ones). The feature stays, so the mesh's rules still hold
back an edge or a corner of a triangle inside a flat area.

The issue's repro (the floor's 44 pieces, one 505 kg body with a
car's inertia, 2 g, 120 Hz, 4 sub-steps; the same scene in
plain aephysics), most upward speed after settling:

| road | speed | across, yaw | before | after |
|---|---|---|---|---|
| seam, rows 4 m against 1 m | 15 m/s | 1 m/s, 0 deg | 0.96 m/s, 54 mm | 0.0001 m/s |
| | | 3 m/s, 0 deg | 1.24 m/s, 61 mm | 0.0001 m/s |
| | | 1 m/s, 2 deg | 0.53 m/s, 21 mm | 0.0001 m/s |
| | | 3 m/s, 2 deg | 1.29 m/s, 40 mm | 0.0001 m/s |
| | | 1 m/s, 5 deg | 0.0001 m/s | 0.0001 m/s |
| | | 3 m/s, 5 deg | 0.69 m/s, 32 mm | 0.0001 m/s |
| | 47 m/s | 1 m/s, 0 deg | 1.28 m/s, 91 mm | 0.0002 m/s |
| | | 3 m/s, 0 deg | 0.57 m/s, 19 mm | 0.0001 m/s |
| | | 1 m/s, 2 deg | 1.04 m/s, 61 mm | 0.0003 m/s |
| | | 3 m/s, 2 deg | 1.74 m/s, 160 mm | 0.0002 m/s |
| | | 1 m/s, 5 deg | 0.0003 m/s | 0.0003 m/s |
| | | 3 m/s, 5 deg | 1.72 m/s, 188 mm | 0.0001 m/s |
| one mesh | 15 and 47 m/s | 1 m/s, 2 deg | 0.0002 m/s | 0.0002 m/s |
| seam, one hull of all the points | 15 m/s | 1 m/s, 2 deg | 0.0002 m/s | 0.0002 m/s |
| | 47 m/s | 1 m/s, 2 deg | 5.54 m/s, 1.70 m | 0.0022 m/s |

The test's own rounded floor (tests/test_mesh_seams.ae, a slab with 5 cm
arcs and a rising back, a car's mass) across the road of rows at 3 m/s:
0.23 m/s before, under 0.01 after. A box tilted 45 degrees on an inner
edge of a flat grid rests on one cluster with the grid's normal, where
Box3D gives the two faces at its edge each their own.

The determinism trace changes in one scene, the wave pile on a height
field whose edges bend up to the 5 degrees: it sleeps at step 325 where
it slept at 320 (converting every flat feature's contact, the 5 degrees
included, made it 362). The other scenes are unchanged.

## Two fields both ways, static compounds, field recycling (2026-12-20, #420, #421, #422, #425)

**A moving mesh on a static compound (#420).** The pairing had no
compound against mesh case, so a dynamic mesh fell through every static
compound. A box mesh (0.25 m half) dropped on a compound's hull child,
then on its grid mesh child, with the centre's height at rest:

| child | box hull | plain box mesh | box mesh with a field |
|---|---|---|---|
| hull, top at 0 | 0.249898 | 0.254955 (main: fell to -19.04) | 0.254955 (main: -19.04) |
| grid mesh at 0 | 0.254898 | passes through, no contact (as on a grid alone) | 0.254898 (main: -19.04) |

A mesh meets each child as it meets that shape alone, the child's
material, conveyor speed included, mixed as the child's own.

**Two fields sampled both ways (#421).** A cube's corner held into a
slab, gravity off, both with fields, and the deepest separation the
pair reports (the depth and the 5 mm rest offset):

| corner depth | one way, slab made first | one way, cube first | both ways, either order |
|---|---|---|---|
| 10 mm | -0.0050 | -0.0150 | -0.0150 |
| 30 mm | -0.0124 | -0.0350 | -0.0350 |

One way with the slab first, the slab's triangles were searched in the
cube's field: the face's depth inside the cube, not the corner's, so a
corner 10 mm in read as touching. PhysX's contactMeshMesh samples both
ways; here the lower shape id's triangles split against the other's
field, then the other's whole triangles against the first's field.

**Normals and the patch (#422).** A contact inside a triangle (or on a
flat edge of it) takes the triangle's face normal, one at a feature edge
or corner the field's gradient. With the gradient everywhere, as PhysX
does, a cube resting on a slab held eleven manifolds, its side faces'
pushing sideways in opposed pairs. A patch keeps a contact within 0.5 mm
of the deepest as deep as it: at PhysX's 1e-6 a resting cube lost a
corner to a centre point 0.05 mm deeper and rested 0.8 mm tilted.

**Field contacts recycled within a slop (#425).** A 0.5 m field cube
dropped corner first on a 4 m field slab (bench/field_pairs.ae); the
hull pair's corner sinks 6.9 mm:

| | slab first | cube first | rest's bottom corners apart, the worse order |
|---|---|---|---|
| main | 22.9 mm | 6.9 mm | 0.8 mm |
| both ways, recycled as a convex pair | 12.8 mm | 12.2 mm | 0.1 mm |
| both ways, recycled within a slop | 6.9 mm | 6.9 mm | 0.14 mm |

A field manifold holds each sampled triangle's deepest point, reduced
to four, not every feature near the other surface. Box3D's recycling
keeps the anchors while the bodies move less than 5 cm, and a dump at
the deepest steps showed anchors where corners had been 15 to 30 steps
earlier, none at the corner sinking. PhysX keeps no manifold for these
contacts. The recycling tolerance for a field pair (the pile of 27
cubes and of 27 rings on a grid, 300 steps, one layout):

| tolerance | slab first | cube first | cubes | rings |
|---|---|---|---|---|
| 0 (never) | 6.9 mm | 6.9 mm | 1178 ms | 3710 ms |
| 2 mm | 6.9 | 6.9 | 411 ms | 1021 ms |
| 5 mm (the linear slop) | 6.9 | 6.9 | 394 ms | 932 ms |
| 10 mm | 6.9 | 6.9, rests 1.5 mm tilted | 277 ms | 735 ms |
| 50 mm (Box3D's) | 12.8 | 12.2 | 154 ms | 574 ms |

27 rings in three layers over twelve starting layouts (900 steps): at
the slop all twelve sleep, between steps 127 and 400, the lowest ring
at 0.0639 to 0.0644 (0.065 is a ring's rest); on main eleven sleep
(203 to 363), lowest 0.0631 to 0.0640, and in the twelfth a ring
landing on its rim rolls off the 8 m grid. At 50 mm rings rested up to
4.2 mm deep (0.0608).

**Cost.** bench/field_pairs.ae, main against the branch (300 steps,
best of three):

| | main | branch |
|---|---|---|
| 27 field cubes | 109 ms, not all asleep by 300, lowest 0.2524 | 381 ms, asleep at 286, lowest 0.2548 |
| 27 field rings | 332 ms, asleep at 243, lowest 0.0634 | 896 ms, lowest 0.0642 |

The rings' cost splits between the two changes: without the reverse
pass they take 510 ms, and recycled over Box3D's 50 mm 574. bench/mesh_body.ae (64 rings, sleep off; one field per
pair, so only the recycling changes): a field ring lying flat on the
grid 0.127 ms a step on main, 0.096 here; tumbling 0.361 against 0.417,
12.4 manifolds a ring against 10.5. The other rows are unchanged within
noise.

Fail checks (tests/test_sdf_contact.ae, 26 checks): recycled as a convex
pair (2 fail), one way (2), the gradient everywhere (2), the reduction's
tolerance at 1e-6 (1), no compound against mesh pairing (4). The
determinism trace is unchanged (1346 lines): no scene of it has a field
pair.

## Static-only queries among moving bodies (2026-12-20, #423)

ae3d's feet cast ground, ceiling and inside probes in a world of animated
and falling bodies. A visitor could reject the moving hits, but the query
had walked every broad-phase tree and tested their shapes first. PhysX
gives a query `PxQueryFlag::eSTATIC` and `eDYNAMIC` to pick its pruners;
here a `QueryFilter` carries `body_kinds`, and a world query walks only
the trees of the kinds it asks for (the aggregates' members' tree, which
holds both moving kinds, when either is asked for, its shapes then
checked by kind). 0 is every kind, the default, so every existing caller
walks what it walked.

bench/static_rays.ae: 2,000 boxes on a 60 m slab with a wave mesh and 400
static kerbs; each frame 200 rays 1.5 m long down from 0.5 m, the
closest static hit, 300 frames:

| | ms a frame | tree nodes a ray |
|---|---|---|
| every tree walked, moving bodies rejected in the visitor | 0.099 | 21.8 |
| `body_kinds = QUERY_STATIC` | 0.037 | 7.0 |

The two agree on all 60,000 rays. With only the slab and the wave mesh
static (no kerbs) the rays cost 0.019 ms against 0.075. ae3d measured the
same kind of change through a copied static scene (#197): its feet went
from 1.451 to 0.314 ms a frame; this gives that without the copy, on the
live world.

Tests (tests/test_background.ae, 51 checks): static, kinematic, dynamic
and both moving kinds against the visitor's rejection, bit for bit, over
a dense dynamic tree and aggregate members, before and after a static
ground is added, moved and removed. Fail checks: every tree walked (7
fail, the node counts), every shape of the members' tree visited (1
fail, the kinematic rays: 380 of 400). Recordings write the filter's
kinds (major version 13).

## Retiring a sleeping island (2026-12-20, #424, #428, #429)

ae3d turned resting debris into static colliders by hand: it installed a
static hull where a piece rested and disabled the piece, and the disable
woke what the piece touched (#424). `dynamics.retire_island` does it in
the engine, for a complete sleeping island only: one static body with a
compound of every piece's shapes where they rest, the pieces destroyed
without waking anything, refused when the island cannot be kept exactly
(awake, past the caller's budget, a joint, a kinematic support, a
sensor, a shape a compound cannot hold, filters that differ). Neither
Box3D nor PhysX has it.

bench/retire_island.ae, the shape of the scene in the issue's report:
288 bricks in four walls, two volleys of four heavy balls, 120 Hz, 2,380
steps. The retiring run retires the islands of the bodies whose move
events say they fell asleep, at most 32 pieces a step:

| | dynamic only | retiring |
|---|---|---|
| bricks still dynamic at the end | 288 | 40 (islands of more than 32) |
| bodies awake at the end | 1 | 1 |
| transforms written | 125,912 | 121,409 |
| of them after the second volley | 32,517 | 28,014 |
| step time, whole run | 114 to 118 ms | 109 to 112 ms |
| retiring (152 islands, 256 pieces) | | 1.0 to 1.2 ms |
| static tree rebuilds | | 0.34 ms |
| reading the sleep events | | 0.16 ms |

Most transforms are written while the walls fall, which retiring cannot
change; after the second volley it writes 14% fewer, as the retired
walls take the balls as static geometry. That is the trade: a retired
piece no longer moves.

Retiring first cost 32 to 50 ms over the run, 0.23 ms an island, all of
it in `compound.create_compound` (#429). Every `dynamic_tree.tree_create`
allocated the queries' per-worker stacks, 786,688 bytes plus 262,144 of
distances, zeroed, and a compound's tree is built, rebuilt and baked
without a query; its baked tree queries on the compound module's shared
stacks. The rebuild took its item stack from the caller's query slot,
which is why every tree needed the whole block. A rebuild now uses a
16 KB stack of the tree's own (a tree is rebuilt on one thread at a
time), and `tree_create_unqueried` makes a tree without the query stacks
(a query on it takes stacks for its length, as a nested query does).
The tree's layout is unchanged, so compound bytes, snapshots, recordings
and the determinism golden trace are the same. bench/compound.ae:

| | origin/main 2bd0a80 | this change |
|---|---|---|
| 1,000 one-hull compounds built and freed | 261 to 273 ms | 1.6 to 1.7 ms |
| ten builds of the 2,000-child compound | 15.1 to 17.1 ms | 11.8 to 14.0 ms |

Testing the snapshot of a retired world found #428: a world where a
sleeping island had been destroyed (its solver set freed) loaded fine,
then crashed on the step a body fell asleep in it. `create_solver_set`
reused a free slot without making its buffers, relying on the element
sizes a destroyed buffer keeps; a loaded world's free slots are zeroed.
It crashed on origin/main too, without any retiring.

Tests: tests/test_retire_island.ae (70 checks), the new checks in
tests/test_snapshot.ae (472) and tests/test_dynamic_tree.ae (14,816).
Fail checks: each refusal removed (the awake one with both its guards,
the budget, the joint, the kinematic support, the sensor, the filter)
fails its check; children numbered without the kinds before them fail
2, hulls or rounded boxes left unturned fail the rays (5 and 1), the
default material fails 7, the compound without its pieces' contact
events fails 1, the replay without the retirement diverges; the solver
set slot reused without new buffers crashes the snapshot test, and a
rebuild on the query stacks or a query without its own stacks crashes
the tree test.

## Fast dynamic meshes (2026-12-20, #415)

A dynamic mesh was never swept by the continuous pass, and its least
extent was its bounds' corners' distance from its centre: a 0.5 m box mesh
counted as fast only past 0.22 m a step, and its one-sided faces let a
thin slab through below that. Now a mesh's least extent is half its least
thickness, as a hull's inner radius, and a fast mesh sweeps its own
triangles against what they can reach (see the guide's
[Where aephysics goes past Box3D](../docs/guide.md#where-aephysics-goes-past-box3d)).
PhysX sweeps a convex shape against a mesh triangle by triangle
(GuCCDSweepConvexMesh.cpp) and leaves a mesh against a mesh unswept.

bench/mesh_continuous.ae: 64 pieces thrown down at 40 m/s onto a 40 m
ground, 60 Hz, 4 substeps, 180 steps. Pieces: a 0.5 m box hull, the box
as a mesh with a field (12 triangles), a ring with a field (2,304
triangles). Grounds: a grid mesh of 0.5 m cells, a flat height field of
1 m cells, a 5 cm hull slab. "Deepest" is the furthest any piece's centre
went below its resting height while over the ground; "left" counts the
pieces that ended off the ground sideways. Per step, over all 180 steps,
optimized builds, the second of two runs:

| ground, piece | main: step, deepest, resting/left | branch: step (finalize, which holds the sweep), deepest, resting/left |
|---|---|---|
| grid mesh, box hull | 0.10 ms, 0 mm, 64/0 | 0.12 ms (0.01), 0 mm, 64/0 |
| grid mesh, box mesh | 3.09 ms, 162 m through, 57/4 | 1.93 ms (0.04), 114 mm, 47/17 |
| grid mesh, ring | 5.29 ms, 655 mm, 62/2 | 11.82 ms (3.16), 1 mm, 64/0 |
| height field, box hull | 0.07 ms, 4 mm, 64/0 | 0.07 ms (0.00), 4 mm, 64/0 |
| height field, box mesh | 3.10 ms, 162 m through, 57/4 | 1.88 ms (0.02), 79 mm, 46/18 |
| height field, ring | 4.51 ms, 636 mm, 63/1 | 11.87 ms (3.15), 7 mm, 64/0 |
| hull slab, box hull | 0.03 ms, 6 mm, 64/0 | 0.03 ms (0.00), 6 mm, 64/0 |
| hull slab, box mesh | 0.05 ms, 162 m through, 24/6 | 0.20 ms (0.01), 2 mm, 61/3 |
| hull slab, ring | 12.59 ms, 85 m through, 45/2 | 16.60 ms (4.92), 40 mm, 64/0 |

On main the meshes fall through and their pairs end: the cheaper steps
are the ones with nothing left to touch. On the branch every ring stays
on every ground. Rings roll and wobble at about 3 m/s and 6 rad/s for
seconds after landing, faster than half their 0.1 m tube a step, so 22
to 55 of the 64 are swept each step; the sweep costs them 3.2 ms a step on
the grid (about 0.08 ms a ring). Two things keep it there: each triangle's
own swept bounds, grown by its turn, are tested against where the target
can be met before any time of impact (a rolling ring's top never comes
near the ground), and once a triangle starts in contact the rest are not
tried, since only the core is swept then. Before those two, the rings
cost 10.2 ms a step in the sweep.

The box meshes that left the ground: landing on a corner, the field
contact holds only the points near that corner, the box pivots and sinks
(79 to 114 mm) and the contact throws it off sideways. A box hull on the
same grounds stays. That is the manifold, not the sweep: fixed in #431,
see [Field landings](#field-landings-2026-12-20-431).

Scenes without a dynamic mesh are bit-identical: the determinism trace
matches its golden file.

## Field landings (2026-12-20, #431)

A field (SDF) manifold kept its points within the speculative distance
(2 cm). A box mesh landing on a corner held only that corner's points,
pivoted on them and slammed its far corners in, where a box hull's
clipped face keeps its whole incident face. Now a field pair closing
along its last normals faster than the speculative distance and a step
of push-out recover (4.2 m/s at 60 Hz) keeps points out to its step's
travel and spin, capped at the larger body's farthest extent. A pair
touching for the first time collides again with that reach, and a point
past the speculative distance holds only when its gap lies along the
normal (see the guide's [Shapes](../docs/guide.md#shapes)).

bench/mesh_continuous.ae, the scene of
[Fast dynamic meshes](#fast-dynamic-meshes-2026-12-20-415). Optimized
builds, the second of two runs, main 9a6eb38 against the branch:

| ground, piece | main: step (collide), deepest, resting/left | branch: step (collide), deepest, resting/left |
|---|---|---|
| grid mesh, box mesh | 1.92 ms (1.81), 114 mm, 47/17 | 3.09 ms (2.98), 27 mm, 62/2 |
| grid mesh, ring | 12.44 ms (8.76), 1 mm, 64/0 | 12.89 ms (10.01), 4 mm, 64/0 |
| height field, box mesh | 1.95 ms (1.86), 79 mm, 46/18 | 3.41 ms (3.31), 18 mm, 64/0 |
| height field, ring | 12.36 ms (8.69), 7 mm, 64/0 | 12.30 ms (8.75), 10 mm, 64/0 |
| hull slab, ring | 18.16 ms (11.44), 40 mm, 64/0 | 18.81 ms (12.00), 40 mm, 63/1 |

The box hull rows, and the box mesh on the hull slab, are unchanged.
The box meshes cost more because they stay: on main 17 and 18 were
thrown off the ground and their contacts ended. The first touch also
collides twice. The rings cost the same within run-to-run noise
(8.0 to 11.5 ms of collide on either build over three runs). One ring
ending off the slab rolled there on its rim: thrown sideways by the pile on landing,
as on main, it stayed up on its rim instead of falling flat.

A single 0.5 m box mesh, turned 0.4 rad so it lands on a corner, thrown
straight down. Deepest corner over 120 steps (the box hull's in
brackets, unchanged):

| target, speed | main | branch |
|---|---|---|
| grid mesh, 20 m/s | 88 mm | 16 mm (63) |
| grid mesh, 160 m/s | 235 mm | 40 mm (100) |
| grid mesh, 640 m/s | 230 mm | 81 mm (79) |
| height field, 20 m/s | 83 mm | 55 mm (18) |
| height field, 160 m/s | 234 mm | 44 mm (88) |
| height field, 640 m/s | 230 mm | 44 mm (24) |

Spinning at 20 rad/s as well, at 160 m/s: 205 to 28 mm on the grid,
207 to 66 on the height field. Landing flat: at most 34 mm on main, 19 on
the branch. Two variants failed on the way. Reaching out before
the first touch held a box ending a step 8 cm above the grid at 160 m/s
at that gap: it spun at 27 rad/s and later sank 67 mm, and the rings'
collide rose about 60%. Without the facing rule, a flat landing at 40 m/s
sank 157 mm, and 8 and 9 box meshes were thrown off. The same reach on
box hulls against meshes was mixed (#433).

Scenes without a field pair landing fast are bit-identical: the
determinism trace matches its golden file.

## Custom convex shapes (2026-12-21, #445)

A custom convex shape is given by a support function registered under a
type id, and a small block of parameters (PhysX's PxCustomGeometry with a
convex core, Box3D has none). `bench/custom_convex.ae` builds a wheel
(radius 0.33 m, 0.24 m wide) from a support function on its radius and
half width and runs 256 of them against the same 256 built-in cylinders:
rolling at 10 m/s on a box, lying on their sides, standing on their caps,
600 steps of 1/60 s in 4 sub-steps, sleep off. Making one wheel takes
2.1 to 2.2 ms (mass from a 48-cell cube-sphere grid, a 42-corner hull);
its block is 7376 bytes. Two runs agreed to every digit on the distances;
times are the second run's, AVX2 build:

| wheels | ms per step | off the ground, mean / worst | other |
|---|---|---|---|
| custom, rolling | 0.79 | 0.0510001 / 0.0510002 mm | up at 5.2e-9 m/s at most |
| built-in, rolling | 0.48 | 0.0510001 / 0.0510001 mm | up at 1.5e-9 m/s at most |
| custom, on its side | 1.13 | 0.0542 / 0.0553 mm | tilted 0.0021 degrees at most |
| built-in, on its side | 0.47 | 0.0510 / 0.0510 mm | tilted 2.9e-6 degrees at most |
| custom, on its cap | 0.18 | 0.1327 / 0.1447 mm | tilted 0.0096 degrees at most |
| built-in, on its cap | 0.23 | 0.0775 / 0.0782 mm | tilted 0.00014 degrees at most |

Before the local surface model and the line face of this PR, the custom
wheel rolled 12.3 mm into the ground on average (14.3 mm at worst): with
no rolling round the predicted separation rose within a step, so the
contact pushed nothing. One wheel on its side, held by a single contact
point, tipped 90 degrees. Now a rolling custom wheel rides as the
built-in one does to six digits, and a wheel tilted 2 degrees into the
ground gets the same two separations as the built-in cylinder within
1e-6 (tests/test_custom_convex.ae).

PhysX 5.13's twin (`bench/custom_convex_physx.cpp`, PxCustomGeometryExt's
CylinderCallbacks, the same scenes), at its default TGS with 1 sub-step
and 4/1 iterations, and at aephysics' budget (4 sub-steps, 1/1):

| wheels | PhysX default: ms, off the ground, tilt | PhysX 4 sub-steps: ms, off the ground, tilt |
|---|---|---|
| custom, rolling | 0.28, 0.001 / 0.003 mm | 1.01, 0.009 / 0.009 mm |
| custom, on its side | 0.26, 0.002 mm, 0.010 deg | 0.97, 0.009 mm, 0.0066 deg |
| custom, on its cap | 0.28, 0.032 / 0.133 mm, 0.020 deg | 0.93, 0.033 / 0.134 mm, 0.020 deg |

At the same budget aephysics' custom wheel is faster rolling (0.79
against 1.01 ms) and on its cap (0.18 against 0.93), and slower on its
side (1.13 against 0.97), where each wheel keeps a two-point line patch.
PhysX's own convex core cylinder (PxConvexCoreGeometry) falls through
the box in all three scenes, so its built-in rows are not comparable.

The contact for one wheel against a box (microbench): the support
function 1.7 to 3 ns, finding a line 49 to 59 ns, a contact at rest
2760 ns and 1 mm apart 1174 ns, against about 530 ns for the built-in
cylinder; the cost at rest is EPA (#448). Found on the way and filed: a
thrown body sinks about 2 cm after its sweep, the built-in sphere too
(#446), and a cone rolling on a large cylinder gains 7% of its energy
(#449).

Scenes without a custom shape are bit-identical: the determinism trace
matches its golden file.

## Continuous sweeps: one static query a body (2026-12-21, #447)

Paddock's race (24 cars of about 100 hulls each) sampled `solve_continuous`
at 3.8% of its main thread, of which the static tree's queries were 21%
and the shapes' extents 20%: each fast shape queried the static tree with
its own sweep, and its extent from the centre of mass walked its hull's
points, every step. Now each shape keeps its extents (its reach from the
body's centre of mass, found again when the centre or the geometry
changes, and its least extent), and a fast body with several shapes
queries the static tree once with the union of its shapes' query boxes;
each shape tries the proxies whose boxes meet its own, in the tree's
order, so every sweep meets the same proxies in the same order:
bit for bit.

`bench/circuit_cars.ae`, 1200 steps at 240 Hz in 4 sub-steps, AVX2, main
and the branch interleaved three times on a loaded machine; transforms is
finalize, which holds the sweep (0.065 ms for the 24 cars at 1 m/s, no
sweep at all):

| world | transforms, main | branch | step, main | branch | state hash |
|---|---|---|---|---|---|
| 10 cars of 36 parts, 9 meshes | 0.080 to 0.084 | 0.064 to 0.068 | 0.37 to 0.39 | 0.36 to 0.38 | same |
| 24 cars of 100 parts, 9 meshes | 0.53 to 0.59 | 0.41 to 0.44 | 2.42 to 2.70 | 2.20 to 2.42 | same |
| the same with 4 wheels on the road | 1.02 to 1.12 | 0.87 to 0.91 | 3.06 to 3.32 | 2.95 to 3.06 | same |

The sweep of the 24 cars drops from about 0.48 to 0.36 ms a step. This
world's static tree holds only the 9 track meshes; Paddock's also holds
its trackside objects, which each shape's query walked. What is left per
shape is its bounds at both ends of the step, which every sweep needs.
The list holds 256 proxies; a body whose sweep meets more queries the
tree a shape, as before.

## Crossing round sides (2026-12-21, #449)

The cone of `tests/test_cone.ae` (height 0.4 m, radius 0.2 m, 500 kg/m^3)
lying on its side and spun at 6 rad/s about the line it touches, rolled
2 s at 60 Hz in 4 sub-steps, on a static cylinder of radius 40 m whose top
runs under its apex; and the wheel of `tests/test_cylinder.ae` (radius
0.33 m, 0.24 m wide) lying 5 degrees off that drum's axis:

| case | main | branch |
|---|---|---|
| cone on the drum: deepest into it | 32 mm | 2.8 mm |
| cone on the drum: energy, 4.525 J at the start, at 2 s | 4.696 J | 4.251 J (on a box 4.130) |
| cone on the drum: energy at its peak | 5.258 J | 4.621 J |
| wheel on the drum: height (0.33 exact) | 0.342 m, rocking at 0.69 rad/s, tilted 0.12 | 0.33 within the slop, level, still, two points |
| wheel on a drum rounded 3 cm | 0.347 m, tilted 0.21 | 0.33, level |
| wheel across a log of radius 0.5 m | rolled 6.8 cm along it | stays within 1 mm, at 0.83 |

The drum falls 2.5 mm from its top under the cone's rim, which a cone
settling into its curve turns into about 0.2 J of speed: the branch's
peak. The probe is `tests/test_cone.ae`'s roll with a per-step depth
sampled over the cone's side; main here is this branch with the crossing
path off.

On main the two sides were lines crossing a few degrees apart, so the
patch was EPA's one point, always an end of the straight side while they
overlapped (an overlap's depth along one axis is deepest at an end). The
cone was held at its apex or its rim in turn and rocked into the drum.
The golden trace is bit for bit: no scene in it crosses two such sides.

## The ragdoll's calves at the reference's masses (2026-12-21, #453)

Box3D's `shared/human.c` makes each calf's shin at the default density and
its foot at half; `aephysics.human` made them the other way round, so a calf
weighed 9.342 kg against the reference's 13.065. Now every bone's mass,
centre of mass and inertia is Box3D's (`b3Body_GetMassData` on a fresh
double build of the current reference).

Dropped from 30 to 50 m (21 heights, 8 ragdolls each: 168), the ragdolls
lost off the ground:

| figure | ground | Box3D | main | branch |
|---|---|---|---|---|
| the reference's (tight limits, slick shins and soles) | torus on the grid | 1 | 0 | 3 |
| the reference's | flat grid | 24 | 72 | 48 |
| the default (anatomical limits, gripping soles) | torus on the grid | | 55 | 31 |
| the default | flat grid | | 84 | 62 |

With the spherical joints' limit rows kept from the start of the step, as the
reference keeps them, instead of made each sub-step (#204), the reference
figure loses 1 and 22 (Box3D 1 and 24); #204 stays for the extra bones'
sake (they overrun by up to 1.19 rad without it). The determinism scene's
ragdolls sleep at step 271 counted from 0, the reference's test 273 (single)
and 274 (double); main 258.

## Rigid sweep stops (2026-12-21, #446)

The continuous sweep stops a body at its time of impact and keeps its
velocity, so the next step's contact takes the impact. Box3D's target ends
a rounded pair a slop deep. There the contact is soft and lets a share of
the closing speed in, where a pair with no radius ends a slop apart and its
speculative contact stops it rigidly. Against a mesh or a height field
every pair ended where the contact, having taken the surface's 5 mm rest
offset off the gap, read none or less, so it was soft for every shape. Now
a body's sweep ends a slop apart at a convex shape, and a slop past the
rest offset at a surface's triangles (a moving mesh: its own rest offset at
a convex shape). Sensors, the core spheres that stand in for a body
already in contact, and `distance.time_of_impact` keep Box3D's target.

`tests/test_impact_response.ae` with the impact response off, a body of
radius 0.25 m thrown along x with no gravity, 40 steps at 60 Hz: how far it
came past touching at its deepest, in mm (a mesh's rest offset is 5 mm, so
-5 is where it rests). 4 sub-steps / 1 sub-step:

| body at | speed | main | #446 |
|---|---|---|---|
| sphere, hull wall | 120 m/s | 20.1 / 108.7 | 0.0 / 0.0 |
| sphere, hull wall | 400 m/s | 60.4 / through the wall | 0.0 / 0.0 |
| sphere, mesh wall | 120 m/s | 18.0 / 108.0 | -5.0 / -5.0 |
| sphere, mesh wall | 400 m/s | 58.3 / 125.0 | -5.0 / -5.0 |
| sphere, height field | 400 m/s | 58.3 / 125.0 | -5.0 / -5.0 |
| capsule, hull wall | 400 m/s | 60.5 / through the wall | -1.0 / -0.9 |
| box mesh, static ball | 120 m/s | 18.0 / 108.0 | -5.0 / -5.0 |

The capsule lying on a height field used to leave it at 1.4 m/s from
400 m/s (4 sub-steps) and now leaves at 0.2, as at a hull wall. The test
counts 205 checks: main fails 73 of them.

The determinism scenes whose sweeps meet a mesh or a rounded body change
(ragdolls, mesh drop, fast parts). The golden trace was written again
(1351 steps on the calves of #456, 1359 before: the ragdolls sleep at
step 296 against 272, the mesh drop at 187 against 219). Measured over more runs than the one scene, main
against #446 (deepest contact with the ground in mm):

| scene | sleep step | mean of each step's deepest | steps past 20 mm |
|---|---|---|---|
| 400 slats on a wave mesh, 6 seeds | 214.7 / 213.8 | 2.07 / 2.01 | 24 / 20 |
| 8 ragdolls dropped from 6 to 22 m | 324.3 / 310.2 | 2.85 / 2.10 | 40 / 39 |

The worst single contact varies from run to run either way (slats 31 to 47
mm on main, 30 to 71 on the branch, one seed). Ragdolls dropped from 27 m
or more never sleep in 3000 steps on main or on the branch.

A moving mesh against a surface still ends a slop apart: a rest offset
further out was mixed for a box mesh landing on a corner, where #431's
field reach keys on where the sweep ends (on a grid mesh 17 to 55 mm at
20 m/s and 82 to 129 at 640; on a height field 57 to 32 at 320 m/s and 67
to 18 spinning at 160), which #433 takes up.

`bench/circuit_cars.ae` (24 cars of 100 parts with wheels on 9 meshes,
AVX2, 600 steps, interleaved): step 3.43 to 3.53 ms on main, 3.32 to 3.36
ms on #446, the same hash.

A custom ball stopped this way shows its contact point 4 mm off the line
of centres (#452): the impact spins it at 5 rad/s and lets it 0.7 mm in.

## A round side's one contact point on the line of centres (2026-12-21, #452)

The custom ball (radius 0.25) thrown head-on at a 2 cm hull wall at
120 m/s with no gravity, the step after the sweep stops it
(`tests/test_custom_convex.ae`, `thrown()`):

| | contact point off the line of centres | spin after | past touching |
|---|---|---|---|
| main | 4 mm | 5.35 rad/s | 0.71 mm |
| #452 | 0 | 2e-11 rad/s | 0.03 mm |

GJK's closest points are barycentric on supports welded within 1% of the
thinnest extent; a round side's support along the normal is the touching
point. The golden trace is bit for bit.

## Round shapes through thin walls (2026-12-21, #457)

Each shape was turned 12 seeded ways, sizes 0.1, 0.3 and 1 m, and thrown
along x at 12, 30, 60 and 120 m/s with no gravity, 60 Hz, 4 sub-steps:
1344 throws a wall, a case. The ellipsoid, the cylinder, the cone, the
rounded box and the rounded cylinder took part, with a sphere and a hull
box as yardsticks. The table counts the throws that end past the wall:

| wall, throw | main | #457 |
|---|---|---|
| hull 2 cm, flat | 162 | 3 (cones) |
| hull 2 cm, tumbling at 20 rad/s | 178 | 3 (cones) |
| single-sided mesh sheet, flat | 18 | 0 |
| mesh sheet, tumbling | 17 | 2 (cones) |

Spheres and hull boxes pass none either way. Before the change, at 12 m/s
alone, half the 0.1 m rounded boxes went through the hull wall.

The cones that still passed did so at 30 to 60 m/s, 8 of 5376 throws, and
are fixed in "Cones through thin walls" below. `tests/test_thin_walls.ae`
holds none of the others passing, at 216 throws a shape. With the change off it fails four
checks: 61 rounded boxes, 34 rounded cylinders, 26 ellipsoids and 2
cylinders through.

The golden trace is bit for bit. Step cost, ms a step, the median of 3
interleaved runs on main and on the branch (AVX2, -O2; this machine
varied by up to 30% from run to run):

| bench | main | branch |
|---|---|---|
| cylinder, rolling at 10 m/s (8 runs; 0.507 with #457 off) | 0.484 | 0.512 |
| cylinder, spinning against the road | 0.581 | 0.557 |
| ellipsoid, pile of 1024 | 2.540 | 2.420 |
| cone, pile of 1024 | 2.760 | 2.587 |
| rounded box, step | 0.415 | 0.339 |
| custom cylinder, rolling | 0.887 | 0.882 |

Giving a round shape's bounds the spin as well as the travel was measured
first, and dropped. A wheel spinning at 200 rad/s reached 1.3 m and paired
with its neighbours: 0.47 to 0.79 ms in "spinning against the road". The
contact's reach takes the spin instead.

## Cones through thin walls (2026-12-21, #457)

The 8 cone throws the round reach left passing had two causes, each
traced on one throw:

- A 0.1 m cone at 30 m/s into the 2 cm hull wall (seed 8) touched at one
  point of its rim and turned about it, its far side through the wall
  within the step. Its parts nearest the face, the supports tilted 45 and
  75 degrees off the normal three ways, are now speculative points too,
  for a pair closing fast whose bodies turn under a quarter radian a
  sub-step.
- A 1 m cone spinning at 20 rad/s, at 12 m/s into the mesh sheet (seed 8):
  its base lay 1 to 4 degrees off the sheet, and each triangle's contact,
  along the base's normal, was taken for the triangle's first edge. In a
  flat area every edge is flat, so all were held back as ghosts: no
  contact from step 13. Such contacts are now what a hull's would be.

| wall, throw (1344 each) | before | after |
|---|---|---|
| hull 2 cm, flat | 3 | 0 |
| hull 2 cm, tumbling at 20 rad/s | 3 | 0 |
| mesh sheet, flat | 0 | 0 |
| mesh sheet, tumbling | 2 | 0 |

Without the turning gate, the pivot points held two torn wheels spinning
at 148 rad/s (0.62 rad a sub-step) over the ground: the solver carries a
rim point along a line, and the spin looked like closing in. Dropping the
points reached over a smooth part instead kept the wheels down and let 7
cones back through.

The golden trace is bit for bit. Step cost, ms a step, the median of 3
runs alternating the branch before (#446 and #452) and after:

| bench | before | after |
|---|---|---|
| cylinder, rolling | 0.630 | 0.607 |
| cylinder, spinning against the road | 0.572 | 0.694 |
| cone, rolling | 0.293 | 0.324 |
| cone, pile of 1024 | 1.805 | 1.866 |
| ellipsoid, pile of 1024 | 2.170 | 2.249 |
| rounded box, step | 0.375 | 0.387 |
| custom cylinder, rolling | 0.898 | 0.875 |
| circuit_cars, 10 cars on 37500 triangles | 0.0081 | 0.0080, same hash |

This machine varied by up to 40% between runs, and the code each hull
case runs is unchanged, yet the sharp and hull boxes read 28 to 38%
slower: noise. Run again 5 times with the branch second and then 4 with
it first, "cylinder, spinning against the road" read -3% and -10%, its
"after" faster both times. The one steady gap is `bench/mesh_contact.ae`'s
sphere, 61.2 to 64.6 ms over 100000 steps at best, +5 to +10% in either
order, about 30 ns a step. A sphere's path through the mesh pass is the
same code; the pass's body grew by the five calls, which is the likely
cause. Its box and capsule cases are even.

## Custom shapes' distance proven without GJK or EPA, and their faces' corners made once (2026-12-21, #448)

A custom convex shape resting in what holds it overlaps it a little, so
every contact ran GJK and then EPA on its support. Against a box (a hull
box or a box core), a sphere, a capsule or a cylinder,
`convex_core.custom_certified` now bounds the pair's signed distance from
both sides. The custom shape's support point p into the other, along the
other's outward normal n, is a point of the shape, so p's exact signed
distance to the other is an upper bound. The supports' separation along n
is a lower bound. When they meet, that is the distance, and n its axis;
otherwise n turns to the other's normal nearest p, up to four turns, and
GJK and EPA run when they still do not meet.

A flat face's contact corners were the face's hull corners reduced to
four point by point on every contact (on a cylinder's cap, 21 corners).
They are now made once with the block (`custom_core.custom_face_corners`,
the block's version 2): the face's widest pair, then on each side the
corner adding the most area, in the face's order. The cap rests on the
square they make.

One contact of the custom wheel (radius 0.33 m, 0.24 m wide) against a box
hull, AVX2, 20000 calls of `collide_custom_and_core_seeded` each:

| pose | GJK and EPA | proven | and the corners made once |
|---|---|---|---|
| on its side, 0.05 mm in | 1.86 us | 0.59 us | the same (no face) |
| on its side, 1 mm apart | 1.07 us | 0.53 us | |
| on its side, 2 mm in | 1.76 us | 0.52 us | |
| the ground tilted 0.2 rad | 1.58 us | 0.39 us | |
| on its cap, 0.1 mm in | 2.95 us | 2.11 us | 0.91 us |

The proof alone costs 0.18 us.

`bench/custom_convex.ae`, 256 wheels, ms a step (three interleaved runs,
the median, against #459's head; the built-in cylinder from the same
bench):

| scene | before | after | built-in cylinder |
|---|---|---|---|
| rolling | 1.18 | 0.78 | 0.56 |
| lying on its side | 0.59 | 0.55 | 0.28 |
| standing on its cap | 0.24 | 0.21 | 0.16 |

How they rest:

| scene | before | after | built-in cylinder |
|---|---|---|---|
| rolling, fastest up | 5.2e-9 m/s | 5.0e-28 m/s | 1.5e-9 m/s |
| standing on its cap, off the ground (mean / worst) | 0.1327 / 0.1447 mm | 0.07744 / 0.07744 mm | 0.07746 / 0.07819 mm |
| standing on its cap, tilted at most | 0.0096 degrees | 5.3e-6 degrees | 1.4e-4 degrees |

On its side and rolling the normal is the ground's exactly, where EPA's
was 2e-9 off. On its cap the square spans the cap, where the corners
reduced as they came left it on a lopsided four and tilted it.

`tests/test_custom_convex.ae` checks the proof against GJK and EPA: the
custom box, ball, cylinder and egg against a hull box, a box core with a
margin, a sphere, a capsule and a cylinder, either side first, 3 mm in to
3 mm apart, with hints up to 0.3 rad off. 698 of 960 pairs are proven,
within 5.8e-7 m of what GJK and EPA give to their tolerances, along the
same axes, and every pose resting on a box's face is proven, at its depth.
Accepting the first axis without the bounds meeting drops a custom stack
through the ground in the same test.

## Triangle sources (2026-12-21, #445 part B1)

A triangle source is a static surface whose triangles the program gives
on demand, through a query and a triangle function it registers. PhysX
5.13 has no counterpart that keeps its own contact machinery:
`PxCustomGeometry` leaves contacts, rays, overlaps and sweeps to the
program. So the comparison here is against a mesh of the same triangles.

`bench/triangle_source.ae` builds a voxel ground of 48 by 8 by 48 cells of
0.5 m, a plateau and terraces, whose exposed faces make 11,228 triangles.
The source works out each face and its edge flags from the cells in the
callbacks. The mesh is those triangles welded, with its own edge flags.
The mirror is a source that hands back the mesh's own triangles, so its
contacts are the mesh's bit for bit and the difference is the callbacks
alone. 256 bodies (boxes, balls and wheels) are dropped from a 16 by 16
grid and stepped 600 times, sleep off, one worker. Then they are thrown at
4 m/s for 120 steps so they slide and roll across the cells. The table
gives ms a step over 3 interleaved rounds (-O2 with no extra flags, as
CI builds):

| scene | mesh | voxel source | mirror source |
|---|---|---|---|
| dropped, at rest | 0.358 / 0.371 / 0.371 | 0.383 / 0.388 / 0.390 | 0.354 / 0.389 / 0.409 |
| thrown across the cells | 1.099 / 1.121 / 1.186 | 1.082 / 1.138 / 1.302 | 0.959 / 0.963 / 1.099 |

The three are the same within this machine's noise. The source asks for
13.4 queries and 71 triangles a step at rest, and 174 queries and 1,135
triangles thrown (the mirror 153 and 1,088). The voxel query sends only
the faces whose squares meet the box. An earlier one sent every exposed
face of the cells within one cell of the box: it asked for 4,023
triangles a step thrown and cost 30% more, 1.52 ms. So a query should be
tight. The mesh takes 486,912 bytes, the source's block 128 bytes.

PhysX 5.13 on the same scenes (`bench/triangle_source_physx.cpp`, the
same triangles cooked as a `PxTriangleMesh`, the wheels its convex core
cylinder; CPU, one thread, MSVC /O2), ms a step over 3 rounds:

| scene | PhysX, its default (TGS, 1 step, 4/1 iterations) | PhysX at the aephysics budget (4 sub-steps, 1/1) |
|---|---|---|
| dropped, at rest | 1.87 / 1.92 / 2.11 | 9.50 / 9.71 / 9.74 |
| thrown across the cells | 1.24 / 1.68 / 1.71 | 4.49 / 5.81 / 6.32 |

So aephysics' source, and its mesh, run the resting heap 5 times faster
than PhysX's mesh at PhysX's own setting, and the thrown one about 1.4
times faster. The bodies stand at 0.653 and 0.342 m on average in PhysX
(0.643 and 0.347 at the aephysics budget), against aephysics' 0.660 and
0.366 m: the heaps settle differently, as two engines' do.

The mean heights the bodies stand at are the mesh's to the printed digit
for the mirror (0.659713 m dropped, 0.366141 m thrown). The voxel source
gives 0.65737 and 0.364276 m: the same triangles with vertex ids and edge
flags worked out from the cells instead of welded, and in another index
order, so the contacts come in another order and the heap settles
differently. Resting alone on the plateau, a box, a wheel and a capsule
sit within 0.5 mm of their depths on the mesh (`tests/test_triangle_source.ae`).

Sliding a box at 10 m/s across the plateau's cells, a cell's corner under
it every step: with the edge flags, it rose 0.03 mm and turned at
0.002 rad/s at most. With the flags dropped (every edge a ridge), it rose
0.27 m and spun at 6 rad/s.

The golden trace is bit for bit, and every module checks with no warning
on Aether 0.1011.0.

## Rooms only off the mesh, and the suite again (2026-12-21, #463)

Box3D's suite on main 6fc8a70 (Aether 0.1011.0), against Box3D
`e77352c` built with AVX2, one thread, the better of two alternated runs
(the machine was busy with other work, so read the ratios), ms per step:

| scene | aephysics | Box3D | step ratio | collide ratio |
|---|---|---|---|---|
| convex_pile | 9.485 | 9.141 | 1.04 | 1.07 |
| junkyard | 19.65 | 19.39 | 1.01 | 1.01 |
| large_world | 0.01004 | 0.00921 | 1.09 | 1.04 |
| sleep | 1.765 | 1.839 | 0.96 | 1.05 |
| spinner | 3.51 | 3.157 | 1.11 | 1.46 |
| trees25 | 1.193 | 1.25 | 0.95 | 0.92 |
| trees50 | 0.5905 | 0.5246 | 1.13 | 1.10 |
| trees100 | 0.3775 | 0.2991 | 1.26 | 1.31 |
| washer | 14.98 | 15.2 | 0.99 | 0.96 |

The SAT runs are past the reference now (complex/complex 0.862 us
against 0.949, cylinder/cylinder 1.315 against 1.407); GJK is 1.12x cold
and 1.16x warm.

The spinner's collide pass was the widest gap. Sampled, ours spent
11.7% in the room walk (`query_mesh_room_on`) and 4.6% in the plain one;
Box3D 6.0% in `b3QueryMesh` and 4.2% in its triangle test. A room (#388)
was tried at every walk, and until a triangle meets the query its walk
visits every node in the room, which is the query box stretched 32 moves
ahead and 5 cm all round. A sphere on the cylinder's wall finds triangles
at every walk, so it proved nothing and paid the wider walk each time.
A room is now tried only after a walk that found no triangles.

Pinned to one core, high priority, three alternated rounds, ms per step
(best; collide best), before / after / Box3D:

| scene | before | after | Box3D |
|---|---|---|---|
| spinner | 3.511 (1.472) | 3.311 (1.303) | 3.062 (0.962) |
| trees50 | 0.586 (0.338) | 0.580 (0.332) | 0.511 (0.301) |
| trees100 | 0.371 (0.146) | 0.365 (0.141) | 0.292 (0.111) |
| junkyard | 19.42 (10.79) | 19.33 (10.76) | 19.33 (10.83) |

`bench/circuit_cars.ae`, where the rooms pay, before / after, best of
three, the hash the same in every row:

| setting | before | after |
|---|---|---|
| default | 0.00764 | 0.00774 |
| PARTS=36 MESHES=9 | 0.2512 | 0.2464 |
| WHEELS=1 | 0.0624 | 0.0608 |
| WHEELS=1 PARTS=36 MESHES=9 CARS=40 | 1.581 | 1.545 |
| WALL=3 | 0.01016 | 0.01025 |

Every result is the same: the spinner's height sum, contacts and motor
angle, the cars' hashes, the golden trace. tests/test_mesh_contact.ae's
room refresh checks that no room is proved from the mesh. Against the old
code, 2 and 4 walks from the mesh proved one, as the box left it.

## The continuous sweep's body box from the shapes' own boxes (2026-12-21, #463)

trees100 (Box3D's suite: fifty stacks of 22 cylinders falling over a wave
mesh of 1 m cells) was the widest gap left after the rooms: 1.26x
Box3D's step. In its first 100 steps, while the stacks fall with 50
contacts, ours took 0.378 ms a step to Box3D's 0.267, and the difference
was the finalize stage (`transforms`: 0.171 against 0.079), the
continuous sweep of the fast stacks.

Clocked per fast body: the mesh culling (#385) took 3.9 us of it, 2.7 us
of that in each shape's swept box (22 a body) and 0.3 us in the walk that
looks for a triangle in the body's box. Only the lowest shapes' sweeps
reach the mesh's bounds, so the other swept boxes were made for nothing.
With the culling's walk off alone, the stage went from 0.173 to 0.163;
with the whole culling off, to 0.112.

The culling's box is now the union of each shape's boxes at the start
and the end of the step, which the sweep's gather (#447) makes anyway,
grown by the turn as before; the culling runs after the gather, and
skips a body of one shape (its own sweep finds the same triangles). A
shape's swept box is made when its own sweep meets a mesh, by the same
function, so the bits are the same.

Pinned to one core, ms per step (best), before (#464's head) / after:

| scene | before | after |
|---|---|---|
| trees100, 100 steps | 0.378 (transforms 0.171) | 0.333 (0.126) |
| trees100 | 0.368 (0.079) | 0.354 (0.063) |
| trees50 | 0.587 (0.109) | 0.570 (0.093) |
| trees25 | 1.202 (0.195) | 1.196 (0.180) |
| spinner | 3.413 (0.538) | 3.373 (0.536) |

`bench/circuit_cars.ae`, best of three, the hash the same in every row:
default 0.00760 / 0.00767, PARTS=36 MESHES=9 0.2461 / 0.2362, WHEELS=1
0.0596 / 0.0599, WHEELS=1 PARTS=36 MESHES=9 CARS=40 1.541 / 1.551,
WALL=3 0.01017 / 0.01016.

tests/test_continuous_cull.ae has a wall whose mesh's bounds reach past
the step's end. A body box from the end boxes alone culls it, and the
part goes through to 6.05 (the check fails); from start to end, the part
stops at the wall. The golden trace is bit for bit.

## The figure as one articulation (2026-12-21, #475)

`Human.articulated` against the jointed figure. The scene of #453: eight
figures a drop, 21 heights from 30 to 50 m, 60 Hz with four sub-steps, on a
grid mesh, bare or with a torus on it. "Gained" is the energy the figures
gain over their fall, summed over the steps, J/kg.

| ground | figure | lost | drops never asleep | gained | past a limit (rad) |
|---|---|---|---|---|---|
| flat | jointed | 53 of 168 | 21 of 21 | 420 | 0.53 |
| flat | articulated | 0 | 0 | 0.0003 | 0.18 |
| torus | jointed | 2 | 1 | 113 | 0.52 |
| torus | articulated | 0 | 0 | 0.008 | 0.24 |

Its cost, one thread, ms per step, best of three:

| bench | jointed | articulated |
|---|---|---|
| ragdolls.ae, 24 standing | 0.451 | 4.381 |
| ragdolls.ae, HEAP=1 | 0.502 | 5.025 |
| human.ae, the rain | 4.113 | 32.69 |

The cost is #478. The joint's frame on the body
(`articulation_set_child_frame`) costs an articulation nothing that shows:
best of three, the lines of `bench/articulation.ae` read from 2.5% slower
to 3.6% faster, and one ("tree, driven and limited") 12% faster.

### Its cost, first cuts (#478)

`bench/ragdolls.ae`, ARTICULATED=1, one thread, 60 Hz with four sub-steps,
ms per step, best of three runs taken in turn:

| scene | before | nothing unread | coupling through the ancestor |
|---|---|---|---|
| 24 standing | 4.02 | 3.68 | 3.49 |
| a heap of 24 | 4.67 | 4.19 | 3.91 |

"Nothing unread": filter joints on links take no responses, and a sub-step
takes the articulated inertias at its new poses without the accelerations
but for the step's last, whose a host may read. The same bits. "Through the
ancestor": a contact between two links of one tree takes their cross
response from the Omega of their nearest common ancestor, where it sent six
test impulses to the root and back; the same to 1e-12, so the bits move.

## Rays from many threads (2026-12-21, #480)

A query counts how deep its thread is in a tree's or a mesh's traversal,
so that a query from inside a visitor takes stacks of its own. The 64
slots' counts lay side by side, sixteen to a cache line, and every ray
writes its count twice a tree: threads casting rays at once kept taking
the line from each other. Each count now has 64 bytes to itself.

bench/ray_threads.ae: 20,000 closest-hit rays over a slab, a wave mesh, 400
kerbs and 2,000 boxes, nanoseconds a ray by the wall clock, the best of 200
passes, the median of three runs of each taken in turn, on every core of an
i7-13700K (24 hardware threads, Windows' power throttling switched off for
the bench). The hits' fractions sum to the same at every count, before and
after.

| threads | before | after |
|---|---|---|
| 1 | 562 | 571 |
| 2 | 328 | 310 |
| 4 | 178 | 156 |
| 8 | 114 | 89 |
| 16 | 74 | 57 |
| 24 | 56 | 43 |

One thread alone is 2% slower. The first table here was taken where Windows
puts a hidden program, on the eight slow cores: 270 to 232 ns at 4 threads,
170 to 132 at 8, 139 to 116 at 24, and with rays 40 m across (LONG=1) 740 to
669, 478 to 406 and 324 to 266.

The world's own step does not change (bench/circuit_cars.ae, CARS=24
PARTS=36 MESHES=9, best ms before and after: 1.018 and 1.019 on one
thread, 0.776 and 0.764 on 4, 0.686 and 0.678 on 8, 0.688 and 0.695 on 24).

## Bodies of many shapes finalized over every worker (2026-12-21, #480)

After the sub-steps the finalize moves each awake body, sweeps the fast ones
and updates their shapes' bounds, in blocks of bodies spread over the
workers. A block was 16 bodies whatever they carried, so 24 cars of 101
shapes made two blocks and used two workers at most. A block now holds about
64 shapes: 16 bodies while the world's moving bodies average up to four
shapes, fewer past that, down to one.

bench/circuit_cars.ae with WORKERS, HZ=120 CARS=24 PARTS=100 MESHES=9
STEPS=300 SPEED=60 (2,424 moving shapes, 21,816 contacts), ms per step, best
of 12 runs taken in turn, the same hash in every run. These
were taken on the slow cores alone (see the next section, which has the step
on every core, 0.83 to 0.70 ms on 24 threads):

| threads | step before | step after | finalize before | finalize after |
|---|---|---|---|---|
| 1 | 2.89 | 2.81 | 0.47 | 0.45 |
| 2 | 2.17 | 2.09 | 0.36 | 0.30 |
| 4 | 1.84 | 1.71 | 0.35 | 0.25 |
| 8 | 1.71 | 1.47 | 0.34 | 0.17 |
| 24 | 1.61 | 1.40 | 0.34 | 0.16 |

One thread runs the same work before and after, so its 3% is the spread of
the measurement. Small worlds do not change: 3 cars of 13 shapes 0.136 and
0.134 ms on 4 threads, 0.133 and 0.138 on 24; 10 cars of 5 shapes 0.154 and
0.155, 0.155 and 0.157. Blocks of 16 shapes were tried and cost those 3 cars
about 5 us a step, a worker woken for 9 us of work.

## Workers short of cores (2026-12-21, #480)

A world stepped on several threads got much slower than on one when the
program had more busy threads than cores. Two waits gave their core up too
soon. A helper between two solver stages yielded after a dozen pauses, and
got its core back milliseconds later; the step waits for every helper to
report back, so it waited too. The stepping thread yielded in that wait,
and lost its own core as well. Both now keep their core for up to 50 us of a
wait before they yield (parallel.wait_turn). Changing either one alone did
not help.

Being short of cores is easier than it looks: Windows holds a hidden
program (power throttling) to the slow cores, eight of the 24 hardware
threads here. bench/circuit_cars.ae, HZ=120 CARS=24 MESHES=9 STEPS=300
SPEED=60, BUSY threads of the program's own that never rest; ms per step,
median of 5 runs taken in turn (3 at PARTS=100), before and after (with the
finalize's blocks above), one hash for a scene in every run. On every core
(throttling switched off for the bench's process):

| parts a car | busy threads | 1 worker | 2 | 4 | 8 | 24 |
|---|---|---|---|---|---|---|
| 1 | 0 | 0.117, 0.113 | 0.104, 0.103 | 0.104, 0.103 | 0.106, 0.105 | 0.106, 0.106 |
| 1 | 8 | 0.138, 0.130 | 0.136, 0.121 | 0.121, 0.122 | 0.125, 0.126 | 0.138, 0.133 |
| 1 | 16 | 0.145, 0.155 | 0.176, 0.138 | 0.258, 0.137 | 0.156, 0.144 | 0.151, 0.136 |
| 100 | 0 | 1.560, 1.541 | 1.082, 1.051 | 0.910, 0.803 | 0.830, 0.695 | 0.826, 0.700 |
| 100 | 8 | 1.609, 1.583 | 1.212, 1.145 | 1.063, 0.946 | 0.961, 0.830 | 0.935, 0.773 |

As Windows runs a hidden program, on the slow cores:

| parts a car | busy threads | 1 worker | 2 | 4 | 8 | 24 |
|---|---|---|---|---|---|---|
| 1 | 0 | 0.180, 0.180 | 0.162, 0.158 | 0.165, 0.166 | 0.185, 0.179 | 0.181, 0.175 |
| 1 | 8 | 0.260, 0.278 | 0.623, 0.330 | 0.908, 0.292 | 1.045, 0.291 | 1.658, 0.277 |
| 1 | 16 | 0.437, 0.437 | 3.607, 0.395 | 3.542, 0.426 | 6.468, 0.639 | 5.959, 0.544 |
| 100 | 0 | 2.764, 2.774 | 2.231, 1.909 | 2.029, 1.693 | 1.899, 1.597 | 1.812, 1.665 |
| 100 | 8 | 3.026, 3.020 | 2.515, 2.190 | 2.393, 1.851 | 2.409, 1.880 | 2.348, 1.943 |

Bounds of 10, 50, 100, 200 and 1000 us were tried on the slow cores: 10 left
24 workers up to five times slower, 50 to 1000 were alike.

The cost is on one processor: the process held to a single one with 2 or
more workers takes about 0.1 ms a step more (0.12 to 0.22 at 1 part). Held
to 2 or 4 cores, with up to 24 workers, it is level.

## New pairs found over the workers (2026-12-22, #484)

The broad phase looked for new pairs on the stepping thread alone. Its walk
was already cut into pairs of subtrees and moved sibling pairs; these are now
the items of one parallel_for, each worker with its own stacks, batch and
keys, joined and sorted at the end, so the contacts come out in the same
order on any number of workers. A world with a custom filter keeps the
search on the stepping thread, as does an update expecting under 2,000
candidates.

bench/circuit_cars.ae, HZ=120 MESHES=9 STEPS=300 SPEED=60, on every core
(throttling off), ms per step, median of 5 runs taken in turn (7 in the last
two rows), the same hash for a scene in every run:

| cars, parts | candidates | 1 worker | 2 | 4 | 8 | 24 |
|---|---|---|---|---|---|---|
| 24, 100 | 22,706 | 1.739, 1.782 | 1.343, 1.067 | 1.057, 0.791 | 0.919, 0.606 | 0.923, 0.580 |
| 24, 36 | 8,865 | 0.673, 0.663 | 0.546, 0.512 | 0.448, 0.365 | 0.386, 0.301 | 0.408, 0.293 |
| 8, 36 | 2,955 | | | 0.189, 0.168 | 0.183, 0.164 | 0.199, 0.188 |
| 4, 36 | 1,477 | | | 0.152, 0.145 | 0.143, 0.143 | 0.159, 0.162 |

The last row stays on one thread, and shows the measurement's spread. With a
threshold of 1,000 it went over the workers, and lost 0.016 ms on 24.

Of the first scene's update the walk goes from 333 us on one worker to 98 on
4, 70 on 8 and 56 on 24. What is left is the tree's rebuild, about 100 us on
the stepping thread; the reference runs it beside the narrow phase.

## The stale trees rebuilt beside the contacts (2026-12-22, #486)

After the search for pairs the moved parts of the broad phase's trees are
rebuilt. That ran on the stepping thread before the contacts, about 100 us
for 2,424 moving shapes. It is now one task beside the collide pass, as in
the reference, when the moving trees hold 500 proxies or more; nothing in
the collide pass reads a tree.

bench/circuit_cars.ae, HZ=120 MESHES=9 STEPS=300 SPEED=60, on every core
(throttling off), ms per step, median of 7 runs taken in turn, before (the
search over the workers, above) and after, the same hash in every run:

| cars, parts | 1 worker | 2 | 4 | 8 | 24 |
|---|---|---|---|---|---|
| 24, 100 | 2.116, 2.098 | 1.301, 1.234 | 0.844, 0.726 | 0.602, 0.502 | 0.555, 0.463 |
| 24, 36 | 0.770, 0.771 | 0.498, 0.489 | 0.381, 0.361 | 0.297, 0.280 | 0.303, 0.274 |
| 24, 20 | 0.428, 0.486 | 0.336, 0.313 | 0.269, 0.253 | 0.225, 0.222 | 0.243, 0.229 |
| 8, 36 | 0.283, 0.273 | 0.216, 0.217 | 0.193, 0.182 | 0.173, 0.169 | 0.198, 0.206 |

One worker runs the same work before and after, and the last row is under
the 500 proxies: both show the measurement's spread.

The four changes since 3ec7652 together (the finalize's blocks, the waits,
the search and the rebuild; #483, #484, #486), measured the same way:

| cars, parts | 1 worker | 2 | 4 | 8 | 24 |
|---|---|---|---|---|---|
| 24, 100 | 2.023, 1.942 | 1.493, 1.142 | 1.209, 0.675 | 1.224, 0.535 | 1.092, 0.477 |
| 24, 36 | 0.662, 0.685 | 0.528, 0.448 | 0.453, 0.319 | 0.396, 0.240 | 0.405, 0.251 |
| 24, 1 | 0.123, 0.125 | 0.118, 0.114 | 0.110, 0.113 | 0.113, 0.112 | 0.112, 0.114 |

## Articulations on the workers (2026-12-22, #478)

A step's articulations, with the contacts on their links, were solved by the
stepping thread alone. The trees of one island and those contacts are now one
block, and the blocks are the stages' as the colours' are, taken by any
worker. Within a block the order is the one the stepping thread had, so the
bits are the same. Joints on links stay on the stepping thread. A tree with
a link the host made static or disabled is not held in one island; in a
world with one, all the trees are one block.

bench/ragdolls.ae, ARTICULATED=1 STEPS=300, figures standing apart and
falling limp, on every core (throttling off, other programs running), ms per
step, median of 5 runs taken in turn, before and after, the same hash for a
scene in every run:

| figures | 1 worker | 2 | 4 | 8 | 24 |
|---|---|---|---|---|---|
| 1 | 0.224, 0.225 | 0.236, 0.229 | 0.236, 0.216 | 0.235, 0.233 | 0.230, 0.245 |
| 2 | 0.346, 0.355 | 0.398, 0.276 | 0.393, 0.281 | 0.385, 0.286 | 0.453, 0.305 |
| 6 | 1.122, 1.108 | 1.186, 0.764 | 1.397, 0.593 | 1.411, 0.400 | 1.377, 0.470 |
| 24 | 5.045, 4.794 | 4.862, 2.711 | 4.810, 1.691 | 4.464, 1.258 | 4.833, 1.190 |
| 96 | 18.487, 18.438 | 16.796, 8.500 | 18.578, 5.594 | 20.638, 5.423 | 25.232, 5.503 |

A heap gains nothing: its figures all touch, so they are one island and one
block. HEAP=1 with 24 figures, median of 9: 4.474, 4.308 on one worker,
4.541, 4.490 on 4 and 5.505, 5.381 on 24.

## An articulation's passes over its contacts and joints together (2026-12-22, #477)

A contact on a link was solved once a pass whatever its articulation asked;
only the joints' rows were iterated. `body_set_solver_iterations` on any link
now gives its tree that many passes over the joints on its links, its
contacts and its joints' rows together, as PhysX's articulation iterations.
One pass, the default, is as before bit for bit.

An articulated figure with ankles, 146 kg on feet of 1.9 kg, dropped from 1
to 6.5 m (12 drops, 60 Hz, 4 sub-steps, one thread): how far a foot passes
its range on landing, and the first 150 steps' mean time, taken together
in one run:

| passes, iterations of the rows in each | mean of the drops' worst | worst | us per step |
|---|---|---|---|
| 1, 4 (before) | 0.56 rad | 0.80 | 169 |
| 1, 1 | 0.55 | 0.77 | 117 |
| 2, 1 (the figure's now) | 0.42 | 0.51 | 130 |
| 4, 1 | 0.38 | 0.45 | 180 |
| 4, 4 | 0.37 | 0.45 | 284 |
| 8, 1 | 0.37 | 0.44 | 222 |
| 16, 1 | 0.38 | 0.43 | 372 |

The jointed figure's feet pass theirs by 0.20 on average, 0.27 at the worst.
Of the 168 drops from 30 to 50 m (#453) none is lost and all sleep at any of
1, 2, 3 or 4 passes; the most any joint passes its range goes from 0.18 to
0.10 rad on flat ground and from 0.24 to 0.25 beside the torus.

bench/ragdolls.ae, ARTICULATED=1 STEPS=300, on every core (throttling off),
ms per step, before and after, runs taken in turn (median of 7, the heap's
of 11):

| scene | 1 worker | 4 | 24 |
|---|---|---|---|
| 1 figure | 0.185, 0.168 | 0.212, 0.179 | 0.205, 0.190 |
| 24 standing apart | 4.570, 4.008 | 1.621, 1.365 | 1.379, 1.172 |
| 24 in a heap | 5.033, 5.334 | 4.512, 4.767 | |

The heap, with many contacts a figure, costs 6% more: two passes over the
contacts are more than the three iterations of the rows saved.

## Shapes in a mesh's box with no triangle near (2026-12-22, #489)

A hull inside the box of a mesh that spans the track has a contact with it,
and 24 cars of 101 hulls over nine such meshes have 21,816. The mesh's
cache already knew that no triangle was near (#388, #406), but the collide
pass read both bodies, composed their relative pose and kept it before
asking. On a fixed, unrotated mesh it now asks first: two box tests.

bench/circuit_cars.ae, HZ=120 MESHES=9 STEPS=300 SPEED=60, on every core
(throttling off), ms per step, median of 9 runs taken in turn, before and
after, the same hash for a scene in every run:

| cars, parts | contacts | 1 worker | 2 | 4 | 8 | 24 |
|---|---|---|---|---|---|---|
| 24, 100 | 21,816 | 1.909, 1.728 | 1.008, 0.891 | 0.607, 0.545 | 0.457, 0.417 | 0.410, 0.404 |
| 24, 36 | 7,992 | 0.702, 0.616 | 0.421, 0.375 | 0.318, 0.272 | 0.256, 0.237 | 0.247, 0.238 |
| 8, 36 | 2,664 | 0.267, 0.237 | 0.201, 0.181 | 0.160, 0.149 | 0.153, 0.149 | 0.182, 0.178 |

An articulation's links, and a world with kinematic or travel speculation,
whose contacts may reach farther, keep the whole pass. Fewer meshes save more
than this does: one mesh with a material per triangle has one contact a
hull where nine meshes have nine.

## Contacts on links that push nothing (2026-12-22, #324)

Most contacts of a tree with itself are of links side by side, apart, within
the reach of the contacts. Each still took both links' responses again every
sub-step, and passed impulses of zero up the tree, which dropped the
velocities the tree had worked out. Now:

- a contact between two links of a tree takes its responses again only when
  it is about to push;
- a contact that holds nothing and whose points stay open is left once its
  velocities are read;
- an impulse of zero is not passed on;
- a contact under no load holds no rolling impulse. The limit's tolerance let
  0.0003 N m s through, enough to stop a 10 g marble spinning 5 mm above the
  ground (tests/test_articulation_world.ae). This alone changes bits, for
  links with rolling resistance; every checksum of the articulation bench and
  the golden trace are the same.

bench/articulation.ae against bench/articulation_physx.cpp at the
like-for-like budget (4 sub-steps, `4 tgs 1 1`), on every core (throttling
off), 7 runs taken in turn, ms per step, best (median):

| tree in a world | before | after | PhysX TGS |
|---|---|---|---|
| on the ground | 0.150 (0.160) | 0.156 (0.160) | 0.159 (0.168) |
| colliding with itself | 0.252 (0.264) | 0.196 (0.210) | **0.169** (0.190) |
| driven and limited, 1 iteration | 0.196 (0.216) | **0.168** (0.172) | 0.177 (0.186) |
| driven and limited, 4 iterations | 0.260 (0.276) | 0.229 (0.250) | |
| under 64 boxes | 0.352 (0.372) | 0.312 (0.322) | |

bench/ragdolls.ae, ARTICULATED=1 (figures with rolling resistance), median ms
per step, before and after:

| scene | 1 worker | 4 |
|---|---|---|
| 24 standing apart | 3.893, 3.497 | 1.412, 1.245 |
| 24 in a heap | 5.310, 4.388 | 5.355, 4.346 |

Of 168 drops from 30 to 50 m none is lost and all sleep, and the joints pass
their ranges by as much as before (0.10 rad at the worst on flat ground,
0.25 beside the torus).

## Shapes against a cloth's triangles (2026-12-22, #508)

bench/cloth.ae: covers of 1.6 m dropped on nine crates of 0.3 m, 300 steps at
4 sub-steps, one thread held to one fast core at high priority. us a step of
the cloth and the world, median and range of 5 runs taken in turn:

| vertices | vertices alone meet shapes | triangles too, first version | now |
|---|---|---|---|
| 289 | 582 (577 to 611) | 912 (825 to 1,013) | 753 (749 to 832), 1.29x |
| 1,089 | 3,783 (3,637 to 3,994) | 4,889 (4,535 to 5,284) | 4,152 (4,083 to 4,512), 1.10x |

What took the rest off, with the same result to the bit: a triangle out of
reach of the fastest vertex is passed by first, and the nearest point is not
looked for where the triangle's whole plane is no nearer than its vertices, as
on a crate's face. (Left to Windows, which moved the runs between fast and
slow cores, one program took 600 or 1,450 us.)

With it a ball, a box on its corner and a thin
rod are caught by cells wider than they are, where they fell through.

## Grains (2026-12-24, #551)

bench/grains.ae: 10 cm balls poured in a bin 21 layers deep, `grains.step` at
1/60 s and 4 sub-steps, kept awake. Settling is steps 40 to 100, lying 140 to
180. An i7-13700K with other work on it; ms a step, the median and range of 3
runs:

| grains | pairs | | 1 worker | 2 | 4 | 8 |
|---|---|---|---|---|---|---|
| 10,164 | 32,000 | lying | 9.5 (9.4 to 9.5) | 5.3 (5.3 to 5.6) | 3.1 (3.1 to 3.4) | 2.1 (2.1 to 2.2) |
| | | settling | 11.1 (10.9 to 11.3) | 6.2 (6.1 to 6.3) | 3.6 (3.5 to 3.8) | 2.4 (2.4 to 2.8) |
| 40,656 | 132,000 | lying | 41.3 (39.7 to 42.3) | 22.0 (21.2 to 22.8) | 12.6 (12.0 to 13.0) | 8.5 (8.2 to 8.6) |
| | | settling | 50.0 (48.8 to 50.2) | 27.2 (25.6 to 27.5) | 15.1 (14.5 to 16.4) | 9.8 (9.6 to 10.5) |

Asleep a step takes under 0.02 us. The bits are the same at every count.

A ball of 270 kg thrown at 15 m/s through 10,000 on a floor of 12,800 triangles,
`grains.step_in` over 2 s, the same runs: it goes 7.2 m.

| 1 worker | 2 | 4 | 8 |
|---|---|---|---|
| 11.2 (11.0 to 11.7) | 6.5 (6.4 to 6.7) | 4.2 (4.0 to 4.3) | 3.0 (2.9 to 3.1) |

One fast grain used to have the neighbours of all looked for again, up to four
times a step and half of its time. Now the fast ones look by themselves, up to
1,024 of them. On 8 workers, 3 runs of each build in turn:

| | all look again | the fast ones |
|---|---|---|
| settling | 3.68 (3.47 to 3.75) | 2.53 (2.52 to 2.70) |
| lying | 2.25 (2.13 to 2.41) | 2.30 (2.18 to 2.39) |
| the ball | 3.11 (3.08 to 3.32) | 2.86 (2.74 to 3.39) |

What made it so, the 10,164 on 8 workers, steps 80 to 160:

| | ms a step |
|---|---|
| the first version, in doubles | 4.8 to 5.0 |
| speeds and contacts in single precision, places still in double | 4.2 to 4.5 |
| a team of workers in place of `parallel_for` | 3.1 to 3.2 |
| the sort, the planes and the check of how far they went shared too | 2.5 to 2.7 |

`parallel_for` wakes its threads through a semaphore, and a step has over a
hundred short ranges. 16 pieces of work of a set length, us a range on 8
workers, one run:

| a piece | `parallel_for` | a team | work alone |
|---|---|---|---|
| nothing | 12.2 | 0.8 | 0 |
| 2 us | 16.9 | 6.6 | 4 |
| 4 us | 23.3 | 12.0 | 8 |

The shape of a block, from 2 x 2 x 2 to 4 x 4 x 4 cells, made no difference
beyond the noise.

## Cloths on each other (2026-12-24, #537)

bench/soft.ae: two sheets of 1.2 m and 0.5 kg/m2, one 5 cm over the other, fall on
a floor. Steps of 1/60 s at 4 sub-steps, never asleep, ms a step, median of 3 runs;
landing is the first 24 steps, at rest the next 24. Without `meets` the two lie in
the same place:

| vertices | off, landing | at rest | on, 1 worker, landing | at rest | 4 workers, landing | at rest |
|---|---|---|---|---|---|---|
| 169 and 196 | 0.94 | 1.03 | 7.18 | 9.08 | 5.71 | 7.49 |
| 1,681 and 1,764 | 18.0 | 19.6 | 150 | 185 | 87.1 | 121 |

They rest 9.999 mm apart of 10. It is dear, and four workers give little (#541).

Eased by one sheet's factor alone, as a sheet on a solid is, 21,274 of 25,647 solves
were not done and the sheets were 48 mm through each other. So those that hold each
other are one matrix, factored with their contacts in it. How far contacts may give
way is by what they bear, up to 2% of the gap. Where all but a sliver of a contact is
held, that made it harder and harder: one vertex free among held ones was thrown at
32 m/s, 100 mm off. Now such a contact gives way itself (at most 1.5 m/s and 23 mm).

What is near is found in a tree over each mesh at rest, its boxes fitted anew each
sub-step. Trees made anew each time cost a sheet of 169 vertices on a block 28%.
Against main, on one pinned core, best of 5 runs taken in turn, ms a step:

| scene | main | now |
|---|---|---|
| sheet of 169 vertices on a block | 1.445 | 1.454 |
| sheet of 1,681 | 36.4 | 34.0 |
| block of 144 vertices that meets itself | 0.789 | 0.692 |
| block of 729 vertices that meets itself | 14.1 | 13.1 |
| block of 729 vertices, hanging | 9.69 | 9.41 |

A row of 200 flush blocks takes 78.0 against 73.4 on one worker and 22.3 against 20.8
on eight (median of 3, not pinned).

## Soft solids at rest: asleep, and held in each other (2026-12-24, #546)

200 blocks of 2 x 2 x 7 cells with `meets` as they stand round a circuit, each
with its back held, all asleep, us a step of the 200, the median of 70 steps in
three runs, not pinned:

| | before | now |
|---|---|---|
| all asleep | 111, 122, 117 | 31, 32, 31 |

Blocks whose held backs lie in each other from the beginning
(tests/test_soft.ae: 100 mm, 1 MPa, giving at 60 kPa, 480 sub-steps a second),
2 s later:

| | before | now |
|---|---|---|
| two in a row | both awake, 3.8 m/s | asleep |
| three in a row | all awake, 1.2 m/s | asleep |

The 200 stood awake at their places on a circuit's own ground, a gravel bed 10 mm
over the lawn in one mesh, 1 to 4 s later, two builds side by side, one run:

| | before | now |
|---|---|---|
| awake | 53 | 0 |
| us a step | 10,100 to 10,900 | 18 to 22 |

A block of 0.5 m on two such floors, its fastest vertex past the first 2 s,
against the floors, mm/s (tests/test_soft.ae):

| floors | before | now |
|---|---|---|
| at rest | 210 | under 2 |
| going up at 2 m/s | 271 | under 2 |
| going along at 3 m/s | 285 | under 2 |

## Cloths sewn to each other, and what lifts a sheet (2026-12-24, #540, #543, #541)

tests/test_sheets.ae, panels of 1 m and 0.5 kg/m2 with 13 vertices a side, 4
sub-steps. Before: `sew` let through for two cloths, without the rest.

| | before | now |
|---|---|---|
| hung under another by an edge, both meet: the seam opens | 9.6 mm | 0.001 mm |
| and bears, of 5 N | 5,531 N | 4.99 N |
| three at one seam: the fastest vertex | 21.2 m/s | 2.8 m/s |
| a box of six dropped 0.3 m: the seams open | 26.7 mm | 0.08 mm |
| two sewn 10 mm over each other, dropped 0.5 m: the least between them | 2.9 mm | 9.9 mm |

What it costs, with 160 vertices sewn of two sheets of 1,681: 0.6 ms a step to list
what is near a seam, and about 1 ms each time the contacts are looked for (13.3 to
14.5 ms). Going through all of the seam for each contact took 36 ms.

A touch let go in the sub-step another cloth lifts its sheet (#543) costs nothing
that can be measured: bench/soft.ae's cloths, pinned, best of 4, went -5% to +4%.
For soft solids it bought nothing (five sewn along a wall that a car scrapes opened
0.6 mm for 0.5) and took up to 2.6 times as long, so it is for sheets alone.

The joint matrix of two large sheets is filled by the crew (#541): a step with 4
workers takes 8% less for 1,681 on 1,764 vertices and 13% less for 169 on 196, with 8
workers 12% less for the large pair, with one worker the same.

## A body standing on sheets that meet (2026-12-24, #545)

Two sheets of 1 m and 0.5 kg/m2, 9 x 9 vertices, sewn round the rim 10 mm over each
other, dropped flat on a floor with a post and a lid of 5 kg standing on them and a
soft block beside (`test_stood_on` in tests/test_sheets.ae). Drops from 0.33 to
1.35 m with posts of 2, 5 and 20 kg that end with an edge of one through the other:

| | before | now |
|---|---|---|
| 4 sub-steps | 40 of 54 | 5 of 54 |
| 4 sub-steps, from below 1 m | 29 of 36 | 0 of 36 |
| 8 sub-steps | 35 of 54 | 12 of 54 |

What is left is the seam's doing (#549, below).

ms a step over the first second, pinned to one core, best of 3 taken in turn. Before,
the sheets were through each other in all seven:

| drop | before | now | slowest step before | now |
|---|---|---|---|---|
| 0.45 m, 5 kg | 7.0 | 9.9 | 32.2 | 21.9 |
| 0.75 m, 5 kg | 6.6 | 10.1 | 28.9 | 31.2 |
| 1.05 m, 5 kg | 6.6 | 10.0 | 33.5 | 44.3 |
| 0.51 m, 20 kg | 6.5 | 10.0 | 42.2 | 32.4 |
| 0.87 m, 20 kg | 6.5 | 8.8 | 35.0 | 23.9 |
| 0.87 m, 2 kg | 8.4 | 10.6 | 34.6 | 32.6 |
| 0.45 m, 20 kg, 8 sub-steps | 9.5 | 16.2 | 46.3 | 35.2 |

So 1.3 to 1.7 times the time: contacts are solved again as hard as they bear. Sheets
that meet with nothing on them (bench/soft.ae) move the same and took -4% to +5%,
which is the noise of these runs.

## A seam that holds sheets off each other (2026-12-24, #549)

What held a vertex 10 mm off another sheet gave its force back on that sheet's
surface, without the turn of the 10 mm lever. So it made energy: two sheets of 1 m,
sewn round the rim, and a post of 5 kg let go together with no air and no floor, the
most the sheets move against free fall within 1 s, mJ (tests/test_sheets.ae):

| sub-steps | before | now |
|---|---|---|
| 4 | 252 | 22 |
| 8 | 508 | 23 |

In long drops a corner fluttered until it folded under, and its flaps crossed. Drops
that end with an edge of one sheet through the other:

| | before #545 | with #545 | now |
|---|---|---|---|
| 4 sub-steps | 40 of 54 | 5 of 54 | 0 of 54 |
| 8 sub-steps | 35 of 54 | 12 of 54 | 0 of 54 |

And none of 780 closer together (0.33 to 1.35 m by 0.02 m, posts of 2, 5 and 20 kg;
4 and 8 sub-steps with air and without, and 8 without the lid).

What it costs: the seven drops above take 0.95 to 1.18 times as long (best of 4, in
turn). Rows of barriers and a block of 729 vertices, 36 runs each in turn: the best
of each within 0.5%.

## Soft solids sewn together (2026-12-23, #536)

Five barriers of 99 cells in a row, scraped by a car of 600 kg at 30 m/s and 25
degrees, the first half second. Neighbours apart, joined by a plate of 20 kg in
a gap of 0.1 m, or flush and sewn by 16 vertices. Steps of 1/60 s at 4 sub-steps,
us a step, median of 3 runs:

| | ends apart at the most | 1 worker | slowest step | 4 workers |
|---|---|---|---|---|
| apart | 454 mm | 2,501 | 3,643 | |
| plates | 100.1 mm (100 at rest) | 7,652 | 9,095 | 2,625 |
| sewn | **0.5 mm** (0 at rest) | 8,244 | 12,028 | 3,326 |

Seams need no plate and no gap, and cost 8% more than plates on one worker and
27% on four.

## A cloth on a soft solid (2026-12-23, #535)

A block of 0.6 m, 27 cells and 21.6 kg, let go at 10 m/s into a sheet of 1.2 m
held by its rim (0.5 kg/m2, `thickness` 10 mm), steps of 1/120 s at 4 sub-steps.
How near a vertex of the block comes to the sheet, mm, below 0 through it:

| the solve between the two | 169 vertices | 25 vertices |
|---|---|---|
| none (before) | falls through | falls through |
| conjugate gradients as between solids | 9.4 | -152 |
| eased by the sheet's own factor, at most 4 solves | 9.4 | -23 |
| and solved until nothing is left 0.01 mm deep (now) | **9.5** | **9.6** |

As between solids, 82% of the solves were not done after their 24 rounds, by up
to a fifth of what was asked for, and the sheet twitched at 1 to 3 m/s for as
long as the block lay on it. Now both come to a full stop and sleep.

The same block on the floor under a sheet of 1.2 m, awake, one worker, ms a step
of 1/60 s, median of 3 runs. Without `meets` the sheet lies on the floor:

| vertices | off | on, eased with two solves a round | on |
|---|---|---|---|
| 169 | 0.56 | 4.3 | **1.70** |
| 1,681 | 9.4 | 138 | **37.9** |

The sheet's answer to an eased push is known from the easing itself, which saved
one of the two solves; most of the rest is that a contact that did not press in
the last sub-step is not taken to press in the next.

The gap is to the nearest point of the solid, round at its edges. Where it ended
with the face, a sheet that slid over the edge was all at once in it and thrown
off: a scrap gliding at 1 m/s left with 2.4 times its energy.

## Soft solids that meet themselves (2026-12-23, #533)

A C of 34 cells of 0.1 m, density 300, young 1e5: two arms on a neck of one
cell, a slot of 100 mm. The slot's outer corners, one over the other, mm at the
least and after 2 s, by the load on the upper arm:

| load | before | now |
|---|---|---|
| none | -200, -200 | **-4.5, -2.8** |
| 5 kg | -200, -200 | **-3.4, -3.2** |
| 20 kg | -202, -200 | **-4.2, 0.2** |
| 60 kg | -204, -200 | **-5.5, 0.0** |

(The arms are bent, so corners a little past each other are no overlap.) With
200 kg they come 35 mm past at the least, and 2 mm in the end.

A block awake on the floor, that has nothing to fold, steps of 1/120 s at 4
sub-steps, one worker, us a step, median of 3 runs:

| vertices | off | on |
|---|---|---|
| 72 | 194 | **287** |
| 144 | 650 | **837** |
| 729 | 12454 | **14075** |

With every vertex tried at every face, and before edges were looked for in these
runs, it took 369, 1370 and 25819. Now boxes are compared first. The boxes leave every place as it was to the last digit printed. For 200 units
flush in a row that meet each other they gain nothing beyond the noise.

## Bodies on joints at soft solids (2026-12-23, #532)

A car of 505 kg with two wheels of 20 kg welded to its front, wheels first into
foam 1.14 m deep before concrete. How far a wheel comes off its weld, mm:

| speed | steps a second | sub-steps | before | left where the world has it | now, moved as one |
|---|---|---|---|---|---|
| 55.6 m/s | 120 | 4 | 63 | 16 | **16** |
| 55.6 m/s | 120 | 16 | 227 | 29 | **27** |
| 55.6 m/s | 480 | 4 | 194 | 50 | **53** |
| 55.6 m/s | 1920 | 4 | 90 | 36 | **36** |
| 15 m/s | 120 | 4 | 113 | 8 | **8** |
| 15 m/s | 480 | 4 | 139 | 31 | **29** |
| 15 m/s | 1920 | 4 | 49 | 18 | **18** |

Leaving a body with joints alone is not enough. Five joined blocks scraped by a
car at 30 m/s, wheels welded to the car and a bolt to each plate, from eight
places 13 cm apart: the seams come off by 3.9 to 40 mm before, 3.1 to 147 left
alone (and the car stood still in one), 4.8 to 46 now.

The greatest force in the weld is that of the first touch, 99 kN at 55.6 m/s and
120 steps a second before and now. It is a blow within one step: 1921 kN at 1920.

## Soft solids edge on edge (2026-12-23, #531)

Two beams of 150 kg, 0.5 m square and 2 m long, young 1e6, across each other,
each turned so that an edge looks at the other. No gravity, steps of 1/120 s.
Their axes are 0.707 m apart when the edges touch; how near they come, m:

| closing at | | 1 cell a side, 4 sub-steps | 2 cells | 4 cells | 2 cells, 32 sub-steps |
|---|---|---|---|---|---|
| 0.5 m/s | before | 0.643 | 0.643 | 0.659 | 0.644 |
| | now | **0.698** | **0.694** | **0.687** | **0.694** |
| 2 m/s | before | 0.350 | 0.506 | 0.596 | 0.511 |
| | now | **0.669** | **0.655** | **0.625** | **0.654** |
| 10 m/s | before | 0.360 | 0.150 | 0.387 | 0.395 |
| | now | **0.466** | **0.438** | **0.387** | **0.408** |

Before, only vertices met faces, and the edges sank in till one did. What is
left is the beams bending and being pressed: smaller cells give more there. At
10 m/s, 4 cells a side, it is as it was.

A pair of edges begins only from outside. While one could begin up to a quarter
of a cell in, two a little across each other in a struck row came to be so past
their ends, were pushed out with 7 kN and let go, every 14 sub-steps: 4 of the
96 struck rows below never slept. Now all 96 do.

200 flush in a row, as below, all awake, ms a step, median of 3 runs one after
another in turn (least to most):

| `meets` | workers | before | now |
|---|---|---|---|
| on | 1 | 81.2 (77.0 to 83.4) | 82.6 (80.6 to 92.0) |
| on | 8 | 15.7 (15.3 to 17.1) | 16.9 (15.9 to 18.0) |
| off | 1 | 44.7 (42.0 to 46.1) | 41.7 (41.2 to 44.4) |
| off | 8 | 6.4 (6.3 to 6.9) | 6.3 (6.1 to 8.2) |

## Soft solids that meet each other (2026-12-23, #527)

bench/soft.ae: 200 units of 2 x 2 x 7 cells of 0.5 m, 72 vertices each, stood
flush in a row on a floor, steps of 1/120 s at 4 sub-steps on a PC busy with
other work, ms a step, median of 5 runs (least to most):

| `meets` | workers | all awake | all asleep |
|---|---|---|---|
| off | 1 | 48.9 (47.7 to 52.0) | 0.047 |
| on | 1 | 91.5 (90.1 to 98.1) | 0.090 |
| on, every solve from nothing | 1 | 141.0 (137.7 to 152.1) | 0.097 |
| off | 8 | 7.9 (7.3 to 8.6) | 0.025 |
| on | 8 | 18.3 (17.8 to 20.1) | 0.030 |
| on, every solve from nothing | 8 | 25.9 (24.4 to 28.0) | 0.030 |

Of a sub-step's 11.5 ms on one thread before it was split over the workers,
2.6 went on finding 3,600 places where a vertex is at a face, and 8.6 on six
rounds of conjugate gradients. They begin from the last sub-step's forces now,
which halves what meeting costs. With `meets` off nothing changed: the same
places to the last digit printed, and the same time within the noise.

Two blocks of 3 x 3 x 3 cells stacked sink 20.23 mm, one of 3 x 6 x 3 sinks
20.22. A block on another on a slope of 0.4 by a friction of 0.5 settles by
1.9 mm; it crept at 40 mm/s while each step forgot what the last one's
friction held.

Seven units held to a wall and struck by 700 kg, 96 speeds and angles from 6 to
29.5 m/s at 4 and 16 sub-steps: all rows are asleep 6 s later. In 7 of them two
vertices at a rim let go of each other and were caught again without end, until
one that presses was held on a little past the rim.

## A touch found deep in a solid let out by degrees (2026-12-23, #520)

A corner first met 5 cm deep in a crumpled fold was taken out of it in one
sub-step, the whole depth as a speed: a throw, and a harder one the finer the
sub-steps. Now the depth it is found with goes at 3 m/s, as in the world's
contacts. 600 kg, foam units of 11 x 3 x 3 cells of 0.35 m, no friction, the
highest its centre comes, m, from 0.32:

| | before | now |
|---|---|---|
| square nose, 30 m/s, 25 degrees, units on the floor, 32 sub-steps | 0.57 | **0.33** |
| the same, 4 sub-steps | 0.37 | 0.37 |
| rounded, 45 m/s head on, steps of 1/2880 s, 4 sub-steps | 2.14 | **0.32** |
| rounded, 60 m/s head on, the same | 1.35 | **0.32** |
| rounded, 60 m/s head on, 1/120 s, 4 sub-steps | 0.35 | 0.35 |

The seams of joined blocks are as they were (0.62 mm at 8 sub-steps); the
time is within the noise of single runs.

## A foam barrier for less (2026-12-23, #515)

600 kg, rounded nose, along five units 1.05 m deep, steps of 1/120 s, friction
0.39 in all, single runs on a busy PC. Speeds along and off the wall after 1 s,
how far the nose gets, and the mean of the first second, us a step:

| cells of a unit | sub-steps | 40 degrees, 30 m/s: along, off, m/s | nose in, m | 1 worker | 2 workers |
|---|---|---|---|---|---|
| 11 x 3 x 3 of 0.35 m | 8 | 5.5, 5.1 | 1.07 | 6,181 | 3,404 |
| 11 x 3 x 3 of 0.35 m | 4 | 5.7, 5.4 | 1.03 | 3,154 | 1,723 |
| 7 x 2 x 2 of 0.525 m | 8 | 5.1, 4.7 | 1.14 | 1,216 | 760 |
| 7 x 2 x 2 of 0.525 m | 4 | 5.6, 4.8 | 1.08 | **672** | **422** |

How stiff it is, with the last of these; `young` goes up with `gives`:

| gives, Pa | 40 degrees, 24 m/s: nose in, m | 40 degrees, 30 m/s | 50 degrees, 30 m/s | 25 degrees, 55 m/s |
|---|---|---|---|---|
| 30,000 | 0.93 | 1.08 | 1.05 | 1.21 |
| 60,000 | 0.64 | 0.78 | 0.77 | 0.96 |
| 100,000 | 0.48 | 0.58 | 0.58 | 0.79 |
| 150,000 | 0.40 | 0.46 | 0.49 | 0.68 |

## A mesh carried by a solid (2026-12-23, #515)

`soft.carry`, 50,000 points in 11 x 3 x 3 cells, one thread, the least of 40
calls on a busy PC: 325 us for the points, 1,307 us with their normals.
`soft.bind` takes 640 us, once.

## Touches found again within a step (2026-12-23, #515)

A car of 600 kg with a rounded nose at 30 m/s and 25 degrees along five loose
foam barriers of 11 x 3 x 3 cells, without friction, at steps of 1/120 s. The
speed it keeps along them, m/s; at steps as short as the sub-step, where all is
found anew each time, it is 7.1 to 7.4:

| sub-steps | found once a step | found again |
|---|---|---|
| 4 | 7.6 | **7.3** |
| 8 | 19.6 | **7.3** |
| 16 | 7.5 | **7.2** |
| 32 | 25.0 | **6.7** |

The seam between blocks that light plates join, the middle one struck at
10 m/s, opens by at most, mm:

| sub-steps | found once a step | found again |
|---|---|---|
| 4 | 1.84 | 2.08 |
| 8 | 3.55 | **0.62** |
| 16 | 1.30 | **0.27** |
| 32 | 0.73 | **0.19** |

What it costs, bench/soft.ae, 4 sub-steps, up to 8 cores of a busy PC, median
of 5 runs taken in turns (least to most), us a step:

| | found once a step | found again |
|---|---|---|
| along five loose ones, 1 worker | 2,352 (2,232 to 2,581) | 2,871 (2,782 to 3,990) |
| 2 workers | 1,650 (1,336 to 1,727) | 2,213 (2,097 to 2,266) |
| 4 workers | 1,653 (1,529 to 1,953) | 2,025 (1,696 to 2,351) |
| along five joined ones, 1 worker | 9,054 (8,653 to 9,974) | 9,931 (9,781 to 10,891) |
| 2 workers | 5,006 (4,892 to 5,120) | 5,654 (5,572 to 6,133) |
| 4 workers | 3,014 (2,954 to 3,198) | 3,414 (3,397 to 3,536) |
| one struck square at 15 m/s | 1,122 (1,080 to 1,280) | 1,262 (1,114 to 1,425) |
| one struck square at 30 m/s | 1,206 (1,148 to 1,254) | 1,295 (1,214 to 1,569) |

Solids at rest or hanging cost what they did, within the runs' spread.

## Solids that share a body (2026-12-23, #515)

bench/soft.ae: a car of 600 kg at 30 m/s and 25 degrees along five foam
barriers of 11 x 3 x 3 cells, loose, or joined by plates of 20 kg. The first
half second, 4 sub-steps, up to 8 cores of a busy PC, median of 5 runs (least
to most), us a step:

| workers | loose | the slowest step | joined | the slowest step |
|---|---|---|---|---|
| 1 | 2,458 (2,100 to 2,678) | 3,609 | 9,702 (7,087 to 11,938) | 12,691 |
| 2 | 1,545 (1,458 to 1,623) | 2,308 | 4,508 (4,230 to 6,713) | 5,289 |
| 4 | 1,625 (1,296 to 1,909) | 2,363 | 3,666 (2,759 to 10,120) | 6,607 |

The car goes the same way to the last digit printed on any of them.

A body now ends a step where the solids had it go, and not where their impulse
spread evenly takes it. How fast a box of 10 kg at 10 m/s comes off a free
block of 4 x 4 x 4 cells, m/s, at steps of 1/60 s with 4 sub-steps:

| block | box | before | now | at 1/3840 s |
|---|---|---|---|---|
| foam | 0.5 m | 0.16 | **0.38** | 0.51 |
| foam | 0.3 m | 0.31 | **0.56** | 0.59 |
| elastic | 0.5 m | 0.56 | **0.89** | 1.40 |
| elastic | 0.3 m | 0.77 | **1.27** | 1.58 |

With 16 sub-steps it is nearer too, but for the 0.3 m box off foam: 0.89, and
0.50 before.

## Foam that keeps a dent (2026-12-23, #515)

bench/soft.ae: a car of 600 kg, a box 1.8 m wide and 0.6 m high, into a
barrier of 11 x 3 x 3 cells, 3.85 x 1.05 x 1.05 m, a wall behind it. The first
half second, 4 sub-steps, one thread pinned to one core of a busy PC, median
of 5 runs (least to most):

| m/s | gives at | comes back at, m/s | gets in, m | us a step | the slowest step |
|---|---|---|---|---|---|
| 15 | never | 4.73 | 0.26 | 1,039 (962 to 1,289) | 2,167 |
| 5 | 30 kPa | 0.96 | 0.09 | 1,171 (1,014 to 1,233) | 2,168 |
| 15 | 30 kPa | **1.91** | 0.34 | 1,081 (1,033 to 1,155) | 1,743 |
| 30 | 30 kPa | 1.85 | 1.00 | 1,227 (1,195 to 1,526) | 1,727 |
| 60 | 30 kPa | 5.21 | 1.09, all but flat | 1,126 (1,054 to 1,230) | 1,867 |

What it comes back at depends on the sub-steps: 2.9, 3.3 and 3.6 m/s with 4, 8
and 16 of them, for a barrier of 12 x 3 x 3 cells giving at 60 kPa.

## Soft solids (2026-12-23, #515)

bench/soft.ae, one thread pinned to one core of a PC busy with other work,
us a step of 1/60 s at 4 sub-steps, median of 5 runs (least to most):

| cells | vertices | hanging by one end | on the floor | with 40 kg on it |
|---|---|---|---|---|
| 4 x 2 x 2 | 45 | 76 (64 to 105) | | |
| 4 x 2 x 4 | 75 | | 247 (235 to 272) | 400 (360 to 464) |
| 8 x 3 x 3 | 144 | 559 (541 to 633) | 652 (591 to 781) | 919 (803 to 958) |
| 12 x 3 x 3 | 208 | 925 (848 to 998) | | |
| 8 x 8 x 8 | 729 | 12,737 (12,569 to 13,152) | | |

Asleep, the 8 x 3 x 3 one with its load takes 0.4 us.

How much farther than it should each layer of a 4 x 4 x 4 block is pressed by
a box, bottom to top, 4 sub-steps, with the box's mass shared among its
touches as on a sheet, and solved for with the block:

| box | shared | solved for |
|---|---|---|
| 40 kg | 1.026, 1.003, 1.003, **1.272** | 1.025, 1.001, 1.001, **1.024** |
| 4 kg | 1.028, 1.020, 1.041, **2.366** | 1.026, 1.003, 1.003, **1.012** |

## A cloth asleep (2026-12-23, #508)

bench/cloth.ae: covers of 1.6 m dropped on nine crates of 0.3 m, one thread,
the machine busy with other work. us a step of `step_in`, the range of 3 runs:

| vertices | awake (the first 300 steps) | asleep | asleep after |
|---|---|---|---|
| 289 | 819 to 877 | 0.86 to 0.95 | 11.8 s |
| 1,089 | 4,608 to 4,819 | 2.2 to 2.5 | 11.7 s |

Before, a cover at rest cost what a falling one does. The sheet's own
swinging decides when it sleeps: its hanging sides take 11 s to be slower
than 5 cm/s without `damping`.

## One cloth over a world's workers (2026-12-23, #508)

bench/cloth.ae: a flag for 100 steps, and a square metre fallen in a heap on
the floor with its layers 1 cm apart for 240, `cloth.step_in` at 4 sub-steps,
on 8 cores of a machine 60 to 70% busy with other work. ms a step, the median
and range of 3 runs in turn with the version before, on one worker:

| cloth | before | 1 worker | 2 | 4 | 8 |
|---|---|---|---|---|---|
| flag, 425 vertices | 0.91 (0.86 to 1.07) | 1.01 (0.83 to 1.35) | 0.75 (0.68 to 0.86) | 0.82 (0.82 to 0.86) | 0.93 (0.91 to 1.36) |
| flag, 1,617 | 7.3 (5.7 to 7.8) | 7.1 (6.3 to 9.1) | 5.0 (3.9 to 5.3) | 3.6 (3.5 to 4.1) | 3.9 (3.8 to 5.7) |
| flag, 3,577 | 25.6 (24.5 to 25.9) | 22.7 (21.5 to 35.3) | 15.5 (11.3 to 18.2) | 11.3 (10.0 to 12.7) | 10.9 (8.8 to 15.5) |
| heap, 441 | 6.0 (5.9 to 6.4) | 6.1 (5.6 to 8.0) | 5.0 (4.0 to 5.5) | 3.8 (3.8 to 4.7) | 4.1 (4.0 to 5.0) |
| heap, 1,681 | 81.1 (77.7 to 82.3) | 69.1 (53.1 to 72.9) | 39.9 (35.7 to 45.5) | 31.2 (29.3 to 32.6) | 25.9 (25.5 to 26.7) |

Every worker count ends on the same bits. Against the version before, a
flag's bits differ by round-off, as its edges are added up in another order:
nothing in the first 3 steps, 1e-13 m after 10, and flapping grows it from
there.

Four workers are enough. The last fronts of the factorization come one after
the other, and are the largest. In the heap the search for pairs and their
weighing go 5 to 6 times as fast on 8 workers; what is left is the rounds of
conjugate gradients, 20 to a solve, each a solve too short to share well.

## Many cloths over a world's workers (2026-12-22, #508)

bench/cloth.ae: 64 flags of 247 vertices each by `cloth.step_all`, 200 steps
at 4 sub-steps, on a machine about half busy with other work. ms a step, 3
runs:

| workers | ms a step | against one |
|---|---|---|
| 1 | 29.1 to 33.5 | |
| 2 | 15.1 to 17.3 | 1.9 to 2.1x |
| 4 | 8.0 to 9.0 | 3.6 to 3.8x |
| 8 | 4.7 to 5.4 | 6.2x |

Each cloth is one task here; `step_in` shares a single large one (above).

## Cloth (2026-12-22, #508)

bench/cloth.ae: flags of 1.5 m by 1 m held by one edge in a wind of 8 m/s,
600 steps of 1/60 s at 4 sub-steps, one thread. PhysX's deformable surfaces
run on a GPU only, so there is nothing of it to time beside. us a step, the
range of 3 runs:

| vertices | triangles | us a step | made and first stepped, ms |
|---|---|---|---|
| 117 | 192 | 146 to 152 | 0.41 to 0.55 |
| 425 | 768 | 895 to 931 | 1.9 to 2.8 |
| 1,617 | 3,072 | 5,946 to 6,047 | 11.2 to 11.7 |

Nearly all of it is the factorization of the edges' sums, once a sub-step.
What was tried for that, each on these flags or on a sheet holding a 1 kg
ball, in earlier and noisier sessions:

- a solve along a tree of the edges, the rest one by one: 51, 235 and
  1,361 us, but a sheet held on two sides and loaded kept 200 J of strain it
  should not have;
- conjugate gradients with that tree as preconditioner: 70 to 80 rounds a
  sub-step under a load;
- an incomplete factorization as preconditioner: pivots below zero on loaded
  sheets, and 80 rows at 2 sub-steps fail;
- a full factorization row by row: about 160, 1,230 and 9,400 us;
- the same by dense fronts, four doubles at a time: the table's.

A 4 kg box hung from a metre of sheet stretches it 7.99 mm for m g L / (E t W)
= 7.85, and falls asleep on it. A thrown ball and the sheet that catches it
keep their momentum to 8e-7 N s of 1.27, the rounding of the body's single
precision velocity.

### Against itself (2026-12-23)

A square metre let fall from its edge on the floor into a heap, 240 steps at
4 sub-steps, one thread, one core; us a step, the range of 3 runs. Its layers
1 cm apart, and passing through each other:

| vertices | through itself | layers apart | |
|---|---|---|---|
| 169 | 339 to 375 | 1,258 to 1,460 | 3.7 to 3.9x |
| 441 | 1,143 to 1,469 | 4,993 to 6,059 | 3.9 to 4.9x |
| 1,681 | 6,764 to 8,066 | 58,379 to 72,683 | 7.9 to 9.0x |

In 36 heaps of 169 vertices, `apart` 5, 10 and 20 mm, no edge went through a
triangle at any of 60 looks. What was tried on them:

- a pass after the solve that puts layers back apart: a heap of 1 J got 0.8 J
  from it a sub-step, so the layers are held in the solve;
- pairs found once a step with a fixed margin: 7 of 30 heaps crossed, by
  vertices that a fold set moving within the step. Now each vertex has a box
  for the step, and leaving it has the pairs looked for again;
- contacts 20 times as stiff as the vertices are heavy: the edges, 100 times,
  pulled layers through;
- rounds stopped at 1% of the first remainder: momentum off by 30%, and
  at 0.3% friction still about 15% too strong. Moving all as one is now solved apart, which
  keeps momentum to round-off, and the rounds go to 0.1%;
- the nearest points of the two wherever they are, not only where each is over
  the other: twice the time, and no calmer.

## A character controller (2026-12-22, #506)

bench/character.ae against PhysX 5.13's PxCapsuleController
(bench/character_physx.cpp): 1,000 walkers on a wavy mesh of 80,000
triangles with 400 blocks from 0.15 to 2 m, 600 moves each at 3 m/s, on one
thread. us a move, 3 runs taken in turn, and how far they got of 27 m:

| | aephysics | PhysX | gone, aephysics | gone, PhysX |
|---|---|---|---|---|
| without each other | 2.55 to 2.91 | **1.66 to 1.69** | 26.62 m | 26.78 m |
| as a crowd | **4.62 to 4.64** | 10.5 to 11.4 | 25.96 m | 25.66 m |

PhysX keeps the triangles near each controller from move to move, and each
of its moves looks at every other controller; ours asks the world's trees
anew each time. The first version took 6.2 to 6.6 alone and 8.9 to 9.7 in a
crowd, with the same walkers in the same places. What took the rest off:

- a step that leaves every surface near it on the far side of its plane is
  not swept: the planes already found prove it clear;
- a triangle whose plane the capsule stays over is passed by before its
  distance is solved, in the mover's planes and in shape casts;
- a segment against a triangle is settled by one end when the rest of the
  segment lies past it, before the crossing and the three edges are tried
  (every capsule on a mesh or height field gains);
- the mover's planes no longer try a triangle's edges against its box.

## A mesh's vertices moved in place (2026-12-22, #501)

bench/mesh_change.ae: 81 vertices of a grid mesh on a shape moved, against
the mesh built and its shape made again, ms, and a ray on the tree after
1001 such moves against one built from the same vertices, us, median of 3:

| triangles | a move | the first (copies the mesh) | made again | ray, refitted | ray, built |
|---|---|---|---|---|---|
| 2,048 | 0.025 | 0.062 | 0.54 | 0.137 | 0.142 |
| 32,768 | 0.029 | 0.28 | 9.0 | 0.205 | 0.218 |
| 131,072 | 0.031 | 0.79 | 38 | 0.268 | 0.263 |
| 524,288 | 0.035 | 3.2 | 169 | 0.553 | 0.489 |

## A height field changed in place (2026-12-22, #497)

bench/height_field_change.ae: a crater of 17 x 17 grid points cut into a
field on a shape, against the field built and its shape made again, ms,
median of 3:

| field | a change | the first (copies the field) | made again |
|---|---|---|---|
| 257 x 257 | 0.015 | 0.050 | 2.9 |
| 1025 x 1025 | 0.015 | 0.90 | 47 |
| 2049 x 2049 | 0.014 | 3.4 | 178 |

## Liquids (2026-12-24, #551)

bench/liquid.ae: 10 cm drops at 1/60 s and 4 sub-steps, kept awake. The dam is a
block 22 x 21 x 22 let go in a tank three times as long, its first 2 s; at rest
is the same block in a tank of its size, steps 300 to 360. An i7-13700K with
other work on it; ms a step, the median and range of 3 runs:

| drops | pairs | | 1 worker | 2 | 4 | 8 |
|---|---|---|---|---|---|---|
| 10,164 | 169,000 | dam | 34.9 (30.3 to 36.4) | 17.2 (16.4 to 19.5) | 9.8 (9.0 to 11.1) | 7.2 (5.9 to 7.7) |
| | | at rest | 25.5 (20.1 to 27.1) | 12.7 (10.9 to 13.6) | 7.3 (6.2 to 8.7) | 5.3 (4.7 to 5.3) |
| 40,656 | 700,000 | dam | | | | 32.9 (31.8 to 36.9) |
| | | at rest | | | | 24.1 (21.3 to 25.9) |

Two crates that fall into 10,164 drops in a pool of static boxes, `grains.step_in`
over 3 s: 33.4 (32.3 to 37.5) on 1 worker, 8.6 (7.9 to 8.9) on 8. Asleep a step
takes under 0.01 us; 10,164 were, 30 s after they were let go.

Each drop looks two spacings far, at some 34 others. PhysX's kernel looks 1.67 far,
at 20, and by that a crate of wood let go a metre under hung there. In turn with
it, 3 runs of each: a dam 7.2 ms to its 6.2 on 8 workers and 34.9 to 27.0 on one,
40,656 drops 32.9 to 28.8, two crates 8.6 to 7.2.

In a splash the neighbours of all are looked for in every sub-step, 40% of the
time. Four candidates are now tried at once and none guessed at, and a link's
sums are done four floats at a time. Grains gained by the first too, on the same
bin, 5 runs of each build in turn: 2.03 to 1.89 ms on 8 workers, 8.22 to 7.39 on
one.

## A liquid's surface (2026-12-24, #556)

bench/surface.ae: `surface.of_liquid` for a dam of 10 cm drops a second after it is
let go, the mesh's cell a drop's radius. An i7-13700K; ms a build, the median of 21:

| drops | triangles | 1 worker | 2 | 4 | 8 |
|---|---|---|---|---|---|
| 10,164 | 41,644 | 42.2 | 21.8 | 11.5 | 6.7 |
| 40,425 | 95,248 | 169 | 87.6 | 46.8 | 29.0 |

On 8 workers that is about what a step of the same liquid costs. The sum is worked out
in the midst of the liquid too, where no surface is.

## A liquid's pressure on a grid (2026-12-29, #553)

bench/liquid.ae as above, by the sum over each drop's neighbours (before) and by the
points of a grid (now), in turn, 3 runs of each; ms a step, the median and range. An
i7-13700K with other work on it:

| drops | | workers | before | now |
|---|---|---|---|---|
| 10,164 | dam | 1 | 32.6 (26.7 to 36.4) | 25.4 (23.5 to 25.5) |
| | | 2 | 16.8 (16.1 to 16.9) | 14.4 (13.4 to 15.4) |
| | | 4 | 9.5 (9.0 to 10.4) | 8.8 (7.9 to 8.9) |
| | | 8 | 6.4 (6.4 to 6.8) | 7.1 (6.8 to 7.1) |
| | at rest | 1 | 24.9 (22.3 to 25.5) | 19.2 (16.5 to 20.2) |
| | | 2 | 12.2 (10.8 to 13.7) | 10.0 (9.8 to 10.0) |
| | | 4 | 7.1 (7.0 to 7.5) | 6.6 (5.9 to 6.7) |
| | | 8 | 4.9 (4.7 to 4.9) | 5.2 (5.0 to 5.2) |
| 40,656 | dam | 8 | 34.7 (34.1 to 36.9) | 26.4 (26.3 to 28.1) |
| | at rest | 8 | 25.8 (23.1 to 25.9) | 17.6 (17.5 to 20.3) |
| 10,164 and two crates | | 1 | 36.5 (34.9 to 39.9) | 27.5 (23.1 to 30.6) |
| | | 8 | 7.6 (7.4 to 7.7) | 8.3 (7.4 to 9.4) |

It has less to do, and goes through more memory: a drop's 27 shares of 20 bytes, three
times a sub-step. That is what keeps 8 workers from more. Tried and left out: the points
in eighths of a block, with eight times as many pieces to share out, was no faster on 8
and slower on one; and a second pass that takes back the speed of putting right cost a
tenth on 8 workers, and changed nothing the test measures for the better.

## Many bodies in a liquid (2026-12-29, #561)

bench/liquid.ae, `crowd`: crates 0.3 m wide let go over 40,656 drops of 10 cm, steps 30
to 120 at 4 sub-steps, `grains.step_in`. An i7-13700K with other work on it; ms a step,
the median and range of 6 runs, those before and after (now) one after the other:

| | workers | before | now |
|---|---|---|---|
| 10 crates | 1 | 100.6 (92.7 to 106.9) | 102.9 (91.7 to 133.5) |
| 100 crates | 8 | 45.7 (42.5 to 51.5) | 33.5 (30.0 to 41.3) |
| two crates into 10,164 | 8 | 8.7 (8.1 to 9.4) | 8.8 (7.6 to 10.2) |

What bodies have of the grid's points, those points and the drops on the bodies were one
worker's. With 100 crates on 8 workers that took 15.6 ms of a step and takes 6.5; with 10
it is some 2 ms, and one crate has too little to share out. A body is in many patches of
the grid, so each pushes a copy of it with its share of the mass, and the copies are added
up after each of the eight turns.

## Surface tension (2026-12-29, #552)

bench/liquid.ae, `pulls`: two pools of 10,164 drops kept awake, one with 200 N/m, a step
of each in turn; ms a step, the median of 150 steps, 3 runs. An i7-13700K with other work
on it:

| workers | without | with |
|---|---|---|
| 1 | 28.1, 26.3, 25.3 | 35.5, 33.5, 32.3 |
| 8 | 7.8, 7.5, 7.3 | 9.6, 9.0, 8.6 |

That moving bodies are pulled too (#566) costs nothing that shows here, where there is
none: 31.7, 32.0 and 32.3 ms on one worker before, 30.8, 32.4 and 32.8 after, the two
programs run in turn; on eight 6.76, 6.77 and 6.82, then 6.67, 6.94 and 6.94.

Nor does it that a liquid holds on to what it touches (#569): with a surface that pulls a
step took 1.31, 1.31 and 1.33 times as long as without on one worker before, 1.31, 1.32
and 1.33 after.

The slope and the stress spread three times and not twice (#567), the two programs run in
turn; how many times as long as without a surface that pulls:

| workers | twice | three times |
|---|---|---|
| 1 | 1.31, 1.32, 1.30 | 1.41, 1.40, 1.39 |
| 8 | 1.19, 1.20, 1.21 | 1.25, 1.24, 1.26 |

## A liquid behind thin walls (2026-12-30, #598)

A tank of 1.6 x 1.6 m filled 0.8 m deep, kept awake, 300 steps at 1/60 s and 4 sub-steps on
one worker; ms a step, the median and the least of 13 runs (5 for the finest), old and new in
turn. Nearly every drop of these is by a wall or the floor. An i7-13700K:

| drops | walls | before | now |
|---|---|---|---|
| 8 cm, 4,000 | 1 m | 6.42, 6.16 | 6.38, 6.22 |
| 8 cm, 4,000 | 10 cm | 6.26, 6.08 | 6.57, 6.46 |
| 8 cm, 4,000 | 2 cm | 6.74, 6.67 | 6.80, 6.69 |
| 5 cm, 16,384 | 10 cm | 28.6, 26.9 | 29.9, 27.8 |

So thick walls cost nothing more and thin ones 1 to 6%.

The same tank with drops of 10 cm, once at rest: how high the water stands in the lowest and
the highest of 16 columns, and in how many of the places 2.5 cm apart no drop is within 11 cm
(most of a regular grid's are within 8.7):

| walls | before | hollows | now | hollows |
|---|---|---|---|---|
| 2 cm | 674 to 720 mm | 244 | 757 to 770 mm | 0 |
| 10 cm | 685 to 732 mm | 229 | 757 to 770 mm | 0 |
| 30 cm | 758 to 770 mm | 0 | 758 to 770 mm | 0 |
| 1 m | 758 to 770 mm | 0 | 758 to 770 mm | 0 |

## Grains in a liquid (2026-12-29, #552)

bench/liquid.ae, `soaked`: a pool of 10,164 drops 10 cm apart kept awake, grains of 4 cm
radius on its floor, and the two stepped together, a step of each in turn; ms a step, the
median of 60 steps, 3 runs. An i7-13700K:

| grains | workers | the pool alone | the grains alone | together |
|---|---|---|---|---|
| 1,000 | 1 | 20.0, 21.1, 20.6 | 0.58, 0.60, 0.59 | 24.9, 27.3, 26.5 |
| 1,000 | 8 | 5.6, 5.5, 5.6 | 0.35, 0.35, 0.35 | 7.6, 7.5, 7.6 |
| 10,000 | 1 | 20.3, 20.5, 20.7 | 6.3, 6.4, 6.6 | 75.0, 74.2, 75.1 |
| 10,000 | 8 | 5.6, 5.5, 5.5 | 1.8, 1.8, 1.8 | 20.7, 20.5, 20.3 |

So a grain in a liquid costs some 5 us a step on one worker, two and a half times a drop.

147 stones of 15 cm radius, each more than a cell of the grid and so laid on 125 points and
not 27: 24.7 ms with the pool, by 17.3 for it alone, on one worker, and 8.2 by 5.4 on eight
(medians of 9 runs).

## A pile-up of bodies of many shapes (2026-12-29, #585)

bench/pile_up.ae: 36 cars, each one body of 100 hulls, at 60 m/s down a track of triangles
into a wall, 120 Hz, 4 sub-steps; 40 steps after the first strikes each car loses 40 of its
pieces as four bodies. An i7-13700K, old and new run in turn, the best of 5 runs, the machine
not idle; ms a step from the first strike on:

| workers | mean before | mean by pairs | worst before | worst by pairs |
|---|---|---|---|---|
| 1 | 5.93 | 4.79 | 9.98 | 7.89 |
| 2 | 3.86 | 2.67 | 6.15 | 4.72 |
| 4 | 2.75 | 1.59 | 4.89 | 2.94 |
| 8 | 2.14 | 1.21 | 4.17 | 2.56 |
| 16 | 2.16 | 1.17 | 4.26 | 2.56 |

A crash is chaotic, so the two orders' piles are not the same pile. From one saved state
(SAVE and LOAD, about 4,100 contacts), the mean of the first 24 steps, the best of 9 runs:

| workers | before | by pairs | of it the solve, before | by pairs |
|---|---|---|---|---|
| 1 | 4.22 | 4.22 | 1.90 | 1.93 |
| 4 | 2.30 | 1.55 | 1.49 | 0.80 |
| 8 | 1.96 | 1.17 | 1.41 | 0.65 |
| 16 | 1.87 | 1.14 | 1.37 | 0.66 |

Box3D from the same state on one worker (bench/pile_up_box3d.c): 3.41 in single precision,
3.60 in double. The difference is the collide pass (1.64 against 1.13 and 1.15) and the
first step, which makes every contact at once (9.9 against 5.6 and 7.0).

With every car's pushes solved pair by pair (#582, `PAIR=1`), from the same saved state, the
best of 10 runs on a quieter machine than the tables above, ms a step:

| workers | off | on | of it the solve, off | on |
|---|---|---|---|---|
| 1 | 2.41 | 4.46 | 1.08 | 2.97 |
| 8 | 0.86 | 1.40 | 0.49 | 1.03 |

## Aggregates in a pile-up (2026-12-30, #594)

One aggregate a car (`AGG=1`) made the pairs pass of a pile-up slower on several workers: the
aggregates' members were tested on the calling thread after the shared walk, and before each
test the bits of the moved members were cleared one at a time, 10,000 for two cars of 100
hulls. Now only the bits that are set are visited, a box test is four lanes and one branch,
and each test is an item of the walk the workers share. bench/pile_up.ae from the saved state
above, an i7-13700K, old and new run in turn, the median of 9 runs, ms a step:

| workers | pairs, no aggregates | pairs before | pairs now | step, no aggregates | step before | step now |
|---|---|---|---|---|---|---|
| 1 | 0.48 | 0.40 | **0.22** | 3.89 | 3.50 | **3.14** |
| 4 | 0.18 | 0.35 | **0.16** | 1.26 | 1.41 | **1.27** |
| 8 | 0.14 | 0.40 | **0.15** | 1.09 | 1.31 | **1.02** |
| 24 | 0.16 | 0.38 | **0.16** | 1.10 | 1.35 | **1.07** |

On 8 workers the cheaper clearing takes the pass from 0.46 to 0.25 ms, and sharing it to
0.18 (another run, a busier machine). Sharing pays from about 7,000 members looked at a step;
36 cars that only drive look at 3,600, stay on one thread and cost what they did. 24 ragdolls
in a heap: pairs 0.059 to 0.049 ms, 0.040 without aggregates. The hash is the same before and
after, with aggregates and without, on every worker count.

## Trees rebuilt over six steps (2026-12-30, #596)

A step rebuilt the trees of all that moved, on one thread beside the contacts (#486): for 36
cars of 100 hulls more than half of a driving step on 8 workers. Now a step refits them, and
the rebuild is spread over six steps. "All in one step" below is the simpler version tried
first: seven steps that only refit, and the whole rebuild in the eighth.

bench/pile_up.ae before the first strike, an aggregate a car (`AGG=1`), the cars set back
every 61 steps, an i7-13700K that other builds were using too, the three run in turn six
times for 5 s each. ms a step:

| workers | version | mean | median | 90% | 99% | median of each step of the cycle |
|---|---|---|---|---|---|---|
| 1 | every step, as before | 0.698 | 0.645 | 0.933 | 1.456 | 0.650 |
| 1 | all in one step | 0.620 | 0.588 | 0.847 | 1.517 | 0.556 to 0.595, then 0.751 |
| 1 | **spread over six** | **0.627** | 0.614 | 0.824 | 1.488 | 0.591 to 0.653 |
| 4 | every step, as before | 0.359 | 0.349 | 0.452 | 0.636 | 0.348 |
| 4 | all in one step | 0.308 | 0.271 | 0.414 | 0.897 | 0.259 to 0.274, then 0.404 |
| 4 | **spread over six** | **0.291** | 0.272 | 0.354 | 0.676 | 0.265 to 0.277 |
| 8 | every step, as before | 0.338 | 0.334 | 0.425 | 0.603 | 0.333 |
| 8 | all in one step | 0.238 | 0.212 | 0.355 | 0.638 | 0.202 to 0.212, then 0.352 |
| 8 | **spread over six** | **0.230** | 0.208 | 0.272 | 0.487 | 0.202 to 0.211 |
| 24 | every step, as before | 0.397 | 0.355 | 0.472 | 1.221 | 0.355 |
| 24 | all in one step | 0.237 | 0.218 | 0.323 | 0.465 | 0.211 to 0.218, then 0.353 |
| 24 | **spread over six** | **0.242** | 0.214 | 0.292 | 0.742 | 0.205 to 0.220 |

Rebuilding all in one step costs the mean the same but leaves the worst step of the cycle
where it was, or dearer. The 99% and the single worst step (0.8 to 16 ms, for all three) are
the machine's: they change place between runs. Without aggregates, the mean before and now:
0.970 and 0.813 on one worker, 0.385 and 0.255 on 8.

Where the bodies press on each other, before and now:

| scene | workers | step | pairs | collide |
|---|---|---|---|---|
| the pile, `AGG=1` (11 runs) | 1 | 2.942, **2.780** | 0.192, 0.195 | 1.389, 1.255 |
| the pile, `AGG=1` (25 runs) | 8 | 0.959, **0.912** | 0.130, 0.136 | 0.300, 0.243 |
| 100 ragdolls in a heap (11 runs) | 1 | 4.422, **4.109** | 0.438, 0.443 | 1.329, 1.167 |
| 100 ragdolls in a heap (21 runs) | 8 | 1.478, 1.493 | 0.185, 0.201 | 0.289, 0.295 |
| 24 ragdolls in a heap (21 runs) | 8 | 0.533, 0.511 | 0.042, 0.043 | 0.073, 0.064 |

On 8 workers the heap of 100 ragdolls pays about 1% of its step (2% in a second set of 21
runs): bodies that tumble past each other leave a tree that lags, and its pair search takes 8%
more. A cycle of eight, spread, took 15 to 24% more there, so it is six.

How long a tree can go without a rebuild at all: the pairs pass alone, one worker, ms a step,
rebuilt in one step every so many (3 to 7 runs):

| scene | 1 | 4 | 8 | 16 | 64 | 1000 |
|---|---|---|---|---|---|---|
| 24 ragdolls in a heap | 0.032 | 0.033 | 0.036 | 0.033 | 0.042 | 0.070 |
| 100 ragdolls in a heap | 0.54 | 0.53 | 0.60 | 0.60 | 0.69 | 1.63 |
| 36 cars, the whole crash | 0.65 | 0.66 | 0.69 | 0.71 | 0.73 | 1.38 |

The hash is the same for every one of them and on every worker count.

One thing the numbers showed: a leaf's place is kept as four lanes, the fourth its node's
index, and the split subtracted and scaled all four. Read as a float an index is a denormal,
and those take the slow way through the processor: the collide pass's 90% was 0.19 to 0.33 ms
in the steps that split, and is 0.10 to 0.12 with only the three axes in the arithmetic.

The collide pass also hands its contacts out 16 at a time, where it was 64: 504 contacts with
the track were 8 blocks. Measured on the version that rebuilt all in one step, ms a step, the
median of 7 to 9 runs:

| scene | workers | step, 64 | step, 16 | collide, 64 | collide, 16 |
|---|---|---|---|---|---|
| driving, `AGG=1` | 8 | 0.324 | **0.301** | 0.144 | **0.124** |
| driving, `AGG=1` | 24 | 0.307 | **0.280** | 0.141 | **0.111** |
| the pile, `AGG=1` | 8 | 1.077 | 1.074 | 0.320 | 0.302 |
| the pile, `AGG=1` | 24 | 1.075 | **1.024** | 0.311 | **0.274** |
| 24 ragdolls in a heap | 8 | 0.517 | 0.495 | 0.061 | 0.060 |
| 24 ragdolls in a heap | 24 | 0.542 | 0.553 | 0.073 | 0.081 |

## Parts that come off (2026-12-30, #587)

bench/pile_up.ae: 36 cars of 100 hulls crash, and in one step each loses 40 of them as four
bodies. `TAKE=0` destroys the shapes and makes them again on their new bodies, `TAKE=1` has
them taken over (`body_take_shapes`). 8 workers, an i7-13700K, the two in turn, the median of
13 runs; ms for all of that step, the parts' leaving with it, and for the one after:

| the cars | made again | after | taken over | after |
|---|---|---|---|---|
| in no aggregate | 5.15 | 2.09 | **1.15** | 1.50 |
| an aggregate a car, the parts leave it (`AGG=1`) | 4.50 | 1.97 | **2.11** | 1.70 |
| an aggregate a car, the parts stay in it (`AGG=2`) | 5.55 | 1.70 | **1.09** | 1.09 |

A second set of 13 runs with `AGG=1` gave 5.22 and 2.34 to 2.51 and 1.94. What is left there is
one insertion into the world's tree for each shape that leaves its aggregate.
