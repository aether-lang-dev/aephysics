# Using aephysics

This guide walks through a program's view of the engine: worlds, bodies,
shapes, joints, stepping, events, queries, threads and the tools around
them. Every call named here is real; the [examples](../examples) put most of
them in programs that CI builds and runs.

The API is Box3D's. A function is Box3D's without its `b3` prefix, in snake
case, and a test or sample written against Box3D reads the same here:

| Box3D | aephysics |
|---|---|
| `b3CreateWorld(&def)` | `dynamics.create_world(&def)` |
| `b3World_Step(id, dt, n)` | `physics_world.step(id, dt, n)` |
| `b3CreateBody(world, &def)` | `dynamics.create_body(world, &def)` |
| `b3Body_GetPosition(id)` | `dynamics.body_get_position(id)` |
| `b3CreateHullShape(body, &def, hull)` | `dynamics.create_hull_shape(body, &def, hull)` |
| `b3RevoluteJoint_SetMotorSpeed(id, s)` | `joint_solver.revolute_joint_set_motor_speed(id, s)` |

## Contents

1. [Modules a program imports](#modules-a-program-imports)
2. [Units and ids](#units-and-ids)
3. [Worlds and stepping](#worlds-and-stepping)
4. [Bodies](#bodies)
5. [Shapes](#shapes)
6. [Materials and filtering](#materials-and-filtering)
7. [Joints](#joints)
8. [Events](#events)
9. [Queries](#queries)
10. [Threads](#threads)
11. [Determinism](#determinism)
12. [Ragdolls](#ragdolls)
13. [Articulations](#articulations)
14. [Cloth](#cloth)
15. [Soft solids](#soft-solids)
16. [Grains](#grains)
17. [Snapshots, recording and replay](#snapshots-recording-and-replay)
18. [Debug drawing](#debug-drawing)
19. [Fitting into a host engine](#fitting-into-a-host-engine)
20. [Where aephysics goes past Box3D](#where-aephysics-goes-past-box3d)

## Modules a program imports

Aether binds a module by its last name, so `import aephysics.dynamics` is
used as `dynamics.`. Most programs need four or five of these:

| module | what a program uses it for |
|---|---|
| `aephysics.math` | `Vec3`, `Quat`, `Transform`, `AABB` and their arithmetic (`math.vec3`, `math.quat_identity`, `math.transform`) |
| `aephysics.dynamics` | creating and destroying worlds, bodies, shapes and joints; every body, shape and joint accessor; the definitions and their defaults |
| `aephysics.physics_world` | stepping, the world's settings and callbacks, events, queries, explosions, counters, drawing |
| `aephysics.character` | a character controller: a capsule that walks, climbs steps, rides platforms and pushes |
| `aephysics.cloth` | cloth: flags, nets, covers and sheets that hang from bodies and rest on them |
| `aephysics.soft` | soft solids: cushions, foam blocks, anything of cube cells |
| `aephysics.grains` | gravel, sand, shingle: thousands of small balls that heap; and liquids, that flow and float things |
| `aephysics.surface` | a liquid's surface, as a mesh to draw |
| `aephysics.volume` | how much of space a shape takes up, by cells or as points; a liquid's pressure uses it |
| `aephysics.hull` | convex hulls: boxes, cylinders, cones, rocks, and hulls of any points |
| `aephysics.manifold` | the `Sphere` and `Capsule` values shapes are made from (`manifold.sphere`, `manifold.capsule`) |
| `aephysics.ellipsoid`, `aephysics.rounded_box` | the `Ellipsoid` and `RoundedBox` values those shapes are made from (`ellipsoid.ellipsoid`, `rounded_box.rounded_box`) |
| `aephysics.custom_core` | custom convex shapes: a type's support function registered under its id, a shape's block made from it (`custom_core.register_custom_type`, `custom_core.create_custom_data`) |
| `aephysics.triangle_source` | triangle sources: a type's query and triangle functions registered under its id, a shape's block (`triangle_source.register_triangle_source_type`, `triangle_source.create_triangle_source_data`) |
| `aephysics.mesh`, `aephysics.height_field`, `aephysics.compound` | triangle meshes, height fields and baked compounds |
| `aephysics.decompose` | a concave mesh as a few convex hulls (V-HACD), at load time |
| `aephysics.shape` | collision and query filters (`shape.default_filter`, `shape.default_query_filter`) |
| `aephysics.material` | `SurfaceMaterial` and `material.default_surface_material` |
| `aephysics.joint_solver` | each joint kind's accessors: limits, springs, motors, angles, forces |
| `aephysics.human` | the ragdoll |
| `aephysics.articulation` | trees of links in joint coordinates (Featherstone) |
| `aephysics.vehicle`, `aephysics.tyre` | wheeled vehicles; tyre models and the Magic Formula |
| `aephysics.snapshot`, `aephysics.recording` | saving and loading worlds; recording and replaying them |
| `aephysics.debug_draw` | the callbacks a renderer draws a world with |
| `aephysics.basics` | the host's allocator, log and assert hooks; the SIMD width |

The rest (`solver`, `contact_solver`, `broad_phase`, `dynamic_tree`,
`distance`, `sat`, ...) are the engine's own layers. A program can import
them, and the tests do, but nothing above needs to.

## Units and ids

Lengths are in metres, masses in kilograms, time in seconds and angles in
radians. The engine is tuned, as Box3D is, for objects between about 10 cm
and 10 m. Positions are double precision, so a world can sit far from the
origin (the tests run a stack and a bullet at x = 10,000 km).

Gravity defaults to (0, -10, 0). Nothing else assumes which way is up.

Worlds, bodies, shapes and joints are handed out as ids (`WorldId`,
`BodyId`, `ShapeId`, `JointId`): small values that carry a slot and its
generation. Once its object is destroyed an id fails
`dynamics.body_is_valid` (or `shape_is_valid`, `joint_is_valid`,
`physics_world.is_valid`), even after the slot is reused. Check an id you
kept from an earlier step before you use it.

## Worlds and stepping

```aether
world_def = dynamics.default_world_def()
world_def.gravity = math.vec3(0.0, 0.0 - 9.81, 0.0)
world_def.worker_count = 4
world = dynamics.create_world(&world_def)

while running {
    physics_world.step(world, 1.0 / 60.0, 4)
}

dynamics.destroy_world(world)
```

`step(world, time_step, sub_step_count)` advances the world by
`time_step` seconds, solved in `sub_step_count` sub-steps. Four sub-steps at
60 Hz is Box3D's recommendation and what every benchmark here uses; more
sub-steps make stacks and joint chains stiffer at a proportional cost.
Destroying a world destroys everything in it.

The world definition's fields, with their defaults:

| field | default | meaning |
|---|---|---|
| `gravity` | (0, -10, 0) | m/s² |
| `worker_count` | 1 | threads a step runs over (see [Threads](#threads)) |
| `scheduler` | null | a host's job system to step on instead |
| `enable_sleep` | true | resting islands go to sleep |
| `enable_continuous` | true | fast bodies are swept against static geometry |
| `contact_hertz`, `contact_damping_ratio` | 30, 10 | the contact spring |
| `contact_speed` | 3 | the fastest a contact pushes overlapping bodies apart, m/s |
| `restitution_threshold` | 1 | approach speed below which nothing bounces |
| `hit_event_threshold` | 1 | approach speed that makes a hit event |
| `maximum_linear_speed` | 400 | m/s |
| `contact_count`, `dynamic_shape_count`, `static_shape_count`, `dynamic_body_count`, `static_body_count` | 0 | how many the world should have room for from the start |
| `friction_callback`, `restitution_callback` | geometric mean, maximum | how two materials mix, unless a material sets a combine mode |
| `enable_mesh_seams` | true | static meshes and height fields that meet edge to edge treat the seam as an inner edge (#412; see [Where aephysics goes past Box3D](#where-aephysics-goes-past-box3d)) |
| `enable_kinematic_static_softness`, `enable_kinematic_speculation`, `enable_travel_speculation`, `enable_round_contacts`, `enable_impact_response`, `canonical_begin_order`, `loaded_contacts`, `loaded_limits` | false | see [Where aephysics goes past Box3D](#where-aephysics-goes-past-box3d) |

A world grows as it needs to, and the step that grows it pays for the memory.
That is most noticeable in a crash, whose worst step is the one that makes
all the contacts. Set `contact_count` and the world is created with that room
already taken from the system: 36 cars of 100 hulls meeting at once (1,737
contacts) then take 1.4 ms on eight workers, not 2.1. Results are the same to
the bit, and a world that needs more still grows. It costs under 2 KB a
contact. `physics_world.get_max_capacity(world)` gives the most a world has
held: play the busiest scene once, read it, and ask for that.

Most settings can change between steps through `physics_world`:
`enable_sleeping`, `enable_continuous`, `enable_warm_starting`,
`set_gravity`, `set_contact_tuning`, `set_restitution_threshold`,
`set_hit_event_threshold`, `set_maximum_linear_speed`,
`set_worker_count`, `enable_mesh_seams`, and the callbacks `set_friction_callback`,
`set_restitution_callback`, `set_custom_filter_callback`,
`set_pre_solve_callback` and `set_contact_modify_callback` (see
[Contact modification](#contact-modification)), cleared by
`clear_contact_modify_callback`.

`physics_world.get_counters(world)` reports the world's sizes (bodies,
shapes, contacts, joints, islands, the bytes it holds, the tasks it ran),
`get_profile(world)` the milliseconds each stage of the last step took
(the solver's stages among them: prepare, velocities, warm start, solve,
positions, relax, restitution and stores, taken on the main worker as
Box3D's are, #404), and
`dump_memory_stats(world)` the memory part by part to the host's log.
`physics_world.explode(world, &def)` pushes bodies away from a point
(`default_explosion_def()`: position, radius, falloff, impulse per area).

## Bodies

```aether
body_def = dynamics.default_body_def()
body_def.kind = dynamics.BODY_DYNAMIC
body_def.position = math.vec3(0.0, 2.0, 0.0)
body_def.linear_velocity = math.vec3(1.0, 0.0, 0.0)
body = dynamics.create_body(world, &body_def)
```

A body is one of three kinds:

- `BODY_STATIC` (the default): never moves; the ground and walls. Static
  bodies cost nothing to step.
- `BODY_KINEMATIC`: moved by its velocity, unaffected by forces and
  contacts; platforms, doors, a character's capsule driven by the game.
  `body_set_target_transform(body, target, time_step, wake)` sets the
  velocity that reaches a transform in one step.
- `BODY_DYNAMIC`: moved by gravity, forces, contacts and joints. Its mass
  comes from its shapes' densities unless set by hand.

What a body definition holds besides the kind: `position`, `rotation`,
`linear_velocity`, `angular_velocity`, `linear_damping`,
`angular_damping`, `gravity_scale`, `sleep_threshold`, `motion_locks` (any
of the six axes held fixed), `enable_sleep`, `is_awake`, `is_bullet`,
`is_enabled`, `allow_fast_rotation`, `name` and `user_data`.

The calls on a body, all in `dynamics`:

| what | calls |
|---|---|
| where it is | `body_get_position`, `body_get_rotation`, `body_get_transform`, `body_set_transform`, `body_get_world_point`, `body_get_local_point`, `body_get_world_center` |
| how it moves | `body_get_linear_velocity`, `body_set_linear_velocity`, `body_get_angular_velocity`, `body_set_angular_velocity`, `body_get_world_point_velocity` |
| pushing it | `body_apply_force(body, force, point, wake)`, `body_apply_force_to_center`, `body_apply_torque`, `body_apply_linear_impulse`, `body_apply_linear_impulse_to_center`, `body_apply_angular_impulse` |
| its mass | `body_get_mass`, `body_get_mass_data`, `body_set_mass_data`, `body_apply_mass_from_shapes`, `body_get_local_rotational_inertia` |
| its behaviour | `body_set_linear_damping`, `body_set_angular_damping`, `body_set_gravity_scale`, `body_set_motion_locks`, `body_set_bullet`, `body_set_type`, `body_disable`, `body_enable` |
| sleep | `body_is_awake`, `body_set_awake`, `body_reset_sleep_time` (for one that is busy though it hardly moves), `body_enable_sleep`, `body_set_sleep_threshold`, `body_get_island`, `body_get_island_bodies`, `retire_island` |
| what it holds | `body_take_shapes` ([parts that come off](#parts-that-come-off)), `body_get_shapes`, `body_get_joints`, `body_get_contact_data`, `body_set_user_data`, `body_set_name` |

Forces last one step; apply them every step they act. A force or impulse
with `wake` false on a sleeping body does nothing.

A body that moves more than half its size in a step is swept against static
geometry so it cannot tunnel through a wall. A bullet (`is_bullet`) is
swept against dynamic and kinematic bodies too, at more cost.

The sweep stops the body at its time of impact and, as in Box3D, keeps its
velocity: the next step's contact meets the impact at full speed. That
contact comes off the wall a little with no restitution (a box thrown at a
2 cm wall at 30 m/s leaves it at 0.89 m/s, at 120 m/s at 8.7 m/s), and
with one sub-step it may not hold at all (the box at 120 m/s goes through
the wall). `WorldDef.enable_impact_response`, or
`physics_world.enable_impact_response(world_id, flag)`, resolves the
impact where the sweep stops, as PhysX's sweep CCD does (#343): the
approach speed along the hit's normal is taken away and given back times
the pair's restitution above the restitution threshold, and the slide is
taken by Coulomb friction under that impulse, at the point of contact. The
thrown box then stays at the wall at rest at 10 to 240 m/s with 4
sub-steps or 1, a box with restitution 0.5 leaves at half its speed, and a
ball thrown down and along onto a floor leaves rolling at 5/7 of its slide
speed. A kinematic wall's own velocity counts; a bullet's hit on a dynamic
body keeps Box3D's handling, as that body is another worker's to move. The
body's `max_contact_impulse` caps the impulse. The impact raises its hit
event in the step it happens, at its approach speed, with a null contact
id, as it has no contact yet (`tests/test_impact_response.ae`).

The sweep ends every body a slop short of touching, rounded or not, so the
next step's contact is speculative and stops it rigidly where it touches
(#446). Box3D ends a rounded pair (a sphere, a capsule, anything with a
radius) a slop deep instead, where the contact is soft and lets a share of
the closing speed in: a 0.25 m sphere thrown at a 2 cm wall sank 2 cm past
its face at 120 m/s and 6 cm at 400 m/s, and with one sub-step at 400 m/s
went through the wall. Now the sphere stops at the wall at rest at 30 to
400 m/s, with 4 sub-steps or 1, as a box does. Against a mesh or a height
field the sweep ends a slop past the surface's rest offset, which its
contact takes off the gap (`shape_set_rest_offset`, 5 mm by default), so
there too the contact is speculative: a sphere that sank 18 mm past a mesh
wall's face at 120 m/s and 108 mm with one sub-step stops 5 mm short of
it, where it rests. A moving mesh ends past its own rest offset against a
convex shape; against a surface it ends a slop apart as before (#433). A
sensor's sweep keeps Box3D's target, and so does `distance.time_of_impact`;
`distance.time_of_impact_apart` is the sweep's.

A pair that starts the step within a contact's reach (the 2 cm speculative
distance) stops where Box3D stops it, a slop deep (#467). Its contact was
in the step's solve and took the closing speed along its normal, so what
is left is a turn or a slide that dips, which the contact after takes
softly. Stopped a slop apart, a ragdoll's calf sliding 6 m/s over the
ground as a car struck the figure dipped toward it while turning, and was
held for the rest of the step: the car drove 6.4 cm into the held calf,
and 3.6 cm with the pair stopped a slop deep, as before #446.

A shape the sweep stands in for with something larger reaches out like a
field pair (#457). The ellipsoid sweeps as a polytope 7% wider than it,
a rounded box or rounded cylinder as its sharp outline (up to 0.73 times
the rounding past a corner), a cylinder as a prism and a cone as a
pyramid, a custom shape as its hull grown by its gap. A stop could leave
the shape farther off than the speculative distance, and the step after
its contact held no point while its sweep, starting touching, was
skipped: a rounded box thrown at 12 m/s at a 2 cm wall went through it
half the time, and 162 of 1344 round throws at 12 to 120 m/s did. A pair
with such a shape closing faster than the speculative distance and a
step of push-out recover keeps points out to what it closes in the step
and its spin sweeps, along its last normals, or at its bodies' relative
speed while it has no manifold yet; such a shape travelling that fast
has its bounds grown over its next step, so its pair exists the step
before its sweep stops it. A wheel rolling or spinning in place keeps
the speculative distance and its own bounds. A round side's one contact
point is its support along the normal (#452), on the line of centres of
a head-on impact. Against a face, closing that fast, the body could turn
about that one point and swing its far side through: the round side's
parts nearest the face away from it, its supports tilted 45 and 75
degrees off the normal three ways, are speculative points too where
they lie over the face within the pair's reach. On a mesh or height
field a round shape's contact whose normal is not the triangle's is
what a hull's would be: over the triangle, its own surface is the
reference (a hull face's feature), and past it, the edge or corner it
lies beyond; at a flat one either takes the triangle's normal. Each was
taken for one edge before, and inside a flat area every edge is flat,
so a cone whose base lay a few degrees off a mesh sheet had every
contact held back as a ghost and went through. Now none of 5376 round
throws at 12 to 120 m/s goes through a 2 cm hull wall or a mesh sheet
(#457).

### Retiring a sleeping island

Debris that has come to rest still costs a body each: a sleeping island
wakes as a whole when anything touches it, and a renderer copies every
piece's transform when it does. `dynamics.retire_island(body, max_pieces,
bodies, children, capacity)` makes the complete sleeping island `body` is
in one static body: a compound (see Shapes) of every piece's shapes
where they rest, the pieces destroyed without waking anything, as the
static body stands exactly where they were (#424). It returns the new
body, or a null id and changes nothing when it refuses an island that

- is awake, or holds more than `max_pieces` bodies;
- has a joint on any of its bodies, even one between two of them;
- touches a kinematic body;
- has a shape a compound cannot hold: a height field, a compound, a
  sensor, or an ellipsoid turned off the axes by anything but quarter
  turns (an ellipsoid child cannot turn);
- has shapes with different filters or rest offsets (a compound has one).

A touching contact with the ground or another static body ends with its
end event, as a destroyed body's does; the static body's own contacts
begin with the next step, and it asks for the events its pieces asked
for. The static body stands at the first piece's origin, unturned, so its
children sit near the compound's origin. Rebuild the static tree
(`physics_world.rebuild_static_tree`) when it suits, as after any static
change. The world keeps the compound and frees it with itself;
`dynamics.shape_get_compound` reads it.

For each of the pieces' shapes, in the island's order and then each
body's shape order, up to `capacity`, `bodies[k]` is its body and
`children[k]` its child in the compound, the `child_index` a ray hit on
the static body reports: a game keeps its own handles through it.
Children come in the compound's order by kind (capsules, hulls, meshes,
spheres, cylinders, ellipsoids, cones, rounded boxes), so a body's
shapes need not be neighbours.

A caller plans with `dynamics.body_get_island(body)`, an `IslandInfo`
(`awake`, `body_count`, `shape_count`, `joint_count`,
`kinematic_touches`; empty for a static, kinematic or disabled body), and
`dynamics.body_get_island_bodies(body, out, capacity)`, which lists the
bodies in the order `retire_island` takes them. A body move event with
`fell_asleep` set is the moment to try:

```aether
k = 0
while k < physics_world.body_event_count(world_id) {
    e = physics_world.body_event(world_id, k)
    if e.fell_asleep && dynamics.body_is_valid(e.body_id) {
        info = dynamics.body_get_island(e.body_id)
        if info.awake == false && info.body_count <= budget {
            made = dynamics.retire_island(e.body_id, budget, bodies, children, capacity)
            if made.index1 != 0 { budget = budget - info.body_count }
        }
    }
    k = k + 1
}
```

Retired pieces no longer move: a later hit meets a static compound. That
is the trade a game makes for debris it wants to keep cheap. Recordings
replay a retirement at its step (minor version 4); a snapshot holds the
result as an ordinary static body with a compound
(`tests/test_retire_island.ae`, `bench/retire_island.ae`).

## Shapes

A body holds any number of shapes. Each is made from its geometry and a
shape definition:

```aether
shape_def = dynamics.default_shape_def()
shape_def.density = 500.0
shape_def.base_material.friction = 0.4

dynamics.create_sphere_shape(body, &shape_def, manifold.sphere(math.vec3_zero(), 0.5))
dynamics.create_capsule_shape(body, &shape_def, manifold.capsule(math.vec3(0.0, 0.0 - 0.5, 0.0), math.vec3(0.0, 0.5, 0.0), 0.25))
// A wheel: a cylinder between two cap centres, flat-capped.
dynamics.create_cylinder_shape(body, &shape_def, manifold.capsule(math.vec3(0.0 - 0.12, 0.0, 0.0), math.vec3(0.12, 0.0, 0.0), 0.33))
// An egg: a centre and its radii along the body's x, y and z.
dynamics.create_ellipsoid_shape(body, &shape_def, ellipsoid.ellipsoid(math.vec3_zero(), math.vec3(0.2, 0.3, 0.2)))
// A traffic cone: its base's centre, its apex and its base's radius, and a rounding (0 for sharp).
dynamics.create_cone_shape(body, &shape_def, manifold.capsule(math.vec3_zero(), math.vec3(0.0, 0.7, 0.0), 0.18), 0.01)
// A crate: a centre, a rotation and its half extents, its edges and corners rounded by 2 cm.
dynamics.create_rounded_box_shape(body, &shape_def, rounded_box.rounded_box(math.vec3_zero(), math.quat_identity(), math.vec3(0.4, 0.3, 0.3)), 0.02)

box = hull.make_box_hull(0.5, 0.25, 1.0)       // half extents
dynamics.create_hull_shape(body, &shape_def, box)
hull.destroy_hull(box)                          // the world kept its own copy
```

The eleven kinds:

| kind | geometry | made with |
|---|---|---|
| sphere | a centre and a radius | `manifold.sphere(center, radius)` |
| capsule | two centres and a radius | `manifold.capsule(center1, center2, radius)` |
| cylinder | its caps' two centres and a radius, flat-capped | `manifold.capsule(center1, center2, radius)` to `create_cylinder_shape` |
| rounded cylinder | a cylinder with its rims rounded by a margin | the same capsule and the rounding to `create_rounded_cylinder_shape` |
| ellipsoid | a centre and three radii along the body's axes | `ellipsoid.ellipsoid(center, radii)` to `create_ellipsoid_shape` |
| cone | its base's centre, its apex and its base's radius, sharp or with its edges rounded | `manifold.capsule(base, apex, radius)` and a rounding to `create_cone_shape` |
| rounded box | a centre, a rotation and half extents, its edges and corners rounded (0 for sharp) | `rounded_box.rounded_box(center, rotation, half_extents)` and a rounding to `create_rounded_box_shape` |
| custom convex | a support function the host registers under a type id, and its parameters' bytes | `custom_core.register_custom_type(type_id, support)`, then `custom_core.create_custom_data(type_id, params, size)` to `create_custom_shape` |
| convex hull | up to 128 vertices | `hull.make_box_hull`, `make_cube_hull`, `make_offset_box_hull`, `create_cylinder`, `create_cone`, `create_rock`, or `hull.create_hull(points, count, max_vertex_count)` for any points |
| triangle mesh | vertices and triangles under a tree | `mesh.mesh_def()` filled in, then `mesh.create_mesh(&def, null, 0)`; also `create_grid_mesh`, `create_wave_mesh`, `create_box_mesh` |
| height field | a grid of heights with materials and holes | `height_field.height_field_def()` filled in, then `height_field.create_height_field(&def)` |
| triangle source | a static or kinematic surface whose triangles the program gives on demand: voxel ground, procedural or streamed terrain | `triangle_source.register_triangle_source_type(type_id, query, triangle)`, then `triangle_source.create_triangle_source_data(type_id, bounds, params, size)` to `create_triangle_source_shape` |
| compound | spheres, capsules, hulls, meshes, cylinders, ellipsoids, cones and rounded boxes baked into one shape | `compound.compound_def()` filled in, then `compound.create_compound(&def)` |

Meshes and height fields, and a compound's mesh children, collide with
spheres, capsules, hulls, cylinders, ellipsoids, cones and rounded boxes,
and with each other only through a signed distance field on one side
(below). A compound's children are spheres, capsules, hulls, meshes,
cylinders, ellipsoids, cones and rounded boxes. A compound is static, and
a moving mesh meets each of its children as it meets that shape alone
(#420): a box mesh rests on a hull or a ball child, a conveyor child
carries it, and a mesh child meets it through a field.

**A mesh on a dynamic body (#415).** A closed mesh (every edge used once
each way, so it bounds a solid and is wound one way) takes its mass,
centre and inertia from its triangles at the shape's density, as a hull
does; one wound inside out is the same solid. An open mesh bounds nothing
and gives no mass. A ring, a chair or a crate's shell can then fall, roll
and rest as one concave shape: a ring dropped around a pole falls past
it, where a convex hull of it would sit on the pole's top. It touches
the convex kinds above, and another mesh or a height field only through
a signed distance field (below). A fast one is swept by its own
triangles (see [Where aephysics goes past
Box3D](#where-aephysics-goes-past-box3d)), so it does not pass through a
thin wall or a floor. Each triangle near what it touches is a contact
to solve, so a ring of 2,304 triangles lying flat costs several convex
bodies; see
[bench/RESULTS.md](../bench/RESULTS.md#dynamic-meshes-2026-12-16-415).
Edges pair by vertex index, so a mesh whose triangles carry their own
copies of a vertex wants `weld_vertices` to be closed.

**A mesh's signed distance field (#415).** Debris resting on a track
mesh, a prop on terrain: two surfaces collide when one is a mesh with a
signed distance field, as PhysX 5.13 collides a mesh only with an SDF
mesh (it has no other CPU path for a mesh pair). `MeshDef.sdf_spacing`
(0 by default) cooks the field with the mesh, or
`mesh.add_mesh_sdf(data, spacing)` gives a built mesh (the built-in
torus, box and wave) a copy with one. The field is a dense grid of
distances over the mesh's bounds and two cells more, kept in the mesh's
block (so snapshots, recordings and compounds carry it), each point's
distance signed by the nearest feature's pseudo-normal: only a closed
mesh takes one, and `add_mesh_sdf` answers null otherwise. The cell's
side sets what the field resolves: a fifth of the thinnest part is a
good start (2 cm for a ring with a 10 cm tube). The other surface's
triangles under the field mesh's bounds are searched for their deepest
point in the field (large ones split, up to 8 levels), the contacts
grouped by normal and each group kept to four points, the deepest of
each quarter of the patch. Two fields meeting (debris on debris) are
sampled both ways, as PhysX's contactMeshMesh does (#421): the lower
shape id's triangles against the other's field, split, then the other's
triangles whole against the first's field. One way, a corner of the
second pressed into a face of the first read as the face's depth inside
it, not the corner's: a cube's corner 10 mm into a slab read 0, and 30 mm
read 7.4. A contact inside a triangle, or on a flat edge of it, takes the
triangle's face normal; one at a feature edge or corner takes the
field's gradient (#422), so a cube resting on a slab has one manifold,
where its side faces made sideways ones. A patch keeps a contact within
0.5 mm of the deepest as deep as it (at PhysX's 1e-6 a resting cube's
corner lost to a centre point 0.05 mm deeper, and it rested 0.8 mm
tilted). A field pair is recycled only while its bodies move less than a
linear slop (#425): its manifold holds each sampled triangle's deepest
point, not every feature near the other surface, and recycled over the
full distance a settling cube's corner the anchors never saw sank
12.8 mm, a hull pair's 6.9. A field pair landing fast reaches out
(#431): the sampled points stop at the speculative distance, so a box
mesh landing on a corner held only that corner's points, pivoted on them
and slammed its far corners in, where a hull's clipped face holds its
whole incident face. A field pair closing along its last normals faster
than the speculative distance and a step of push-out recover (4.2 m/s at
60 Hz) keeps points out to what it closes in the step and its spin
sweeps, up to the larger body's farthest extent; a pair touching for the
first time collides again so, with its new normals. A point past the
speculative distance holds only when the field's way out there lies
within 45 degrees of the normal: a gap along the normal, as a clipped
face point's, where a point beside the field mesh has its gap sideways
and would hold the box off and tip it. A pair resting, sliding or
rolling keeps the speculative distance and costs no more. A field mesh
at a non-uniform scale reads its field through the inverse scale with distances at the smallest factor, as
PhysX does, which is approximate. `mesh.sample_mesh_sdf(data, point)`
reads a field's distance and gradient in the mesh's own coordinates.

**A mesh's edges (#380).** `mesh_def()` identifies a mesh's edges by
default (`identify_edges`), as PhysX's cooking computes a mesh's active
edges unless told not to: each edge learns whether its two triangles meet
flat, convex or concave, and contacts on a flat or concave inner edge are
taken on the faces. Without it each triangle is alone, Box3D's default
(`b3MeshDef` starts with it off), and its inner edges are convex edges: a
box gliding at 72 m/s 15 mm over a flat road mesh caught one with its
corner, a normal 51 degrees from up closing at 6.8 m/s, and left the road
at 2.3 m/s up. Edges pair by vertex index, so a mesh whose triangles carry
their own copies of a vertex wants `weld_vertices` with a small
`weld_tolerance` too (`tests/test_edge_cases.ae`).

**Seams between surfaces (#412).** A road laid as several static meshes,
a painted line as its own strip between two asphalt pieces say, leaves
each piece's border edges unflagged, and a box sliding across the line
was lifted off at 0.4 to 1.0 m/s, flush or a few millimetres lower. With
`enable_mesh_seams` (on by default) the world matches the border edges of
its static meshes and height fields: a border edge that runs along other
surfaces' border edges (within 1 cm of the line, covered end to end, the
other triangle on its far side) is flagged as an inner edge, flat when the
two faces are within 5 degrees, concave when the other face rises, as a
wall does. A convex seam, and a border with nothing beyond it, stay
borders. Contacts then treat the seam as they treat a flat or concave edge
inside one mesh. A border vertex whose border edges are all flat seams
lies inside the level area too: a road cut in rows has one every row, and
a contact on it from the mesh ahead is dropped as well. Matching runs on the first step after a static surface is
added, moved, removed or changed, about 4 ms for 75,000 triangles, and not
again while the static surfaces stay as they are.
`physics_world.enable_mesh_seams(world_id, flag)` turns it on or off on a
live world; kinematic and moving meshes are never matched.

A hull, capsule or rounded shape that presses on a vertex of a mesh, height field or
triangle source is met by the surface around that vertex, not by one triangle
alone (#498). Where a border runs straight on through a vertex, the normal
stays square to it, so a car's floor sliding along the edge of a lower verge
at 64 m/s passes it (it was thrown up at 14.8 m/s). A border or
ridge touched between two vertices is met square to it as well. At the surface's own
corner the normal leans past both borders as before.

A contact that does not touch yet holds a shape to the plane across the gap as
it is now. Before an edge lying across a fast body's way that plane leans back
at it like a wall. So where such a contact with a mesh, height field or
triangle source leans and would press within the step, the shape is taken along
its way past the triangle, and the contact is let go if the path clears it by
more than the plane says (#511): a car's floor 15 mm over the start of a strip
of road passes it (it was thrown up at 17.9 m/s). An edge that is in the way is
met as before.

**A compound's cylinders (#306).** `CompoundCylinderDef { cylinder,
material }` in the definition's `cylinders` and `cylinder_count`, the
cylinder given as a cylinder shape takes it (its caps' centres and its
radius, in the compound's frame). Box3D has no cylinder, so they come after
its kinds in the child order (capsules, hulls, meshes, spheres, then
cylinders) and Box3D's children keep their indices. A cylinder child is
the lone cylinder in every query and contact: a ray, a shape cast, an
overlap and the mover's planes give what the lone cylinder gives at the
same place, to the bit, with the child's index and material; a box dropped
on a compound's lying log runs the course it runs on a lone cylinder, to
the bit; a torn wheel on a compound's disc gains 0.005 m/s at most and
rises at 0.14 m/s at most; a 5 cm ball at 300 m/s stops on a 2 cm disc
(`tests/test_compound_cylinder.ae`). A compound's bytes carry its
cylinders, and a block whose cylinder has no length or radius, is off the
numbers or has its material past the table is refused.

**A compound's ellipsoids (#347).** `CompoundEllipsoidDef { ellipsoid,
material }` in the definition's `ellipsoids` and `ellipsoid_count`, the
ellipsoid's centre in the compound's frame and its radii along the
compound's axes. They come last in the child order, after the cylinders.
An ellipsoid child is the lone ellipsoid in every query and contact: rays,
a cast ball, overlaps and the mover's planes give what the lone one gives,
to the bit, with the child's index and material; a box and a puck dropped
on a compound's mound run the course they run on a lone one, to the bit;
a 5 cm ball at 300 m/s stops on a flat one 4 cm thick
(`tests/test_compound_ellipsoid.ae`). A compound's bytes carry them, and a
block whose ellipsoid is flat or off the numbers, or whose material is past
the table, is refused.

**A compound's cones and rounded boxes (#353).** `CompoundConeDef { cone,
material, rounding }` in the definition's `cones` and `cone_count` (the
cone as a cone shape takes it: its base's centre, its apex and its base's
radius in the compound's frame) and `CompoundRoundedBoxDef { box,
material, rounding }` in `boxes` and `box_count` (a `RoundedBox`: its
centre and rotation in the compound's frame and its outer half extents),
each with its rounding, 0 for sharp. They come last in the child order,
the cones after the ellipsoids, then the boxes: a track's traffic cones,
crates and barrier blocks baked into one static shape. A cone or box child
is the lone shape in every query and contact: rays, a cast ball, overlaps
and the mover's planes give what the lone one gives, to the bit, with the
child's index and material; a box set on a compound's crate or upturned
cone runs the course it runs on the lone one, to the bit, and dropped on
it, within 2e-15 m (a compound's child pair begins when the other shape's
fat box meets the child's own box, a step after a lone static shape's
would, so GJK starts from a different warm start); a 5 cm ball at 300 m/s
stops on a rounded slab 4 cm thick (`tests/test_compound_cone_box.ae`). A
compound's bytes carry them, and a block whose cone or box is flat, rounded
past its core, off the numbers or not a unit rotation, or whose material
is past the table, is refused.

**Cylinders (#305).** A cylinder rolls as a wheel rolls. Its contacts are
PhysX 5.13's convex core (`aephysics.convex_core`, from PhysX's
`GuConvexSupport.h` and `GuRefGjkEpa.h`): the shape is a support function,
GJK and EPA find its closest points and depth against the other shape, and
the two shapes' faces meeting along that axis are clipped into a patch of
up to four points. Its side has no face, so lying on the ground it touches
along the line under its axle, two points with the normal through the
axle, and stood on a cap it touches with the cap. A 16-sided hull of the
same size strikes the ground with its corners instead. A torn wheel
(radius 0.33 m, 148 rad/s, 55 m/s) dropped onto a mesh, measured over the
0.1 s after it lands (`tests/test_cylinder.ae`):

| ground | cylinder: rises at | 16-sided hull: rises at |
|---|---|---|
| box | 0.10 m/s | 0 m/s |
| mesh | 0 m/s | 11.4 m/s |
| height field | 0 m/s | 10.0 m/s |
| any, tumbling | 0.58 m/s at most | 4.84 m/s |

Two straight sides not parallel, either of them round across its line
(a cylinder's or a cone's side on a cylinder's, a log across a log),
touch as two crossing cylinders, each about its line of centres (#449).
PhysX keeps two points only for lines parallel within 1e-5 and otherwise
EPA's one point, which while they overlap is always an end of the side:
a cone lying along a drum of radius 40 m, its side a few degrees off the
drum's axis, was held at its apex or its rim in turn and sank 2 cm. Now
the patch is the straighter side's ends, and its point nearest the other
side's line of centres when that is 0.1 mm deeper than both, each at its
own distance less both radii, on the normal where the two lines pass
closest. A wheel lying 5 degrees off a drum's axis rests level on two
points at its radius; across a log it rests at the sum of the radii; and
a point past the round side's end is left out, so a wheel hanging past a
drum's end tips off it.

It is a solid cylinder for its mass (m = ρπr²L, I = mr²/2 about its axis
and m(3r² + L²)/12 across), its bounds are exact, rays and shape casts
meet the exact cylinder (the cast by conservative advancement on the
convex core's GJK), and it overlaps, senses and blocks the character mover
as itself. Only the continuous collision sweeps a 16-sided prism around
it, which stops no later than the cylinder would; the contacts that follow
are the cylinder's. A resting cylinder skips EPA (#307): GJK on the
cylinder rounded inside itself and the separation along its axis bound
the distance from both sides, and when they meet (a side or a cap on a
face) that is EPA's answer at 1.8 times a 16-sided hull's cost, 2.4
before; a tilted rim on an edge still takes EPA. A box's face is PhysX's
box face (#331): from the axis's largest component, not a search of its
corners, the same patch at less than half the cost. Its rolling resistance takes its radius. A cylinder of
no length or no radius is refused; unlike a capsule, a short one is not
made a sphere. `shape_get_capsule` reads its centres and radius back, and
`shape_set_cylinder` changes them.

**Rounded cylinders (#341).** PhysX 5.13 gives its cylinder core a margin;
`create_rounded_cylinder_shape(body, &def, cylinder, rounding)` is that
shape: the cylinder's outline kept, its two rims rounded by `rounding`
(a torus around a smaller cylinder). It is a sharper core, height and
radius each less by the rounding, with the rounding added in every query
and contact, so it costs what a cylinder costs. A rounded rim rides over a
lip a sharp one stops on: a puck of radius 0.3 m and length 0.2 m sliding
on its cap at 3 m/s into a 1.5 cm step stops at x = 0.29 m when sharp and
reaches x = 3.17 m on top of the step when rounded by 5 cm. Its mass is the
rounded solid's (Steiner's volume: 54.60 kg at density 1000 against the
sharp cylinder's 56.55), its moments the solid's sliced along its axis.
Rays meet the rim on its torus, 7 mm past the sharp corner along the
diagonal. A rounded ray is exact (#355): the caps' planes and the side in
closed form, and only when neither takes the ray (their planes and
cylinder bound the solid, so a hit on them is the first) each rim's
torus, its quartic solved on its monotone pieces, so a ray grazing a rim
a micrometre inside its outline hits its tube and a micrometre outside
misses, within 5e-16 m of marching the solid, at 94 ns a ray against
PhysX's GJK ray cast's 545 (`bench/rounded_rays.ae`). The continuous sweep takes its sharp outline, which
holds it, so a fast one stops no later than it would and a rolling one
costs what a sharp one does. A rounding must be at least zero and less than half the
cylinder's length and less than its radius; zero is the sharp cylinder.
A compound takes one through `CompoundCylinderDef.rounding`, and its
contacts keep it: a ball dropped on a compound's rounded rim rolls off it
on the lone cylinder's course, to the bit.
`shape_set_rounded_cylinder` changes it and `shape_get_cylinder_rounding`
reads it back (`tests/test_rounded_cylinder.ae`).

**Ellipsoids (#342).** `create_ellipsoid_shape(body, &def, e)` takes
`ellipsoid.ellipsoid(center, radii)`: a solid ellipsoid with its radii
along the body's x, y and z (a turned one is a body turned). It is PhysX
5.13's ellipsoid convex core: a support function with no face, so it
touches at one point with the normal of its surface there, where a hull
made of its points touches on facets and tips from face to face. Its mass
is the solid's (m = ρ4/3πabc, I = m(b² + c²)/5 and its turns), its bounds
are exact under any rotation, its area is the surface's (within a part in
10⁸ of the spheroids' closed forms, by a fixed integral with no libm), and
rays, shape casts, overlaps and the mover's planes meet the exact surface.

A resting ellipsoid skips EPA. The ball of radius least²/most fits inside
it at every point of its surface (Blaschke's rolling theorem), so along an
axis n the ball tangent at the ellipsoid's support bounds the distance to
the other shape from above (GJK of the ball's centre against it), and the
supports' separation along n bounds it from below; when the two meet within
GJK's tolerance that is the distance and n its axis. It is not only
cheaper: under plain GJK and EPA a box resting on an ellipsoid pad sinks
2.8 cm into it. Two ellipsoids use both balls. A contact deeper than the
ball falls back to GJK and EPA.

Its contact is predicted through the sub-steps from the centre of the ball
that fits its surface where it touches, as a wheel's is from its axle. At
rest that ball's radius is the curvature's geometric mean, abc / |Rn|².
While it rolls it is the normal curvature's along the way its point moves,
1 / (|Rn| tᵀR⁻²t) for the tangent t the bodies' spin across the normal
gives (Euler's), and its lever turns with the body about that centre
(#346). At an egg's end that centre holds still to first order (an
ellipse's evolute has a cusp there), so a rocking egg swings as a ball
rocker does: 0.052 rad after 10 s at 60 Hz from 0.052, where it reached
0.16. An egg rolling on its side rides 0.07 mm off the ground, as it rests,
where the mean's radius (0.3 for the side's 0.2) held it 0.44 mm up. The continuous sweep takes a
42-cornered polytope around it (an icosphere's corners and edge middles
scaled by the radii and pushed out by the icosphere's inradius, at most 7%
past it), so a fast one stops no later than it would: thrown at a 2 cm
wall at 120 m/s an egg stops where it touches. A compound takes them as
children (#347, above). `shape_get_ellipsoid` reads it back and
`shape_set_ellipsoid` changes it (`tests/test_ellipsoid.ae`).

A contact with a curved side (a cylinder, cone, ellipsoid or rounded box,
a sphere or capsule with `enable_round_contacts`, or a compound's such
child) is recycled by rolling its points (#346); off, a sphere's and a
capsule's keep Box3D's recycling, so that Box3D's scenes keep Box3D's
results. Recycling, the reference's persistent-manifold shortcut,
keeps a manifold's points as material points and moves only their
separations: exact for a hull's corners and faces, but the true point of a
ball or a wheel runs over its surface as it turns. A kept point lifts off
the ground as the body rolls, and its stale lever pumped a rocking body
(Box3D does the same). Here a curved side's point goes back over its
surface by its principal radii of curvature times the turn about each: a
ball's radius every way, a capsule's, cylinder's or cone's across its axis
only (a cone's growing from 0 at the apex to r / cos at the rim), an
ellipsoid's from its shape operator, a rounded box's rounding on its edges
and corners and nothing on its faces. A flat side meets it at the same
point. The rolled points are the narrow phase's: a rocker (two balls, round
contacts on) tipped 3 degrees swings at its curvature's period (0.8165 s against 0.815), and a cone
rolling round its apex keeps its base level within 0.01 mm (1.1 mm
before).

The solver turns a side's lever with its body through the sub-steps
where that side's core is a point of the body: a ball's centre, a
capsule's segment, a cylinder's axis under its side. Round contacts
(#305) already predict the separation from that core, which turns with
the body; the lever the normal row pushes at was held where the step
began, a sub-step behind, and it pumped the rocker to 0.19 rad in 10 s at
60 Hz (0.40 with stale points). Turned, the rocker never swings past its
start: 0.048 rad after 10 s at 60 Hz and 0.051 at 480 Hz, from 0.052, and
a wheel's or a capsule's rocker the same. A cone's side and a face keep their levers: their core is one length
for a line or a patch, not a point of the body, and turned with the body
it pumped a rolling cone (106% of its energy after 10 s). An ellipsoid's
turns about its curvature's centre along the way it rolls (#346, above),
and an egg tipped 3 degrees never swings past its start
(`tests/test_rolling_contact.ae`).

**Cones (#350).** `create_cone_shape(body, &def, c, rounding)` takes a
capsule whose first centre is the base's centre, its second the apex and
its radius the base's, and a rounding (0 for a sharp cone). It is PhysX
5.13's cone convex core: a support function whose contact face is its
base (a disc, four points on its rim) or a line from the apex to the rim
along its side, so lying on its side it touches along that line with the
normal across it and rolls round its apex in a circle, where a hull cone's
16-sided base bumps from edge to edge and stops. A rounded cone is the
largest cone with every edge rounded by `rounding` inside the given one:
its base and side are the given cone's, its rim and apex rounded. Its
core is the same cone smaller, the base up by the rounding and the apex
down by the rounding over the sine of the half angle. A rounding must be
at least zero and less than the largest ball inside the cone,
rh / (r + slant).

Its mass is the solid's: m = ρπr²h/3, its centre a quarter of the way up,
I = 3/10 mr² about its axis and m(3/20 r² + 3/80 h²) across; a rounded
cone's by the profile's discs, within a part in 10⁶ of slicing it. Its
bounds are exact under any rotation (the base's disc and the apex), its
area and its shadow are the closed forms (a rounded cone's the core's
grown by the rounding, Steiner's sum), rays meet the exact surface (a
rounded one's base, band, rim torus and apex ball, as the rounded
cylinder's), and shape casts, overlaps and the mover's planes run GJK on
the core.

Its contact is predicted through the sub-steps from the points moved back
along the normal by the surface's radius of curvature where they touch:
on the base and at the apex none, on the rim the rim's (as a cylinder's),
and along the side the side's at the points' centre, the distance along
the normal to the axis, from none at the apex to r / cos at the rim. With
the side's points left on the surface a rolling cone gained a third of its
energy in 10 s; with them moved back it loses 11% in 10 s, as PhysX's cone
loses 12 to 17% (bench/cone.ae, [results](../bench/RESULTS.md#cone-2026-12-14-350)).
The continuous sweep takes a 16-sided pyramid around the sharp outline
(the corners on a circle of r / cos(π/16), so its sides touch the rim), so
a fast one stops no later than it would: thrown base first at a 2 cm wall
at 120 m/s it stops where it touches. `shape_get_capsule` and
`shape_get_cone_rounding` read it back and `shape_set_cone` changes it
(`tests/test_cone.ae`).

**Rounded boxes (#351).** `create_rounded_box_shape(body, &def, b,
rounding)` takes a `RoundedBox` (its centre, its rotation and its outer
half extents in the body's frame) and a rounding, 0 for a sharp box. It
is PhysX 5.13's box convex core with the rounding for its margin: the
core is the box less the rounding, so the faces are the given box's and
flat, the edges quarter cylinders and the corners ball octants of the
rounding's radius. A face on the ground touches at the core face's four
corners, so it rests and stacks as a box; an edge or a corner touches at
one point with the surface's normal there, so a box slid at a 3 mm step
rides up onto it where a sharp box stops dead against it, and a box
resting on a ball touches it at one point. A rounding must be at least
zero and leave a core along every axis (less than the least half
extent). A rounding of 0 is a sharp box on the same core and contacts.

Its mass is the solid's in closed form: the volume 8abc + 8r(ab + bc +
ca) + 2πr²(a + b + c) + 4/3 πr³ of the core's half extents a, b, c and
the rounding r, the moments from its slabs', edges' and corners' second
moments, within 3 parts in 10⁶ of slicing it into rows (the slicing's own
error). Its bounds are exact under any rotation, its area is the core's
faces, edges and corners (the rate the volume grows with the rounding),
its shadow the core's zonogon grown by the rounding (Steiner's sum), and
a ray meets the exact surface: the faces' slabs, the edges' cylinders and
the corners' balls in closed form, the first hit of any of them, so a
grazing ray is as exact as any other (within 3e-15 m of marching the
solid). Shape casts, overlaps and the mover's planes run GJK on the core.
The continuous sweep takes the sharp outer box, which holds the rounded
one, so a fast box stops no later than it would: thrown at a 2 cm wall at
120 m/s it stops where it touches. `shape_get_rounded_box` and
`shape_get_box_rounding` read it back and `shape_set_rounded_box` changes
it (`tests/test_rounded_box.ae`).

**Custom convex shapes (#445).** A shape the engine knows only by a
support function, as PhysX 5.13's `PxCustomGeometry` with
`PxCustomGeometryExt::BaseConvexCallbacks`: the host registers a function
under a type id (0 to 255), `custom_core.register_custom_type(type_id,
support)`, where `support(dir, params) -> Vec3` gives the farthest point of
the solid along `dir` (any length) in the shape's frame from the bytes of
its parameters. `custom_core.create_custom_data(type_id, params, size)`
copies the parameters into a block and makes, once, from the support:

- the bounds, exact (the support along the six axes, and under any
  rotation the support along the world's axes);
- the mass at unit density, from the surface the support draws over a
  grid of 48 by 48 directions on each of a cube's faces, two triangles a
  cell, extrapolated from that grid and the one half as fine: a polytope's
  exact (a box's to the bit of its hull's), a smooth shape's within a few
  parts in 10⁶ (a ball's 1.5e-6 of 4/3πr³, a cylinder's 1e-6 of the
  built-in's), and the area likewise (a cell folded back over a flat face
  counts against the area it covers twice);
- a hull of at most 42 of those points, inside the solid, and how far
  the solid reaches past any of its faces (a ball's 9% of its radius, a
  box's nothing);
- which of the hull's faces lie on the solid: the support along a face's
  normal no farther than its plane. Those are the shape's flat faces.

`create_custom_shape(body, &def, data)` makes the shape. Its contacts are
the convex core's on the support, as the cylinder's are: GJK and EPA find
the closest points or the depth, and the two shapes' contact faces
clipped along the normal make the patch. A custom shape's faces are its
hull's flat faces, so a custom box rests and stacks on four points as a
box does, and a custom cylinder stands on four points of its cap. Off its
flat faces the support itself tells what lies around the point where a
normal meets it (`custom_core.local_surface`): the support along the
normal tilted a little either way, at two tilts, parts a smooth surface's
radius-of-curvature tensor from a jump, and a jump is a ruled line, a
cylinder's or a cone's side, whose two ends make the face, as the
built-in cylinder's side does (within about 8 degrees of square). The
radii give the solver its lever about the centre of curvature as the
shape rolls, along the way it rolls (#346), and roll a recycled contact's
point over the surface: a custom wheel rolled at 5 m/s rides the ground
as deep as the built-in cylinder to the last printed digit, and stays up
on its rim. PhysX gives its custom geometry one point a step and, for its
cylinder and cone, swaps in a box or a capsule on a cap or the side
(`useSubstituteGeometry`); here the faces, lines and radii come from the
support, with nothing per shape. Against a box (a hull box or a box
core), a sphere, a capsule or a cylinder the distance is proven without
GJK or EPA where it can be (#448): the support point into the other along
the other's normal is a point of the shape, so its exact signed distance
to the other bounds the pair's from above, and the supports' separation
along that normal bounds it from below. A side, a rim or a cap resting on
a face meets both in one turn. A flat face rests on four corners made
once with the block: its widest pair and the corner adding the most area
on either side. A custom wheel resting 0.05 mm into a box then takes 0.59
us a contact where GJK and EPA took 1.86, on its cap 0.91 where it took
2.95, and stands on its cap as level as the built-in cylinder. Rays, shape casts, overlaps, the closest
point and the mover's planes run GJK on the support (a ray to a
millionth of the shape's size: 0.9 µm on a ball of 25 cm against its
closed form). The continuous sweep takes the hull grown by its gap, which
holds the solid, so a fast one stops no later than it would: thrown at a
2 cm wall at 120 m/s a custom box stops where it touches, and a custom
ball as deep as a built-in sphere (#446). A custom shape is a convex
shape everywhere else: against every kind, on meshes and height fields,
in sensors and queries. It cannot be a compound's child.

The support is called from the step's workers at once: it must read its
parameters and nothing that changes. The block holds no pointer, so a
snapshot or a recording keeps its bytes and finds the function again by
its type id: register every type before loading one, or the load is
refused. The block is the host's, as a mesh is: destroy it
(`custom_core.destroy_custom_data`) after the shapes. `shape_get_custom`
reads it back and `shape_set_custom` changes it
(`tests/test_custom_convex.ae`, bench/custom_convex.ae).

**Triangle sources (#445).** A static surface whose triangles the
program gives when the engine asks: voxel ground, procedural terrain, a
world streamed in tiles, anything too large or too changeable to hold as
a mesh. PhysX 5.13 brings such shapes through `PxCustomGeometry`'s
callbacks, which leave every contact, ray, overlap and sweep to the
program. Here the program gives triangles, and the engine treats them as
a height field's (itself a triangle source over a grid): the mesh
contacts with each triangle's warm start and the ghost-edge rules, rays,
shape casts, overlaps, the mover's planes and continuous sweeps. The
program registers two functions under a type id (0 to 255),
`triangle_source.register_triangle_source_type(type_id, query, triangle)`:

- `query(bounds, params, out, capacity) -> int` writes the indices of
  every triangle that may touch `bounds` (a box in the shape's frame) to
  `out` (an `int[]` of `capacity`) and returns how many there are in all.
  When that is more than the capacity, the engine asks again with room for
  all of them. Order and repeats do not matter: the engine sorts the
  indices and drops repeats. An index is the program's own stable id for
  a triangle, such as a voxel cell's face times two plus a half. A
  contact keeps each triangle's warm start by its index from step to step.
  Send only triangles near the box: each index sent is a `triangle` call.
- `triangle(index, params, out) -> bool` writes that triangle to `out` (a
  `*SourceTriangle`). It gives the corners in the shape's frame, wound
  counter-clockwise seen from the front, and three vertex ids, equal
  where two triangles share a corner, so a contact on a shared edge is
  made once. It gives the edge flags and a material index. It returns
  false for an index with no triangle.

The edge flags are the mesh's. Edge 1 runs from v1 to v2, edge 2 from v2
to v3, and edge 3 from v3 to v1. `0x01 << (edge - 1)` marks an edge whose
neighbour does not fold behind it, `0x10 << (edge - 1)` one whose
neighbour does not fold in front, and both mark a flat edge.
`triangle_source.source_edge_flags(t, edge, far_corner)` works them out
from the far corner of the triangle across the edge. With the flags, a
box slides across a voxel ground's cells as on one plane: it rose 0.03 mm
and turned 0.002 rad/s at most. Without them every edge is a ridge, and
the same slide rose 0.27 m and spun at 6 rad/s.

`triangle_source.create_triangle_source_data(type_id, bounds, params,
size)` copies the parameters and the box every triangle lies in (the
shape's bounds for the broad phase) into a block, and
`create_triangle_source_shape(body, &def, data)` makes the shape, on a
static body or a kinematic one. A kinematic body carries the source as it
carries a mesh, with the contacts kept in the source's own frame (#407):
a source on a sliding, turning kinematic body steps bit for bit as a
mesh does there. A dynamic body is refused, as a source has no mass, and
`body_set_type` will not make its body dynamic. `def.materials` maps the triangles'
material indices, clamped to the count, as a mesh's do. Both functions
are called from the step's workers at once, so they must read their
parameters and what does not change while the world steps. Snapshots and
recordings keep the parameters' bytes and find the functions again by
the type id: register every type before loading one, or the load is
refused. The block is the program's: destroy it
(`triangle_source.destroy_triangle_source_data`) after the shapes. A
source takes no part in the seams between static surfaces, because a
seam is found from a surface's whole set of triangles and a source does
not list them.

What it costs: a source that hands back a mesh's own triangles steps bit
for bit as the mesh does. On a voxel ground of 11,228 triangles, 256
bodies cost the same per step on the mesh and on the source, within the
noise: 0.36 to 0.39 ms at rest, 1.1 ms thrown across the cells. The mesh
takes 486,912 bytes and the source's block 128
(`tests/test_triangle_source.ae`, bench/triangle_source.ae).

A round surface's contact points are predicted through the sub-steps from
the shape's core (its axle), which turns with the body, not from the
points, which on a spinning wheel turn up off the ground: at 148 rad/s a
wheel turns 0.6 rad a sub-step, and predicted from its points it sank
6 cm into the ground before the next step found it. Spheres and capsules
have the same choice behind `enable_round_contacts`, off by default so
Box3D's scenes keep Box3D's results; see [Where aephysics goes past
Box3D](#where-aephysics-goes-past-box3d).

Who owns the geometry: a hull shape holds the world's own copy (equal hulls
share one), so the caller may destroy its hull once the shape is made. A
mesh, height field or compound stays the caller's, and must outlive every
shape made from it; destroy it after the world. A hull shape can also be
made moved and scaled: `create_transformed_hull_shape(body, &def, hull,
transform, scale)`. A mesh shape takes a scale, which may mirror.

The shape definition's fields: `density` (kg/m³, default 1000),
`base_material` (or `materials` and `material_count` for a mesh's
per-triangle materials), `filter`, `is_sensor`, the event switches
`enable_contact_events`, `enable_hit_events`, `enable_sensor_events` and
`enable_pre_solve_events` (all off by default), `enable_contact_modification`
(off; see [Contact modification](#contact-modification)), `enable_custom_filtering`,
`update_body_mass`, `rest_offset`, `name` and `user_data`.

**A mesh's rest offset (#254).** A body rests `rest_offset` above a mesh
or height field: its contacts take it off every separation, so the solver
holds the body that far out. The default is Box3D's 5 mm
(`B3_MESH_REST_OFFSET`). PhysX sets it per shape
(`PxShape::setRestOffset`), and so does aephysics: any value from 0 to
below the speculative distance (0.02), at creation or with
`shape_set_rest_offset(shape, value)`. A unit box rests at 0.50493 on a
grid mesh by default, 0.50193 at 2 mm and 0.49993 at 0, the height a
hull floor gives. Other shapes ignore it.

What the 5 mm buys was measured with 64 boxes dropped turning and
spinning on a grid mesh, the deepest any went below the triangles: small
fast ones go less deep with it (0.1 m boxes at 30 m/s: 4 mm at 5 mm,
9.5 mm at 2 mm, 11.4 mm at 0), large slow ones about as deep (0.5 m boxes
at 3 m/s: 4.9, 4.6 and 5.4 cm). All settle and sleep alike. A game that
wants a body flush on a track or a floor mesh can set 0 and accept the
deeper impacts.

A sensor shape (`is_sensor`) detects overlaps without colliding. It reports
only when it has `enable_sensor_events`, and then only the shapes that have
it too.

After creation, a shape's density, filter, friction, restitution,
material and rest offset can change (`shape_set_density`, `shape_set_filter`, `shape_set_rest_offset`,
`shape_set_friction`, `shape_set_restitution`,
`shape_set_surface_material`), and so can its geometry
(`shape_set_sphere`, `shape_set_capsule`, `shape_set_cylinder`,
`shape_set_hull`, `shape_set_mesh`). `destroy_shape(shape, update_body_mass)` removes one.

A height field changes in place, for craters, ruts and digging:

```aether
// 17 x 17 grid points from grid line (100, 40), their heights row by row;
// null for the materials keeps them (HEIGHT_FIELD_HOLE makes a hole).
dynamics.shape_change_height_field(ground, 100, 40, 17, 17, heights, null)
```

The shape holds its own copy from its first change on, so the block it was
made from, and the shapes and worlds that share it, stay as they are. A
change costs what its rectangle does (0.015 ms here, on a field of any
size), the first also a copy of the field. The contacts over it meet the new
ground on the next step and what sleeps on it wakes; nothing else on the
field is touched. The heights are held to the range the field was made with.
A vehicle asleep on its springs has no contact with the ground: wake it
with `body_set_awake`.

A triangle mesh's vertices move the same way, for a bent barrier, a dented
wall or ground that gives way:

```aether
// `count` vertices by index (int[]) and their new places (Vec3[]), before
// the shape's scale, in the mesh's frame. The triangles stay as they are.
mesh_data = dynamics.shape_get_mesh_data(barrier)    // mesh.mesh_vertices(mesh_data)
dynamics.shape_move_mesh_vertices(barrier, indices, places, count)
```

The shape holds its own copy here too, and `shape_get_mesh_data` gives it: do
not keep it past the shape. A move costs what the triangles on its vertices
do (0.03 ms for 81 vertices, on a mesh of 2,048 triangles or half a million),
the first also a copy of the mesh. The edges are flagged anew, so bodies
slide over the changed ground without bumps. The tree's boxes are refitted
and not built again: vertices carried far across the mesh make queries
slower, until `shape_set_mesh` with a new one. The mesh of a compound's
child, and one with a distance field, cannot be changed. If the shape gives
its body mass, call `body_apply_mass_from_shapes` after.

### Convex decomposition

A closed triangle mesh can move (see [Shapes](#shapes)), but it touches
only convex shapes and pays a contact for each triangle near them. A
render mesh that is not convex (a chair, a ring, a car's bodywork) is
usually better given as a few convex hulls, made once at load time by
`aephysics.decompose`, the V-HACD 2 that PhysX ships in Blast's authoring
tools:

```aether
d = decompose.def()                 // at most 8 hulls from 200,000 voxels; V-HACD's other settings
d.max_hulls = 8
parts = decompose.mesh(vertices, vertex_count, indices, triangle_count, &d)
i = 0
while i < parts.hull_count {
    dynamics.create_hull_shape(body, &shape_def, decompose.decomposition_hull(&parts, i))
    i = i + 1
}
decompose.destroy_decomposition(&parts)   // the world kept its own copies
```

The mesh is voxelised, its voxels split by axis-aligned planes where the
parts are most concave, the parts' hulls merged down to `max_hulls`, and
each hull's vertices moved onto the mesh. The triangles are wound
counter-clockwise; a mesh need not be closed (an open shell's voxels are
its skin). For static geometry, `decomposition_compound(&parts, material)`
bakes the hulls into one compound. The same mesh gives the same hulls, bit
for bit, on every platform, so recordings and snapshots that store them
replay.

What to set:
- `max_hulls`: more hulls hug the mesh closer and cost more contacts.
- `resolution`: the voxels. A part is split only while it is more concave
  than its surface voxels' volume, so at too few voxels a mild concavity
  stays whole. The default is 200,000, which splits an L that V-HACD's
  own 100,000 leaves whole; Blast asks for 1,000,000 (about 5 times the
  time, closer hulls).
- `concavity`: a part this concave or less (over the whole mesh's hull
  volume) is not split.
- `max_vertices`: a hull's vertex cap (64, and at most what a hull shape
  holds).
- `project_vertices`: off leaves the hulls on the voxels' corners, half a
  voxel out of the mesh.

A torus of 1,024 triangles takes 0.23 s at 200,000 voxels (the reference
1.29 s); a race car's sidepod cover of 18,000 triangles 0.40 s (2.7 s).
The numbers against the reference are in
[bench/RESULTS.md](../bench/RESULTS.md#convex-decomposition-2026-12-15-391).

A point cloud's hull can also be measured without packing it into a shape:
`hull.point_hull` gives its vertices and volume past what a hull shape
holds (a fracture's pieces, a decomposition of your own). A loop that
builds many keeps one workspace, whose memory grows to its largest hull
and is then reused, so the builds past it allocate nothing; a
decomposition keeps one for its thousands of hulls:

```aether
w = hull.create_hull_workspace()
i = 0
while i < piece_count {
    r = hull.point_hull_in(&w, pieces[i].points, pieces[i].count, 64, out)   // out holds 64
    // r.vertex_count vertices in out, r.volume
    i = i + 1
}
hull.destroy_hull_workspace(&w)
```

### A body with its mass set by hand

With `update_body_mass` on (the default), creating or destroying a shape
masses the body from its shapes again, as Box3D does, and drops what
`body_set_mass_data` had set. A car whose 505 kg were set by hand weighs
its colliders' few kilograms after one more shape. To add a part to such a
body, create its shape with `update_body_mass = false` and fold its mass in
with `shape.mass_data_combine`. To take it off again, use
`shape.mass_data_remove`:

```aether
sdef.update_body_mass = false
part = dynamics.create_hull_shape(chassis, &sdef, bumper_hull)
part_mass = dynamics.shape_compute_mass_data(part)
dynamics.body_set_mass_data(chassis, shape.mass_data_combine(dynamics.body_get_mass_data(chassis), part_mass))
// The bumper breaks off:
dynamics.body_set_mass_data(chassis, shape.mass_data_remove(dynamics.body_get_mass_data(chassis), part_mass))
dynamics.destroy_shape(part, false)
```

The masses add, the centre is their mass-weighted mean, and each inertia
moves to the new centre by the parallel axis theorem. These are the same
sums the dynamics does over a body's shapes, so the result matches massing
the body from its shapes, and removing a part gives back what was set
before it. A massless part changes nothing. Removing all of the mass, or
more, leaves none, at the old centre. Jolt handles an overridden mass the
same way: the program composes the mass properties itself.

### Parts that come off

A bumper that breaks off, a wall that cracks: `body_take_shapes` hands shapes from one body
to another as they are. Destroying them and making them again costs a hull, a place in the
broad phase and new contacts for each; this keeps all three, and each shape's id, settings
and user data.

```aether
def = dynamics.default_body_def()
def.kind = dynamics.BODY_DYNAMIC
t = dynamics.body_get_transform(car)
def.position = t.p              // exactly the car's own transform
def.rotation = t.q
part = dynamics.create_body(world, &def)
dynamics.aggregate_add_body(world, aggregate, part)   // if the car is in one
dynamics.body_take_shapes(part, shapes, count, true)
// It goes on as fast as the car did there:
dynamics.body_set_linear_velocity(part, dynamics.body_get_world_point_velocity(car, dynamics.body_get_world_center(part)))
dynamics.body_set_angular_velocity(part, dynamics.body_get_angular_velocity(car))
```

- The shapes stay where they are in the world and keep their contacts with other bodies, with
  the impulses in them. No end and no begin event is sent for those.
- Give the new body the old one's transform to the bit, as above. In another frame it works
  too, but each hull is baked again, and a mesh, a custom shape or a triangle source is
  refused.
- With `true` at the end both bodies' masses are worked out from their shapes, once each. Pass
  `false` if you set masses yourself (`shape.mass_data_remove`, above).
- The part and the car may touch from the next step on. To keep them apart, join them with a
  joint that does not let them collide, or leave the part in the car's aggregate, if that has
  no `self_collision`, and take it out once it is clear of the car. That is also the fastest:
  the aggregate does not have to be sorted anew in the step of the crash.
- It returns false and changes nothing if any of it cannot be done: a shape that is on that
  body already or comes twice, a static body on either side, a world in the middle of a step.

36 cars that lose 1,440 parts in one step, on 8 workers: 5.6 ms for that step with the parts
made again, 1.1 with them taken over ([times](../bench/RESULTS.md#parts-that-come-off-2026-12-30-587)).

## Materials and filtering

A `SurfaceMaterial` has `friction` (default 0.6), `restitution` (0),
`rolling_resistance` (spheres, capsules and cylinders), `tangent_velocity` (a
conveyor's surface speed in the shape's frame), `user_material_id` (passed
through to events and query results) and `custom_color` for drawing. Two
touching materials mix through the world's friction and restitution
callbacks, by default the geometric mean of the frictions and the larger
restitution.

A material can also be compliant: rubber, foam, mud, a trampoline.
`contact_hertz` is its contact spring's frequency and
`contact_damping_ratio` the spring's damping, in place of the world's
`contact_hertz` and `contact_damping_ratio`. 0 hertz, the default, is the
world's rigid contact; a ratio of 0 with a frequency set takes the world's
ratio. Of two touching materials the softer spring wins, the one of lower
frequency, with its ratio. The spring is the whole contact's on the
bodies' mass, whatever its points (#321): a body rests sunk into a
compliant surface by g / (2 pi f)^2, 10 mm at 5 Hz and 63 mm at 2 Hz, a
cube or a long box alike. A spring of k N/m on a body of m kg is
f = sqrt(k / m) / (2 pi). A compliant contact does nothing until it
touches: a body comes in with its speed and the spring takes it from
the surface. A 600 kg box at 10 m/s into a wall of 2.43 Hz (140 kN/m)
and ratio 0.7 goes 0.28 m deep at 20 g, where the spring-damper gives
0.30 m and 21.8 g; a rigid wall stops it at its face at 61 g. A lightly damped spring
throws a dropped body back up (ratio 0.05: 2.7 m/s back from a 4.47 m/s
landing), a heavily damped one (ratio 2) absorbs it. The frequency is
capped at an eighth of the sub-step rate, as the world's.

```aether
floor = dynamics.default_shape_def()
floor.base_material.contact_hertz = 5.0          // a soft mat
floor.base_material.contact_damping_ratio = 0.5
```

Change one at run time with `dynamics.shape_set_surface_material`, or one of
a mesh's with `shape_set_mesh_material`; the shape's contacts take the whole
new material on the next step, under a body at rest too. No setter wakes a
body: under one asleep, call `body_set_awake` (a belt switched on under a
sleeping crate carries it once it is awake). A set walks the contacts of the
shape's body, so set a track's materials when they change, not every step.

A compliant contact is a spring the way a joint's is: soft in every solver
pass, so its velocity is kept and it can rebound, and its push is the
spring's, not held to the world's `contact_speed`. A rigid contact is soft
only while it pushes apart and then is solved rigid, as Box3D's, which is
why a stiff world's contacts never bounce without restitution. This is
PhysX's compliant contact (a material's stiffness and damping), in Box3D's
frequency and ratio. A mesh's per-triangle materials mix the same way, the
softest wins.

A material can give a contact of one point torsional friction (#357):
`torsional_patch_radius` and `min_torsional_patch_radius`, PhysX's shape
settings of the same names. Box3D holds a contact's twist about its normal
to the friction times each point's normal impulse times its arm about the
friction centre. A lone point has no arm, so a ball, a capsule on its end
or a cone on its apex spins in place for ever. With these set, a lone
point's arm is the radius its contact patch spreads over:
max(min radius, sqrt(depth x radius)), with depth how far it presses in at
the step's start (a Hertz contact's patch). A contact takes the larger of
its two materials' each, and on a mesh the largest of the touched
triangles'. A ball of radius 0.1 m spun at 20 rad/s with a minimum of
1 cm slows at mu g r / (2/5 R^2) = 15 rad/s^2, as the closed form says,
and stops without turning back. 0 and 0, the default, is Box3D's twist,
bit for bit (`tests/test_torsional_friction.ae`).

A material can tell sticking from sliding (#360): `static_friction` beside
`friction`, PhysX's two coefficients. `friction` is then the sliding one.
While the friction a contact asks stays within static friction times its
normal impulse, the contact sticks. Past it, the contact is sliding only
once its slip is more than the static friction could stop within the
sub-step (#361). Until then the friction is held at static friction times
the normal impulse; once sliding, at min(friction x normal impulse, what
it asks), as PhysX's solver does. The slip that counts as sliding scales
with the sub-step, so the rule tends to Coulomb's, where any slip is
sliding. A static coefficient below the friction holds to the friction. A
contact mixes the static coefficients with the world's friction callback,
as it mixes the friction, a material without one counting its friction.
With 0 on both, the default, the contact has one coefficient and runs as
Box3D's, bit for bit. A box with sliding 0.4 and static 0.6 holds on a
28 degree ramp (atan 0.6 is 31.0 degrees) that it slides down at
g (sin - 0.4 cos) with one coefficient; at 35 degrees it slides at that
rate with both; tilted back to 15 degrees it slows at g (0.4 cos - sin),
stops and stays (`tests/test_static_friction.ae`). A load that comes on at
once holds too: a box placed at rest on the 28 degree ramp, or settled
flat and tilted in one step, moves 0.3 mm in 2 s (5 mm at 1 sub-step).
PhysX 5.13 slides there, 2.33 m. Friction from a cold start takes a few
sub-steps to converge, and the slip it leaves on the way is not
sliding.

A material can say how its coefficients combine with the other
material's (#363), as PhysX's `PxCombineMode`: `friction_combine` and
`restitution_combine`, each `material.COMBINE_WORLD` (the default, the
world's `friction_callback` or `restitution_callback`),
`COMBINE_AVERAGE` ((a + b) / 2), `COMBINE_MIN`, `COMBINE_MULTIPLY` (a b)
or `COMBINE_MAX`. A pair takes the larger of its two materials' modes in
that order, so ice set to `COMBINE_MIN` stays slippery against any
material that keeps the world's mixing, and rubber set to `COMBINE_MAX`
grips whatever it meets. Static friction combines in the friction's mode.
A material's `flags` may hold `material.DISABLE_FRICTION`
(`PxMaterialFlag::eDISABLE_FRICTION`): its contacts have no friction and
no static friction, whatever the other material says. A mesh's
per-triangle materials follow the same rules, triangle by triangle. With
every material at `COMBINE_WORLD` and no flags, the default, mixing is
Box3D's, bit for bit (`tests/test_combine_modes.ae`).

A shape's `Filter` decides what it collides with: `category_bits` (what it
is), `mask_bits` (what it collides with) and `group_index`. Two shapes
collide when each one's category is in the other's mask. A shared positive
group always collides, a shared negative group never does; a group overrides
the bits.

Two bodies joined by a joint do not collide unless the joint's
`collide_connected` is set. For anything else, a shape with
`enable_custom_filtering` is passed to the world's custom filter callback
(`physics_world.set_custom_filter_callback(world, fn, context)`), which
answers per pair. A pre-solve callback (`set_pre_solve_callback`) sees each
contact of a shape with `enable_pre_solve_events` before it is solved and
can switch it off for that step: one-way platforms.

### Dominance, push-out speed and contact impulse

Three per-body controls from PhysX 5.13 change what a contact does to a
body. Each is in `BodyDef` and has a setter and a getter; all three are
recorded and kept in snapshots. A body that sets none costs nothing: the
contact prepares look at them only when one of a pair's bodies sets one.

- **Dominance groups** (`dominance_group`, 0 to 31, default 0). A body is
  pushed by bodies of its own group or a lower one, and not by bodies of a
  higher one: put a car in group 0 and the ragdolls and debris it hits in
  group 1, and they cannot slow or turn it while it shoves them. In a
  contact the held side acts as if its mass were infinite.
  `world_set_dominance_group_pair(world, a, b, a_pushed, b_pushed)` sets a
  pair of groups otherwise: (true, true) to make them even, or the other way
  round from the default. The reverse pair follows, a group with itself stays
  even and (false, false) is refused, as in PhysX. Dominance acts only
  between two dynamic bodies: a static or kinematic body never moves
  anyway, and a body is never let through a floor of a higher group.
- **Maximum depenetration velocity** (`max_depenetration_velocity`, m/s,
  0 for the world's `contact_speed`, 3 m/s by default). It caps how fast a
  contact pushes the body out of an overlap: 0.5 eases a ragdoll that was
  spawned or snapped into the ground out gently, where 3 m/s pops it. A pair
  takes the smaller value set on either body, the world's when neither sets
  one, so a body may also go faster than the world's.
- **Maximum contact impulse** (`max_contact_impulse`, N s, unlimited by
  default). It caps the impulse each contact point applies over a step, the
  pair's the smaller of its bodies'. The contact then gives way: a fence a
  car breaks through, or a prop that cannot hold more than its own weight.

```
def = dynamics.default_body_def()
def.kind = dynamics.BODY_DYNAMIC
def.dominance_group = 1                 // the car (group 0) is not pushed back
def.max_depenetration_velocity = 0.5    // out of an overlap at 0.5 m/s
id = dynamics.create_body(world_id, &def)
dynamics.body_set_max_contact_impulse(post, 20.0)   // gives way past 20 N s
```

Measured in tests/test_contact_controls.ae, the same in the wide and
scalar paths:
- **Dominance:** a 64 kg cube at 5 m/s into an equal one at rest normally
  leaves both at 2.5 m/s. If the moving cube dominates, it keeps 5 m/s
  exactly and the other is shoved ahead. If the resting one dominates, it
  does not move.
- **Push-out:** a cube spawned 0.2 m deep rises at 2.93 m/s under the
  world's 3 m/s, 0.49 under a 0.5 cap and 4.96 under a 10 cap.
- **Contact impulse:** capped at 1 N s a point, 4 N s a step against its
  10.7, the cube sinks into the ground at -0.625 m/s after 0.1 s, the
  6.25 m/s^2 the difference gives.

### Solver iterations per body

PhysX's `setSolverIterationCounts` (#383): `BodyDef.position_iterations` and
`velocity_iterations`, 1 to 255, 1 by default, with
`body_set_solver_iterations(body, position, velocity)`,
`body_get_position_iterations` and `body_get_velocity_iterations`,
recorded and kept in snapshots. The solver takes one pass over each
contact and joint a sub-step, as Box3D does. That cannot carry a heavy
body's impulse through a light one: a car landing on a limp figure lying
on the ground stops on it, and the impulse that stopped it comes back in
the next sub-step through a limb one hundredth of its mass, so the car
springs back up (Box3D lists extreme mass ratios as a limitation).

A dynamic body that asks for more has its contacts and joints solved
serially, in the graph's overflow, each as many times a sub-step as the
more demanding of its two bodies asks: `position_iterations` times in the
pass that pushes out of overlaps, `velocity_iterations` times in the relax
pass. The rest of the world keeps its one pass. A change moves the body's
contacts and joints at once. A body asking for 1 and 1 is the reference's,
bit for bit. Set the light side (the figure's bones, not the car):
the heavy side's count repeats its own contacts alone, and what they push
the light body with goes no further.

An articulation has one count, the most any of its links' bodies asks
(#477). Each pass goes over the joints on its links, its contacts and its
joint rows together, as PhysX's articulation iterations do, and the rows
take `articulation_set_joint_iterations` iterations in each pass (4 by
default). A 400 kg box dropped on an arm of three 1 kg links pushes them
51 mm down with one pass and 28 mm with eight.

```aether
b = 0
while b < human.BONE_COUNT {
    dynamics.body_set_solver_iterations(human.bone_at(&figure, b).body_id, 4, 4)
    b = b + 1
}
```

Measured over nine drops of 1 to 3 m (60 Hz, 4 sub-steps, the wide and
scalar paths alike, a 1380 kg car onto a limp figure on the ground): how
deep the bones sink under the car, and how fast the car moves up after
landing, each the mean of the drops' worst (in brackets the worst drop):

| the figure's bones | bones sink | car moves up |
|---|---|---|
| 1 and 1 (Box3D's one pass) | 0.103 m (0.133) | 0.82 m/s (1.37) |
| 2 and 2 | 0.053 (0.093) | 0.32 (0.46) |
| 4 and 4 | 0.049 (0.080) | 0.56 (0.98) |
| 8 and 8 | 0.058 (0.095) | 0.22 (0.42) |

The depth halves from one pass to two and holds there. The rebound
follows the pose the car lands on more than the passes: each drop meets
the limbs differently, and the figure's resting pose itself moves with
any change to how bones land (#446 moved the one-pass mean from 1.43 to
0.82 m/s and 4 and 4 from 0.30 to 0.56, where with the figure settled
the same way it moves them under 0.04). The same car landing on bare
ground moves up at most 0.19 m/s over drops of 0.5 to 3.5 m, 0.044 on
average: the soft contact pushing the balls back out of the ground they
reached in the step before their contact. Passes do
not stiffen a soft joint: a 200 kg weight on ten 0.5 kg links stretches
the chain 0.85 m at one pass and 0.70 at eight, because most of it is the
joints' spring, sized to the light links.

The cost is the serial solver's, about 65 ns a constraint a pass, where
the colours' wide passes share out over lanes and threads. In
bench numbers, 25 limp figures lying on the ground (1300 contacts, 350
joints) step in 0.7 to 0.9 ms with their bones at 1 and 1, 1.5 to 2.1 at
2 and 2 and 2.8 to 3.7 at 4 and 4 (single thread, three runs each). Ask for passes on the bodies that need
them: the figures a car is about to reach, not a whole crowd.

### A pair's pushes at once

`body_enable_pair_solve(body, true)` (#582), off by default, read with
`body_is_pair_solve_enabled`, recorded and kept in snapshots. The solver
takes the points of a contact one after another, as Box3D does. In a hard,
square blow the first points take most of it, and the body has left the wall
before the later ones can take the turning back: a car that meets a wall head
on yaws and pitches off it. With the option, all the points the body shares
with another one are solved together, whatever shapes they come from.

![The same car after the same blow: its pushes one after another, it has lifted and yawed off the wall; at once, it stands square](images/square.webp)

A 750 kg box, 4 m long, 20 m/s square into a wall, 240 Hz, 4 sub-steps,
no friction and no bounce, so it ought to stop:

| | one after another | at once |
|---|---|---|
| one box | -2.04 m/s, turning at 4.17 rad/s | 0, 0 |
| its face split in two equal hulls | -2.16, 4.41 | 0, 0 |
| split unevenly, one to two | -2.15, 4.34 | -0.0006, 0.002 |

It holds at 60 Hz with 4 sub-steps and at 240 with one, and with friction; at
a restitution of 0.5 the box comes straight back at 10 m/s. One of the two
bodies asking is enough.

The points of a pair all act on one relative motion, six numbers. Newton's
method finds the motion that the pushes it calls for would make, in 2 or 3
rounds on average; each is one pass over the points, so the cost grows with
the points and not with their square. A pile of 36 cars of 100 hulls, every
car asking, takes 1.40 ms a step on eight workers by 0.86 without. Ask for it
on the bodies whose blows are seen or measured, the cars and not the rubble.

A change moves the body's contacts at once. The contacts of an articulation's
link do not take it, and friction is solved after the pushes, as ever.

### Speed caps

PhysX's `setMaxLinearVelocity` and `setMaxAngularVelocity` (#369):
`BodyDef.max_linear_velocity` (m/s) and `max_angular_velocity` (rad/s),
unlimited by default, with `body_set_max_linear_velocity`,
`body_set_max_angular_velocity` and their getters, recorded and kept in
snapshots. Each sub-step, after the solve, a velocity past its cap is
scaled back onto it, as the world's `maximum_linear_speed` is: the smaller
of the two holds. A body that allows fast rotation is still held to its
own angular cap. On an articulation's link the tree holds it, as PhysX's
does, once a step, so a step's acceleration may pass it. A body that sets
neither costs nothing: the integration reads the caps only for a body
that sets one.

```aether
def.max_angular_velocity = 20.0           // debris that never spins into a blur
dynamics.body_set_max_linear_velocity(crate, 8.0)
```

Measured in tests/test_speed_caps.ae and bench/max_velocity.ae against
PhysX 5.13 (bench/max_velocity_physx.cpp):
- **Spin:** a ball spun at 300 rad/s and capped at 50 holds 50, as in
  PhysX.
- **Fall:** a ball falling under 10 m/s^2 and capped at 3 m/s holds 3 m/s
  and falls 2.556 m in 1 s (2.55 the closed form). PhysX clamps before
  its solve, so a step's gravity passes the cap: 3.167 m/s and 2.629 m.
- **Push:** a 65 kg ball pushed by 1000 N and capped at 2 m/s holds 2 m/s
  (PhysX 2.255).
- **Rolling:** slid at 4 m/s on a floor, a ball rolls on at 5/7 of 4
  (2.857 m/s); capped at 5 rad/s, friction slows it toward the 1.25 m/s
  that spin rolls at, on the wide and scalar paths alike.

### Contact modification

PhysX's contact modify callback (`PxContactModifyCallback`, #367). Each
step, after the contacts are found and before they are solved, a world's
callback is handed every touching contact of a shape with
`enable_contact_modification` (in `ShapeDef`, or
`dynamics.shape_enable_contact_modification(shape, flag)` at any time),
one `ContactModify` at a time, and may change for that step alone:

- the pair's `friction`, `static_friction`, `restitution` and
  `tangent_velocity` (a conveyor's target speed along the surface);
- `max_impulse`, the most impulse each of the contact's points applies
  over the step, as a body's `max_contact_impulse`;
- the sides' `inv_mass_scale_a`, `inv_inertia_scale_a`,
  `inv_mass_scale_b` and `inv_inertia_scale_b`: 0 holds a side as if it
  were infinitely heavy, as dominance does, and 0.5 makes it act twice as
  heavy;
- each manifold's normal (`contact_modify_normal`,
  `contact_modify_set_normal`), and each point's `point` (in world
  coordinates), `separation`, and `ignored`
  (`contact_modify_point(m, manifold, index)`).

The record also names the two shapes (`shape_a`, `shape_b`). The contact
itself is left as it was: the next step the callback sees its own values
again, and the impulses the step applied are kept on the contact for the
next warm start, none for an ignored point.

```aether
// A one-way platform: nothing stops a body coming up from below.
one_way(m: *ContactModify, context: ptr) {
    platform = (context as *ShapeId)[0]
    k = 0
    while k < dynamics.contact_modify_manifold_count(m) {
        n = dynamics.contact_modify_normal(m, k)   // from shape A to shape B
        upward = n.y
        if m.shape_b.index1 == platform.index1 { upward = 0.0 - n.y }
        j = 0
        while j < dynamics.contact_modify_point_count(m, k) {
            p = dynamics.contact_modify_point(m, k, j)
            if upward < 0.5 { p.ignored = true }
            j = j + 1
        }
        k = k + 1
    }
}

physics_world.set_contact_modify_callback(world_id, one_way, (&platform_shape) as ptr)
```

A world without a callback, or whose shapes leave the flag off, does no
work for it and steps bit for bit as before. A callback that changes
nothing gives bit for bit the same steps as none, and a friction, a
restitution, a target speed or an impulse cap set by the callback gives
bit for bit what the same value set on the materials or the body gives.
On an articulation's link, whose response is its whole tree's, a side
takes only a zero scale (held); other scales leave a link as it is.
Unlike PhysX, a normal speed target is not offered: the separation is the
same lever, and a contact's own push out is `max_depenetration_velocity`.
The callback runs on the stepping thread, in the order of the contacts'
ids, so the result does not depend on the worker count. A recording keeps
the shapes' flags but not the callback, as with the other callbacks:
wire the same one into the player's world to replay it bit for bit.

Measured in `tests/test_contact_modify.ae`, the same in the wide (hull
floor) and scalar (mesh floor) paths:
- every point ignored, a ball dropped from 2 m is 3 m below the floor
  1 s later;
- separations 10 cm larger, a box rests 10 cm lower (0.1500 against
  0.2499);
- a normal tilted by 0.25 along x, a frictionless box slides at 2.4 m/s
  after 1 s;
- a ball's point moved 5 cm off its centre line spins it at 15 rad/s;
- a box's corner ignored, the other three carry its 500 kg, pressing
  within 6 micrometres of under its centre;
- the pusher's side scaled to zero is bit for bit a dominance group.

### Aggregates

An aggregate is PhysX's `PxAggregate`: a group of bodies that the broad
phase sees as one box, the union of their shapes' boxes. The static
shapes, the kinematic and loose dynamic shapes and the other aggregates
are tested against that box. The members are tested one by one only
where it overlaps something. Member pairs that were already overlapping
are kept per pair of aggregates and are not passed to the pair set again
each step. A car of 36 parts is then one box that moves along the
circuit, instead of 36 boxes that each find the others and the track's
pieces again.

```aether
car = dynamics.create_aggregate(world, false)   // its parts never collide with each other
i = 0
while i < part_count {
    dynamics.aggregate_add_body(world, car, parts[i])
    i = i + 1
}

doll = dynamics.create_aggregate(world, true)   // its limbs collide with each other
```

- `self_collision` decides whether one aggregate's bodies collide with
  each other. With it off they never do, whatever their filters say. Use
  it off for an assembly held by its joints.
- `aggregate_add_body` and `aggregate_remove_body` return false when the
  body is already in an aggregate, or in none, or when the world is
  locked. `body_get_aggregate` returns the aggregate's index, or -1.
  `aggregate_get_body_count` walks the bodies.
- `destroy_aggregate` takes the bodies out of it. They stay in the world.
- Only dynamic bodies' shapes join. A member body made static or
  kinematic keeps its aggregate, and its shapes rejoin when it is dynamic
  again.
- Contacts carry across joining and leaving: the pair set keys shapes,
  not proxies.
- Queries, sensors and explosions also visit members, after the other
  dynamic shapes.
- Aggregates are kept in snapshots and recordings.

A world with aggregates finds the same pairs as one without them, and it
steps bit for bit the same. There is one exception, which PhysX shares: a
custom filter whose answer changes for a pair that still overlaps. A pair
outside any aggregate is passed to the filter again whenever one side
moves. A member pair is passed again only when it starts to overlap, or
after `dynamics.body_reset_aggregate_pairs(body)`. Call that after
changing what such a filter answers for a body. Changing a shape's filter
data, or destroying a joint whose bodies do not collide, does this by
itself.

When aggregates pay off (`bench/RESULTS.md`, Aggregates):
- 24 cars of 36 parts: candidate pairs go from 10,205 a step to 15, the
  pairs pass becomes 2.6 times faster, and the step 8% faster.
- 36 cars of 100 hulls, an aggregate a car: driving on one worker, the
  pairs pass goes from 0.19 to 0.045 ms and the step from 0.92 to 0.74.
  Piled into a wall they cost no more than without: 1.02 ms a step
  against 1.09 on 8 workers.
- 24 limp ragdolls: level when they stand, and about 0.01 ms slower a
  step in a heap. A limp body moves every limb every step, so the members
  are tested anyway, and overlapping aggregates test member against
  member.

Use aggregates for rigid assemblies of many parts that move together.
Leave ragdolls loose.

## Joints

A joint ties two bodies. Each kind has a definition whose `base` holds what
every joint has: the two bodies, a frame on each (`local_frame_a`,
`local_frame_b`, in each body's own coordinates), `collide_connected`, the
force and torque thresholds for joint events, and the constraint's
stiffness.

```aether
hinge_def = dynamics.default_revolute_joint_def()
hinge_def.base.body_id_a = door_frame
hinge_def.base.body_id_b = door
hinge_def.base.local_frame_a.p = math.vec3(0.5, 1.0, 0.0)
hinge_def.base.local_frame_b.p = math.vec3(0.0 - 0.5, 0.0, 0.0)
hinge_def.enable_limit = true
hinge_def.lower_angle = 0.0
hinge_def.upper_angle = 1.5
hinge = dynamics.create_revolute_joint(world, &hinge_def)

joint_solver.revolute_joint_enable_motor(hinge, true)
joint_solver.revolute_joint_set_motor_speed(hinge, 0.5)
```

The kinds, each with `default_<kind>_joint_def` and `create_<kind>_joint`:

| kind | what it does |
|---|---|
| distance | keeps two points apart: rigid, or a spring with a length range, a motor |
| motor | drives B toward a target offset from A: a force and torque budget, springs |
| filter | no constraint; only stops the two bodies colliding |
| parallel | keeps B's axis parallel to A's, with a spring and a torque cap |
| prismatic | slides along an axis: limits, a spring, a motor |
| revolute | a hinge about frame A's z axis: limits, a spring toward a target angle, a motor |
| spherical | a ball joint: a cone limit about frame A's z axis, a twist limit, a spring toward a target rotation, a motor |
| weld | holds B fixed to A, rigid or springy |
| wheel | a suspension along an axis, a spinning motor, steering with its own spring and limits |
| gear | couples two other joints: B's travel `ratio` times A's (below) |

The kinds' accessors are in `joint_solver`, named for the kind:
`revolute_joint_get_angle`, `prismatic_joint_set_limits`,
`spherical_joint_set_cone_limit`, `wheel_joint_set_spin_motor_speed`, and
so on. The calls common to every joint are in `dynamics`:
`joint_get_body_a`, `joint_set_local_frame_a`, `joint_set_collide_connected`,
`joint_wake_bodies`, `joint_set_constraint_tuning`, `destroy_joint(joint,
wake_attached)`. `joint_solver.joint_get_constraint_force` and
`joint_get_constraint_torque` give what the joint applied in the last step.

A joint can see either body as heavier or lighter than it is (#436):
`joint_set_inv_mass_scales(joint, mass_a, inertia_a, mass_b, inertia_b)`,
or `inv_mass_scale_a`, `inv_inertia_scale_a`, `inv_mass_scale_b` and
`inv_inertia_scale_b` on the joint's definition. Each scales that side's
inverse mass or inverse inertia for this joint only.

- 1, the default, is the body as it is.
- 0 holds that side as if it were infinitely heavy: the joint never moves
  it.
- 0.5 makes that side act twice as heavy.

A ragdoll's parent bone at 0 is not jerked by its child's drive, which is
UE5's "parent dominates". Raising a light hand's scale settles a chain of
uneven masses sooner. Momentum is not kept between the two sides when a
scale is not 1: the joint trades realism for control. These are PhysX's
`PxJoint::setInvMassScale0/1` and `setInvInertiaScale0/1`, and Unity's
`massScale` and `connectedMassScale`.

Measured on two 1 kg bodies joined rigidly, with B thrown at 2 m/s:
unscaled, both end at 1 m/s. With A at 0.5 both end at 2/3 m/s. With A
at 0, A never moves and B stops. A turn through a weld goes the same way,
1.5 and then 1 rad/s from 3. With neither scale set, results are bit for
bit what they were.

Limits and springs are soft constraints, as in Box3D. A joint driven past
its limit by a motor, or loaded steadily, settles slightly past it, by the
torque over its stiffness. The stiffness is `constraint_hertz` (60 by
default), capped at a quarter of the sub-step rate. Raising it, or the
sub-step count, holds limits tighter.

A joint's limits can have a softness of their own, separate from its
point and locks: `joint_set_limit_tuning(joint, hertz, damping_ratio)`, or
`limit_hertz` and `limit_damping_ratio` on the joint's definition. Every
limit row of the joint is then a spring of that hertz and damping past its
limit, a soft stop like a person's end range. 0 hertz, the default, is the
constraint's softness, as in Box3D. With `loaded_limits` on, the load
sizing starts from it. This is the soft limit of other engines (PhysX
`PxJointLimitParameters`, Unity `SoftJointLimitSpring`). A passive
moment that rises before the stop belongs in a joint spring.

A ball joint's twist stops can be tuned apart from its cone:
`spherical_joint_set_twist_limit_tuning(joint, hertz, damping_ratio)`.
`joint_set_limit_tuning` sets both, and a new joint's twist follows its
definition's `limit_hertz`. Each row's stiffness is its own effective
inertia times (2 pi hertz) squared, so one hertz is a different torque per
radian about the twist and across the cone. A hip with a soft end of
flexion and a rigid twist takes 0 hertz for the twist. UE5's constraint,
PhysX's D6 and Unity's ConfigurableJoint soften swing and twist limits
apart in the same way.

A ball joint's spring toward its target rotation can differ per axis of
frame A: `spherical_joint_set_spring_axes(joint, hertz, damping_ratio)`
with a `Vec3` of each, x and y the two swings and z the twist, or
`spring_per_axis`, `axis_hertz` and `axis_damping_ratio` on the
definition. Each axis is then its own spring row, pulling its part of the
rotation back at its own frequency without turning the others. An axis of
0 hertz is free. A shoulder can be stiff across its swing and loose in its
twist, and a joint whose passive moment a host reads off a curve can
re-tune each axis every step. These are PhysX D6's swing and twist drives
(`PxD6Drive::eSWING1`, `eSWING2`, `eTWIST`) and UE5's twist-and-swing
angular drive, in hertz and damping ratio. `spherical_joint_set_spring_hertz`
and `set_spring_damping_ratio` set all three axes; with three equal
values the joint is the one spring about the rotation it always was, bit
for bit. Swung by 0.3 rad from rest, a cube on axes of 2, 2 and 0.5 Hz
comes back through zero in 0.127 s about x and y and 0.503 s about z (a
quarter period: 0.125 and 0.5), turning nothing else.

Each axis of the spring also has a drive (#401), set with
`spherical_joint_set_axis_drives(joint, max_torque, drive_velocity)` or
`axis_max_torque` and `axis_drive_velocity` on the definition, both `Vec3`
in frame A's axes and kept in single precision:

- **The torque limit** caps the spring's torque about that axis, so a weak
  twist can sit beside a strong flexion. The default `MAX_FLOAT` is no limit.
- **The drive velocity** is the angular velocity of B relative to A that
  the axis drives toward. The default is zero. A pose spring fed only a
  moving target trails it by about 2 ratio / (2 pi hertz) times the
  target's speed. Fed the target's velocity as well, it follows.

An axis of 0 hertz stays free, and its drive does nothing there. For a
drive of velocity alone, use the joint's motor
(`spherical_joint_set_motor_velocity`).

Setting either one solves the spring per axis. With neither set, the
spring is what it was, bit for bit. These are PhysX D6's drive
`forceLimit` and `setDriveVelocity`.

Measured, with a target turning at 1 rad/s on a 2 Hz spring at ratio 1:
the lag falls from 0.157 rad (0.159 in theory) to 0.006 rad. A 2 N m
limit about x holds that axis's spring torque at 2 N m, where it peaks at
18.2 N m unlimited. It leaves the swing about y at a quarter period of
0.127 s, against 0.125 in theory.

PhysX's acceleration drive is not needed here: a spring set in hertz and
damping ratio already behaves the same whatever the bodies' inertia.

### Gears and racks

A gear joint (#335) couples the motion of two other joints. Here, a joint's
travel is a revolute's angle, unwound so a whole turn counts, or a
prismatic's translation. Each is counted from where it was when the gear
was made. B's travel is held at `ratio` times A's:

- Two revolutes make a gear pair (PhysX's `PxGearJoint`). Two wheels in
  mesh turn opposite ways, so their ratio is negative: minus A's teeth over
  B's.
- A revolute and a prismatic make a rack and pinion
  (`PxRackAndPinionJoint`). The ratio is the pinion's pitch radius.
- Two prismatics make a lever, which PhysX does not have.

`base.body_id_a` and `base.body_id_b` are the gear bodies, each one of its
own joint's two bodies. A gear body may be either of its joint's bodies.

```aether
gear_def = dynamics.default_gear_joint_def()
gear_def.base.body_id_a = pinion
gear_def.base.body_id_b = crown
gear_def.joint_a = pinion_hinge
gear_def.joint_b = crown_hinge
gear_def.ratio = 0.0 - 12.0 / 36.0
gear = dynamics.create_gear_joint(world, &gear_def)
joint_solver.gear_joint_set_ratio(gear, 0.0 - 1.0 / 3.0)   // a shift
```

How it holds:

- **The row:** like PhysX's, it moves the two gear bodies alone. What a
  joint's other body does reaches the gear through the travels.
- **No drift:** each step reads both joints' coordinates and holds the
  travels to the ratio. Two cubes geared -2 stay within 0.007 rad of it over
  1000 turns of the driven one. Without the travels, held by their rates
  alone, they drift 49 rad.
- **Shifts:** `gear_joint_set_ratio` counts the travels afresh, so a shift
  engages where the joints are, as a gearbox does.
- **Lifetime:** a gear whose joint is destroyed pushes nothing, and the
  bodies move as they would without it. A gear cannot join an
  articulation's links. Inside a tree, mimic joints do the same job.
- **Fast gears:** a body that turns faster than a quarter turn a step
  (15 rad/s at 60 Hz) needs `allow_fast_rotation`, as a wheel does.
  Without it Box3D's cap holds its turn back while the gear reads its rate.

A train of 32 wheels geared to the next, driven by 1 N m, turns as one
inertia, as the articulation's mimic train does, at less than half its
cost (see `bench/RESULTS.md`).

## Events

Events are collected during a step and read after it, from `physics_world`.
They stay readable until the next step.

| event | count and read | the shapes or bodies that ask |
|---|---|---|
| contact began touching | `contact_begin_event_count`, `contact_begin_event` | either shape has `enable_contact_events` |
| contact stopped touching | `contact_end_event_count`, `contact_end_event` | either shape has `enable_contact_events` |
| hit: a contact that closed faster than the hit threshold | `contact_hit_event_count`, `contact_hit_event` | either shape has `enable_hit_events` |
| a shape entered a sensor | `sensor_begin_event_count`, `sensor_begin_event` | both the sensor and the shape have `enable_sensor_events` |
| a shape left a sensor | `sensor_end_event_count`, `sensor_end_event` | both the sensor and the shape have `enable_sensor_events` |
| a body moved | `body_event_count`, `body_event` | every awake body that moved |
| a joint pulled harder than its threshold | `joint_event_count`, `joint_event` | joints with a force or torque threshold |
| a joint broke, and was destroyed | `joint_break_event_count`, `joint_break_event` | joints with a break force or torque |
| a kinematic body began or stopped touching a static or kinematic shape | the contact begin and end events | the kinematic body asked (`body_enable_kinematic_contacts`) and either shape has `enable_contact_events` |
| a pair of bodies pressed harder than a threshold, still pressed, or let go | `contact_force_event_count`, `contact_force_event` | either body has a `contact_force_threshold` |

```aether
k = 0
while k < physics_world.contact_hit_event_count(world) {
    hit = physics_world.contact_hit_event(world, k)
    // hit.shape_id_a, hit.shape_id_b, hit.point, hit.normal, hit.approach_speed
    k = k + 1
}
```

A body move event carries the body's id, its new transform, its user data
and whether it fell asleep: the one list a renderer needs to update what
moved.

### Joints that break

A joint can break by itself (#438): `break_force` and `break_torque` on its
definition's `base`, or `dynamics.joint_set_break_thresholds(joint, force,
torque)`. After each step's solve, a joint whose reaction force or torque
(as `joint_get_constraint_force` and `_torque` read it) is more than either
value is destroyed at the end of the step, and its bodies are woken.

- **The break event** carries the joint's id, which is no longer valid,
  its user data, its two bodies, and the force and torque that broke it.
- **Contacts:** the two bodies collide again from the next step, as PhysX
  re-enables a broken constraint's contacts.
- **Defaults:** `MAX_FLOAT`, the default, never breaks.
- **Cost:** a world with no breakable joint checks nothing. With 5,000 awake
  breakable joints the check costs about 0.03 ms a step.

This is PhysX's `PxJoint::setBreakForce` (`PxConstraintFlag::eBROKEN` and
`onConstraintBreak`), and Unity's `breakForce` and `breakTorque`, which
destroy the joint as here. The step's joint events, read before the break,
may still name it.

```aether
bolt_def = dynamics.default_weld_joint_def()
bolt_def.base.body_id_a = chassis
bolt_def.base.body_id_b = bumper
bolt_def.base.break_force = 8000.0         // the bumper tears off past 8 kN
bolt = dynamics.create_weld_joint(world, &bolt_def)
// after a step:
k = 0
while k < physics_world.joint_break_event_count(world) {
    gone = physics_world.joint_break_event(world, k)
    // gone.body_id_a, gone.body_id_b, gone.user_data, gone.force, gone.torque
    k = k + 1
}
```

### Kinematic touch reports

Two bodies of which neither is dynamic never collide: nothing could move
either of them. A kinematic body can still ask to know what it touches
(#440): `dynamics.body_enable_kinematic_contacts(body, with_static,
with_kinematic)`, read back with `body_get_kinematic_contacts`. With
`with_static`, the body pairs with static shapes; with `with_kinematic`,
with other kinematic bodies' shapes. Either side's flag is enough for a
pair of two kinematic bodies.

- **What is reported:** as for a dynamic body. Begin and end touch events
  come where either shape has `enable_contact_events`, and the manifolds
  (points, normal, separations) are in `body_get_contact_data` and
  `shape_get_contact_data`.
- **Never solved:** the contacts are kept in no island and no graph
  colour, and no impulse is applied. The bodies move exactly as they
  would without the flag.
- **Timing:** a contact touches when its shapes come within the
  speculative distance (2 cm). With contact recycling (on by default), a
  touching contact keeps its manifold until the pair moves 5 cm, so its
  separations and its end can lag by up to that. Turn recycling off on the
  body (`BodyDef.enable_contact_recycling = false`) for exact separations
  every step.
- **Sleep:** a kinematic body at rest falls asleep with its contacts still
  touching, and sends no end event until it moves away.
- **Turned off:** turning the flag off destroys the contacts it allowed,
  each with its end event. The flag is recorded and kept in snapshots.
- **Cost:** the broad phase looks for these pairs only while some body
  has the flag; a world without it does no extra work. While fewer than
  a third of the kinematic proxies ask, each one is looked up in the
  static and kinematic trees, so the cost follows the bodies that ask.
  From a third on, the kinematic tree is walked against the static tree
  and its own moved siblings, which is cheaper than as many lookups.
  `bench/kinematic_contacts.ae` (2,000 sliding kinematic cubes on a
  floor) measures 0.32 ms per step with no body asking, the same with
  one asking, 0.63 ms with all asking for static pairs and 0.95 ms with
  all asking for both kinds.

This is PhysX's `PxRigidBodyFlag::eFORCE_STATIC_KINE_NOTIFICATIONS` and
`eFORCE_KINE_KINE_NOTIFICATIONS` (per body, as here, rather than the
scene's `PxPairFilteringMode::eKEEP`). Unity gives the same through a
kinematic rigidbody's `OnCollisionEnter`. A sensor on the kinematic body
sees the same overlaps, but gives no points, no normal and no depth.

```aether
// A pit-crew jack, moved by animation, that should know when it meets the car's floor pan.
jdef = dynamics.default_body_def()
jdef.kind = dynamics.BODY_KINEMATIC
jack = dynamics.create_body(world, &jdef)
sdef = dynamics.default_shape_def()
sdef.enable_contact_events = true
dynamics.create_hull_shape(jack, &sdef, saddle_hull)
dynamics.body_enable_kinematic_contacts(jack, true, true)
// after a step: contact_begin_event / contact_end_event name the jack's shape
```

### Contact force reports

PhysX's contact report threshold (`setContactReportThreshold` with
`eNOTIFY_THRESHOLD_FORCE_FOUND`, `_PERSISTS` and `_LOST`, #371):
`BodyDef.contact_force_threshold` (N), none by default, with
`body_set_contact_force_threshold` and its getter, recorded and kept in
snapshots. After each step, each pair of touching bodies of which one has
a threshold is weighed: the normal impulses of all its contacts over the
step, summed across their shapes, over the step's time. That mean force
is compared with the smaller of the two bodies' thresholds, and the pair
reports:
- `FORCE_BEGIN` the step it passes the threshold;
- `FORCE_PERSIST` each step it stays past it;
- `FORCE_END` the step it falls back, stops touching or falls asleep,
  with a force of 0.

A `ContactForceEvent` carries:
- the two bodies, in id order, and a shape of each;
- the force (N);
- the point that carried most of it, and the contact's normal there,
  from body A to body B.

The events of a step come in (A, B) order, each pair once. A static or
kinematic body may set a threshold too: a floor that reports whatever
presses on it hard enough. A world with no threshold set does no work
for them.

```aether
def.contact_force_threshold = 20000.0           // a crate that cracks past 20 kN
k = 0
while k < physics_world.contact_force_event_count(world) {
    e = physics_world.contact_force_event(world, k)
    if e.kind == dynamics.FORCE_BEGIN { crack(e.body_id_b, e.point, e.force) }
    k = k + 1
}
```

PhysX reports these only on its PGS solver, and only on the CPU: its TGS
writeback has none (DyTGSContactPrep.cpp). aephysics reports them on
its own solver, wide or scalar, with every feature.

Measured in tests/test_contact_force.ae and bench/contact_force.ae
against PhysX 5.13 on PGS (bench/contact_force_physx.cpp):
- **Rest:** a 1000 kg box resting with a 9 kN threshold begins on its
  first step, then persists at 10000 N (PhysX 9999.94).
- **Press:** pressed down 5 kN a second harder with a 15 kN threshold, it
  begins at step 60, the closed form's, at 15000 N (PhysX step 61). It
  ends the step it is lifted off.
- **Pairs:** a body of two boxes reports one pair at both boxes' weight.
  A box on a box on a floor with thresholds of 5, 15 and 25 kN reports
  both pairs at the smaller threshold.
- **Cost:** a pile of 1024 boxes, every one at 1 N, reports 1716 pairs a
  step for 0.21 ms (PhysX 1944 pairs for 0.20 ms, on a pile that steps
  in 2.8 ms against aephysics's 0.92).

## Queries

The world answers queries between steps, from any thread. Every query takes
a `QueryFilter` (`shape.default_query_filter()` sees everything; its
`category_bits` and `mask_bits` work as a shape's filter does).

A filter's `body_kinds` picks the kinds of body a world query visits, as
PhysX's `PxQueryFlag::eSTATIC` and `eDYNAMIC` do (#423):
`shape.QUERY_STATIC`, `QUERY_KINEMATIC` and `QUERY_DYNAMIC` or'd
(`QUERY_MOVING` is both moving kinds), 0 for every kind, the default. The
broad phase keeps a tree per kind, and a query walks only the trees it
asked for, so a ground probe asking for static bodies alone in a crowd of
moving ones skips their trees instead of rejecting each of their shapes in
its visitor. The hits are the same, bit for bit; 200 short ground rays
among 2,000 boxes on a level of 400 static props cost 0.037 ms a frame
against 0.099 (bench/static_rays.ae). The static scene's queries
(`build_static_scene`) answer nothing to a filter without static bodies;
the one-body queries (`body_cast_ray` and the rest) name their body and
ignore the kinds.

| query | call |
|---|---|
| the closest hit along a ray | `cast_ray_closest(world, origin, translation, filter)` returns a `RayResult` (`hit`, `shape_id`, `point`, `normal`, `fraction`, `user_material_id`) |
| every hit along a ray | `cast_ray(world, origin, translation, filter, visitor, context)` |
| shapes whose bounds overlap a box | `overlap_aabb(world, box, filter, visitor, context)` |
| shapes that overlap a convex proxy | `overlap_shape(world, origin, proxy, filter, visitor, context)` |
| a convex proxy swept along a line | `cast_shape(world, origin, proxy, translation, filter, visitor, context)` |
| a character capsule swept, and the planes it rests on | `cast_mover`, `collide_mover` |
| how far and which way to move one shape out of another | `dynamics.shape_compute_penetration(a, b)`, `dynamics.compute_penetration(geometry_a, xf_a, geometry_b, xf_b)` |
| the same against one body at a transform of your choosing | `body_cast_ray`, `body_cast_shape`, `body_overlap_shape`, `body_collide_mover` |

A visitor is a plain function. An overlap visitor
`fn(ShapeId, ptr) -> bool` returns false to stop. A cast visitor
`fn(ShapeId, point, normal, fraction, user_material_id, triangle_index,
child_index, ptr) -> float` returns where to clip the cast: the hit's
fraction to find the closest, 1 to collect every hit, 0 to stop, -1 to
ignore this shape. The `context` pointer is passed to every call:

```aether
count_shape(id: ShapeId, context: ptr) -> bool {
    count = context as int[]
    count[0] = count[0] + 1
    return true
}

found = 0
physics_world.overlap_aabb(world, box, shape.default_query_filter(), count_shape, (&found) as ptr)
```

A proxy is a convex point cloud with a radius:
`distance.shape_proxy(points, count, radius)`. One point and a radius is a
sphere; two points a capsule.

The character mover is Box3D's: `cast_mover` sweeps a capsule and returns
the fraction it can travel, `collide_mover` gathers the planes it touches,
and `mover.solve_planes` and `mover.clip_vector` turn those into a
movement that slides along walls and stands on slopes. For a whole
character, that also climbs steps, rides platforms and pushes crates, use
the controller below.

### Character controller

`aephysics.character` (#506) is PhysX's `PxCapsuleController`: the program
asks for a displacement and a capsule goes there, as far as the world lets
it.

```aether
import aephysics.character

// A capsule 1.8 m tall and 0.6 m wide, by its middle.
who = character.character(math.vec3(0.0, 0.95, 0.0), 0.3, 0.6)

// Each frame: the program's own walk, gravity and jump in one displacement.
if who.grounded { fall = 0.0 } else { fall = fall - 10.0 * dt }
went = character.move(world, &who, math.vec3(walk.x * dt, fall * dt - 0.001, walk.z * dt), dt)
if went.hits & character.HIT_ABOVE != 0 { fall = 0.0 }
```

`Character` is a plain struct the program holds, so a copy is a saved
state. After a move, `position`, `grounded`, `ground` (the shape under it),
`ground_normal` and `ground_velocity` say where it is and what it stands on.
Its fields are its settings, free to change between moves:

| field | default | meaning |
|---|---|---|
| `radius`, `half_height` | given | the capsule; `half_height` from its middle to a cap's centre |
| `up` | y | any unit vector: planets, walls |
| `step_height` | 0.35 m | the highest step it climbs |
| `step_down` | 0.35 m | how far it follows the ground down stairs and slopes; past it, it falls |
| `least_ground` | 0.7071 | the cosine of the steepest slope it walks up and stands on; steeper is a wall |
| `skin` | 0.02 m | the gap it keeps from every surface; above twice the linear slop |
| `push_force` | 0 N | what it pushes dynamic bodies with; a crate whose friction is higher stays |
| `filter` | everything | what it meets, a `QueryFilter` as every query's |

- **The ground carries it:** on a kinematic or dynamic body it goes where
  the point under it goes, lifts and turning platforms too.
  `went.turned` is how the ground turned, for its facing.
- **Uphill it keeps its speed:** a displacement along the level is made in
  full along the level, on a slope too.
- **What moves into it pushes it aside:** a car's nose at walking pace puts
  it out of the way at the car's own speed. It is moved by `move`, so call
  that every frame, with no displacement when it stands.
- **A jump** is a displacement upward: it leaves the ground, and lands when
  the program's own fall brings it down.
- **In the world:** `add_body(world, &who)` makes a kinematic body for it,
  so bodies and other characters meet it, and `follow(&who, dt)` after each
  move sends that body along. Without it nothing sees the character, and it
  still sees everything.
- **Threads:** characters move between steps. Those with no `push_force`
  may move on several threads at once, each thread its own. Pushing and
  `follow` change bodies, so call them while no other thread uses the
  world. A recording holds the queries and the pushes.

It costs 2.7 us a move on a mesh of 80,000 triangles with 400 blocks where
PhysX takes 1.7, and 4.6 in a crowd of 1,000 where PhysX takes 11: here
characters find one another through the world's tree, there each move looks
at every other controller (bench/character.ae, bench/character_physx.cpp).

### Penetration depth

PhysX's `PxGeometryQuery::computePenetration` (#372): for two shapes,
whether they overlap, and the unit `normal` and the `depth` that move A
out of B (move A by `normal * depth`). Use it to push a character, a
spawned prop or a teleported body out of what it landed in, without
stepping the world. `shape_compute_penetration(a, b)` reads two shapes
where their bodies are; `compute_penetration` takes geometry and poses.

- **Two hulls:** the SAT's axis of least penetration, which for convex
  polytopes is the exact shortest move.
- **Other convex pairs:** the deepest point of the manifold the solver
  uses, so the answer is what a step would push apart.
- **Mesh or height field:** the deepest point of the welded clusters the
  mesh contacts use. The shape is moved out by it and checked again until
  nothing is left inside, at most 8 passes. A face's points are predicted
  exactly under the move, so a shape on a floor takes one pass.
- **Compounds** (#375): every part of A against every part of B. A is
  moved out by the deepest answer and checked again, at most 8 passes.
  A pair is asked again unless the move proves it clear: its bounds are
  apart, or it is a convex pair whose answer the move went past. A pair
  on a mesh or height field has no such bound, so it is always asked
  again. PhysX has no compound geometry: there a caller loops over an
  actor's shapes.
- **Not answered:** two meshes, and a mesh and a height field, give no
  overlap. PhysX answers no mesh pair either.

```aether
r = dynamics.shape_compute_penetration(crate_shape, wall_shape)
if r.overlap { dynamics.body_set_transform(crate, math.add(position, math.mul_sv(r.depth, r.normal)), rotation) }
```

Measured in tests/test_penetration.ae and bench/penetration.ae against
PhysX 5.13 (bench/penetration_physx.cpp):
- **Exact cases:** a cube 0.1 m into a slab, on its edge 0.05 m, two
  cubes edge on edge, a ball in a cube's face, a capsule and a cylinder in
  a slab, and a cube in a mesh floor. Each gives the closed form, the
  same as PhysX.
- **Height field:** a flat one gives the closed form less the half step
  its 16-bit heights put the surface low.
- **Crease:** a ball pressed 0.3 m down into a crease of two slopes at 90
  degrees comes out straight up by 0.3, clear of both. PhysX answers
  0.15, which leaves it inside both.
- **Cost:** a cube and a slab take 291 ns a query (PhysX's box-specific
  test 146), a ball and a cube 90 to 117 (46), a cube in a mesh floor
  2345 (2002).
- **Compounds:** two cubes, one 0.15 m into a slab, take 875 ns. A cube
  in a compound's corner takes 1121 ns over two passes, out of both.
  A cube pushed up into a ledge, and a ball moved out of a slope back
  into a crease, are each asked again and come out exact.

## Threads

`world_def.worker_count` sets how many threads a step uses; 1, the default,
is the calling thread alone and never makes a thread. With more, the world
makes its worker threads when it is created and parks them between steps.
`native.processor_count()` gives the machine's count, and
`physics_world.set_worker_count` changes it between steps.

The narrow phase, the solver's stages, the bodies' finalize and the bullets
are split over the workers in Box3D's way. The result does not depend on
the count: a world steps to the same bits on one worker or twenty-four.

A world of many small islands (a crowd of ragdolls, separate piles) is
solved as PhysX solves one: each small island goes whole to one task,
which prepares it, runs every sub-step and stores it with no wait on the
other workers, while the large islands keep the colours' stages (#410).
An island is small when it has at most a worker's even share of the
step's constraints, or at most 64 of them. An island
with a constraint in the overflow colour (an articulation's link, a body
with passes of its own, a colour run out) keeps the colours. The bits are
the same either way. `solver.set_island_batches(false)` turns it off for
the process, `solver.set_island_batch_limit(n)` sets the size by hand (0
for the step's own), and `get_counters(world).island_batch_count` gives
how many islands the last step batched. With one worker it never runs.

Bodies of many shapes that crash into each other (cars of a hundred hulls)
hold dozens of contacts a pair, and a body may have one contact in each
colour, so most of them end in the overflow. From 128 contacts on, the
overflow is solved by pairs of bodies (#585): one pair's contacts stay
together on one worker, and pairs that share no moving body are solved side
by side. The result is the same bits on any number of workers. A smaller
overflow keeps Box3D's order. `solver.set_overflow_pairs_from(n)` sets the
size by hand (0 for the default).

![Eighteen cars of 72 pieces each pile up against a wall](images/crash.webp)

A host with its own job system lends it instead: create an
`aephysics.parallel` scheduler, keep it, and set `world_def.scheduler` to
it. The scheduler's worker count then rules.

The search for new pairs is spread over the threads too, except in a world with
a custom filter callback, whose search calls it on the stepping thread alone.
(A fast body's sweep may call it from any of the step's threads.)

Queries may run on any number of threads at once, but not while that world
steps. That holds while the world is recorded too: each query is added to
the recording under a lock, and only their order depends on the threads.
Each thread takes one of 64 scratch slots the first time it queries,
and gives it back when it exits.

Long work a host runs beside its steps, such as a planner, goes on the
scheduler's background lane:

```aether
handle = parallel.submit_background(scheduler, plan_job, job)
// ... steps ...
if parallel.background_done(scheduler, handle) {
    // read the job's results
    parallel.release_background(scheduler, handle)
}
```

A thread takes a background task only when no step task is pending, and a
step's `finish` never takes one, so a long task never stalls a step's
slots. Each runs as a worker index of the lane's own. With one worker there
are no threads, and a background task runs on the caller as it is
submitted.

For many short ranges one after another, keep a team: `parallel_for` wakes its
threads each time, 12 us for 8 workers, and a team's stay awake, 1 us.

```aether
team = parallel.start_team(scheduler)      // null is the caller alone
parallel.team_for(team, body, count, least, context)
// ... more of them; the scheduler does nothing else meanwhile ...
parallel.stop_team(team)
```

Rays on the static geometry may be cast from such a task while the world
steps. `build_static_scene(world)`, on the world's thread and outside a
step, copies what a static ray reads. `static_cast_ray` and
`static_cast_ray_closest` on it give the same hits as `cast_ray` for static
shapes, bit for bit, and touch nothing of the world. A scene shares the
world's geometry blocks, so no static shape it holds may be destroyed while
a query runs. `world_static_version(world)` moves whenever static geometry
changes; when it differs from `static_scene_version(scene)`, build another
scene.

## Determinism

The same world stepped the same way gives the same bits:

- every run, on every platform CI covers (Linux and Windows x86-64, macOS
  arm64), optimized or not;
- at any worker count, and at either SIMD width;
- after a snapshot is saved and loaded.

Where a step sums or stops on what a query visits, it sorts what it
visits by shape id first: an explosion's impulses and a bullet's sweep
against the moving shapes do not depend on which tree a shape is in or
the order a tree returns it (#397).

`dynamics.hash_world_state(physics_world.world_of(world))` is a hash of
every body's state, for checking that two runs agree.

That holds only if the C compiler never fuses a multiply and an add into
one rounding, which GCC and Clang do by default wherever the target has
FMA. A program that builds aephysics in must pass `-ffp-contract=off` in its
own `aether.toml`, since `ae` reads only the root project's C flags. The
engine's trigonometry is its own (Box3D's approximations), and its square
root is std.math's, exact at every optimization level.

The bits are the same across platforms but not across engine versions: a
change that alters results says so in its commit and regenerates the
golden trace.

## Vehicles

`aephysics.vehicle` puts wheels on a dynamic chassis body, as Jolt's
`VehicleConstraint` and PhysX's Vehicle SDK do. The chassis may be an
articulation's link (#277), say the root of a tree that carries a hinged
wing or a towed arm: the vehicle's impulses then move the whole tree. A
car on a lone root, or on a root with 60 kg of its mass on a second
link, launches within 0.02 mm of the same car on a body
(tests/test_vehicle.ae). Each step a listener casts
down each wheel's suspension. The vehicle is then a custom joint,
solved with the other constraints in every sub-step:

- **Wheel casts (#249):** a ray by default, or the tyre's own shape
  (`VehicleWheelDef.cast`): a sphere of its radius or a cylinder of its
  radius and `width`, as Jolt's vehicle collision testers. A shape meets
  a kerb or a step at the tyre's edge, ahead of the hub, where a ray
  meets it only with the hub over its face and the wheel's length jumps
  by its height in one step. On a 5 cm kerb at 1 m/s a sphere or
  cylinder touches with the hub 0.167 m before the face (the tyre's edge
  is at 0.175; the cast sees it once a step) and the length moves 7 mm a
  step at most, where the ray's jumps 5 cm. The length is taken from the
  hit point (the hub where the tyre's circle, or sphere, passes through
  it), exact where the cast itself stops a slop short; a cylinder's
  contact is in the wheel's middle plane. On flat ground every cast rests
  at the same length and ride height. `VehicleDef.max_slope` (80 degrees
  by default, Jolt's) leaves out a hit steeper than that to the
  suspension: a wall the tyre's side touches, the far face of a kerb.

- **Suspension:** a spring along the contact normal, with the wheel rate
  and damping given as data. It only pushes, and a bump stop limits it.
  Anti-roll bars join pairs of wheels (`add_anti_roll_bar`).
- **Tyres:** forces and the aligning moment from a tyre model at the
  wheel's slip ratio, slip angle and load. Pacejka's relaxation lengths
  carry the slip from sub-step to sub-step, so a tyre is stable down to
  standstill. The friction of the ground material under the tyre over
  `reference_friction` scales the tyre's grip: on a mesh or height field
  with per-triangle materials, the hit triangle's (asphalt, kerb, grass
  and gravel on one track mesh), on a compound its child's (#250, as a
  contact on the triangle takes its friction). The wheel's state gives
  the material's user id (`material_id`) for the surface's sound, dust
  and marks; `dynamics.shape_get_hit_material` is the same lookup for any
  query's hit.
- **Drivetrain:** an engine torque curve with an idle governor, friction
  (engine braking) and a limiter; a clutch, automatic or by pedal; a
  manual or automatic gearbox; an open or limited-slip differential;
  brakes and a handbrake. They are solved together as bounded impulses,
  so an open differential gives both wheels the same torque, and a wheel
  on ice spins up.
- **Aero:** downforce at a front and a rear point and drag, each an area
  table by ride height (`aero_count`, `front_lift_area`, ...).

```aether
def = vehicle.default_vehicle_def()
def.chassis = chassis                  // a dynamic body with its mass set
// def.curve_rpm / curve_torque / curve_count, gear_ratios / gear_count, final_drive ...
car = vehicle.create_vehicle(world, def)   // null: a def out of range, a chassis not dynamic, a world that records
tyre_data = tyre.example_pac2002_235_60r16()   // or your tyre's coefficients
w = vehicle.default_wheel_def()
w.position = math.vec3(0.9, 0.38, 0.0)         // the suspension's top, chassis frame
w.tyre = tyre.magic_formula_model(&tyre_data)
vehicle.add_wheel(car, w)              // and the other three
vehicle.set_gear(car, 1)
vehicle.set_input(car, throttle, brake, steer)
state = vehicle.get_wheel_state(car, 0) // slip, load, forces, Mz, spin, patch sliding velocity
vehicle.set_wheel_tyre(car, 0, worn_model)    // a tyre changed as it heats, wears or deflates
vehicle.destroy_vehicle(car)                    // false, nothing done, while the world steps
```

A world snapshot does not hold the vehicle's own state (spin, slip,
engine, gearbox). Save it beside the snapshot with `save_state`:

- Into a new world (`snapshot.load_world`, in this process or another):
  rebuild the vehicle with `restore_vehicle`, add the same wheels and bars
  in the same order, and call `load_state`.
- In place (`snapshot.restore_world` on the car's own world, a rewind):
  the vehicle stays, with its listener; call `load_state` on it.

Loading a snapshot clears the vehicle joint's callbacks, which are the
saving process's addresses. Until `restore_vehicle` or `load_state`
binds them again, the joint does nothing. Either way the vehicle runs on
to the same bits.

**Recordings (#247).** A vehicle in a world that records is recorded
with it, and the replay makes its own vehicle and drives it to the same
bits (the replay's vehicles: `recording.player_vehicle(player, i)`):

- `create_vehicle` records the def and the anchor and joint ids it made
  (one record makes all three in the replay); `destroy_vehicle` records
  their end. A vehicle the world holds when the recording starts is
  recorded whole (def, wheels, bars, tyres, state).
- Before each step the vehicle compares itself with what the last step
  left and records what the host changed: only the controls (throttle,
  brake, steer, handbrake, clutch, gear) when that is all, the whole
  state otherwise, and the def, wheels, bars and tyres when any changed
  (a radius, a bar, a tyre's coefficients changed in place). A drive
  that moves the controls every step costs about 70 bytes a step for the
  car.
- A Magic Formula tyre is recorded with its coefficients and replays
  alone. A host's own tyre model is code: give the player a binder,
  `recording.player_set_tyre_binder(player, bind, context)`, which fills
  the model of a chassis's wheel; it is asked when the recording's model
  for that wheel changes. Without one the replay fails at that record,
  never plays a different car. Data the host changes inside its own model
  is not seen.
- The wheels' casts are the step's own work and are not recorded as the
  host's queries, nor is what keeps the car awake while its engine or
  wheels turn (#590). Seeking rebuilds the replay's vehicles from the
  keyframe.
- The state hash checked after each step takes in each vehicle's own
  state (#302), so a replay whose engine or wheels part from the
  recording is found at that step, before the difference reaches a body.
  A step listener of the host's can do the same with
  `physics_world.set_step_listener_hasher`.
- `restore_vehicle` is refused while the world records: restore, then
  start the recording.

**Moving ground (#248).** A wheel stands on whatever its ray finds
except the chassis: static, kinematic or dynamic. Every velocity the
wheel reads (the suspension's closing speed, the tyre's slip) is the
chassis point's over the ground point's, as PhysX's vehicle takes the
road's velocity from the hit actor, so a lift or a moving platform
carries the car. On a dynamic body the wheel's impulses also go on that
body, equal and opposite at the contact, and its velocity is read live in
the solve, as Jolt's wheels are two-body constraints: a car pushes a
trolley back as it drives off it, and loads a crate it stands on. The
suspension's length in the solve follows the ground point as it moves
within the step too (a deck falling under the car, a rising lift), not
the chassis alone. On an articulation's link the impulses go through
the tree's response, as a contact's on a link (PhysX's impulse
response), gathered up the link's path and moved into the whole tree
once at the end of each of the joint's passes (#297): a car drives a
floating trolley and its hanging arm back. The
vehicle's joint is then solved serially (in the overflow colour, which
runs on one thread before the colours and may touch a third body; see
`joint_set_solve_serially`), and the car and the body under it sleep and
wake together. On static and kinematic ground the joint keeps its colour
and every existing car gives the same bits. Measured
(tests/test_vehicle.ae): a parked car on a kinematic platform moving at
3 m/s moves with it, 0.27 mm along the deck after 3 s; a car driving off
on a free 2 t flatbed on a frictionless floor pushes the flatbed back,
the two keeping their momentum to 4e-6 of the car's, and the floor
carries both their weights to 0.1 %. On a 2 t trolley that is a
floating tree's root, with a 300 kg arm hung from it, the car and the
tree keep their momentum to 1e-5 of the car's; the same trolley
weightless in the air, nothing but the car touching it, falls with the
car's weight's impulse alone to 1e-6.

The car keeps its chassis awake while it has throttle, a shift under way,
the engine above idle or a wheel turning, as Jolt's does. Below
`low_speed` the tyre is a damper with no static friction, so a car held
on a slope by its brakes creeps while it is awake. It is still once it
sleeps, which it may: brakes alone do not keep it awake.

`aephysics.tyre` is the Magic Formula: Pacejka, *Tyre and Vehicle
Dynamics*, 3rd ed., 2012, section 4.3.2, in its 6.1 form and in the form
of the PAC2002 `.tir` property files. Its coefficients are a struct, named
as in the book and the files. It uses TYDEX signs, as the files are
measured. Set `mirrored` on a wheel that wears a tyre on the other side
from where it was measured. A host can supply its own tyre model through
`TyreModel`. The sine, arctangent and exponential are written in plain
arithmetic, so a lap gives the same bits on every platform.

## Ragdolls

`aephysics.human` is Box3D's ragdoll, grown for games: twelve capsule bones
(pelvis, two spine bones, the neck and head, thighs, calves, upper and lower
arms) on spherical and revolute joints.

```aether
figure = Human { bones: null, filter_joints: null, filter_joint_count: 0, friction_torque: 0.0, is_spawned: false }
human.create_human(&figure, world, feet_position, 5.0, 1.0, 0.7, 1, null)
// joint friction 5 N m, springs toward the standing pose at 1 Hz and a
// damping ratio of 0.7, and filter group 1 (see below)

pelvis = human.bone_at(&figure, human.BONE_PELVIS).body_id
human.destroy_human(&figure)
```

- **Masses.** The reference's, bone for bone: 146 kg in all at the default
  density, each calf's shin at that density and its foot at half, as Box3D's
  figure is built (#453; the calves were 3.7 kg light before, their shins at
  half and their feet at full).
- **Self-collision.** The lower spine and the thighs share the negative
  filter group of the index given, so they never collide with each other,
  and filter joints keep the other limbs that would clash apart. Give each
  figure its own index, or two figures' hips pass through each other.
- **Joint ranges.** By default the joints have a person's ranges: shoulders
  that reach overhead and turn 70 degrees inward and 90 outward, hips on an
  elliptical cone that turn 45 degrees each way, knees and elbows that
  never pass straight. Every joint's
  frames meet at the rest pose, so its angles are measured from the rest,
  the two sides are mirrors, and a joint spring holds the rest.
  Meeting the rest turns a frame but not its cone: the spine and the neck
  keep the reference's ranges, the trunk flexing 90 degrees over its two
  spine joints and extending 50 (a person's 80 and 25), the neck 40 and
  20. Each cone sits off the rig's own rest as the reference's sits off
  its rest, 10 degrees forward, so a fitted rig whose spine curves
  differently keeps the same ranges about its own posture.
  `human_tight_limits(shape)` puts Box3D's tighter ranges, and its own
  frames, on a figure's shape before `create_human_shaped`.
- **Feet.** With `figure.ankles = true` before creation, the feet are bones
  of their own on elliptical ankle cones, so a crouched figure's soles lie
  flat.
- **Head, clavicles, hands, spine_02.** `figure.head`, `figure.clavicles`,
  `figure.hands` and `figure.spine_02`, set before creation, add those
  bones at fixed indices (`BONE_HEAD` 14 to `BONE_SPINE_02` 19), each on a
  joint with a person's range. A figure with any of them has
  `MAX_BONE_COUNT` bones; a slot it was not given has no body, so a loop
  over `bone_count` asks `human_has_bone` first. They are made from the
  twelve and ride them through `human_fit_shape`; `human_fit_bone` puts
  one on a rig bone of its own.
- **Twisting elbows and knees.** `figure.twist = true` makes each a hinge
  that also turns about the bone: the forearm 80 degrees either way
  (pronation, supination), the shin 10. Its sideways swing is locked.
- **Light bones give on impacts.** Box3D's joints are soft, with a
  stiffness that goes with the mass they move. A hand pinned under the
  figure, or a head on its neck in a hard spin, overruns its limit for a
  few steps by up to half a radian at four sub-steps (eight halve it), and
  settles back within a few degrees.
- Every flag off, the figure is built and steps as before, bit for bit.
- **As one articulation.** `figure.articulated = true` before creation makes
  the figure one articulation (#475) in place of bodies and joints: the same
  bones, masses, ranges, springs and friction, and joints that cannot come
  apart. Dropped 168 times from 30 to 50 m onto a flat grid mesh at 60 Hz
  with four sub-steps, 53 jointed figures fall through the ground and none of
  the articulated ones; all of those come to rest and sleep.
  - It costs about 9 times a jointed figure's step, about 0.17 ms for twelve
    bones. Figures that do not touch are solved on different worker threads,
    a heap of them on one (#478). Use it for the figures that are seen
    closely or fall hard.
  - Its contacts and joints take two passes together a sub-step, with one
    iteration of the joints' rows in each (`TREE_PASSES`, #477).
    `body_set_solver_iterations` on every bone changes the passes.
  - Each bone's body is where the jointed figure's is, so code that reads
    bodies is the same. A bone has no `joint_id`: its joint is link
    `bone.link_index` of `human_articulation(&figure)`, with the
    articulation's setters.
  - A velocity or pose set on a bone's body is overwritten, as on any
    link's. `human_set_pose` and `human_set_bone_velocities` give the whole
    figure an animation's pose and motion, on either kind of figure.
    `human_set_velocity` also ends its turning and its joints' rates.
  - A foot or a hand caught between the ground and the figure's weight
    passes its range for a few steps on landing, by up to 0.52 radian over
    falls of 1 to 6.5 m at four sub-steps (0.45 with four passes, #477). The other joints pass
    theirs by under 0.05 in a fall from a metre, and by at most 0.24 in the
    falls from 30 to 50 m.
- **Pose drive.** Every joint has a spring toward a target
  (`human_set_joint_spring_hertz`, `human_set_joint_damping_ratio`) and a
  motor whose torque limit is the joint's friction
  (`human_set_joint_friction_torque`). Setting the targets from an
  animation each step drives the ragdoll.
- **Anchors.** `human_create_motor_anchors` hangs every bone from a
  kinematic anchor through a motor joint; move the anchors with
  `human_set_anchor_target` and the figure follows, with the world pushing
  back. `human_create_parallel_anchors` drives rotation only, so the figure
  falls while it keeps its shape. `human_align_spring` springs the pelvis
  upright.
- **A figure fitted to a rig.** `human_reference_shape` gives the figure as
  data, `human_fit_shape` moves its joints and bones onto a rig's
  skeleton, and `create_human_shaped` builds the fitted figure.
- **A rig's own hinge axes.** A fit keeps each elbow and knee axis where
  the reference's sits against the anatomy. A rig whose takes flex about
  their own axis passes it, in figure space, to `human_fit_hinge_axis`
  after `human_fit_shape` and before `human_anatomical_limits`. Both joint
  frames turn onto it, so the rest angle is kept, and the axis takes the
  old one's sign, so the range still bends the bone the same way. A
  twisting hinge bends about the same axis.

## Articulations

`aephysics.articulation` holds a tree of links in joint coordinates, as
PhysX's reduced-coordinate articulations: each joint's angle (or slide,
or rotation) and its rate are the state, and the links' poses follow
from them, so a chain cannot stretch or drift at any mass ratio. The
accelerations are Featherstone's articulated-body algorithm, O(links).

```aether
a = articulation.create_articulation(2, false)           // fixed to the world
up = Transform { p: math.vec3_zero(), q: math.quat_identity() }
articulation.articulation_add_link(a, 0 - 1, articulation.JOINT_REVOLUTE, math.vec3_axis_z(), up,
                                   1.0, math.vec3(0.0, 0.0 - 1.0, 0.0), math.mat3_zero())
articulation.articulation_set_joint_position(a, 0, 0.5)
articulation.articulation_step(a, 1.0 / 60.0, 4)
angle = articulation.articulation_get_joint_position(a, 0)
```

A link's frame is its joint's frame on the child side (a body may keep its
own: `articulation_set_child_frame`, below). Its mass, centre of
mass and inertia are given in that frame, and its joint frame is given in
its parent's frame. The joints are revolute, prismatic, spherical and
fixed. A floating articulation's first link is free: its pose and
velocity are the root's (`articulation_set_root_pose`,
`articulation_set_root_velocity`). Joint forces are
`articulation_set_joint_force`.

What it gives today (#252 part A), measured in tests/test_articulation.ae:
- The accelerations match a double pendulum's closed-form equations to
  1e-9.
- A compound pendulum's quarter period is within 0.2% of
  (pi / 2) sqrt(I / m g L).
- The joints of a 40-link chain holding 100 kg stay exactly where their
  frames put them.
- The explicit step is semi-implicit Euler taken to the implicit midpoint:
  the accelerations again at the mean of the old and new rates. Euler's
  step alone gains energy on any fast spin, by (h w)^2 / 2 a sub-step; at
  the midpoint five links spinning at 10 rad/s keep their energy to
  0.006% over a second, against +1.7%. The second pass reuses the
  articulated inertias, which depend on the poses alone, and passes the
  velocity terms only.
- A floating root moves in the world frame, its centre of mass by its
  velocity and its orientation by its angular velocity, as a body does,
  and the tree's linear momentum is held each sub-step to what gravity,
  the applied forces and the impulses gave it (to 1e-12).

**Heavy on light (#259).** A heavy weight on light links is stiff: a light
link's own rotation under the weight's pull is faster than an explicit
sub-step can follow. A 100 kg weight on 0.1 kg links, explicit at 4
sub-steps, gains energy without end. Two answers, as PhysX gives:
- The guards on the default explicit step. `articulation_set_joint_damping`
  damps every joint's rate (1/s, none by default), and
  `articulation_set_max_joint_velocity` caps it (100 rad/s by default,
  PhysX's), with an equal and opposite impulse on the joint's two links,
  so it only takes energy out and a floating tree keeps its momentum. The
  cap keeps a step that outruns its sub-steps finite; it does not make it
  right.
- The implicit step, `articulation_enable_implicit`: linearly implicit
  Euler in the joint coordinates, its derivatives by finite differences of
  the articulated-body algorithm. The heavy chain at 4 sub-steps holds for
  10 s with its energy never above where it started, and every joint where
  its frame puts it. It costs n + 1 accelerations and an n x n solve per
  sub-step for n degrees of freedom (the velocity terms), and n more a
  step: the position terms depend on the pose alone and are taken at a
  step's first sub-step and held to its end (#315), as PhysX takes its
  articulated inertias once a step. The 40-link heavy chain takes 0.67 ms
  per step, and a 25-link tree (78 degrees of freedom) 1.25 ms, against
  0.03 to 0.09 ms explicit. Use it for the rigs that need it. A loop that
  drives a sub-step's halves itself (`articulation_integrate_velocities`,
  `articulation_integrate_positions`) begins each step with
  `articulation_begin_step`, as `articulation_step` and a world do, to
  hold them; with no step begun they are taken every sub-step. Its position stiffness is taken at
  rest: the velocity terms' change with position is centrifugal, which
  the implicit step turns into a growth of 1 / (1 - (h w)^2), and a tree
  whose legs struck the ground at a run blew up through it.

The explicit step costs about 0.23 microseconds per link per sub-step on
one thread (bench/articulation.ae: a 100-link chain takes 0.09 ms per step
at 4 sub-steps). Against PhysX 5.13's articulations on the same scenes
([bench/RESULTS.md](../bench/RESULTS.md#articulations-against-physxs-2026-12-10-252)),
a free tree's sub-step costs a half to a third of PhysX's TGS sub-step,
while a tree on the ground cost about three times PhysX's until #271 made
it 1.6 to 2 times and #320 1.3 to 1.7 times, and PhysX's recommended single step blows up on the
ragdolls that four sub-steps hold.

### Joint limits, drives, friction and armature

A revolute, prismatic or spherical joint takes PhysX's joint rows
(#252 part C), solved in the joint's own coordinates:

```aether
articulation.articulation_set_joint_limits(a, elbow, 0.0, 2.4)            // rad, or m on a slide
articulation.articulation_set_spherical_limits(a, shoulder, 1.2, 0.0 - 0.6, 0.6)  // cone, twist range
articulation.articulation_set_joint_drive(a, elbow, 400.0, 40.0, 150.0, false)    // k, c, max force, acceleration?
articulation.articulation_set_drive_target(a, elbow, 1.1, math.vec3_zero())       // position, velocity
articulation.articulation_set_drive_target_rotation(a, shoulder, pose)            // a spherical joint's
articulation.articulation_set_joint_friction(a, knee, 5.0, 3.0, 0.2)              // static, dynamic, viscous
articulation.articulation_set_joint_armature(a, elbow, math.vec3(0.02, 0.0, 0.0)) // added to the joint's inertia
```

- **Limits** push only, and are speculative while open: a joint may close
  on its stop by the gap a sub-step and no further. A violated one is
  pushed out softly with Box3D's joint softness (60 Hz, damping ratio 2,
  `articulation_set_limit_tuning`), then relaxed without the push. Soft
  means a spring under load: a limp 25-link ragdoll (cone 1 rad, twist
  0.5) landing on its 10 kg torso goes past its limits by up to 0.23 rad
  for about four frames and is within 0.01 rad after 2 s. More
  iterations hardly change it (0.18 rad at 64): the rows converge, and
  the spring yields as the load over its stiffness. At 120 Hz it is
  0.09 rad. A
  spherical joint's cone holds the angle between the joint frame's z and
  the child's; its twist range holds the turn about the child's z, each
  row along its angle's own gradient (the twist's is the child's z only
  while the joint is not swung, #329).
- **Cone shapes** are the spherical joint's (#475):
  `articulation_set_cone_axis` tilts the cone's centre off the frame's z
  (the twist is read from there too), `articulation_set_cone_ellipse`
  narrows it across its major axis, and `articulation_lock_cone_minor`
  holds the child's z in the plane of the two, for an elbow that bends and
  turns but never bends sideways.
- **Drives** are PhysX's implicit springs: the impulse that, with the rate
  it leaves, meets `k (target - q) + c (target rate - rate)`, so a drive a
  thousand times stiffer than the step could follow explicitly lands on
  its target without overshoot. An acceleration drive scales by the
  joint's response, the same motion whatever it carries. A force cap
  holds the impulse to `max_force h`.
- **Friction** is PhysX 5.13's: held still while the effort that would
  stop the joint is within the static effort, otherwise held to the
  dynamic effort plus the viscous coefficient times the rate.
- **Armature** is added to the joint's inertia S^T I^A S, as a motor's
  rotor reflected through its gearbox adds to a robot joint. It needs no
  rows.

A joint impulse is the articulated-body algorithm's generalised force:
`articulation_propagate_joint_impulse` starts the backward pass at the
joint, so its parent takes the equal and opposite impulse and the tree's
momentum is unchanged.

A pass over the rows is one sweep down the tree (#279, as PhysX's
`solveInternalJointConstraintRecursive`), and exact Gauss-Seidel:
- Each sub-step, every visited link's response to an impulse on it, the
  whole tree moving, comes from its parent's in one step (Featherstone's
  inverse operational-space inertia,
  Omega = P X Omega_parent X^T P^T + S D^-1 S^T), and with it the joint's
  response and its link's to a joint impulse: O(n), against a test
  impulse's walk to the root for each joint.
- Going down, a link's change of velocity is the articulated-body
  algorithm's forward pass from its parent's, exact while nothing below
  it has moved. Its joint's rows are solved one after another on that
  rate against the joint's response, and move the link by its response.
- Each child's subtree hands its impulse back up as the backward pass
  would; a link with more children to visit moves by its own response to
  it, so the next child starts from the velocities the impulses so far
  left.
- One forward pass at the end puts the pass's impulses on every link.
  Links with no rows at or below them are not visited, and a pass whose
  rows all held (open limits) moves nothing.

Measured in tests/test_articulation_rows.ae:
- A joint impulse matches the mass matrix's inverse on a double pendulum
  to 1e-9, and leaves a floating pair's momentum to 1e-12.
- Armature: a pendulum's quarter period within 0.2% of
  (pi / 2) sqrt((I + armature) / m g L).
- A pendulum let go at 1 rad against a stop at -0.3 rad never passes it
  by 5 mrad, gains no more energy than the free swing's own semi-implicit
  wobble, and swings back lower. A block sliding down a slope rests on its
  stop within 2 mm, its impulse m g sin 45 a sub-step.
- A spherical joint's 0.6 rad cone holds a falling link below 0.61 rad,
  and its 0.2 rad twist range holds a spinning one below 0.205 rad, swung
  0.8 rad too. A limp ragdoll (25 links, a 1 rad cone and a 0.5 rad twist
  on every ball joint, no drive) falls for 10 s on its limits with no
  energy made and every cone within 0.05 rad.
- A drive follows the damped spring's closed form to 14 mrad over 2 s at
  8 sub-steps, halving at 16 (first order, as an implicit drive is); at
  k = 1e7 it lands on its target with no overshoot.
- Static friction holds a pendulum level against 20 N m and lets it go
  at 15; dynamic and viscous friction give a slide's exact rate and its
  terminal one.
- One sweep equals the same rows solved a joint at a time, depth first,
  each through the tree (to 1e-12, on a branched floating tree whose
  depth-first order is not its index order); the responses from Omega
  match test impulses to 1e-9 on trees with every joint kind; a tree built
  level by level moves as one built limb by limb.

The standalone step solves the rows four times with their push and four
without (`articulation_set_joint_iterations`). A powered ragdoll (25
links, a drive, a cone and a twist on every joint) takes 0.135 ms per step
at 4 sub-steps, against 0.03 ms unpowered, and a 100-link chain with a
limit on every joint 0.27 ms against 0.09 ms (bench/articulation.ae;
before the sweep, 0.51 and 0.69 ms). At one iteration a pass, PhysX's
like-for-like budget, they take 0.072 and 0.159 ms, less than PhysX's
TGS at 4 sub-steps (0.101 and 0.191 ms, #316).

The rows' responses are taken once a step, on the articulated inertias at
its start, by `articulation_prepare_joint_rows`, as a world's are and as
PhysX's are; the impulses still go through the tree on each sub-step's
inertias, so a tree's momentum holds. What the rows read from the pose (a
spherical joint's cone axis, a tendon's length, a spatial tendon's
segments) is taken each sub-step after the first by
`articulation_refresh_joint_rows`.

### Mimic joints

A mimic joint (#290, PhysX's `PxArticulationMimicJoint`) holds two
revolute or prismatic joints of one tree to
`q_a + gear q_b + offset = 0`: meshed gears, a rack and pinion, a
gripper's fingers closing together.

```aether
m = articulation.articulation_add_mimic_joint(a, pinion, rack, 0.0 - 1.0 / radius, 0.0)  // the rack at radius times the angle
articulation.articulation_set_mimic_gear(a, m, gear, offset)
articulation.articulation_set_mimic_compliance(a, m, 4.0, 1.0)   // a 4 Hz spring, critically damped, instead of rigid
impulse = articulation.articulation_get_mimic_impulse(a, m)      // on joint A over the last sub-step; gear times it on B
```

- It is solved with the joint rows, ahead of them, as PhysX orders it
  (with the tendons, before friction, drives and limits). Rigid, a
  violation is pulled back with the limits' softness and the relax pass
  holds it; compliant, it is a spring in both passes, as a drive is.
  PhysX's natural frequency is 2 pi `hertz`: its erp / dt and
  1 / (r + cfm) are the soft step's bias rate and mass scale over r, so
  the same values give the same motion.
- Its mass is 1 / r with r = J M^-1 J^T, J = [1, gear]. PhysX takes r
  from four test impulses (rAA, rAB, rBA, rBB); here one test impulse,
  J^T itself, goes up both joints' paths and the rates' change comes down
  them, O(depth).
- A pass gathers each mimic joint's impulse up its two paths as a
  deferred impulse (the contacts' #271 machinery, joint shares where a
  contact has link ones) and reads the next one's rates through them, so
  the pass is exact Gauss-Seidel at O(depth) a joint, and one forward
  pass at its end moves the tree. Applying each through the whole tree
  had cost 0.76 ms a step on a 32-wheel gear train; deferred it costs
  0.08 ms, the same as PhysX's (bench/RESULTS.md).
- A spherical joint takes none: its position is a rotation, not an angle
  about an axis. The mimic joints are in the articulation's state, so
  snapshots, body sets and recordings carry them.

Measured in tests/test_articulation_mimic.ae:
- The response equals J M^-1 J^T from a double pendulum's mass matrix to
  1e-12.
- Two wheels geared 2 to 1 under a torque on one, a rack and pinion, and
  a train of 8 wheels each turn as one inertia (I_a + I_b / 4,
  I + m R^2, 8 I): within 0.5% of the closed form after 1 s (the
  semi-implicit step's own t (t + h) / 2), the coupling held to 3e-5 rad.
- A jolt of 5 rad/s on the train's first wheel keeps the train's
  momentum along the meshes to 1e-12 and is shared out in one step at 8
  iterations to within 4.6% of each wheel's 5/8 rad/s (Gauss-Seidel's
  convergence over a chain of 7 couplings; without reading each joint's
  rates through the impulses before it, 12.6%).
- A 0.2 rad violation: rigid, gone in 0.5 s; a 2 Hz undamped spring
  crosses zero at 0.127 s (a quarter period, 0.125); critically damped,
  it never passes zero.
- The same in a world, and through bytes bit for bit.

### Fixed tendons

A fixed tendon (#252 part F, PhysX's `PxArticulationFixedTendon`) is a
length over revolute and prismatic joints of one tree,
`L = sum c_i q_i + offset`. A spring pulls it to a rest length, and a
second spring pushes it back into a range from outside. Uses: fingers
that curl together off one cable, a car's linked steering, a wire-driven
arm.

```aether
t = articulation.articulation_add_fixed_tendon(a, stiffness, damping, limit_stiffness, rest_length, low, high, offset)
articulation.articulation_add_fixed_tendon_joint(a, t, knuckle, 1.0)    // c = 1
articulation.articulation_add_fixed_tendon_joint(a, t, middle, 0.6)     // the next joint curls 0.6 as far
articulation.articulation_set_tendon_rest_length(a, t, 0.8, 0.0)        // reel the cable in
articulation.articulation_set_tendon_limits(a, t, 0.0, 1.5, 2000.0)     // 0 stiffness: no limit
length = articulation.articulation_get_tendon_length(a, t)
impulse = articulation.articulation_get_tendon_impulse(a, t)            // along L over the last sub-step; c_i times it on joint i
```

- It is one row along J = c over the joints' rates. The joints feel
  tau_i = -c_i (k (L - L0) + d dL/dt): the cable's energy, exactly.
  PhysX splits a tendon into one row per joint, each with its own
  response and a user-given 1 / c_i, and averages the length error over
  the joints. Here a tendon at rest holds each joint's gravity torque to
  c_i k (L0 - L), and the stiffness means the same thing however many
  joints the tendon has.
- The spring is the drives' implicit spring (PhysX's
  `computeSpringParams`). The limit is the same spring with
  `limit_stiffness` and the tendon's damping, outside [low, high] only,
  and it only pushes back. Inside the range it applies nothing, to the
  bit. With `limit_stiffness` 0 there is no limit, as in PhysX.
- The damping acts on dL/dt everywhere, as PhysX's does, not only near
  the rest length.
- The tendons are solved with the joint rows, ahead of the mimic joints
  and of friction, drives and limits, in PhysX's order. They share the
  mimic joints' deferred pass: each tendon reads dL/dt through the
  impulses before it, and its response r = J M^-1 J^T is one test impulse
  up every joint's path, O(joints x depth).
- PhysX makes a tendon a tree of tendon joints that follows the
  articulation's tree, with a root joint whose coordinate does not count.
  That tree is how its solver walks the joints; the length depends only
  on the set of joints and coefficients, so here a tendon is a flat list.
- A spherical joint takes none: its position is a rotation, not an angle
  about an axis. Tendons are in the articulation's state, so snapshots,
  body sets and recordings carry them.

Measured in tests/test_articulation_tendons.ae:
- The response equals J M^-1 J^T from a double pendulum's mass matrix to
  1e-12.
- Two wheels tied by a tendon of 200 N m/rad under a torque on one: B
  lags A by the spring's static deflection, I_B tau / ((I_A + I_B) k), to
  1%. Momentum stays at tau t to 1e-9, so the tendon is internal.
- A double pendulum hung on a tendon L = q0 + 0.5 q1 settles where each
  joint's gravity torque is c_i k (L0 - L), to 1e-4 N m.
- A limit of 500 N m/rad at [-0.2, 0.2] leaves a wheel turning bit for bit
  as one with no tendon until it reaches 0.2, then holds it at
  0.2 + tau / k_l to 1e-6. The low side holds the other way.
- The same in a world: through a snapshot bit for bit, recorded with a
  rest length reeled in, and replayed without diverging. Stopped, the
  tree sleeps, and reeling the tendon in wakes it.

On the gear train of 32 wheels with a tendon for each mesh (bench/RESULTS.md),
a step costs 0.087 ms against PhysX's 0.098 at the same 4 sub-steps, and
the tendons stretch to 1.03 times their static deflection against
PhysX's 1.85.

### Spatial tendons

A spatial tendon (#252 part F, PhysX's `PxArticulationSpatialTendon`) is
a cable through points on links of one tree: a tree of attachments from
one root, each a point in its link's frame with a coefficient. A leaf's
length is the tendon's offset plus, along its path from the root, each
attachment's coefficient times its distance from its parent's point. A
spring pulls each leaf's length to its own rest length, and a second
spring pushes it back into the leaf's range from outside. Uses: a muscle
over a joint, a cable over pulleys (a coefficient of 2 is a block and
tackle), a bungee between two limbs.

```aether
t = articulation.add_spatial_tendon(a, stiffness, damping, limit_stiffness, offset)
root = articulation.add_tendon_attachment(a, t, 0 - 1, frame, anchor, 1.0, 0.0, low, high)   // the root first
pulley = articulation.add_tendon_attachment(a, t, root, frame, wheel_top, 1.0, 0.0, low, high)
leaf = articulation.add_tendon_attachment(a, t, pulley, hook, eye, 2.0, 4.0, low, high)        // counted twice, rest 4 m
articulation.set_attachment_rest_length(a, t, leaf, 3.5)                                       // reel it in
length = articulation.get_attachment_length(a, t, leaf)     // from the joint positions as they are
impulse = articulation.get_attachment_impulse(a, t, leaf)     // along the leaf's length over the last sub-step
```

- Each leaf is one row along the derivative of its length over every
  segment of its path, J = sum c_i n_i (v_i - v_parent) at the points, so
  each link feels the cable's tension along the cable at its point: the
  cable's energy, exactly. PhysX's row runs from the root's link to the
  leaf's link along the last segment only, which is the same for a
  straight cable and not for one that turns over a pulley.
- The spring, the limit and the damping are the fixed tendons' (the
  drives' implicit spring), with the tendon's stiffness, damping and
  limit stiffness and the leaf's rest length and [low, high]. The root's
  rest length and range are not used, and nor is an attachment's while
  it has attachments under it.
- The leaves are solved after the fixed tendons, in the same deferred
  pass: each leaf reads its rate through the impulses before it, and its
  response is one test impulse along every segment of its path,
  O(segments x depth). Leaves of one tendon that share segments are
  solved one after another, Gauss-Seidel.
- The offset counts once, whatever the root's coefficient (PhysX
  multiplies it by the root's).
- Spatial tendons are in the articulation's state, so snapshots, body
  sets and recordings carry them.

Measured in tests/test_articulation_spatial_tendons.ae:
- A cable from a frame to a point off a pendulum's centre: the leaf's
  response is c^2 (n . (z x p))^2 / I, the cable's lever arm over the
  pendulum's inertia, to 1e-12. Between two pendulums turned to 0.4 and
  -0.3 rad, both ends' lever arms over their inertias, to 1e-12, and a
  cable pulled short turns them toward each other.
- A 2 kg weight on a slider hung on a cable of 400 N/m settles where
  k (L - L0) = m g, to 1e-6 m, and the leaf's impulse is m g h.
- A block and tackle (the last segment counted twice, an offset of 0.25)
  holds the weight at 2 k (L - L0) = m g, to 1e-6 m.
- Two leaves of one cable with rest lengths 2 and 2.5 each hold their own
  weight, 0.5 m apart, to 1e-6 m.
- A limit of 1000 N/m at [0, 2] applies nothing, to the bit, while the
  falling weight's cable is inside it, then holds it at 2 + m g / k_l.
- A floating tree pulled together by a cable between off-centre points
  keeps its momentum to the floating step's own drift (7.4e-6; a joint
  drive moving the same slider drifts it by 3.3e-3, #309).
- The same in a world: through a snapshot bit for bit, recorded with the
  cable reeled in, replayed without diverging, asleep at rest and woken
  by a new rest length.

On 32 weights each hung on a block and tackle (bench/RESULTS.md), a step
costs 0.109 ms and each cable settles to the length its spring gives to
round-off; PhysX's ends 3 mm off at its default (0.034 ms) and at
4 sub-steps of 4/1 iterations (0.138 ms).

### Inverse dynamics

For motion control (#252 part D, PhysX's `computeJointForce`,
`computeGravityCompensation`, `computeCoriolisCompensation`,
`computeGeneralizedExternalForce`, `computeMassMatrix`,
`computeDenseJacobian`, `computeCentroidalMomentumMatrix`). Results go into
caller-owned float arrays, the degrees of freedom laid out as PhysX lays
them: a floating root's 6 first (its spatial velocity in its own frame,
angular then linear), then each joint's in link order (1 for a hinge or a
slide, 3 for a ball joint, 0 for a weld).

```aether
n = articulation.articulation_dof_count(a)
tau = basics.alloc(n * 8)
articulation.articulation_gravity_compensation(a, tau)   // G: holds the pose at rest
articulation.articulation_set_dof_forces(a, tau)         // as the joints' forces
m = basics.alloc(n * n * 8)
articulation.articulation_mass_matrix(a, m)              // M, row-major
```

- `articulation_inverse_dynamics(a, qdd, tau)`: the forces that give the
  accelerations `qdd` from the state as it is, against gravity and the
  links' applied forces, `M qdd + C + G - J^T f`, by the recursive
  Newton-Euler algorithm. `articulation_joint_force_for` is `M qdd` alone,
  `articulation_coriolis_compensation` the velocity terms,
  `articulation_generalized_external_force` the applied forces'.
- `articulation_mass_matrix`: M by the composite rigid-body algorithm,
  armature on the diagonal. It is taken in one frame, the world's axes
  about the first link's origin, where a subtree's inertia is the sum of
  its links' (ten numbers each) and each column's force needs no carrying
  up its path (#317).
- `articulation_jacobian`: 6 rows a link, its world angular velocity and
  its centre's world velocity per unit rate, so `J qdot` is
  `articulation_link_velocity`.
- `articulation_center_of_mass`, and
  `articulation_centroidal_momentum_matrix`: A with `A qdot` the angular
  momentum about the centre of mass and the linear momentum, and its bias
  `A' qdot`.
- `articulation_get_dof_velocities`, `articulation_get_dof_accelerations`
  (the last forward dynamics') and `articulation_set_dof_forces` move dof
  vectors in and out.

Drag and joint damping are not in them, as in PhysX's. Call them between
steps.

Measured in tests/test_articulation_dynamics.ae, on a tree of every joint
kind, fixed (with armature) and floating, posed and moving:
- The inverse dynamics of the articulated-body algorithm's accelerations
  give back the joint forces to 1e-9, and so does M qdd + C + G.
- M is symmetric, positive definite, and qdot^T M qdot / 2 is the kinetic
  energy with the armature's; a double pendulum's M and G are their closed
  forms to 1e-12.
- Gravity compensation holds an arm out for 2 s within 1e-9 rad; Coriolis
  compensation leaves a spinning arm unaccelerated.
- J qdot is every link's velocity to 1e-12, and an applied force's
  generalised force is -J^T f.
- A free tree's centroidal momentum is its links' about the centre of
  mass, and `A qdd + A' qdot` is nil at the accelerations it takes.

On the 25-link tree (78 degrees of freedom) a call takes 1.2 us for the
inverse dynamics, 0.9 us for gravity compensation, 3.3 us for M and 5 us
for the Jacobian (bench/articulation.ae); PhysX's take 2.25, 0.87, 3.44 and
4.95 us.

### Articulations in a world

`dynamics.add_articulation` puts an articulation in a world: each link
becomes a dynamic body, which takes shapes, collides, carries contacts and
takes impulses as any body does (#252 part B).

```aether
index = dynamics.add_articulation(world_id, a)
torso = dynamics.articulation_link_body(world_id, index, 0)
dynamics.create_hull_shape(torso, &shape_def, box)
physics_world.step(world_id, 1.0 / 60.0, 4)
dynamics.remove_articulation(world_id, index)
```

A link's body has the joint's frame unless the joint is given a frame on
the body, PhysX's `setChildPose`:
`articulation_set_child_frame(a, link, frame)`, before the articulation is
added. The body then keeps the frame its shapes were made in, and
`articulation_body_transform` is its pose. After setting joints or the root
of an articulation in a world, `dynamics.articulation_place_bodies` moves
the bodies there at once; otherwise they follow in the next step.

The articulation steps inside the world's sub-steps: its velocities after
the bodies' velocities, its poses after theirs, and the links' bodies
written from it each time. A contact on a link is solved against the
link's response in the tree, the 6x6 world-frame response to an impulse
there that Featherstone's propagation gives, so a ball striking a link
moves the whole tree and keeps the momentum, and an elastic ball
rebounds off a hinged rod by its effective mass, I / d^2. A pass over the
contacts on links gathers each impulse up its link's path to the root
alone, reads a link's velocity down its path through what is gathered,
and moves every joint and link body once at the pass's end, as PhysX's
deferred impulses do (#271): the same velocities as applying each impulse
through the whole tree at once, at O(depth) a contact where that was
O(links). The responses come from every link's inverse operational-space
inertia (Omega), taken in one pass over the tree at each pose and shared
by all the contacts and joints on it, where each side took six test
impulses along its path. Together they halved the cost of a tree in a
world: 0.44 to 0.21 ms a step on the ground, 1.10 to 0.46 ms under a
pile of 64 boxes (bench/articulation.ae). A link's mass,
gravity scale and forces come from its body at each step, and an impulse
on its body (`body_apply_linear_impulse` and the rest) goes into the tree.

A link's body takes joints to other bodies: weld, revolute, spherical,
prismatic, distance, motor, parallel, wheel and filter joints, with their
limits, springs and motors (#268); a joint on a lone link moves as on a
plain body, to 0.2 mm and 2e-4 rad over 1 to 2 s. A prop welded to a hand, a
box hung from an arm, a door hinged to a robot's link, a hand pulled to a
target by a motor joint's spring:

```aether
weld = dynamics.default_weld_joint_def()
weld.base.body_id_a = dynamics.articulation_link_body(world_id, index, hand)
weld.base.body_id_b = prop
weld.base.local_frame_a = grip
dynamics.create_weld_joint(world_id, &weld)
```

Each kind keeps its own blocks (the weld's rotation then its point, the
hinge's axial rows, its perpendicular pair, its point), with the link's
response in place of a body's mass: an angular block's mass is taken
against the sides' responses to a torque, a point block's against their
point responses, and the impulse goes into the tree. So the rigid relax
pass leaves a ball joint's anchors on an arm moving together to 2e-6 m/s,
where the link's free-body mass left 6e-4. The responses are taken again
each sub-step: taken once a step, a tree holding a welded ball went to NaN
on landing.

**Self-collision and loops (#267).** Links of one articulation pass
through each other until it is turned on, as in PhysX:

```aether
dynamics.articulation_set_self_collision(world_id, index, true)
```

A link never collides with its parent, as in PhysX: they meet at the
joint. Other pairs of links collide, each contact between two links of the
tree solved with their coupled response. An impulse on one link moves the
other through the tree (its cross response, one propagation over both
links' paths to the root; the way back is its transpose), so the
contact's mass is J R J^T over both, less what each impulse does to the
other side. An elastic arm striking its own root reverses its approach at
once and keeps the tree's energy to 1% at 60 Hz. Each side's response alone
loses 29%. Turning it off destroys the contacts between the links.

The same coupling lets a joint close a loop through one tree: a ball joint
from the last of three hinged rods back to the first holds a rigid
triangle, hung or spinning afloat. A loop leaves directions neither side
can move along (a planar loop's out of its plane), so a block that loses
rank is solved within its range: Cholesky with complete pivoting, the
directions it drops given no impulse.

Two links of one tree in a contact or a loop have their responses taken
again after each sub-step's positions, the pose their relax impulses go
through. Near a jammed pose (legs straight along the contact's normal)
the response changes sharply, and an impulse sized for the sub-step's
start over-relaxes: a ragdoll folding onto itself gained 1120 J after
landing. Taken again, its total energy never rises.

Links hinged inside another link, or lying along each other, can never be
pushed apart. The bench's ragdoll first hung that way, colliding with
itself, went to NaN by step 82: the push out of a contact a joint holds
shut takes impulses without bound (6300 J in its first step) and the tree
spun up to 415 m/s. Two of PhysX's guards on links bound it (#274), and it
now settles within 3 s, explicit or implicit:
- Constraint force mixing on contacts between two links of one tree:
  0.025 of the links' largest response to a force is added to each such
  row's (PhysX's `cfmScale`), so no impulse is past 40 times what a link's
  own mass would take. PhysX has no term for it in the impulse, so it
  under-relaxes the row and leaves its solution where it was; the
  restitution pass takes the exact mass back. Its first step is 33 J.
- Every link held to its world's speeds, as a body is: its centre to the
  world's `maximum_linear_speed` (400 m/s) and its spin to a quarter turn
  a step, by a force through the tree that brings it back within the
  sub-step (PhysX's link caps, 100 m/s and 50 rad/s).
Either alone is not enough: without the caps the tree still reaches NaN,
without the mixing its first step is 4500 J. Hang limbs clear of the
torso all the same, or filter such pairs with the shapes' filter groups:
a contradictory start is flung once before it settles.

A link takes its body's damping (`body_set_linear_damping`, the angular
one) as a force through the tree, slowing a lone link as a body by
1 / (1 + h c) a sub-step. On an articulation of its own,
`articulation_set_link_damping` and `articulation_set_link_max_velocity`
set a link's damping and held speeds (none by default; PhysX's link
defaults are 0.05 and 100 m/s, 50 rad/s). The drag is taken at the
velocities a sub-step begins with, as a body's damping: taken again at
the explicit step's midpoint, a link held to 47 rad/s came out at 63.5.

A world solves an articulation's joint rows with its articulated
contacts: prepared once a step, warm-started each sub-step, then solved
with their push and relaxed, the articulation's iterations each pass. A
three-link arm on stiff drives holds its targets within 3 mrad under
gravity, and friction holds it once the drives are off
(tests/test_articulation_world.ae). In a world the powered ragdoll takes
0.39 ms per step.

Contacts and joints on links are solved in the solver's serial overflow,
after the plain ones, so worlds without articulations step as before, bit
for bit.

**Sleep (#269).** A tree is one island: once its slowest link has been
under its body's sleep threshold for the world's time to sleep, the whole
tree falls asleep, its rates zeroed, and it costs nothing until it wakes.
The bench's ragdoll, its joints damped, dropped on the ground is asleep
by about 5.3 s: over 10 s it takes 0.17 ms a step where it took 0.33
awake. Undamped, the first link of each limb spins about its own axis
between two frictionless ball joints for ever, and like a spinning body
it never sleeps: give a ragdoll's joints damping or friction. It wakes
whole as a body does: a contact beginning, a joint, an impulse on a link's body,
`body_set_awake`, or at once:

```aether
dynamics.wake_articulation(world_id, index)
```

The articulation's own setters (joint positions, rates and forces, drive
targets and gains, limits, the root's pose and velocity, gravity,
impulses) wake a sleeping tree at the next step's start, as PhysX's
autowake does. Only a change wakes it: a host that sets the same drive
target every frame lets its arm sleep once it is there. A world with
`enable_sleep` off, or a link whose body has sleep turned off
(`body_enable_sleep`), keeps its tree awake. A link's sleep velocity
measures its spin over its shapes' extent; a link with no shapes (a
gear, a driveline's shaft, a robot's inner link) measures it over the
box its mass and inertia give (#291), so a shapeless wheel turning about
its own centre keeps the tree awake. A plain shapeless body keeps
Box3D's zero extent.

**Custom joints on links (#277).** A custom joint's callbacks reach its
two bodies through a `CustomPair`, the same operations the built-in kinds
use on links, so one callback works on plain bodies and links alike:

```aether
p = joint_solver.custom_pair(base, ctx)               // the sides, their velocities
k = joint_solver.custom_pair_point_matrix(&p, r_a, r_b) // a ball's block (custom_pair_mass: one row, custom_pair_turn: angular)
joint_solver.custom_pair_push(&p, impulse, r_a, r_b)    // on B at r_b, its negative on A at r_a
joint_solver.custom_pair_twist(&p, angular_impulse)
joint_solver.custom_pair_finish(ctx, &p)                // a body's into its state, a link's into its tree
```

Between plain bodies the pair is the bodies' inverse masses and inertias,
no dearer than a callback's own arithmetic. On a link it is the link's
response in its tree, so an impulse on it moves every link. A link's
response changes with the tree's pose, so a callback on links takes its
masses in its solve. A callback that writes the body states itself still
works on plain bodies only. A ball joint written this way swings a lone
link exactly as it swings a body of the same mass, and holds a five-link
chain by its tip to 1 cm while the chain swings down
(tests/test_articulation_world.ae). The vehicle is such a callback, so a
car drives on a link chassis (below).

## Cloth

`aephysics.cloth` is PhysX's deformable surface, on the CPU: a triangle mesh
whose vertices are particles. It stretches, bends, takes the wind, lies on
every kind of shape and pushes dynamic bodies back.

```aether
def = cloth.def()
def.vertices = vertices            // Vec3[vertex_count], where it is at rest
def.vertex_count = vertex_count
def.indices = indices              // int[3 * triangle_count]
def.triangle_count = triangle_count
flag = cloth.create(&def)          // null for a mesh it cannot use
cloth.pin(flag, 0, cloth.place(flag, 0))

while running {
    cloth.step_in(world, flag, wind, 1.0 / 60.0, 4)   // just before the world
    physics_world.step(world, 1.0 / 60.0, 4)
}

cloth.destroy(flag)
```

The mesh is copied, so the arrays can go after `create`. Its fields, with
their defaults:

| field | default | meaning |
|---|---|---|
| `density` | 0.2 | kg/m²: a light fabric; denim is 0.4 |
| `stretch` | 5000 | N/m, Young's modulus times the thickness: a metre wide strip loaded with 1 kg/m stretches 0.2% |
| `bending` | 1e-4 | N m, how stiffly it folds |
| `internal` | 0.004 | s, damping along the edges: takes out stretching's ringing, not the sheet's swing |
| `damping` | 0 | 1/s, of all its motion |
| `drag`, `lift` | 1, 0.4 | the air's force on a triangle, along the flow and across it |
| `thickness` | 0.01 | m, how far off a shape its particles stay |
| `friction` | 0.5 | against a shape, the root of its product with the shape's |
| `filter` | all | the `QueryFilter` of what it meets |
| `apart` | 0 | m, how far apart its own layers stay; 0 is a cloth that passes through itself |
| `meets` | false | it meets the other cloths and the [soft solids](#soft-solids) of its `step_all` that have it set too |
| `sleep` | 0.05 | m/s, slower than this everywhere for half a second it falls asleep; 0 never |

On a triangle of area `A` in a flow of speed `v` that meets it at an angle
`a` from edge on, the air pushes with `0.5 * 1.225 * A * v^2 * drag * sin a`
along the flow and `0.5 * 1.225 * A * v^2 * lift * sin a * cos a` across it.
Still air slows it by the same rule.

**Holding it.** `pin(k, i, at)` holds vertex `i` at a place, and called
again moves it there over the next step; `unpin(k, i)` lets go.
`tie(k, i, body, at)` holds it to a point of a body, given in the body's
frame: a flag to a moving pole, a banner under a crane's hook, a sheet
between two crates. A dynamic body bears what it pulls with. `untie(k, i)`
lets go, and so does destroying the body. `tie_force(k, i)` is what a tie
pulled its vertex with over the last step, in N, and
`set_tie_strength(k, i, most)` lets it break by more than `most`: a net torn
off its posts. `is_tied(k, i)` tells.

**Bodies.** `step_in` steps the cloth just before the world's step of the
same length, in the world's gravity. What it gives a dynamic body is a force
and a torque on it for that step, so a ball thrown into a hanging sheet and
the sheet keep their momentum between them. A body it bears can go to sleep,
and wakes when its load changes by more than 1 m/s² of its mass, or the
cloth lets go of it. Shapes that are sensors are passed through.
`step(k, gravity, wind, dt, substeps)` steps a cloth on its own, meeting
nothing.

**What it pushed.** A cloth raises no contact events. After `step_in` or
`step_all`, `push_count(k)` is in how many places it pushed dynamic bodies in
that step, 0 where it slept, and `push(k, i)` is one of them: the body and
shape, the point in the world, the normal from the cloth to the body, the
impulse on the body in N s, and how fast the two closed there when the step
began. Add them up for a sound, or press a dent in at each.

```aether
i = 0
while i < cloth.push_count(k) {
    hit = cloth.push(k, i)
    // hit.body, hit.shape, hit.point, hit.normal, hit.impulse, hit.speed
    i = i + 1
}
```

**Sleep.** Once all of it has been slower than `sleep` for half a second, and
nothing awake is near, a cloth stops, and `step_in` and `step_all` only look
whether it should go on: about 1 us a step instead of 0.9 ms for a cover of
289 vertices, 2.5 us instead of 4.8 ms for one of 1,089. It wakes when an awake or moving body comes near, a shape about it
or a body it is tied to is moved, added or taken away, gravity or (if air
acts on it) the wind is another, or it is pinned elsewhere, untied or given a
speed. A flag in a wind stays awake, and so does one whose wind changes every
step. `is_awake(k)` tells, and `wake(k)` is for what it cannot see, such as a
shape's friction changed. In a world with sleep off it never sleeps, nor when
stepped by `step`. `sleep(world, k, wind)` puts one to sleep where it stands,
without speed, so that a scene can begin with many at rest: place it as it
would lie, for it settles only when it wakes. It is false, and the cloth awake,
with something awake near, a dent coming back or a pin still to be moved.

**What it touches.** Its vertices stay `thickness` off every kind of shape.
Its triangles meet the convex ones (all but meshes, height fields, compounds
and triangle sources) from half of that on, so a ball, a box's corner or a
thin rod narrower than a cell is caught between vertices. A mesh's or height
field's own peaks can still poke through between them: give the sheet cells
smaller than those. A small body fast enough to cross several cells in a step
can get through a coarse sheet: a 4 cm ball at 8 m/s is caught by 25 cm
cells, and at 20 m/s is not.

**Saving it.** A cloth is the program's and not the world's, so a world
snapshot does not hold it. Save it beside the snapshot, between two steps:

```aether
state, size = cloth.save_state(flag)
// ... later, with the world restored, or loaded into a new one
ok = cloth.load_state(flag, world, state, size)
cloth.free_state(state, size)
```

The cloth loaded into is the same one, for a rewind, or one created from the
same mesh and settings. Where its vertices are and go, which are pinned, its
ties and what it touches and bears come back, and it runs on to the same
bits. The mesh and settings are not in the bytes. `load_state` returns false
and changes nothing for bytes that are damaged or of another mesh.

**Against itself.** With `apart` set, its layers meet: it folds, lies in a
heap, and one part slides on another by `friction`. Parts within twice `apart` of each other in the mesh as given count as
neighbours and never push each other, so lay layers out farther apart than
that, and keep `apart` below half a cell. 1 to 2 cm suits cells of 5 to 10.
A layer thrown at 50 m/s stays on its side. Pressed layers can keep a vertex
or two stirring by a tenth of a millimetre a sub-step; a `damping` of 1
quiets them. It costs: a heap takes 4 times what the same sheet takes without
it at 170 to 440 vertices, and 8 times at 1,700 (58 ms a step on one worker,
less than half of that on four), so leave it
off where a cloth hangs free, and keep the mesh coarse where it does not.

**Against each other.** Set `meets` on cloths that should, and step them in one
`step_all`: one lies on the other, slides on it by the root of their frictions'
product, and is caught by it. They stay the larger `thickness` of the two apart.
`apart` is only for a cloth's own layers, and goes with it: a folded cover can lie
on another. One thrown at 120 m/s with cells of 10 cm stays on its side; at 200 it
goes through. Those that lie at each other fall asleep together, and wake when what
they lay on is destroyed or left out of the list. It costs: two sheets of 170 to 200
vertices take some 8 ms a step awake on one worker where they take 1 without, and
two of 1,700 some 185 where they take 20 (#541); asleep, next to nothing. Two sheets
both held, and drawn into each other harder than they can be kept apart, may be left
with edges through each other.

```aether
list = [flag as ptr, cover as ptr]       // both made with def.meets = true
cloth.step_all(world, (&list) as ptr, 2, wind, dt, 4)
```

**What it does not do.** A recording of
the world does not hold them, though it does hold the forces they gave.

**Reading it.** `place(k, i)`, `velocity(k, i)`, `mass(k, i)`,
`particle_count`, `triangle_count`, and `energy(k, gravity)`;
`set_velocity(k, i, v)` throws it.

**Cost.** All its edges are solved at once and exactly each sub-step, so its
stretch does not depend on how fine its mesh is or how heavy its load:
[bench/RESULTS.md](../bench/RESULTS.md#cloth-2026-12-22-508) has times by
size. A world's cloths are stepped side by side on its workers by one call,
about 6 times as fast on eight workers as on one:

```aether
// cloths: ptr[count], each a cloth or null, none twice
cloth.step_all(world, cloths, count, wind, 1.0 / 60.0, 4)
physics_world.step(world, 1.0 / 60.0, 4)
```

The bodies get their pushes afterwards in the list's order, so the result is
the same at any worker count.

One large cloth is shared by the workers in `step_in`, with nothing to ask
for and to the same bits: from about 1,500 vertices on, four workers are
about twice as fast as one, and more add little
([times](../bench/RESULTS.md#one-cloth-over-a-worlds-workers-2026-12-23-508)).
In `step_all` each cloth stays with one worker, so step a cloth that is far
larger than the others by itself.

## Soft solids

`aephysics.soft` is PhysX's deformable volume, on the CPU: a solid of cube
cells side by side, any set of them.

```aether
// cells: int[3 * count], which cubes of a grid there are, by x, y and z
def = soft.def()
def.cells = cells
def.cell_count = count
def.edge = 0.1                       // of a cube, m
def.at = math.transform(place, turn) // where the grid's corner is
block = soft.create(&def)            // null for a definition it cannot use

while running {
    cloth.step_in(world, block, math.vec3_zero(), 1.0 / 60.0, 4)
    physics_world.step(world, 1.0 / 60.0, 4)
}
cloth.destroy(block)
```

What `create` gives is a cloth: its cells weigh and hold, its skin of
triangles meets the shapes. So the calls of [Cloth](#cloth) are its calls:
`step_in`, `step_all`, `pin`, `tie`, `place`, `is_awake`, `save_state`. Its
vertices are the cells' corners, numbered along x, then y, then z.

| `SoftDef` | default | |
|---|---|---|
| `density` | 100 | kg/m³ |
| `young` | 1e5 | Pa, Young's modulus: 1 kg on each cm² presses it by its whole height at 1e5, so soft foam is 1e4 to 1e5, rubber 1e6 and more |
| `poisson` | 0.3 | how much it bulges when pressed: 0 a sponge, to 0.499 rubber |
| `internal` | 0.01 | s, damping of its strain |
| `damping` | 0 | 1/s, of all its motion |
| `gives` | 0 | Pa, the stress above which it keeps a dent; 0 is elastic |
| `most` | 0.7 | the most strain it keeps: from there on it is dense, and as stiff as before |
| `recovers` | 0 | s in which a dent is down to 1/e of itself; 0, it stays |
| `keeps` | 0 | with `recovers`, the share of a dent at its deepest that stays all the same, 0 to 1 |
| `meets` | false | it meets the others of its `step_all` that have it set too |
| `meets_itself` | false | it meets itself where it is folded over |
| `thickness`, `friction`, `filter`, `sleep` | as a cloth's | |

The cells need not be listed by hand: `soft.fill` finds those that a closed
mesh is made of, the grid about the middle of its box.

```aether
f = soft.fill(points, point_count, indices, triangle_count, 0.35, 0.5)
def.cells = f.cells                 // null if the mesh is not closed
def.cell_count = f.count
def.edge = f.edge
def.at = f.at
def.density = mass / ((f.count as float) * f.edge * f.edge * f.edge)
solid = soft.create(&def)
soft.empty(f)
```

The last number is how much of a cell must be in the mesh: 0.5 keeps about its
volume, less keeps parts thinner than a cell. The same mesh can then be drawn
with it by `bind`.

A bar one cell thick already bends as a beam does, so a few cells are enough.
All cells and the bodies on them are solved at once in each sub-step: a
solid's stiffness does not depend on iterations, and a load presses it by
what it weighs. Crushed flat or to a point, it comes back.

**Foam and crash barriers.** With `gives` set, a cell bears that stress and no
more, and what it is strained by beyond it stays as a dent. That takes the
blow: a car of 600 kg into a barrier 1.05 m deep at 15 m/s comes back at
1.9 m/s, and at 4.7 from an elastic one. `gives` times the area struck is
about the force it stops a body with, so half the body's mass times its speed
squared, over that force, is how far it gets in. With `recovers` the dent goes
again, all but the share `keeps` of it, and the solid stays awake until it has.

```aether
def.density = 200.0
def.young = 5.0e5
def.gives = 3.0e4
def.recovers = 10.0
```

**Against each other.** Set `meets` on those that should: a barrier pushed
into the next moves it, and one stands on another. They lie skin on skin, so
make them flush. Only those of one `step_all` meet. One that is struck wakes
those beside it that it moves, not the whole row, and those that lie at each
other fall asleep together. Awake, a row of 200 that all touch costs about
twice what it does without; asleep, next to nothing. Flush, but never in each
other: those that begin in each other are pushed apart and stay dented, and held
vertices that begin in another stay there, for no push moves them. Their vertices meet each
other's faces, and their outer edges each other: those between two faces that
stand out, not the seams of a flat side. Leave it off where they never touch.

**With a cloth.** Set `meets` on both and step them in one `step_all`: a cover
lies on a foam block `thickness` off it and hangs down its sides, and a held
sheet catches a block, from either side of it. A sheet of 169 vertices on a block
costs about 1.1 ms a step more than on the floor, one of 1,681 about 30.

**Sewn together.** `cloth.sew(a, i, b)` holds vertex `i` of `a` to the nearest
point of the skin of `b`, as far off it as it is now: units into a row, a cover
onto a seat. They need no `meets` for it, only one `step_all`, and sleep and wake
as one. `unsew` lets go, `seam_force` is what it pulls with, and past
`set_seam_strength` it breaks. Sew only what is close. What is sewn has to be
sewn alike before `load_state`.

Two cloths are sewn edge on edge, panels to a tent, a sack or a box: put the edges
in the same place and sew each vertex of the finer one to the other. With `meets`
they push each other off everywhere but beside the seam, where they are neighbours
as parts of one cloth are, also three or more sewn at one place. Vertices of the
edge that are left out of the seam may go a few mm through the other there. Sheets
that lie on each other, as the two of a pillowcase, begin `thickness` apart: in the
same place neither is on a side of the other.

```aether
cloth.sew(next, i, unit)                 // false for what cannot be
cloth.set_seam_strength(next, i, 5000.0) // N; 0, as at first, never breaks
```

**Several together.** Step solids that one body may touch at once in one
`step_all`: they are solved together, each with its share of the body. Two
`step_in` calls each stop it as if alone. To join neighbours, sew them, or tie the ends of
both to a light body between them, a plate of 20 kg for units of a ton. Give
its shape `filter.mask_bits` of 0, so that it meets nothing: a plate that a car
jams against a wall throws the car off. The seam gives by up to 3 cm in a blow
at 30 m/s with 4 sub-steps, and by less with more. All that are joined tend to
be awake together, and cost so. A car that
comes along a row digs into it and ploughs on: at 30 m/s and 25 degrees it
leaves at 7 to 8 m/s, with a square nose or a rounded one, where a rigid wall
leaves it more than 20. Finer cells and steps say the same. So foam is for
where cars are to be stopped, and a smooth wall for where they are to go on.

Two cells of depth do for a barrier. Units of 7 x 2 x 2 cells of 0.525 m, in
place of 11 x 3 x 3 of 0.35, leave a car at the same speeds within 0.7 m/s at
30 to 50 degrees and 15 to 30 m/s, for a fifth of the time: five of them, struck
at 40 degrees, take 0.7 ms a step on one worker with 4 sub-steps.

**Fast bodies.** What touches a solid is found once a step, and again within
the step each time a body has gone a quarter of a cell past it. So how a step
is parted hardly changes the outcome; how long a sub-step is still does: a car
at 30 m/s comes back off the barrier above at 1.4 m/s with 4 sub-steps of
1/480 s, and at 3.2 with 16 of 1/1920 s. `step_all` takes a number of
sub-steps of its own, which may be more than the world's. What a body is found
deep in already, a crumpled fold for one, lets it out at up to 3 m/s, as a
contact of the world does.

**What is drawn.** A finer mesh goes with the cells: bind it once, and ask for
where it is when the solid has moved.

```aether
bound = soft.bind(solid, points, normals, count)   // Vec3[count] each, at rest
soft.carry(solid, bound, points_out, normals_out)  // Vec3[count] each, in the world
soft.unbind(bound)
```

`points` are in metres in the solid's own frame, that of the grid which
`SoftDef.at` places. `normals` may be null, and so may `normals_out`. Split
vertices keep their hard edges: each normal turns and tilts as the solid does
there, and is not made anew from triangles. A point in no cell goes with the
nearest, as if that went on, and `bound.outside` counts them. One `bound`
serves all solids made of the same cells. While `cloth.is_awake` is false
nothing moves, and nothing need be asked for. 50,000 points take 0.3 ms, with
normals 1.3 ms.

**Against itself.** Set `meets_itself` on one with a slot, a hook or arms that can
fold onto each other, or they go through. A plain block does not need it: foam
crushed flat is no fold, and nothing changes for it but the time to look, about
half more for 72 vertices and an eighth for 729.

**Bodies on joints.** A solid moves a body it pushed to where its own sub-steps
took it. What hangs on that body by joints, up to 64 bodies, goes with it as one
piece; hung on something that stands still, or a link of an articulation, it
stays where the world has it. The solid still meets each body with that body's
own mass, so the first touch of a light wheel is a blow within one step: read
loads as a sum of `hit.impulse` over some 10 ms, not from one step.

**What it does not do.** A blow far beyond what it can take presses it flat:
the barrier above is all but gone between the car and the wall behind it at
60 m/s. One turned wholly inside out can stay tangled. Up to eight bodies are solved
for with a solid; with more on it at once, the others sink in a little.
What it touches, and what is too small or too fast for it, is as for a
[cloth](#cloth).

**Cost.** It grows faster than the number of cells, most with thickness:
0.6 ms a step for 8 x 3 x 3 cells, 13 ms for 8 x 8 x 8, and under 1 us asleep
([times](../bench/RESULTS.md#soft-solids-2026-12-23-515)). `step_all` steps
several side by side on the world's workers.

## Grains

`aephysics.grains` is for gravel, sand and shingle: many balls of one size that
push each other, roll, and rest in heaps. PhysX has them as particles, on a GPU
only and without turning.

```aether
import aephysics.grains
import aephysics.parallel

def = grains.def()
def.radius = 0.05
gravel = grains.create(&def)               // null for a radius or density not above 0
grains.add_plane(gravel, Plane { normal: math.vec3(0.0, 1.0, 0.0), offset: 0.0 })
id = grains.add(gravel, math.vec3(0.0, 2.0, 0.0), math.vec3_zero())

crew = parallel.create_scheduler(8)        // or null, for the calling thread alone
while running {
    grains.step(gravel, gravity, 1.0 / 60.0, 4, crew)
    // draw each from 0 to count - 1 at grains.place(gravel, i)
}
grains.destroy(gravel)
```

**In a world.** `step_in(world, gravel, dt, substeps)`, just before the world's
own step, takes the world's gravity and its workers. The grains meet every kind
of shape its `filter` lets through, except sensors. They push the bodies and are
pushed by them:

```aether
while running {
    grains.step_in(world, gravel, 1.0 / 60.0, 4)
    physics_world.step(world, 1.0 / 60.0, 4)
}
```

A crate lands on a bed, sinks by its weight, and sleeps with it; what is thrown
at a free body keeps its momentum with it; a wheel or a blade ploughs. The
planes of `add_plane` still hold beside a world's shapes, and cost less than a
box or a mesh. They do not meet cloths or soft solids.

A blade or a wheel arch that ends at the height of a grain's middle over a hard
floor wedges grains under its edge, as a real one does. Let it end lower.

| field | default | |
|---|---|---|
| `radius` | 0.05 | m, of all of them |
| `density` | 2600 | kg/m3, of a grain itself; for when they push bodies |
| `friction` | 0.5 | between two, and at a plane |
| `rolling` | 0.1 | the lever rolling is held back by, of the radius, as a real grain's flats and corners do: one alone stays on a slope up to this much. At 0 there is no heap on a flat floor |
| `sleep` | 0.02 | m/s; those slower than this for half a second sleep. 0 is never |
| `filter` | all | which of a world's shapes they meet |
| `liquid` | false | drops of a liquid, not grains: see [below](#liquids) |
| `viscosity` | 0 | of a liquid, m2/s |

**Ids.** They are 0 to `count - 1`. `add` gives the next. `remove(g, id)` gives
the last one's grain the id that is free, so a list of your own beside them
does the same: move its last entry there. Those left keep the forces they had,
and a heap does not jump.

**Asleep.** They sleep by regions, blocks of about 9 radii: one does when it and
those about it have been still for half a second. A body that moves by them,
a grain that comes, one put in or taken out wakes those near, and a change to
what stands still wakes all. A change of gravity does not, so call `wake` with
it. `awake_count` says how many were awake in the last step, and `awake`
whether any is; with none, a step costs next to nothing. One that has rolled off
the edge of the world falls for ever and never sleeps, and as fast as it is
costs some 1.2 ms a step with 10,000 others, so `remove` those that fall out.

**Saving them.** They are the program's and not the world's, so a world
snapshot does not hold them. Save them beside it, between two steps:

```aether
state, size = grains.save_state(gravel)
// ... later, with the world restored, or loaded into a new one
ok = grains.load_state(gravel, world, state, size)
grains.free_state(state, size)
```

Those loaded into are the same ones, for a rewind, or others created with the
same settings, however many they hold. The planes come back too, and they run on
to the same bits. `load_state` returns false and changes nothing for bytes that
are damaged or of other settings. 10,000 take some 4 MB.

**How stiff.** As stiff as the sub-steps bear: a grain with the weight of `N`
others on one contact lies `2 N g (2 h / pi)^2` in the next, `h` a sub-step's
time. With 10 cm balls and 4 sub-steps, 20 layers lie 1.9% of a radius in each
other on the mean, and 13% where the most weight goes through one contact; with
8 sub-steps, 0.5% and 5%. Smaller grains are softer by their size, so give them
more sub-steps.

**How far they are right.** A column 0.83 times as high as its radius, let go,
runs out 0.90 of its radius where experiments give 1.03 (Lube et al. 2004), with
a radius of 42 grain radii. With 19 it is 0.68: thin columns spread less, in
experiments too (Man et al. 2020).

**Threads.** The result is the same to the last bit with any number of workers.
The scheduler may be the one a world steps with, but not while it does.

**Cost.** On 8 workers 10,000 take 2.1 ms a step where they lie, kept awake, and
2.4 ms as they pour; 40,000 four times that. A ball of 270 kg thrown through
10,000 on a floor of triangles takes 3.0 ms
([times](../bench/RESULTS.md#grains-2026-12-24-551)).

### Liquids

With `grains.liquid_def()` the same calls make a liquid: water in a tank, a dam
that breaks, a crate that floats.

```aether
def = grains.liquid_def()
def.radius = 0.05                          // drops 0.1 m apart: 1,000 to a cubic metre
water = grains.create(&def)
grains.add(water, at, math.vec3_zero())    // each, 2 * radius from the next
while running {
    grains.step_in(world, water, 1.0 / 60.0, 4)
    physics_world.step(world, 1.0 / 60.0, 4)
}
```

Put them in `2 * radius` apart in rows, and they are as dense as `density` from
the first step on. Ids, planes, sleep and saving are as for grains. What differs:

| field | `liquid_def` | |
|---|---|---|
| `radius` | 0.05 | m, half of how far apart they lie; a drop is a cube of its share, not a ball |
| `density` | 1000 | kg/m3, of the liquid |
| `viscosity` | 0.002 | m2/s. Water's is 0.000001, which drops of centimetres cannot show; this much calms them. 0.01 is honey, 0.1 creeps |
| `tension` | 0 | N/m, of its surface: see [below](#surface-tension) |
| `sleep` | 0.05 | m/s |

`friction` and `rolling` do nothing in one: it slides along walls.

![A dam breaks over nine crates and throws them at a wall, after 0.75, 1.5 and 3 s](images/rush.webp)

How true it is, by [its test](testing.md):

- 60 layers deep it is as dense at the bottom as at the top within 3%, and sleeps
  some 6 s after it was poured. Of 128 pools poured 2 to 8 m deep and 0.8 to 1 m wide 127 slept
  within 14 s, and in the last none went faster than 0.1 m/s.
- Bodies float as deep as Archimedes says, to half a drop, and sleep there. So a
  body should be five drops wide or more, and a gap it is to flow through four.
- What is under is held up by the weight of what it displaces, to 1%, whatever its
  shape and however it is turned. Let go a metre under, a crate or a ball of
  900 kg/m3 comes up and one of 1100 goes down.
- What lies on the floor, or on another body, is lifted too: a liquid goes under it as a
  film, with the pressure of what is about it, though no drop fits there. A crate lighter
  than the liquid comes up, one 5% heavier stays, however wide: of 700 kg/m3, with drops of
  10 cm, slabs 1 to 4 m across all come up to within 2 cm of where they float.
- A crate of 900 kg/m3, nearly all under water, comes up and floats right to half a drop.
  One of 950 floats a drop's width too deep, as a layer of drops stays on its lid, and can
  stay down ([#589](https://github.com/aether-lang-dev/aephysics/issues/589)). One that falls
  through a liquid to its floor comes to lie on a layer of drops, a drop's width up.
- A body that rises or sinks does not fall asleep on the way, however slowly it goes.
- What moves through it is held back too much still: a 0.6 m cube towed at 1 m/s by
  2.2 times water's 190 N, and at a quarter of that by 61 N, not 12
  ([#560](https://github.com/aether-lang-dev/aephysics/issues/560)).
- A dam's front takes 1.57 to Martin and Moyce's 1.60 from 1.44 to 3.67 widths, and
  one of 2.16 m sinks as fast in drops of 3.6 cm as in drops of 12.
- A wall holds one side from the other if it is half a drop thick.
- A tank's walls may be thin, of boxes or of closed meshes, down to a fifth of a drop's
  width: the water stands level and close behind them, as it does behind thick ones, and
  does not push what stands outside.
- A boat that is hollow needs a skin a drop's width thick. With one of half that it floats
  13 cm too deep where it should draw 30
  ([#599](https://github.com/aether-lang-dev/aephysics/issues/599)).
- What it gives to a body it loses itself, to one part in a million.
- What a heavy body crushes against a floor squirts out beside it, not through it. No
  drop gets faster in a sub-step by more than 4.8 m/s (at 4 of 1/240 s, 10 cm drops)
  than it was or than what strikes it.
- Sheared faster than some 1 m/s in a metre it is thicker than `viscosity` says, by
  0.004 m2/s at most: its drops are moved apart there, or gaps would open in it.

![A cut through a pool at rest behind walls 10 cm thick, near one of them: before, with gaps in it and its top 10 cm too low; now, closed and level](images/thin_walls.webp)

![Crates of 200, 600 and 1500 kg/m3 on the floor of a tank of water, at the start, after half a second and after 5 s: above, as it was, all three stay there; below, as it is now, the two lighter than water have come up and float](images/rise.webp)

![A slab 1.6 m wide of 500 kg/m3 on the floor of a tank of water, at the start, after 1 s and after 10 s: above, where the film ends a little way in from its edges, it stays there; below, as it is now, it has come up and floats half out of the water](images/wide.webp)

Not in it: two liquids that meet; cloths and soft solids. Grains in it are stepped with it:
see [below](#grains-in-a-liquid).

A drop costs about three times what a grain does
([times](../bench/RESULTS.md#a-liquids-pressure-on-a-grid-2026-12-29-553)). One that
has been stirred takes 6 to 8 s to fall asleep.

#### Surface tension

With `tension` a liquid's surface pulls itself together: a blob in the air goes round and
stays in one piece. It does not hold a hard splash: where a ball of 1 m falls into a pool
at 6 m/s, as many drops fly alone at 300 N/m as with none.

```aether
def = grains.liquid_def()
def.tension = 200.0        // N/m, for drops 10 cm apart
```

![Two cubes of water in no gravity, at the start, after 0.4 s and after 2 s: the one without surface tension stays a cube, the one with 500 N/m becomes a ball](images/tension.webp)

How much it shows goes by the size of the drops. Water's is 0.07 N/m, which rounds what is
under some 3 mm, so drops of 10 cm need far more to look like water close up. A surface
rounds what is smaller than `sqrt(tension / (density * gravity))`: 14 cm for 200 N/m.

- Up to `4 * density * gravity * d * d`, with `d` how far apart the drops lie, a pool
  still comes to rest: 400 N/m at 10 cm, 4 at 1 cm; with crates in it up to 350. Above
  that it goes on moving, by 0.02 m/s at 500 N/m and 10 cm and 0.14 at 700
  ([#567](https://github.com/aether-lang-dev/aephysics/issues/567)).
- A free drop swings, but the swing dies away at once: let go 32% longer than wide, one 1 m
  in radius ends its first half 6.5% shorter, after 1.05 s. By Rayleigh that is 0.88 s with as
  much lost ([#583](https://github.com/aether-lang-dev/aephysics/issues/583)).
- It meets walls and bodies at a right angle, neither drawn up them nor held off.
- A body in it is pulled as much as the liquid, the other way, so the two keep their
  momentum.
- It holds on to what it touches: a crate of 0.4 m and 32 kg at a drop with 250 N/m stays
  when pulled off at 0.8 m/s and comes away at 1.2. It does not hang from a ceiling
  ([#571](https://github.com/aether-lang-dev/aephysics/issues/571)).
- It costs a quarter to two fifths more a step ([times](../bench/RESULTS.md#surface-tension-2026-12-29-552)).

![A crate a third of the way into the side of a free ball of water, at the start, after 1 s and after 2.5 s: above, where only the water is pulled, it is thrown out; below, as it is now, it is pushed out to its face and held there](images/cling.webp)

#### Grains in a liquid

Gravel dropped in water sinks, the water rises by what it takes up, and what is lighter
comes up.

![Stones let go over a tank of water with a crate, as they strike it after 0.6 s, and in a heap under water after 4 s, the crate afloat over them](images/soaked.webp)

Step the two by one call, and neither by itself:

```aether
grains.step_both_in(world, water, gravel, 1.0 / 60.0, 4)        // before the world's step, as step_in
grains.step_both(water, gravel, gravity, 1.0 / 60.0, 4, crew)   // or with no world, as step
```

Each grain takes part in the liquid's pressure with its own volume and weight, and is held
back by the liquid as a ball in a flow is, more where others are close. What one gets the
other loses, to one part in a million, also with `tension`. Everything else is as for the
two by themselves: ids, planes, bodies, saving (each its own state).

- A grain of 2 cm radius and 2,500 kg/m3 sinks at 1.26 m/s; by the book it is 1.34. One as
  wide as a drop sinks at 1.76, not 2.11.
- Grains may be up to 3.7 drops wide. With wider ones the call does nothing: make those
  bodies.
- They sleep together or not at all, and all of each: no part of a large bed sleeps while
  another moves.
- Of light grains as small as a drop, let go at the bottom, a few in a hundred stay in the
  corners, and it takes 4 to 20 s for all to sleep
  ([#574](https://github.com/aether-lang-dev/aephysics/issues/574)).
- 1,000 grains in 10,000 drops cost a quarter more than the drops alone, 10,000 some three
  and a half times as much ([times](../bench/RESULTS.md#grains-in-a-liquid-2026-12-29-552)).

#### A liquid's surface

`aephysics.surface` makes the mesh a renderer draws a liquid by:

```aether
skin = surface.create()                    // once
surface.of_liquid(skin, water, 0.0, crew)  // each frame it is drawn; crew as for grains.step, or null
at = surface.vertices(skin)                // Vec3[skin.vertex_count]
out = surface.normals(skin)                // Vec3f[skin.vertex_count], unit, out of the liquid
three = surface.indices(skin)              // int[3 * skin.triangle_count], counter-clockwise from outside
surface.destroy(skin)
```

The arrays are the surface's own and stay until its next build. The third argument is
the mesh's cell in m, 0 for a drop's radius; half of it makes four times the triangles
of the same shape. `surface.build(skin, points, count, spacing, cell, crew)` does the
same for any points that lie about `spacing` apart.

The mesh is closed, still water is flat in it to a fifth of a drop's spacing, and a
drop alone is a small ball. It holds about 5% less than its drops do, as edges and
corners come out round. It knows of no bodies or walls: it stops short of a wall by
0.15 of a spacing on the mean, and of a ball half under by 0.2, 0.4 at the worst, so
smaller drops leave a smaller gap. What it costs goes by the drops, not by the room
they lie in, and its bits do not depend on the number of workers. It is only to be
looked at: nothing is simulated by it.

Its triangles come in blocks, in no order from the eye. Drawn see-through in one pass,
folds one behind another show as rectangles: draw its depth alone first, then blend
only the nearest surface.

[tools/picture.ae](../tools/picture.ae) draws water by it, bent light and all.

## Snapshots, recording and replay

A snapshot is a whole world as bytes: settings, bodies, shapes and their
geometry, contacts with their warm starts, joints, islands, the trees.
A loaded world steps on as the one it was taken from, bit for bit.

```aether
data, size = snapshot.save_world(world)
copy = snapshot.load_world(&world_def, data, size)
ok = snapshot.restore_world(world, &world_def, data, size)   // into an existing world, its id kept
snapshot.free_snapshot(data, size)
```

A snapshot of another layout, or one damaged in any byte, loads no world.

A world holding articulations saves them too (#270): each tree's links'
bodies and its whole state (joint positions, rates and forces, the root's
pose and velocity, its settings, its limits, drives and friction with
their warm starts, its links' drag), and the loaded world steps on bit for
bit. A loaded world makes its trees itself and destroys them with itself;
reach one by its index:

```aether
copy = snapshot.load_world(&world_def, data, size)
tree = dynamics.world_articulation(copy, index)
```

`restore_world` into the world that was saved refills the articulations
it holds, slot by slot, so the host's pointers stay good: a tree added
after the save is taken out (the host's own is left to it), and one
removed since comes back as one the world owns. `articulation.save_state`
and `articulation.load_state` give one articulation's state as bytes on
its own, checked as a snapshot's are.

A snapshot only fits a world built the same way. For a peer that joins a
networked game late, `save_body_set` takes one set of bodies (a ragdoll's)
as bytes with ids local to the set: their sims and states, sleep timers,
the broad phase's bounds, the joints' warm-start impulses and colours, and
their contacts with manifolds and caches. `restore_body_set` writes them
into another world that holds the same bodies, however it was built. A
shape outside the set, such as the ground, is translated through a map of
shape ids.

A set may hold an articulation's links, but only whole trees (#284). A
tree's motion lives in its state (joint positions and rates, the root's
pose, the rows' impulses), not in its links' bodies, so the set carries
each tree's state (`articulation.save_state`) beside the bodies. On
restore it goes into the other world's articulation whose links are the
same bodies of the set, link for link. That articulation must have the
same shape: as many links, each with the same joint kind under the same
parent, and the same root, fixed or floating. A networked ragdoll on an
articulation then joins bit for bit. A set holding part of a tree is
refused at the save. A tree of another shape is refused at the restore,
and the world is left as it was.

```aether
data, size = snapshot.save_body_set(world, bones, bone_count)
ok = snapshot.restore_body_set(other_world, other_bones, bone_count, shape_map, map_count, data, size)
```

The two worlds then step on alike, bit for bit, until two of the set's
contacts start touching in the same step. Those take their colours in
contact-id order, as Box3D's do, and each world numbers new contacts from
its own history, so the joined world may colour them otherwise and part
from the last bit. For joins that stay exact, put both worlds on a
canonical begin order and give the set's bodies the same order keys in
each (a networked figure's bones by their network ids):

```aether
world_def.canonical_begin_order = true      // or physics_world.enable_canonical_begin_order(world, true)
body_def.order_key = figure_id * 64 + bone  // or dynamics.body_set_order_key(body, key)
```

Contacts that start touching together then take their colours ordered
by their bodies' keys and their shapes' places on them, after every
contact that stopped. Keys must differ between bodies that can touch
(`figure_id * 64 + bone` holds for figures of up to 64 bones); two
bodies with one key, or a body past 65536 shapes, fall back to
contact-id order for their ties. A body with no key (-1) sorts after
every keyed one, by its own id. A sleeping set is saved asleep and goes back to sleep. One joint's impulses alone are
`joint_get_impulses` and `joint_set_impulses`.

A recording keeps every call that changes a world, field by field, with a
state hash after each step and every query with its answers.

Articulations are recorded too (#270): `add_articulation` with the whole
articulation as the call found it (the replay makes one of its own, which
its world owns), `remove_articulation`, self-collision and
`wake_articulation`. An articulation's setters cannot see the world, so
before each step the world compares each tree's state with what the last
step left and records it whole when the host changed anything; the
replay sets the same bytes. Vehicles are recorded the same way (#247, see
[Vehicles](#vehicles)).

```aether
rec = recording.create_recording()
recording.start_recording(world, rec)
// ... create, step, query ...
recording.stop_recording(world)
recording.save_recording_to_file(rec, "session.rec")

player = recording.create_player(recording.recording_data(rec), recording.recording_size(rec), 1)
frames = 0
while recording.player_step_frame(player) { frames = frames + 1 }
diverged = recording.player_has_diverged(player)
recording.destroy_player(player)
recording.destroy_recording(rec)
```

The player replays into a world of its own (`player_world`), checks every
step's hash and every created id against the recording, and asks every
recorded query again. It seeks (`player_seek_frame`) through keyframes kept
under a memory budget. A recording made on several workers replays on one,
and the other way round.

## Debug drawing

`debug_draw.default_debug_draw()` gives a `DebugDraw` whose callbacks a
renderer fills in (segments, transforms, points, spheres, capsules, boxes,
strings, its own drawable per shape) and whose switches choose what to
draw: shapes, joints, contacts with their normals and forces, bounds,
islands, names and masses. `physics_world.world_draw(world, &draw,
mask_bits)` walks the world. The world definition's `create_debug_shape`
and `destroy_debug_shape` give a renderer its own mesh per shape, made once
and released when the shape, its geometry or the world goes.

## Fitting into a host engine

- **Memory.** `basics.set_allocator(allocate, release)` routes every block
  the engine makes through the host. The engine asks for each block's
  alignment: 32 bytes (the widest lanes, Box3D's `B3_ALIGNMENT`), or 64, a
  cache line, for the arrays the step streams (bodies, contacts, joints, the
  step's stack). The host's allocator must honour it. Without a host
  allocator those arrays come from an aligned allocation of aephysics' own,
  until Aether's `alloc.raw_aligned` (aether#3778) replaces it. A 64-byte body
  state on `calloc`'s 16-byte boundary can span two lines, and on the joint
  grid that cost 3% a step. `physics_world.get_counters` and
  `dump_memory_stats` say where the memory went.
- **Logging and failure.** `basics.set_log_fn` takes the engine's messages
  and `basics.set_assert_fn` its one hard stop. Bad input (a NaN, a negative
  radius, a hull of points that make no hull) is refused, never asserted:
  the call does nothing and the world stays as it was.
- **Shared types.** Aether keeps struct names in one namespace across
  modules. aephysics' math types (`Vec2`, `Vec3` as `{x, y, z}`, `Quat` as
  `{x, y, z, w}`, `Transform`) are the same definitions ae3d's core uses,
  so a transform crosses between the two without conversion. A host must
  not define its own `World`, `Body`, `Plane` or `Buffer`; ae3d names its
  own `VoxelWorld`, `FrustumPlane`, `GltfBuffer`.
- **User data.** Worlds, bodies, shapes and joints each carry a `user_data`
  pointer and a name.
- **The C file.** `aephysics/native/aephysics_native.c` (threads, atomics,
  the semaphore) is named by `aephysics.native` with `@source`, so `ae`
  builds it into any program that imports the engine. A host that calls gcc
  itself compiles it too, with the same `-ffp-contract=off`.
- **SIMD width.** A world runs its wide contact stages and its separating
  axis test eight lanes at a time, on AVX2 where the CPU has it.
  `basics.set_simd_width(4)` before a world is made forces the four-lane
  path, and `physics_world.enable_sse2_fallback` switches an existing
  world. Both give the same bits. On AVX2 a colour's motor, revolute and
  spherical joints are also solved four at a time, in double precision
  (#409), as PhysX batches its joint rows (a spherical joint's limit rows
  are rebuilt from the pose joint by joint first; plain ball joints and
  springs per axis stay one at a time); without AVX2 they are
  solved one at a time, since two SSE2 halves bought nothing over the
  scalar solve. The lanes give the scalar solve's bits:
  `solver.set_wide_joints(false)` turns them off to compare. On AVX2 the
  awake bodies are also integrated eight at a time (#443), their
  velocities (forces, gravity, damping, the gyroscopic step) and their
  positions (locks, speed caps, the sub-step's motion), in single
  precision as the scalar loop; a group of eight with a body that has
  speed caps of its own is integrated one body at a time, and so are the
  last few of a block or an island batch. `solver.set_wide_bodies(false)`
  turns them off to compare.

## Where aephysics goes past Box3D

The engine is Box3D's, with these additions. Each is off by default where
it changes results, so Box3D's own scenes give Box3D's checksums.

- **Double positions.** Box3D keeps double world positions only in its
  large-world build; here they are always double, so a transform is one
  `Vec3` and one `Quat`. The solver's own data stays single precision, as
  Box3D's.
- **Kinematic speculation** (`enable_kinematic_speculation`): a fast
  kinematic body's contacts reach out over its travel in the step, so what
  it strikes is brought up to speed in the step the gap closes instead of
  being found inside it on the next.
- **Travel speculation** (`enable_travel_speculation`): the same for every
  moving body, for fast dynamic bodies below Box3D's continuous threshold,
  such as a car.
- **Fast links.** An articulation's link is not swept: stopped alone at its
  time of impact it would come off its neighbours. A link fast enough that a
  body would be swept has its contacts reach out over its travel in the step
  instead, against static and kinematic bodies, and against any body when it
  is a bullet, as PhysX's articulations take speculative contacts (#472).
  `enable_continuous` turns it off with the sweeps. A link given its speed
  within a step of a wall may still pass it on that first step.
- **Compliant materials** (`contact_hertz`, `contact_damping_ratio` on a
  `SurfaceMaterial`): a surface with its own contact spring that a body
  sinks into and bounces off as its frequency and ratio say, as PhysX's
  compliant contacts. See [Materials and filtering](#materials-and-filtering).
- **Torsional friction** (`torsional_patch_radius`,
  `min_torsional_patch_radius` on a `SurfaceMaterial`): PhysX's torsional
  patch, the twist of a one-point contact held as a patch of that radius
  holds it, so a ball spun in place slows and stops (#357).
- **Static friction** (`static_friction` on a `SurfaceMaterial`): PhysX's
  static and dynamic coefficients, a contact sticks under the static one
  and slides at `friction` (#360), and holds when the load comes on at
  once (#361).
- **Combine modes** (`friction_combine`, `restitution_combine` and `flags`
  on a `SurfaceMaterial`): PhysX's average, min, multiply and max per
  material, the larger mode winning, and its disabled friction (#363).
- **Speed caps** (`max_linear_velocity`, `max_angular_velocity` on a
  body): PhysX's per-body caps on its speeds (#369).
- **Contact modification** (`set_contact_modify_callback`,
  `enable_contact_modification` on a shape): PhysX's contact modify
  callback, a step's friction, restitution, target speed, impulse cap, mass
  scales, normals, points and separations per contact, and points ignored
  (#367).
- **Contact force reports** (`contact_force_threshold` on a body): PhysX's
  threshold force events, a pair of bodies pressed past a force, still
  pressed, or let go (#371).
- **Penetration depth** (`shape_compute_penetration`,
  `compute_penetration`): PhysX's computePenetration, how far and which
  way to move one shape out of another (#372), compounds too (#375).
- **Per-body contact controls** (`dominance_group`,
  `max_depenetration_velocity`, `max_contact_impulse` on a body, and
  `world_set_dominance_group_pair`): PhysX's one-way contacts between
  groups, its push-out speed per body and its contact impulse cap. See
  [Materials and filtering](#materials-and-filtering).
- **A rest offset per mesh** (`ShapeDef.rest_offset`,
  `shape_set_rest_offset`): the gap a body rests at over a mesh or height
  field, Box3D's fixed 5 mm by default, set per shape as PhysX's rest
  offset. See [Shapes](#shapes).
- **Cylinders** (`create_cylinder_shape`), on PhysX's convex core: a wheel
  that rolls on a line under its axle instead of a polygon's corners. See
  [Shapes](#shapes).
- **Rounded cylinders** (`create_rounded_cylinder_shape`), PhysX's cylinder
  core with a margin: rims that ride over a lip a sharp rim stops on. See
  [Shapes](#shapes).
- **Ellipsoids** (`create_ellipsoid_shape`), PhysX's ellipsoid core: an
  egg that touches at one point with its surface's normal there, rocks and
  rolls as an egg, and rests without EPA by the ball that rolls inside it.
  See [Shapes](#shapes).
- **Cones** (`create_cone_shape`), PhysX's cone core, sharp or rounded: a
  cone that lies along its side and rolls round its apex, where a hull
  cone bumps over its base's edges and stops. See [Shapes](#shapes).
- **Custom convex shapes** (`create_custom_shape`), PhysX's custom
  geometry: a shape the engine knows only by a support function the host
  registers, its mass, bounds, flat faces, ruled lines and radii of
  curvature taken from the support, so a custom wheel rolls as the
  built-in cylinder does. See [Shapes](#shapes).
- **Triangle sources** (`create_triangle_source_shape`): a static surface
  whose triangles the program gives on demand, a voxel or streamed ground
  that collides as a mesh does, at a mesh's cost and none of its memory.
  PhysX's custom geometry leaves those contacts to the program. See
  [Shapes](#shapes).
- **Round contacts** (`enable_round_contacts`, `WorldDef.enable_round_contacts`):
  a sphere's or capsule's contact predicted through the sub-steps from its
  core, as a cylinder's always is. Box3D predicts it from the contact point,
  which turns with the body, so a rolling ball's point lifts off the ground
  within the step: a 0.25 m ball rolling at 8 m/s rides 5 mm into the
  ground and loses 0.023 m/s in 10 s with no rolling resistance, where with
  this it rides 0.07 mm in and loses 0.0003 m/s; spinning at 148 rad/s it
  sinks 6 cm (a 0.2 m capsule 3.5 cm), with this 0.08 mm at most. A
  recycled contact's points then roll over the ball's surface too, as the
  narrow phase would find them, where Box3D keeps them as material points
  that turn up off the ground (#346), and the lever the solver pushes at
  turns with the ball through the sub-steps: a rocker on a ball swings at
  its curvature's period and keeps its swing, where it gained 8 times its
  swing in 10 s.
  `physics_world.enable_round_contacts(world_id, flag)` turns it on or off
  on a live world.
- **Impact response** (`enable_impact_response`, `WorldDef.enable_impact_response`):
  a body the continuous sweep stops takes the impact there, as PhysX's
  sweep CCD does, instead of keeping its speed into the next step's
  contact. No rebound with no restitution, and no tunnelling through a thin
  wall with one sub-step. See [Bodies](#bodies).
- **Continuous sweeps skip far meshes** (#385). Box3D treats a body as fast
  by its smallest shape, so a car with small parts sweeps every shape. Each
  sweep's query finds every mesh whose bounds reach it, and a circuit's
  meshes span the circuit, so every shape paid a time of impact against
  every mesh, finding no triangle. Here a fast body with several shapes
  tries its whole sweep against each mesh and height field once, and skips
  the ones with no triangle in it for all its shapes. The result is the
  same bit for bit. Ten 37-shape cars at 70 m/s over nine circuit-wide
  meshes: the sweep's 0.43 ms a step fell to 0.08. The body's sweep is the
  boxes its shapes have at the start and the end of the step, which the
  sweep makes anyway (#463); a swept box is made only for a shape whose
  own sweep meets a mesh. Box3D's trees100 (fifty 22-cylinder stacks
  falling over a wave mesh): its first 100 steps 0.378 ms a step to 0.333.
- **Fast dynamic meshes are swept** (#415). Box3D has no dynamic mesh, and
  PhysX sweeps a convex shape against a mesh triangle by triangle but
  leaves a mesh against a mesh unswept. Here a fast mesh sweeps its own
  triangles, only those that can reach what it would hit: against a convex
  shape directly, against a mesh, a height field or a compound triangle by
  triangle (a mesh without a field only against convex shapes, since it
  meets surfaces only through a field). If a triangle already touches the
  target at the start of the step, the mesh is in contact and the solver
  holds it; then only the mesh's core is swept, a sphere around its
  centroid of half its least extent (Box2D v3.1's fallback), so the far
  side of the mesh never stops it buried. A mesh counts as fast as a hull
  does, by half its least thickness (the chord inwards from each
  triangle along its normal, through its field; without a field, its
  centroid's distance to its surface; a flat mesh is always swept). A
  0.5 m box mesh at 10 m/s fell through a 5 cm slab and at 320 m/s through
  every floor; now it stops on each at up to 640 m/s. 64 rings of 2,304
  triangles rolling on a grid mesh spend 3.2 ms a step in the sweep; see
  [bench/RESULTS.md](../bench/RESULTS.md#fast-dynamic-meshes-2026-12-20-415).
  A box mesh landing on a corner then keeps its far corners in the field
  contact too (#431), so it stops as a box hull does: 64 box meshes at
  40 m/s onto a height field all stay, 18 mm deep at most, where 18 were
  thrown off after sinking 79 mm.
- **Dynamic meshes, and no triangle cap** (#415). Box3D's meshes are
  static, and a mesh contact takes at most 256 triangles under the
  other shape's bounds. Here a closed mesh can be a dynamic body's shape,
  its mass from its triangles (Kallay's sums, as a hull's), and a mesh
  contact takes every triangle the bounds hold, as PhysX's does. The cap
  was a defect for static meshes too: a 4 m box dropped on a grid of
  10 cm cells (3,200 triangles under it) was held by the first 256, one
  strip at its edge, and fell through to 41 m below; a ring lying flat
  (about a thousand triangles under the ground's bounds) sank. Both now
  rest, the box level. See [Shapes](#shapes).
- **Mesh against mesh through a signed distance field** (#415). Box3D
  collides no mesh with another mesh or height field. As PhysX 5.13
  does, a closed mesh can cook a signed distance field, and another
  surface's triangles are searched for their deepest point in it, so a
  dynamic mesh rests on a static mesh or a height field and field meshes
  stack. The field is signed by pseudo-normals where PhysX uses winding
  numbers (ours are closed already), and a patch keeps the deepest point
  of each quarter as PhysX's does. See [Shapes](#shapes).
- **Mesh contacts skip proven empty rooms** (#388). A mesh contact keeps
  the triangles near its shape and walks the mesh's tree again when the
  shape leaves that box, as Box3D's does, which a fast shape does every
  step. A walk that finds nothing here also proves a larger box empty,
  stretched along the shape's motion, and while the shape's next boxes stay
  inside it the walk is skipped, with the same result bit for bit. Ten
  37-shape cars over nine circuit-wide meshes: collide 0.33 ms a step to
  0.27, the step 10% cheaper; 24 cars 0.81 to 0.66. A room is tried only
  after a walk that found nothing (#463): a shape on the mesh proves no
  room, and the room's wider walk cost it more than the walk itself.
  Box3D's spinner (1,500 spheres in a cylinder mesh): collide 1.47 ms to
  1.30, the step 3.51 to 3.31 (Box3D 3.06).
- **Fast cars over fixed meshes** (#406). A fixed mesh (on a static
  body) with no rotation keeps its proven empty rooms in the world, so a
  far part's contact skips the move into the mesh's frame. A fast shape
  takes its own part of a sweep against a surface (its swept bounds,
  extent and centroid) once for every surface, the bounds at a full step
  from the mesh culling. Same bits. 24 cars of 36 parts over nine
  circuit-wide meshes: step 1.50 ms to 1.33, collide 0.76 to 0.67. Track
  meshes made in world coordinates at the origin get all of it; a rotated
  mesh gets the sweep half.
- **Moving meshes refresh their triangles** (#407). A mesh contact kept
  its triangles while the shape stayed inside its last query box, as
  Box3D's does, so a kinematic mesh, or a static one moved with
  `body_set_transform`, kept the triangles of where it had been: a
  kinematic wall passed through a ball at rest. A moving mesh's query box
  is now kept in its own frame, and a fixed mesh's is dropped when its
  body is moved.
- **Island batches** (#410). Every solver stage ends in a barrier all
  the step's workers meet, so a crowd of small islands gave each worker a
  few constraints per colour and paid more to meet than to solve. PhysX
  hands each small island to one task whole; here an island of at most a
  worker's share of the constraints is prepared, sub-stepped, restituted
  and stored by one task, colour by colour in the graph's order, while the
  rest keep the colours' stages. Every body meets the same operations in
  the same order, so the bits are the same. On 24 workers: 24 figures
  0.36 ms a step to 0.20, 150 figures 1.35 to 0.77, 10,780 cubes in
  separate pyramids 4.23 to 2.34. See [Threads](#threads).
- **Seams between static surfaces** (`enable_mesh_seams`, on by default,
  #412). Box3D flags only the edges two triangles of one mesh share, so
  where two static meshes or height fields meet, each side's border is a
  convex edge and a body sliding across takes its normal: a 600 kg box at
  47 m/s crossing a painted line laid as its own mesh was lifted at 0.52
  m/s flush and 1.02 m/s with the line 3 mm lower, and a ball rolling at
  8 m/s at 1.22 m/s. The world now matches its static surfaces' border
  edges and flags those that meet another surface flat or concave, as
  PhysX's cooking does inside one mesh; the same box and ball cross with
  under 0.001 m/s up, as on one mesh. Where the meshes are cut in rows,
  each row puts a vertex on the seam, and a box whose long side runs along
  the seam met each one's speculative contact from the mesh ahead (0.72
  m/s up at 47 m/s and 3 m/s across); such vertices are marked level too,
  and it crosses at 0.002 m/s. See [Shapes](#shapes).
- **Mirrored meshes keep their concave edges** (#413). A mesh scaled with
  an odd number of negative axes reverses its triangles' winding, and
  Box3D (and aephysics until now) took each edge's inverse-concave bit
  as its concave bit and dropped the rest. A mirror keeps a concave edge
  concave and only renumbers the edges, so 98 of 192 shared edges of a
  wave mesh mirrored in x came out wrong. Both bit sets now follow the
  renumbering, and a mirrored mesh's flags match those identified on the
  mirrored geometry itself.
- **Stage workers scaled to the work** (#403). Each of a step's solver
  stages ends in a barrier every worker meets, about 140 a step with four
  sub-steps, so on many workers a small world paid more in barriers than
  it saved: one ragdoll was 2.7 times slower on 24 workers than on one.
  The stages now run on sqrt(work / (0.25 barriers)) of the world's
  workers, from one to all of them; the other passes still use every
  worker. Same bits on any count. On 24 workers: one figure 0.108 ms a
  step to 0.045, 24 figures 0.58 to 0.40, 48 figures 0.84 to 0.60.
- **Mesh contacts with no triangle skip the manifold pass** (#400). A far
  mesh contact (its shape's box over the mesh's, no triangle under it)
  still ran the whole manifold pass each step to find nothing. It now
  refreshes its triangle cache first, as the pass would, and with no
  triangle and no manifold it only clears its touching flags, which is
  all the pass would have changed. Recycling is untouched. Same bits;
  24 cars of 36 parts over nine circuit-wide meshes: collide 0.85 ms a
  step to 0.55, the step 1.45 to 1.10.
- **Aggregates** (`create_aggregate`, `aggregate_add_body`, #397): PhysX's
  PxAggregate, a group of bodies one box in the broad phase, with or
  without collisions among its own. Same pairs, same bits; a car of 36
  parts is one box, and 24 such cars' pairs pass 2.6 times faster. See
  [Aggregates](#aggregates).
- **Convex decomposition** (`aephysics.decompose`, #391): Box3D has none;
  PhysX has V-HACD in Blast. Ported here with three changes, each
  measured: the grid's voxel is set by the mesh's longest extent (V-HACD
  takes the last axis's on a tie, which gave an L as wide as deep seven
  times the voxels asked for), a hull's vertices move to the mesh's nearest point
  rather than along a ray from its centre (an L's hulls hold 1.008 of its
  volume, 0.957 by the ray), and the grid grows by an exact cube root
  rather than libm's pow, so the hulls are the same bytes everywhere. With
  only the hulls' possible vertices handed to quickhull, and quickhull
  picking from a queue on large hulls (#393), it runs 4.6 to 30 times
  faster than the reference. See
  [Convex decomposition](#convex-decomposition).
- **Kinematic-static softness** (`enable_kinematic_static_softness`): a
  kinematic body's contacts take the stiffer static softness, so a body the
  game drives hard does not sink into what it pushes.
- **Hulls that settle on an edge.** A hull resting on an edge or vertex
  rocked forever in Box3D, in a 400-step cycle. Its face contact here also
  takes the vertices already within the speculative distance, so it comes
  to rest. A box resting flat has no such vertex, so stacks are unchanged.
- **Elliptical and off-axis cones** on spherical joints
  (`spherical_joint_set_cone_ellipse`, `spherical_joint_set_cone_axis`),
  for hips and shoulders. A circle about z stays the default, bit for bit.
- **A spring per axis** on spherical joints
  (`spherical_joint_set_spring_axes`): the swings and the twist sprung
  apart, as PhysX D6's swing and twist drives. Equal axes stay Box3D's one
  spring, bit for bit.
- **Drives per axis** on spherical joints
  (`spherical_joint_set_axis_drives`): each axis has a torque limit and a
  target velocity, as PhysX D6's drive force limit and drive velocity. A
  pose spring given the target's velocity follows a moving target instead
  of trailing it.
- **Joints that break** (`break_force`, `break_torque`): past either after
  the solve, a joint is destroyed and reported, and its bodies collide
  again, as PhysX's `setBreakForce` and Unity's `breakForce`.
- **Kinematic touch reports** (`body_enable_kinematic_contacts`): a
  kinematic body's contacts with static shapes and with other kinematic
  bodies, reported with points and never solved, as PhysX's
  `eFORCE_STATIC_KINE_NOTIFICATIONS` and `eFORCE_KINE_KINE_NOTIFICATIONS`
  (#440). Box3D pairs no two bodies of which neither is dynamic.
- **Mass scales per joint side** (`joint_set_inv_mass_scales`): a joint
  sees either body as heavier or lighter, as PhysX's
  `PxJoint::setInvMassScale0/1`. At 0 a ragdoll's parent bone is not moved
  by its child's joint (UE5's parent dominates).
- **A locked minor on a cone** (`spherical_joint_lock_cone_minor`): the
  joint swings only along one arc and still twists, as an elbow does.
- **Twist read from a cone's centre.** Box3D reads a spherical joint's
  twist about frame A's z. For a cone centred off it (a shoulder's, whose
  rest hangs down), an arm raised overhead is near the far pole of that
  split, and the twist read jumps by up to pi between steps. The twist is
  read from the cone's centre instead, so it stays well defined across
  the whole cone. The rest still reads no twist. Cones about frame A's z
  read it as Box3D does.
- **Limit rows made each sub-step.** Box3D builds a spherical joint's cone
  and twist rows once a step, where the step starts (its source asks
  whether an updated swing axis would help). A limb swinging fast turns
  about half a radian in a step, so the cone pushed it back about where it
  had been: a foot landing on its shin ran 1.2 rad past its cone, and more
  sub-steps did not help. Here each limit that can act in a sub-step has
  its row built again there, where the bodies are, as Box3D already does
  for a revolute joint's perpendicular rows. A limit too far away to act
  keeps its row, which gives the same bits at no extra cost. Over sixteen thrown figures the worst overrun is 0.69
  rad at 4 sub-steps, 0.47 at 8 and 0.24 at 16. An elliptical cone pushes
  along the normal at the nearest point of its rim. The direction a row is
  built along then turns no faster than the rim curves, so a foot pressed
  hard against its limit comes to rest instead of shaking.
- **Ground contacts sized to their load** (`loaded_contacts`,
  `physics_world.enable_loaded_contacts`). Box3D's soft contact is a spring
  sized to the contact's own effective mass. A light body holding up a
  heavy one through joints, such as a foot under a ragdoll, stands on a
  spring sized to the foot. An 84 kg figure on 1.16 kg feet pitched its
  soles 0.0125 rad into the ground and rocked on them at half a hertz,
  barely damped; a 1 kg box under a 100 kg box sank 7 mm. With the option
  on, a point against a static or kinematic body has its spring made, once
  a step, for the mass its impulse held up: the same hertz and damping
  ratio, sized to the load. The box sinks 0.07 mm, as a box on its own
  does, and the feet lie flat. A point carrying no more than its own body
  is unchanged, and so are contacts between two moving bodies, where a
  light body squeezed between two near-rigid contacts shook. Joint limits
  have the same sizing; see the next item.
- **Joint limits sized to their load** (`loaded_limits`,
  `physics_world.enable_loaded_limits`). A joint limit is a spring sized to
  the joint's own bodies, so a light limb pressed to its limit by a heavy
  body gives as the limb's spring would. On firm ground (`loaded_contacts`)
  a ragdoll lying on its arm rested 0.13 rad past its shoulder's cone.
  With the option on, a joint whose point holds up more than its own
  bodies has its limits' spring made, once a step, for that mass. Over
  sixteen thrown figures with ankles, at 4 sub-steps with both options on,
  the worst settled excursion is 0.014 rad (0.145 with the ground alone,
  0.052 with neither). An 80 kg pole leaning on the 0.1 rad cone of a joint
  on a 1.16 kg foot rests 0.002 rad past it instead of 0.044. Only the
  limits change: sizing the point and the locks the same way held a light
  foot between them and the ground too stiffly for one solver pass, and a
  welded figure toppled. A joint's point still gives a few millimetres
  under such loads; more sub-steps, with `joint_set_constraint_tuning` at
  up to an eighth of the sub-step rate, are what stiffen it.
- **A parallel joint's torque cap is the torque applied.** Box3D caps the
  impulse of the joint's two rows. Those rows are the half-angle's, about
  half a unit long near alignment, so a joint given `max_torque` 331 N m
  applied at most 165.6. Here the cap is on the torque the rows apply,
  which `joint_get_constraint_torque` reports.
- **A parallel joint's impulse turns with the bodies.** The rows turn with
  the bodies between sub-steps. Box3D carries their impulse over as the old
  rows' two numbers, so the turn shows as torque nobody solved for. Near a
  half turn the rows' impulse is cap / (0.5 cos(angle / 2)): a joint at a
  2 N m cap swung through it applied 15% over the cap, 38% over on the
  crossing step, and almost nothing on the step after. Here the impulse is
  carried into the new rows as the torque it is, and the joint applies the
  cap and no more. When the rows haven't turned, results are Box3D's bit
  for bit.
- **Quaternion polarity in a joint's prepare.** q and -q are one rotation.
  Box3D's parallel and revolute solves match B's polarity to A's, but their
  prepares do not. So a joint past a half turn, or one whose body had spun
  a whole turn (its quaternion negated), warm-started each step backwards:
  the parallel joint above then applied half its cap. Here the prepares
  match it too, and q and -q step alike to the bit.
- **A joint's limits can be softer than its point** (`joint_set_limit_tuning`,
  `limit_hertz`). Box3D's limit rows read the joint's one constraint
  softness, so softening a stop softened the point and locks too. Off by
  default. A ball joint's twist stops take a tuning of their own
  (`spherical_joint_set_twist_limit_tuning`).
- **A joint with no dynamic body holds no impulse.** When `body_set_type`
  leaves a joint between kinematic or static bodies, it is not solved.
  Box3D keeps the impulse it last gathered. So its force kept reading that
  impulse for as long as the joint was inert, and when a body turned
  dynamic again, the next step warm-started it into bodies that had moved
  meanwhile. Here its impulses are cleared, so it reads zero and starts
  cold.
- **The parallel and revolute torque reads** use the frames as they now
  stand: the axes the last sub-step solved along and the next step
  warm-starts along. Box3D reads along
  the step's starting axes, so near a half turn a saturated parallel joint
  read 7.9 times its cap.
- **An elliptical cone's separation** (`joint_get_angular_separation`) is
  measured against the ellipse's radius toward frame B's z, not against its
  major half-angle.
- **A set of bodies' solver state** (`save_body_set`, `restore_body_set`,
  `joint_get_impulses`, `joint_set_impulses`), for late-joining peers,
  whole articulations included (#284).
- **Canonical begin order** (`canonical_begin_order`, `order_key`):
  contacts that start touching together are coloured in an order two
  worlds share, so a late join stays bit for bit.
- **Mesh queries without a cap.** Box3D's mesh contact fills a buffer of 256
  triangles and warns; here the buffer grows.
- **No sideways ghosts on a flat floor.** Box3D takes a hull's face as the
  contact normal against a triangle whenever the hull is more than 1 cm
  deep, whatever the angle, so a hull cannot tunnel at a border or a step.
  Where a triangle reaches under one side of a box only by a sliver, that
  side is the separating axis, and the contact pushed the box sideways
  even on a level floor: about 3% of the contacts of a box pressed 1 cm into a
  flat grid, turned and tipped a little. A triangle whose three edges are
  flat lies inside a level area, so such a contact on it is dropped;
  borders, ridges and steps keep Box3D's rule. PhysX 5.13 fixed the same
  kind of ghost in its mesh contacts.
- **No ghosts at a flat inner edge or corner (#418).** Box3D gives a hull
  touching a triangle on one of the hull's faces that face's normal, and
  past an edge or a corner of the triangle the direction between the
  closest points. Where the surface runs on flat beyond that feature (an
  edge flat against its neighbour, within 5 degrees, a corner both of
  whose edges here are, or a seam of #412), that normal is a ghost: a
  rounded hull's sloping face over an inner edge of a flat road held it
  off along the slope and threw it up as it slid along the edge, and a
  hull just past a triangle's corner was pushed back against its motion.
  A car's floor sliding along a painted line at 47 m/s was thrown 1.7 m.
  There the contact takes the triangle's normal, each point's separation
  its height over the triangle's plane, and only the points within the
  speculative distance, as PhysX 5.13 gives a convex's contacts on a mesh
  the triangle's normal. A normal within the 5 degrees is left alone, and
  so is everything at a border, a ridge or a step. A box balanced on its
  edge over an inner edge of a flat mesh now rests on the floor's normal,
  where Box3D gives each face at the box's edge its own.
- **Field contacts recycled within a slop (#425).** Box3D recycles a
  contact while its bodies move less than the recycling distance (5 cm),
  keeping the manifold's anchors. A field contact's manifold holds the
  deepest point of each sampled triangle, not every feature near the
  other surface, so a turn under that distance brought a corner the
  anchors never saw into the floor: a field cube settling on a slab sank
  12.8 mm (a hull pair 6.9), and a pile of field cubes rested 3 mm deep. A
  field pair is recycled only within a linear slop, the overlap the solver
  allows. PhysX keeps no manifold for these: its persistent-manifold table
  sends mesh against mesh to the same contactMeshMesh, sampled every step.
- **Mesh contacts asked again before a wall (#503).** Box3D recycles a
  touching contact until its bodies moved 5 cm, but its points reach 2 cm,
  and a mesh is many surfaces in one contact: a slow ball sliding along a
  mesh's ground went up to 5 cm into a wall of the same mesh. Once what a
  pair moved since its last collide and what it moves in the coming step
  pass 2 cm, a mesh contact is recycled only while the shape can reach no
  triangle in the step that leans more than 24 degrees off its manifolds
  and that it is in front of. A compound's contact is recycled over 2 cm.
- **Mesh vertices moved in place (#501).** Box3D has none. PhysX's
  `getVerticesForModification` and `refitBVH` write the mesh every shape
  shares, lose its active edges, and are recommended for scene queries only.
  `shape_move_mesh_vertices` gives the shape its own mesh, flags the edges
  round the change as creation would, and tells the contacts and sleepers
  there; nothing else on the mesh is touched.
- **Height fields changed in place (#497).** Box3D has none. PhysX's
  `modifySamples` writes the block every shape shares and leaves each shape,
  and whatever rests there, to the caller. `shape_change_height_field` gives
  the shape its own field, wakes what sleeps on the changed ground, and
  leaves the same field, bit for bit, as one made from the new heights.
- **Rolling resistance by its law.** `rolling_resistance` is the tangent of
  the slope a ball just stands on, whatever its mass and radius. Box3D's
  limit has a tolerance of 0.0003 N m s, so a ball of 100 g never rolls on
  any slope once it has some, and between a ball and a box its lever is a
  quarter of the box's inner radius when that is larger, so a thick floor
  held a ball harder than a thin one. Here the limit has no tolerance and
  the lever is the round shape's; two boxes keep Box3D's quarter.
- **A material changed under a body at rest.** Box3D's recycled contact
  keeps the friction, restitution, rolling resistance and belt speed it was
  made with, so a new material waits until the body moves: a belt switched
  on under a crate never starts it. Here a material setter, and a new
  mixing callback, have the contacts mix again on the next step.
- **Retiring a sleeping island (#424).** Neither Box3D nor PhysX turns
  resting bodies into static geometry. `retire_island` makes a complete
  sleeping island one static compound of its pieces' shapes where they
  rest, without waking anything, under a caller's piece budget, and
  refuses an island it cannot keep exactly (a joint, a kinematic support,
  a sensor). In a 288-brick scene with two volleys, 256 bricks retire for
  1 ms over the whole run.
