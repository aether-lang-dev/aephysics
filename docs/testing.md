# Testing and benchmarks

aephysics is held to two references. Box3D's own tests are ported, at
their tolerances, for every layer that has them; where Box3D tests a layer
only through its world, the test here is our own, usually against a brute
force. And every layer is timed against the same code in Box3D, built on
the same machine.

## Running the tests

```sh
scripts/test.sh
```

What it runs, in order, counting every failure and exiting non-zero if
there is any:

1. `ae check` on every module, whole. A warning fails it too.
2. Every benchmark built, not run, so an API change cannot leave one
   behind.
3. Every `tests/test_*.ae` built and run. Each prints its checks and exits
   non-zero on any failure.
4. Every `examples/*.ae` built and run.
5. `scripts/golden_trace.sh check`: the determinism trace (below).

`AETHER_AEPHYSICS_CFLAGS` adds C flags to every build: `-mavx2` makes the
wide stages one AVX2 register in the plain copy too, `-O0` checks the
unoptimized build.

## The tests

**Foundation**

| test | what it holds the engine to |
|---|---|
| `test_math` | Box3D's test_math.c: the deterministic atan2, cosine and sine against libm within their stated accuracy; vectors, quaternions, transforms and matrices |
| `test_basics` | Box3D's test_bitset.c, test_id.c, test_table.c, test_container.c and test_allocator.c; the name cache with Box3D's own hash values |
| `test_hash` | Box3D's test_hash.c's properties on the engine's content hash |
| `test_parallel` | tasks run as the worker they were given; `parallel_for` covers every item of a range exactly once, however the blocks fall |
| `test_host_api` | a host's allocator takes every block a world on four workers makes, and gets each back; the log, the counters, the version |

**Geometry**

| test | what it holds the engine to |
|---|---|
| `test_dynamic_tree` | Box3D's test_dynamic_tree.c: queries against a linear scan, refit and rebuild, save and load, ten corruptions refused, centimetre boxes at 10,000 km; a tree made without the queries' stacks (#429) builds and rebuilds into the same nodes and still answers a query |
| `test_hull` | Box3D's test_hull.c: analytic cubes and tetrahedra, the vertex limit, redundant input, the stress builds; hulls past the conflict queue's start pinned to the face walk's (#393); one workspace through builds of every size, each equal to a fresh builder's, its second round allocating nothing (#395) |
| `test_distance` | Box3D's test_distance.c, plus spheres and capsules at analytic distances and warm against cold caches |
| `test_manifold` | Box3D's test_sat.c (the separating axis against a brute-force oracle over 7,000 random pairs) and test_manifold.c's hull, sphere and capsule parts |
| `test_triangle_manifold` | the triangle parts of Box3D's test_manifold.c; a box's sloping face over a triangle's edge, its edge across it and its corner beside the triangle's take the triangle's normal when the edge or corner is flat and keep Box3D's otherwise, a corner with only one of its edges flat no flat corner (#418) |
| `test_mesh` | Box3D's test_mesh.c: strided, welded and clockwise meshes; rays and casts against analytic hits; a query's proven empty room (#388) on a wave, a mirrored wave and a soup of slivers and walls, 9,000 random queries visiting what the plain query does and nothing found in any box inside a room; the separating reach's flag the overlap test's on 20,000 triangles |
| `test_mesh_change` | a mesh's vertices moved in place (#501): after each of 200 random moves, with edges flagged and without, the flags, area and ray hits of the mesh made anew and a tight box at every node of the tree; bad moves refused whole; in a world a crater wakes the crate over it alone, raised ground meets a ball hovering over it, the caller's mesh and a twin shape stay as they were, the shape keeps its own mesh through another scale, a recording replays and a snapshot goes on alike; scaled, mirrored and kinematic meshes; walls raised ahead of 98 balls, out of their boxes but where their contacts had proven the mesh empty or held its triangles, on level ground and ground turned half round, stop every one |
| `test_height_field_change` | a height field changed in place (#497): after each of 200 random changes, over borders and holes, the field made anew bit for bit; in a world a crater wakes the crate over it alone, a hole lets one through, raised ground meets a ball hovering over it, a contact whose box reaches ground changed ahead of its ball asks again, the caller's block and a twin shape stay as they were, a recording replays and a snapshot goes on alike |
| `test_height_field` | Box3D's test_height_field.c, casts against a brute force over a wave, its files read and written in Box3D's own format |
| `test_watertight_rays` | rays along a grid's row, column and diagonal lines and through its points, on a mesh and a height field, every one a hit where it was aimed; 200,000 random rays answered as the edge-volume test answered |
| `test_compound` | Box3D's test_compound.c, the byte round trip, ten corruptions refused |
| `test_shape` | Box3D's test_shape.c: masses, bounds, rays, the far-origin precision |
| `test_collision` | Box3D's test_collision.c: box validity, a ray against a box in every case, fat bounds at 10,000 km |
| `test_mover` | Box3D's test_mover.c: the plane solver and the shapes' mover collisions |

**Collision and the world**

| test | what it holds the engine to |
|---|---|
| `test_broad_phase` | the pairs found against a brute force through every kind of proxy change; with aggregates, the pairs equal a plain broad phase's step by step through member changes, resets and a save and load |
| `test_aggregates` | a world of ragdolls, crates, a bullet and an explosion in aggregates stepped bit for bit as one without them, through members joining and leaving, bodies made static, an aggregate destroyed, a filter changed, a snapshot and a recording; self collision off and on |
| `test_empty_mesh_pairs` | a hull in a large fixed mesh's box with no triangle near is let go before its bodies are read (#489), hovering or flying; it is not once it comes down, slowly or at 60 m/s, or the mesh is moved up to it or given other triangles; over a turned mesh, and for an articulation's link, the whole pass runs |
| `test_rolling` | rolling resistance against its law: balls of 2 g to 1000 kg, 5 and 20 cm, on a 10 degree slope gather the speed the resistance leaves them, or stay, on a thick and a thin box, on a mesh and as an articulation's link |
| `test_material_change` | a material changed under a body at rest reaches its contact on the next step: friction, restitution, rolling resistance and belt speed, by every setter and the world's mixing callbacks, on a hull floor and on a mesh's second material; a belt carries a resting crate, and a sleeping one once woken; with nothing changed the contact is still recycled |
| `test_mesh_contact` | the four-point cull, the triangle cache, spheres across seams, height fields; a fast box's cache skipping walks inside proven empty rooms, step by step the same as a twin that always walks, on a plain mesh and on a mirrored one under a turning transform, and on fixed meshes (rooms in the world when unrotated, #406) near the origin and 12 km out, the box also lowered in sub-millimetre steps onto the surface |
| `test_mesh_mass` | closed meshes on dynamic bodies (#415), 15 checks: a box mesh has the box hull's mass, centre and inertia to its float vertices, plain and mirrored at a non-uniform scale; a torus mesh's volume and inertia are the torus's within 1%, the error falling fourfold as the tessellation doubles; a grid is open and massless, a box wound inside out the same solid; a dynamic box mesh weighs 500 kg and lands where a box hull does, the rest offset higher; a ring of 2,304 triangles dropped flat around a pole rests on the ground around it, and a 4 m box rests level on a static grid of 10 cm cells (both sank with the 256-triangle cap) |
| `test_mesh_sdf` | a closed mesh's signed distance field (#415): a box mesh's is the box's distance at every grid point, a torus mesh's the torus's within its tessellation, signed right off the surface and between grid points within a twentieth of a cell more; its gradient points the torus's way out within 10 degrees off the ridges; the descent finds a large triangle's deepest point in a field; inside out the same field; none for an open mesh, a spacing of 0 or a grid past the cap; a def's spacing cooks it; the block check takes it and refuses one running past the block or holding a NaN; prints the cooking time and bytes at three cells |
| `test_sdf_contact` | a mesh with a field against other surfaces (#415): a box mesh rests on a static grid mesh where a box hull does, level, on a grid of 5 cm cells too (the field's gradient as the normal), at scale 2 and off the origin, and dropped on an edge settles flat; a ring rests flat on the grid and on a height field (it sank to 0.067 with the clusters' widest-points cull); without a field it passes through and makes no contact, and still rests on a hull; two field boxes stack; two fields (#421): a cube's corner held 10 mm and 30 mm into a slab reports its depth whichever shape was made first (one way, 0 and 7.4 mm), and dropped corner first it sinks no deeper than a hull pair (6.9 mm; 12.8 recycled like a convex pair, #425) and rests flat within 0.25 mm in both orders (0.8 mm tilted at PhysX's 1e-6 reduction tolerance), with one manifold on the slab's normal (#422; eleven with the gradient everywhere); a static compound (#420): a box mesh with or without a field rests on a hull child and a ball child, a field one on a grid mesh child where a box hull does (a plain one passes through, no contact), a conveyor child carries it as it carries a hull, and a world in mid contact saves, loads and steps on bit for bit |
| `test_retire_island` | a sleeping island made one static compound (#424): two stacked 20 cm cubes refused at a budget of one piece (both stay asleep), retired at two into one static body of two children, the pieces gone, two end events and nothing woken; rays hit the children where they hit the pieces, with the same materials and the reported child; a cube dropped on it rests on it and begins touching; a hull, a rounded box and an upright cylinder each its child by kind; an awake island, a joint, a kinematic support, a sensor and differing filters refused; a snapshot round trip and a recording replay bit for bit |
| `test_mesh_seams` | seams between separate static surfaces (#412) and mirrored meshes' edges (#413), 27 checks: a box and a 24-box body sliding at 47 m/s across a painted line laid as its own mesh, flush, 3 mm lower, cut in a T-junction, turned 30 degrees and mirrored, stay on the ground as on one mesh (with seams off too, since #511); a ball rolling across at 8 m/s; a wall meets the floor concave, two height fields side by side flat; no seam for a lone mesh, a strip 5 cm lower or 5 cm away, a duplicate laid over another; a short strip along half a long one leaves the long one a border; matching follows moves, `shape_set_mesh`, the switch and a snapshot load; a wave mesh mirrored in x, y and xyz gets the flags identified on the mirrored geometry; strips one cell wide cut in rows (1 m both sides, or 4 m against 1 m) are crossed at 3 m/s with the floor's long side along the seam without a kick (with seams off too, since #511), and the line's vertices along the seam are level, its end ones not; a rounded floor (long sides turned up in 5 cm arcs, the back rising) with a car's mass crosses the road of rows yawed 2 and 5 degrees without a kick (0.23 m/s before #418) |
| `test_mesh_recycle` | a slow body on a mesh meets the next surface where it stands (#503): a 5 cm ball at 0.3 and 1 m/s towards a slope of 80 degrees of a height field and an upright wall of a mesh, and a 7 cm capsule foot sliding to the slope and to a kerb 10 cm high, from sixteen starts each, get no more than 3 mm farther than when they collide every step (up to 55 mm before) |
| `test_open_edge` | a hull along an open mesh edge (#498): a 505 kg floor with rounded edges crosses from a road and its painted line to a verge level with them or 0.5, 2 or 4 cm lower, at 30 and 64 m/s, twelve crossings each, without being thrown (14.8 m/s up before); a 10 cm capsule lying along the road and one across it make the same crossings (12.2 m/s up before); a leaning box on a plate's border, at a vertex and between two, is met square to the border, and at the plate's corner past both borders; an edge lying across the way (#511), passed over 6 to 18 mm up at 5, 20 and 52 m/s from 87 distances each, does nothing to the floor or the capsule (8.8 and 14.2 m/s up before), and one 3 cm up in their way is met |
| `test_dynamics` | the step-free parts of Box3D's test_body.c, test_world.c and test_joint.c: bodies, shapes, contacts, islands, sleep, joints, sensors; a ball lifted off a tilted mesh at 41 heights, its contact bit for bit the same mesh's as a compound's child (which always runs the manifold pass), and on the mesh and a height field touching exactly when it has manifolds, with contacts left alive with no triangle (#400); a static mesh moved through a ball at rest, its contact finding the wall's triangles (#407) |
| `test_sensor_overlaps` | 80 sensors against 240 visitors of every kind, against brute force |
| `test_world_queries` | 300 bodies of every kind; 3,000 rays, overlaps and casts against brute force |
| `test_threads` | four threads querying meshes, height fields, compounds and hulls at once, every answer the serial one |
| `test_background` | the background lane (#196) and the static scene (#197): long tasks beside a world's steps, the world stepping bit for bit as without them; a static scene's rays the world's own static hits, bit for bit, from the lane's threads; the static version moving for every static change and for none other; a query's body kinds (#423): 400 rays asking for static bodies alone, in a world of 600 more boxes in their way and moving boxes of both kinds in aggregates, hit what rays rejecting moving bodies in the visitor hit, bit for bit, before and after a static ground is added, moved and removed, walking fewer tree nodes; kinematic, dynamic and both moving kinds the same; every kind walks what 0 walks; a static scene asked for moving bodies hits nothing |
| `test_character` | the character controller (#506): as far as it is sent on level ground, up a slope of 30 degrees and on a mesh of 5 cm cells; steps of 10 and 33 cm climbed and one of 40 not, slopes of 44 degrees walked and 46 not; stairs up and down; along walls, still in a corner, under a beam, at a ceiling, out of a wall it starts in; platforms that slide, lift, sink and turn; a crate of 50 kg pushed and one of 200 not; another way up; a kinematic car at 1.5, 5 and 12 m/s puts it aside no faster than it goes; steps of 29 cm, 20 m and 60 m through nothing; forty to one place and none inside another; 48 courses on four threads at once end to the bit where they do alone; a recording replays |
| `test_fronts` | the sparse factorization under the cloth (#508): 60 random matrices of 3 x 3 blocks, neighbouring and scattered, solved to round-off, the same bits on four lanes and eight, all memory given back |
| `test_cloth` | a cloth by itself (#508): the stretch of a hung sheet, the bend of a clamped one, the catenary between two points and the period of a swing against their closed forms, at several finenesses; a swing gains no energy, a free sheet keeps its momentum; air's drag and lift by the angle it is met at, pins that move, meshes refused |
| `test_cloth_world` | a cloth among bodies (#508): at rest on a floor, held and sliding on a slope as friction says, draped over a ball, momentum kept with a thrown one, a ball at 100 m/s stopped, a ball, a box on its corner and a thin rod narrower than a cell caught between vertices and at rest there, the ball at 8 m/s too, a box borne flat by a ridge, a sensor passed through, carried and lifted on a tray, a ball lying in a hammock, a mesh and a filter; tied to a rail that moves and turns; a box hung from it by its own weight's stretch, asleep without being woken, and woken when it is untied, pulled, or its cloth destroyed; ties whose forces add up to the box's weight within 1%, and break when too weak; ten cloths stepped one by one and together on 1, 3 and 8 workers to the same bits; saved in mid motion with its world and loaded into a copy and back into the first, on to the same bits, a body asleep on it the copy's, and refused when damaged, cut short or of another mesh; asleep on a table with a box, woken by each of twelve causes (wind, gravity, pins, ties, a shape moved, added or gone, a small ball into the middle of a cell) and by none of four that change nothing, and loaded asleep beside its world, on to the same bits; everything twice with all memory given back |
| `test_cloth_self` | a cloth against itself (#508): a sheet dropped on a held one lies 2 cm over it and still, thrown at 5 to 50 m/s stays on its side, and so does one struck by a third within a step; stiff cloth drawn hard over another is not pulled through; two free ones that meet keep their momentum and gain no energy; friction holds one on a slope and lets it slide as far as it should within 12%; six sheets of three gaps and two stiffnesses fall in heaps, no edge through a triangle, and come to rest (without `apart` they go through); saved in the midst of it, on to the same bits; a sheet of 1,229 vertices, with `apart` and without, on 1, 3 and 8 workers to the same bits; a ripple in a sheet finer than `apart` the same bits as without it; a vertex free among held ones, met by a held sheet, is only pushed aside (#528) |
| `test_sheets` | cloths against each other (#537): one on another on a floor, held by its rim and over a soft block, 10 mm off it and still, no edge through a triangle, to the same bits on four workers, and with their places in the list changed again and again; an empty place put before them changes no bit; one thrown at a held one at 5 and 120 m/s stays on its side; one vertex free among held ones is pushed aside by a held sheet and not thrown; a stiff one drawn hard over a held one is not left under it; two free ones keep their momentum and gain no energy; friction holds one, or lets it slide as far as it should within 6%; two layers of one cloth on another, then by themselves when that is destroyed; what slept on one that is gone wakes and falls, and one far off sleeps on; on from a saved state to the same bits; all memory given back |
| `test_soft` | soft solids (#515): a hung bar's stretch within 3% and a level one's sag within 5% of their closed forms, 1 to 3 cells thick; a free one keeps its momentum and 99% of its spin at 20 rad/s for 1 s and gains no energy; crushed to a tenth, flat, to a point and at every corner at once, it comes back; pressed by its own weight and by 40 kg as it should be within 3%, the top layer by 4 kg within 5%, asleep, and as high as before with the load gone; struck by a box at 10 m/s, momentum kept and the box kept out, and the pushes told of are on its struck face, met at 10 m/s, and add up to what it got; foam that gives at 8 kPa keeps no dent of 2.5 kPa, is crushed to its densest by 9.8 as far as it should within 3%, stays so or is back to 1/e in the time given within 5%, or to the quarter of it that is to stay, and sleeps when done; held a fifth shorter it bears the stress it gives at; struck it sends the box back slower, gains no energy, and does the same turned, about as fast as at steps 64 times as fine; pushed at a thin wall, a light box stops there, and so does all of the block; held to a wall and up against it, within a millimetre inside to a centimetre off, a barrier stands within 2 cm (#528); a box on two blocks goes as half of it on one, and lying over two presses each by half its weight, all asleep; three blocks joined by light plates hold when the middle one is struck, keep their momentum and do the same on 1 and 4 workers, and five do with a car scraped along them at 30 m/s; along loose ones a car keeps as much speed at 32 sub-steps as at 4, within a fifth, and is neither pressed into the floor nor thrown up, by barriers off the floor or on it; two of foam stepped one by one and together on 1 and 4 workers, and on from a saved state, to the same bits; put to sleep as they are made, blocks stay where they are until struck, only the struck one wakes, and none is put to sleep with something awake at it, a pin to be moved or sleep off; a box, one with walls along the diagonal of the lines it is told by, and a ring are filled with the cells they should be, and a mesh with a face missing with none; a finer mesh carried where it was made, at any even strain exactly and also outside the cells, its normals square to the surface, without an edge between cells of a bent bar, and with a place and unit normals when all is crushed to a point; two that meet at 10 m/s keep their momentum, gain no energy, and go on from a saved state to the same bits, two stacked sink as far as one as high within 1%, sleep, and lie still when one never does, one holds on another on a slope of 0.4 and slides on one of 0.6 by a friction of 0.5, a box at two that are at each other loses and gains nothing, on 1 and 4 workers to the same bits, half a kilo over two of 37 is not flung, and a flush row wakes one after another, not one a metre off, and sleeps again, also seven held to a wall and struck at 25 m/s (#527), and at 19 m/s at an angle, where two edges a little across each other let go and caught without end; two beams edge across edge at 2 m/s are stopped there, axes over 0.63 m apart of the 0.707 at which they touch (0.51 before), also when they change places in the set, with momentum and energy kept and the same bits from a saved state, and a beam with one edge across two solids made alike holds by its friction on each, whichever is first (#531); two wheels welded to a car stay within 2 cm of it as foam stops them at 15 m/s (112 mm before), and joined blocks scraped by a car on welded wheels, with a bolt on each plate, hold as they do without (#532); a C whose upper arm comes down on its lower one under 20 kg is shut to 2 mm (it went through to the floor), its arms sent together at 3 m/s stop at each other with momentum and energy kept and the same bits from a saved state, and the same without a world, #531's two crossed beams as one solid of two pieces are stopped edge on edge like two solids, and foam crushed to under half its height is to the last nanometre as one that does not look for itself (#533); a cloth laid over a block lies 10 mm off it, corners still, to the same bits on four workers, and falls through without `meets`; a block of 22 kg dropped at 10 m/s into a held sheet, fine or coarse, wound either way, never comes nearer than 5 mm to it and comes to rest; a beam lies across a ribbon that only its edges cross; a scrap gliding over a block's edge gains no speed; a box on the cloth on the block, or half on each, rests (#535); a block hung from another by nine seams pulls on them with its weight within 1%, gapes less than 0.2 mm, sleeps and wakes with it, falls when they are too weak, and either may be destroyed first; two sewn end to end turn as one with spin and energy kept, on from a saved state to the same bits; a cover goes with the block it is sewn to, 10 mm off as it was (#536); definitions refused; everything twice with all memory given back |
| `test_mover_world` | the world parts of Box3D's test_mover.c |

**Solving**

| test | what it holds the engine to |
|---|---|
| `test_contact_solver` | a cube on a slab, the solver's passes run by hand with Box3D's numbers |
| `test_contact_solver_wide` | one scene solved one contact at a time and eight at a time lands in the same place |
| `test_integrate_wide` | the awake bodies integrated eight at a time (#443) give the scalar loop's bits: 61 boxes with three different extents, among them forces and torques that change every step, gravity scales (0 among them), damping, motion locks on each axis, spins past the quarter turn a step (capped) and the same spin allowed fast rotation, speeds past the world's cap, kinematic bodies that move, and two bodies with caps of their own (their groups go to the scalar loop); stepped with and without the lanes on one worker and on four (where island batches, #410, bring their bodies through the step's body order), the same world hash after every step, the same bodies capped at every step, and the same pose and velocities of every body at the end |
| `test_joint_solver_wide` | motor, revolute and spherical joints solved four at a time (#409) give the scalar solve's bits: 23 motor joints with each part (angular spring, angular velocity, linear spring, linear velocity) on in some and off in others, caps that bind, turned and offset frames, and static, kinematic and dynamic anchors; 22 revolute joints mixing spring, a motor whose cap binds and limits (one pushing), and one hinge whose sides cannot turn; 26 spherical joints with cones (about frame A's z, off it, elliptical, with the minor lock), twist limits, a spring, a motor whose cap binds (cone and twist limits pushing), and the two kinds left to the scalar solve (a spring per axis, a plain ball joint) beside them; stepped with and without the lanes on one worker and on four, the same world hash after every step and the same force and torque on every joint |
| `test_contact_controls` | PhysX's per-body contact controls (#337, #338, #339), wide and scalar: dominance groups one way and reversed, a static floor of a higher group; push-out capped at 0.5 and raised to 10 m/s; a capped cube sinking at the closed form's 6.25 m/s^2; the settings refused out of range |
| `test_solver_iterations` | PhysX's per-body solver iteration counts (#383), wide and scalar: a 1380 kg car dropped 1 to 3 m onto a limp figure sinks its bones 0.07 m and more with one pass and springs back, with the bones at 4 and 4 less deep at nearly every drop and under two thirds as deep on average over twelve poses, and the car springs back slower; the car alone hardly springs back on bare ground; a 200 kg weight on ten 0.5 kg links stretches less at 8 passes; the settings read back, refused at 0 and 256, kept by a snapshot; a resting box's contact moved to the overflow and back keeps it resting; set and unset before stepping, bit for bit |
| `test_impact_response` | PhysX's sweep CCD response (#343): the reference's rebound and one-sub-step tunnelling with it off; off, a sphere and a capsule of radius 0.25 m at 30 to 400 m/s at a hull, a mesh, a compound's hull and a height field, and a box mesh at a static ball, no nearer than touching (a mesh's rest offset short of it), ending there and barely leaving, with 4 sub-steps or 1 (#446); on, a box at 10 to 240 m/s at rest at a 2 cm wall with 4 sub-steps or 1; restitution 0.5 giving half the speed back; a ball leaving a floor rolling at 5/7 of its slide; a kinematic wall's speed; a bullet on a dynamic body as the reference; the impulse cap; the impact's hit event; the setting and its snapshot |
| `test_mesh_continuous` | Continuous collision for a dynamic mesh (#415): a mesh's least extent is half its least thickness (a box mesh's half side with or without a field, at scale 2 doubled, at (2, 1, 2) the least factor's; a ring's tube radius and a 2 cm panel's half thickness from the field); a 0.5 m box mesh at 10 m/s lands on a 5 cm slab (it fell through with the corners' 0.43); at 320 and 640 m/s, flat, turned and spinning, with and without a field, it stops on the slab (it went through: meshes were not swept); with a field it stops on a grid mesh and a height field, turned held by its core (without the core it went through); without a field it passes a grid mesh exactly as with nothing there; landing (#431): turned at 20 m/s onto a grid mesh within 45 mm (88 before), at 40 m/s onto a height field within 60 mm (88), at 320 and 640 m/s within 120 mm (230), spinning at 160 m/s within 120 mm (207), flat at 40 m/s onto a height field within 20 mm (157 without the facing rule), flat at 160 m/s onto a grid mesh within 30 mm (67 when it reached out before touching); through a sensor one begin event; a bullet mesh stops at a thin dynamic plank and pushes it |
| `test_thin_walls` | Round shapes thrown at thin static walls (#457), no gravity: a 2 cm hull wall and a single-sided mesh sheet, six turns, sizes 0.1, 0.3 and 1 m, at 12, 30 and 120 m/s, flat and tumbling at 20 rad/s: no ellipsoid, cylinder, rounded cylinder, rounded box, sphere or hull box passes (61 of 216 rounded boxes did, 34 rounded cylinders, 26 ellipsoids, 2 cylinders), or cone (cones pivoted through the hull wall at 30 m/s and up, and a spinning 1 m cone through the sheet at 12 m/s, both traced and held by name) |
| `test_continuous_cull` | The continuous sweep's mesh culling (#385): a body at 90 m/s with a 10 cm part under a 1 m box stops at a wall mesh only the part reaches, whose bounds reach the box too (the box alone sails past); the part lands on a height field patch whose bounds run on under the box as holes; a spinning body stops at a wall; each beside a circuit-wide mesh the sweep culls. The static proxies found once for the whole body (#447): the part stops at a static post among 40 balls in the body's sweep and in neither shape's, and at the nearest of 1500 balls on its path (more than the list holds); the extents kept on a shape are its own from the centre of mass, found again after a new hull or a moved centre, and carried by no snapshot |
| `test_decompose` | Convex decomposition (#391), V-HACD 2 as Blast ships it: a box stays one hull, the box; an L becomes two hulls holding every point of it, none over its notch, within 5% of its volume; a torus at 8 hulls gives 8 valid ones in its bounds, none over its hole, the same bytes again and the bytes pinned for every platform and -O; at 4 hulls its parts merge along the ring; the torus's hulls as hull shapes on a body fall around a rod through its hole to the ground; the L's static compound lets a ray down the notch through; a flat square is one plate a voxel thick; no hulls for a mesh at one point, an index out of range or a vertex not finite |
| `test_rounded_cylinder` | PhysX's cylinder core with a margin (#341): mass to Steiner's volume and sliced moments; bounds tilted 45 degrees; rays on the side, cap and rim's torus to round-off, alone and in a compound; 200 rays against marching the solid, rays grazing each rim a micrometre inside and outside its outline, and a grid of rays' shadow against the closed form (#355); overlaps past the sharp corner; resting heights; a sharp puck stopped by a 1.5 cm step and a rounded one riding over it; a ball rolling off the rounded rim, on a compound's child to the bit; refusals and a snapshot round trip |
| `test_ellipsoid` | PhysX's ellipsoid core (#342): mass and moments against elliptic slices; exact tilted bounds; the spheroids' closed-form areas and the shadow; rays on the axes and along a surface normal, a cast ball, overlaps; the rolling-ball certificate apart and overlapping; resting heights on a box and a mesh; pads stacked on pads and under a box, a cylinder, a static ball and a static capsule; tipped near upright it falls over; the sweep stopping it at a 2 cm wall at 120 m/s where it touches; refusals, a set and a snapshot round trip |
| `test_rounded_box` | PhysX's box core with a margin (#351): mass and moments against rows sliced from the solid, sharp and rounded; exact turned bounds; the area as the volume's growth; shadows against a grid of 90000 parallel rays; 400 rays against marching the solid; a ray at an edge and at a corner's inside; a cast ball; a ball clear of a rounded corner it would overlap sharp; flat on a box and a mesh, a stack of three asleep; resting on a ball, a capsule, a cylinder, an ellipsoid, a cone's base and another rounded box; riding up a 3 mm step a sharp box stops at; the sweep stopping it at a 2 cm wall at 120 m/s; refusals, a set and a snapshot round trip |
| `test_custom_convex` | custom convex shapes (#445): a box, a ball, a cylinder and an egg given as support functions; mass, centre, moments and area against the closed forms; exact bounds; the hull and its flat faces; rays against the analytic ball and the hull box, a cast ball and overlaps; flat on a box and a mesh, three stacked asleep, a cylinder on its cap's four points, resting on a ball, a capsule, a cylinder, an ellipsoid, a rounded box, a hull box and another custom box; the surface model (a ball's radius, a cylinder's side's line and radius, none on a cap or a face); a wheel rolled at 5 m/s as deep as the built-in cylinder, and standing on its rim on two points; an egg rocking as the built-in ellipsoid; down a slope as fast as the built-in ball; thrown at a 2 cm wall at 120 m/s, stopped where it touches and unspun (its one contact point on the line of centres, #452); 1 and 4 workers alike; snapshots and recordings, refused while a type is unregistered; refusals, a set and the block read back; the signed distance proven without GJK or EPA (#448) against a box, a sphere, a capsule and a cylinder is GJK and EPA's to their tolerance over seeded poses, and every pose resting on a box's face is proven |
| `test_triangle_source` | triangle sources (#445): a source handing back a wave mesh's own triangles steps bit for bit as the mesh (a sliding box, a capsule, a ball, a wheel, a pile of hull boxes, a bullet at 150 m/s; 1 and 4 workers; indices given backwards and twice each; on a kinematic body sliding and turning), its rays, overlaps and mover planes the mesh's and its casts stopping at the mesh's fractions; a voxel ground rests a box, a wheel and a capsule as deep as a mesh of its triangles, a box slides across its cells without a bump (nor with the edge flags dropped), its tops give a ray their material, a ray across the whole ground (past the slot's indices) stops where the mesh's does; snapshots and recordings, refused while the type is unregistered; refusals (a dynamic body, made dynamic later) and the block read back |
| `test_cone` | PhysX's cone core (#350): mass, centre and moments against discs sliced from the profile, sharp and rounded; exact tilted bounds; areas and shadows to the closed forms and the profile's; 400 rays against marching the solid, rounded too to round-off (#355); rays grazing the rim and the apex a micrometre inside and outside; a grid of rays' shadows against the closed forms; a cast ball at the apex and the side; overlaps; standing and lying heights on a box and a mesh, sharp and rounded; standing on a ball, a capsule, a cylinder, an ellipsoid and another cone's base; rolling round its apex without bumping or gaining energy, against a 16-sided hull cone that stops, on a static cone's base as the contact's B side (#445), and on a drum of radius 40 m without sinking or gaining energy (#449); the sweep stopping it at a 2 cm wall at 120 m/s; refusals, a set and a snapshot round trip |
| `test_compound_cone_box` | cone and rounded box children in compounds (#353): the child order, material and rounding; rays, a cast ball, overlaps and the mover's planes as the lone shapes' to the bit; the bytes round trip and fourteen corruptions refused; refused definitions; a box set on a compound's crate and upturned cone on the lone one's course to the bit, dropped within round-off; a 300 m/s ball stopped on a rounded slab; a snapshot round trip |
| `test_compound_ellipsoid` | ellipsoid children in compounds (#347): the child order and material; rays, a cast ball, overlaps and the mover's planes as the lone ellipsoid's to the bit; the bytes round trip and seven corruptions refused; refused definitions; a box and a puck on a compound's mound on the lone mound's course to the bit; a 300 m/s ball stopped on a flat one; a snapshot round trip |
| `test_joint_solver` | every kind's accessors as Box3D's test_joint.c uses them, every accessor asked of the wrong kind or a stale id, each kind solved by hand |
| `test_gear_joint` | gear joints (#335): two cubes geared -2 through 1000 turns without drift, either side of each hinge, a rack and pinion, a shift of ratio, a hinge destroyed, bad definitions refused |
| `test_joint_frames` | five joint kinds with their frames turned every way on both bodies, 60 of each, every one held |
| `test_solver` | free fall against the closed form, sleeping, a stack, a bounce, a pendulum, a fast sphere stopped by a thin wall, a bullet, two worlds alike |

**Whole scenes**

| test | what it holds the engine to |
|---|---|
| `test_physics_world` | Box3D's test_world.c and test_body_query.c whole: HelloWorld, events, the explosion near and ten million metres away, the hull database; a kinematic wall mesh pushing a ball at rest ahead of it (#407) |
| `test_stage_workers` | the stage worker count (one for a figure's work, all for a great deal, never fewer for more); one and thirty falling figures the same bit for bit every step on 1, 4 and 24 workers; every solver stage's time taken, within the constraints'; the bodies a finalize block takes by the shapes they carry, and fast bodies of 20 and 100 shapes the same on 1 and 8 workers |
| `test_parallel_pairs` | the broad phase's search over the workers: compounds, kinematic movers, aggregates and free bodies thrown together, the same bits every step and the same candidates on 1, 4 and 24 workers; a custom filter asked by the search on the stepping thread only; no tree left stale after a step |
| `test_island_batches` | small islands solved whole on one task (#410) step to the colours' bits: figures with joint events, bouncing piles with a kinematic plank and a body with passes of its own, an island spilling into the overflow beside a ball bouncing on a mesh; hashes, hit events and joint events equal every step on 1, 4 and 24 workers, batches run on 4 and 24 and never on one |
| `test_determinism` | Box3D's determinism scenes (a wave pile, a query spawn, a mesh drop, falling ragdolls, a rolling mix) and fast three-shape bodies swept over meshes, a compound and a height field (#406), each run twice, on four workers and on a host's scheduler, at both SIMD widths, compared bit for bit |
| `test_large_world` | Box3D's test_large_world.c: a stack, a bullet and the queries at x = 0 and x = 10,000 km agree |
| `test_restitution` | Box3D's test_restitution.c whole; its numbers are Box3D's own to every printed digit |
| `test_edge_cases` | every number a world takes refused when it is NaN, infinite or out of range, the world left as it was; degenerate geometry; heavy chains, perfect bounces, free spins; a box gliding at 72 m/s 5 to 15 mm over a flat mesh made with the defaults keeps its velocity (#380) |
| `test_soak` | seeded piles of every convex kind thrown into a pen for fifteen seconds: no energy made, nothing through a wall, everything asleep in the end |
| `test_human` | the ragdoll's shape and its bones' masses (the reference's, #453), its fall to rest in one piece, its joint ranges measured through the joints, the pose held on anchors |
| `test_human_articulated` | the figure as one articulation (#475): with all 64 sets of flags its bones stand where the jointed figure's do, with its masses and ranges; it falls and sleeps inside them; its feet pass their range on landing by under 0.6 rad, 0.77 with one solver pass (#477); none of ten dropped from 30 to 50 m goes through the ground (#453); a pose and velocities given to it are its bones' at once, a hinge taking the part about its axis; the spring, friction, align spring, anchors and kick act; a saved one goes on to the same bits and a recording replays |
| `test_torsional_friction` | PhysX's torsional patch radius (#357): a ball spun at 20 rad/s keeps its spin with no radius and, with a 1 cm minimum on the floor, on itself or on a compound floor's child, slows at the closed form mu g r / (2/5 R^2) on a hull floor (the wide solver) and a mesh floor (the scalar one); a depth-based radius at the rate its depth gives; it stops without turning back; a compound keeps its materials' contact spring and radii; a snapshot keeps them; negative radii refused |
| `test_static_friction` | PhysX's static friction (#360): a box with sliding 0.4 and static 0.6, tilted over half a second, holds on a 28 degree ramp on a hull floor (the wide solver) and a mesh floor (the scalar one) and slides there at the closed form g (sin - mu cos) with one coefficient; at 35 degrees it slides at the dynamic rate, the same as one coefficient; tilted back to 15 degrees it slows at the closed form, stops and holds; a static coefficient below the friction never brakes harder, and placed at 15 degrees never holds weaker; the load at once (#361): placed at rest on the 28 degree ramp or tilted in one step, it holds on both floors at 4 sub-steps and at 1, and placed at 33 degrees it slides; a compound and a snapshot keep it; a negative one refused |
| `test_combine_modes` | PhysX's combine modes (#363): friction 0.25 on 1.0 and restitution 0.25 on 1.0 in each mode give the contact average, min, multiply and max exactly (the world's sqrt and max by default), a slide slowing at mu g on a hull floor, a mesh floor and a mesh of two materials, a bounce returning e of its speed, each bit for bit the run of two materials at the mode's value; the larger mode wins; static friction in the friction's mode; disabled friction on either material leaves none; unknown modes and flags refused; a compound and a snapshot keep them |
| `test_contact_modify` | PhysX's contact modify callback (#367), on a hull floor (the wide solver) and a mesh floor (the scalar one): a callback that changes nothing is bit for bit none, sees one contact a step of the flagged shape only, and stops when the flag or the callback is cleared; a friction, restitution or impulse cap it sets is bit for bit the materials' or the body's own; a target tangent speed carries a box at 2 m/s; the pusher's side scaled to zero is bit for bit dominance; every point ignored lets a ball through the floor; one point ignored leaves its impulse zero and the other three carrying the box under its centre; separations 10 cm larger sink a box 10 cm; a tilted normal pushes a frictionless box sideways; a point moved off a ball's centre line spins it |
| `test_speed_caps` | PhysX's per-body speed caps (#369): a ball spun at 300 rad/s with fast rotation holds a 50 rad/s cap and keeps 300 without; without it the world's quarter turn a step and a looser cap give 47.1, a tighter one 20; a ball falling capped at 3 m/s holds 3 and falls 2.55 m in 1 s; one pushed by 1000 N holds 2 m/s; slid on a hull floor (the wide solver) and a mesh floor (the scalar one), caps above anything reached are bit for bit none, a speed cap rolls it at 5/7 of 3 and a spin cap slows it toward 1.25 m/s; an articulation link holds its body's cap within a step's gravity; read back, refused when negative or NaN, kept by a snapshot |
| `test_kinematic_contacts` | PhysX's kinematic touch reports (#440): a kinematic cube driven down into a static hull floor (the convex path) and a grid mesh (the mesh path) and back up begins at step 14, within 2 cm, has one manifold of four points on the floor's normal as deep as the step's collide saw it, and ends at step 47, 2 cm out (with contact recycling within 3 steps later); unflagged, no events, no contact and the same motion bit for bit; two kinematic cubes passing through each other begin at step 90 and end at 151 whichever asks, and not at all when it asks only for static pairs; turned off while touching, the contact gone with one end event, and asked again it is found where it lies; a dynamic box rides a flagged kinematic platform bit for bit as an unflagged one; a world saved while touching restores touching, with no second begin and one end; asleep on the floor, the contact kept with no end, woken and lifted one end; the floor, pair and turn-off cases again with 16 idle kinematic cubes overhead, so the broad phase looks the asking ones up instead of walking the kinematic tree; the broad phase looks for these pairs only while some body asks, counted again when it goes; every step keeps the contact invariants |
| `test_contact_force` | PhysX's contact force threshold events (#371), on a hull floor (the wide solver) and a mesh floor (the scalar one): a 1000 kg box resting with a 9 kN threshold begins on its first step and persists at its weight, with a threshold above its weight nothing; pressed 5 kN a second harder past 15 kN it begins at step 60 and ends the step it is lifted; a body of two boxes is one pair at both weights; three bodies with thresholds of 5, 15 and 25 kN report each pair at the smaller; a ball made before its floor is A with the normal down; asleep, an end; a pile of 128 boxes in (A, B) order, each pair once; no threshold, no events and the same motion; refused when negative or NaN; kept by a snapshot loaded or restored in place |
| `test_snapshot` | a world of every kind of thing saved at four moments and stepped 150 steps beside its original, the same hash and events every step (a box dropped into the sensor so the early moments always have events); a figure's body set restored into another world with its contacts' mixed values (torsional radii, static friction); every corruption refused; a world where a sleeping island was destroyed loads, and a box falls asleep in it as in the original (#428: the freed solver set slot crashed the loaded world) |
| `test_penetration` | PhysX's computePenetration (#372), each pose both ways round (the same depth, the other way): balls 1.5 m apart, a cube 0.1 m into a slab and 0.05 on its edge, cubes edge on edge, a capsule and a cylinder in a slab, a ball in a cube's face, each the closed form; apart, and touching within 1 um, no overlap; a cube in a mesh floor and a flat height field (less its 16-bit half step); a ball 0.3 m into a 90 degree crease out straight up by 0.3; compounds (#375): two cubes one 5 cm lower into a slab, a mesh floor and another compound, a ball into the crease, a cube into a corner's floor and wall (two passes), a cube pushed up into a ledge and two balls in the crease and its slope (each pair asked again after the move); two meshes not answered; a ball beside one mesh, then 0.2 m into another where the first had none (no room carried over, #388) |
| `test_rolling_contact` | a curved side's contact recycled by rolling its points (#346), round contacts on for the sphere and capsule: a ball and a capsule rolling at 1 m/s are recycled and their separations stay at rest; a cone rolling round its apex keeps its base level within 0.3 mm; a resting ball is recycled; with round contacts off a rolling ball keeps Box3D's recycling, anchors untouched; the rocker of #346 tipped 3 degrees keeps its amplitude within 5% over 10 s at 480 Hz and swings at the linear theory's 0.815 s within 2%, and at 60 Hz, with friction and without, never swings past its start (its levers turn with it through the sub-steps); so do a wheel's and a capsule's rocker; an ellipsoid on its side tipped 3 degrees never swings past its start, at 60 Hz with friction and without and at 480 Hz |
| `test_recording` | Box3D's test_recording.c: every one of 160 calls recorded and replayed, seeking, query replay, names, file round trips, every corruption caught |
| `test_debug_draw` | every shape drawn once in its colour, every option counted against the world, the host's drawables made and released |

## The determinism trace

```sh
AEPHYSICS_TRACE=1 target/test_determinism   # prints every scene's checksum after every step
scripts/golden_trace.sh check               # diffs that against tests/golden/determinism_trace.txt
scripts/golden_trace.sh write               # regenerates it
```

The trace is 1,250 lines, one per step of the five determinism scenes,
each a checksum of every body's state with its exact bits, and every
platform CI runs gives the same file. A change that alters
results on purpose regenerates the file and says why in its commit; a
change that alters it by accident is a bug.

## CI

`.github/workflows/test.yaml` runs on every pull request and every push to
`main`:

| job | what it runs |
|---|---|
| Linux x86-64, two parts | `scripts/test.sh`, then (part 2) the determinism, wide solver, soak and solver tests again with `-mavx2 -mfma` and the trace checked |
| macOS arm64 | `scripts/test.sh`, where the C compiler would fuse multiply-adds without `-ffp-contract=off` |
| Windows x86-64, two parts | `scripts/test.sh` under MSYS2 UCRT64, without the benches, then (part 2) `test_determinism` at `-O0` with the trace checked |

The two-part legs run at once, each with `AE_TEST_SHARD=k/2`: part 1
checks the modules, part 2 runs the examples and the golden trace, and
each builds every other test (and on Linux every other bench). The same
variable splits a local run: `AE_TEST_SHARD=0/2 scripts/test.sh`.

`scripts/test.sh` builds the package once as one library (`ae build
--emit=lib --package aephysics --shared-runtime`) and the tests and
benches against it, so each compiles only its own code: about 2 s, where
from source every program compiled the whole engine again at `-O3`. ae
takes the project of the directory it runs in, so those builds run
outside the tree. A program the library cannot serve is built from source
and named in the output: `test_determinism` (its `@target("avx2")`
import), and until aether#4158 a test calling a function that returns an
array view (`hull.points`). The examples are built from source, as a
project uses the package, and so are the golden trace and the AVX2 and
`-O0` runs. `AE_TEST_FROM_SOURCE=1` builds everything from source.

`scripts/test.sh` also prints how long the module checks and each batch of
builds took, the builds' seconds added up and the three slowest:
`built N test programs in T s, 4 at a time; S s of builds, the slowest:
...`. The builds are most of every leg, so a change to them is
measured by these lines, run against run.

On Windows, ae compiles the Aether runtime itself (the release's
`libaether.a` is built against an older mingw-w64 than the runner's gcc,
aether#4156), about 140 core-seconds each time, and until aether#4155 once
per set of imports. The Windows job keeps the runtime archives in
`AETHER_CACHE_DIR` from one run to the next with `actions/cache`: it
prints how many it restored, used and built, and saves them when it built
one.

CI installs one Aether release, pinned in the workflow's `env`. Moving the
pin is a pull request of its own, green on every job.

## Benchmarks

The references are fetched and built first, once:

```sh
scripts/fetch_references.sh   # Box3D at the pinned commit and Jolt, into the ignored reference/
```

Then:

```sh
scripts/bench.sh tree           # one layer: bench/tree.ae against bench/tree_box3d.c
scripts/bench.sh suite          # Box3D's benchmark suite: its scenes against ours
scripts/bench.sh vehicle        # cars: bench/vehicle.ae against Jolt's VehicleConstraint (bench/vehicle_jolt.cpp)
scripts/bake.sh 300             # the bake-off: Box3D, Jolt and PhysX on identical scenes
```

PhysX 5.13 is Windows and Visual Studio 2022 only; `scripts/build_physx.sh`
fetches and builds it with the bake-off's program and the articulation
bench:

```sh
scripts/build_physx.sh
target/articulation_physx.exe           # bench/articulation.ae's scenes at PhysX's recommended setting
target/articulation_physx.exe 4 tgs 1 1 # at aephysics's budget: four sub-steps, one iteration
ae build bench/articulation.ae -o target/articulation && target/articulation
```

It builds the convex decomposition's reference too, Blast's V-HACD as
Blast compiles it, into `target/decompose_vhacd.exe`. `bench/decompose.ae`
writes its meshes as OBJ, the reference decomposes one into a file with
its hulls and time, and the bench measures both sets of hulls the same
way (count, volume over the mesh's, how far out of the mesh they reach,
time):

```sh
ae build bench/decompose.ae -o target/decompose
WRITE_OBJ=1 target/decompose            # aephysics alone; writes target/decompose_<mesh>.obj
target/decompose_vhacd.exe target/decompose_torus.obj target/torus.bin 8 200000 3
MESH_FILE=target/torus.bin target/decompose   # the reference's hulls and ours, side by side
```

Every pair runs the same scene through the same code path in both engines,
one thread unless stated, and prints the checksums that show the two did
the same work. `bench/physics_world.ae` reads `AEPHYSICS_SIMD_WIDTH` (4 or
8) to time one width. Results go in [bench/RESULTS.md](../bench/RESULTS.md)
with the date, the machine and the build, ratios read within one session:
the machine's speed wanders between sessions, the ratios do not.

## Profiling

On Windows, where gprof and perf are not available under MinGW:

```sh
scripts/profile.sh bench/physics_world.ae 30   # the 30 hottest functions
```

It links the program with `tools/sampler.c`, a thread that records the main
thread's instruction pointer every half millisecond, and ranks the samples
by symbol with `tools/rank.ae`. Unlike an instrumented profiler it costs
the small maths nothing, so the picture is not distorted. On Linux,
`ae build --profile` and perf do the same job.
