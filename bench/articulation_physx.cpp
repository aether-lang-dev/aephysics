// bench/articulation.ae's scenes on PhysX 5.13's reduced-coordinate
// articulations (CPU, single thread), link for link: the 100-link revolute
// chain, the 25-link tree of ball joints on a floating root, the heavy
// 40-link chain, the tree with capsule links on the ground (alone, and
// spread and colliding with itself), the tree driven and limited alone and
// on the ground, the chain with every joint limited, and the inverse
// dynamics on the tree. Each scene 600 steps of 1/60 s; the time per step
// and per link and sub-step, and the tip's height as the checksum (the
// scenes are chaotic: heights agree in kind, not in digits).
//
//   articulation_physx [sub-steps] [pgs|tgs] [position iterations] [velocity iterations]
//
// The default is PhysX's recommended setting for articulations: TGS, one
// simulate() a frame, 4 position and 1 velocity iterations. Given
// "4 tgs 1 1" it takes the budget aephysics takes: four sub-steps of
// 1/240 s, one iteration each.
//
// The models: PhysX's joint axis is the joint frame's x (twist), so each
// joint frame is turned to put x on the aephysics joint's axis (its z for a
// ball joint's cone and twist). A fixed tree's root joint is to the world
// in aephysics; PhysX has none, so a fixed chain gets a root link fixed at
// the anchor (not counted in the link count) and its first joint under it.
// Masses and inertias are set as in aephysics (a link's centre of mass in
// its frame and its diagonal inertia); on the ground, from the shapes'
// densities, as aephysics's link bodies take them. Sleeping is off, and a
// link's damping and speed caps (PhysX's defaults, none in aephysics) too.
// A scene whose tree blows up prints the step it left 1e6 m or went NaN.
//
// PhysX is built with MSVC, aephysics with GCC: compare ratios with that
// in mind.
#include "PxPhysicsAPI.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace physx;

static double now_ms()
{
	using namespace std::chrono;
	return duration<double, std::milli>( steady_clock::now().time_since_epoch() ).count();
}

static const int STEPS = 600;
static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;
static bool g_tgs = true;
static int g_substeps = 1;
static PxU32 g_position_iterations = 4;
static PxU32 g_velocity_iterations = 1;

// The rotation that takes x to z: a ball joint's twist on the aephysics z.
static PxQuat x_to_z() { return PxQuat( -PxHalfPi, PxVec3( 0.0f, 1.0f, 0.0f ) ); }

static PxScene* make_scene()
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = PxDefaultSimulationFilterShader;
	desc.solverType = g_tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	return g_physics->createScene( desc );
}

static void ground( PxScene* scene )
{
	PxRigidStatic* body = g_physics->createRigidStatic( PxTransform( PxVec3( 0.0f, -1.0f, 0.0f ) ) );
	PxRigidActorExt::createExclusiveShape( *body, PxBoxGeometry( 50.0f, 1.0f, 50.0f ), *g_material );
	scene->addActor( *body );
}

// A box's inertia about its centre, half extents h.
static PxVec3 box_inertia( float mass, PxVec3 h )
{
	return PxVec3( mass / 3.0f * ( h.y * h.y + h.z * h.z ), mass / 3.0f * ( h.x * h.x + h.z * h.z ), mass / 3.0f * ( h.x * h.x + h.y * h.y ) );
}

static void set_mass( PxArticulationLink* link, float mass, PxVec3 com, PxVec3 inertia )
{
	link->setMass( mass );
	link->setCMassLocalPose( PxTransform( com ) );
	link->setMassSpaceInertiaTensor( inertia );
}

static PxArticulationReducedCoordinate* new_articulation( bool fixed )
{
	PxArticulationReducedCoordinate* a = g_physics->createArticulationReducedCoordinate();
	a->setArticulationFlag( PxArticulationFlag::eFIX_BASE, fixed );
	a->setArticulationFlag( PxArticulationFlag::eDISABLE_SELF_COLLISION, true );
	a->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
	a->setSleepThreshold( 0.0f );
	return a;
}

// bench/articulation.ae's chain: `count` revolute links 0.25 m apart about
// z and x in turn, 0.1 kg each but the tip, its first joint at 1.2 rad.
// Returns the articulation; the tip is its last link.
struct Model
{
	PxArticulationReducedCoordinate* articulation;
	std::vector<PxArticulationLink*> links;   // the aephysics links, in order
};

static Model chain( PxScene* scene, int count, float tip, bool limited )
{
	Model m;
	m.articulation = new_articulation( true );
	PxArticulationLink* parent = m.articulation->createLink( nullptr, PxTransform( PxIdentity ) );
	set_mass( parent, 1.0f, PxVec3( 0.0f ), PxVec3( 0.01f ) );
	PxVec3 half( 0.02f, 0.125f, 0.02f );
	PxVec3 at( 0.0f );
	for ( int i = 0; i < count; ++i )
	{
		PxQuat axis = ( i % 2 == 1 ) ? PxQuat( PxIdentity ) : x_to_z();
		PxVec3 offset = i == 0 ? PxVec3( 0.0f ) : PxVec3( 0.0f, -0.25f, 0.0f );
		at += offset;
		PxArticulationLink* link = m.articulation->createLink( parent, PxTransform( at ) );
		float mass = i == count - 1 ? tip : 0.1f;
		set_mass( link, mass, PxVec3( 0.0f, -0.125f, 0.0f ), box_inertia( mass, half ) );
		PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
		joint->setJointType( PxArticulationJointType::eREVOLUTE );
		joint->setParentPose( PxTransform( offset, axis ) );
		joint->setChildPose( PxTransform( PxVec3( 0.0f ), axis ) );
		if ( limited )
		{
			joint->setMotion( PxArticulationAxis::eTWIST, PxArticulationMotion::eLIMITED );
			joint->setLimitParams( PxArticulationAxis::eTWIST, PxArticulationLimit( -0.4f, 0.4f ) );
		}
		else
			joint->setMotion( PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE );
		m.links.push_back( link );
		parent = link;
	}
	scene->addArticulation( *m.articulation );
	m.links[0]->getInboundJoint()->setJointPosition( PxArticulationAxis::eTWIST, 1.2f );
	m.articulation->updateKinematic( PxArticulationKinematicFlag::ePOSITION );
	return m;
}

// bench/articulation.ae's tree: a 10 kg floating torso with four limbs of
// six 2 kg links on ball joints, each joint turning at first; `spread`
// hangs the limbs from the torso's corners, clear of it. With `shapes`, a
// box on the torso and a capsule on each limb link, the masses from their
// densities; `driven` drives every joint to rest and limits it.
static Model tree( PxScene* scene, bool spread, bool shapes, bool driven, bool self_collision )
{
	Model m;
	m.articulation = new_articulation( false );
	m.articulation->setArticulationFlag( PxArticulationFlag::eDISABLE_SELF_COLLISION, !self_collision );
	PxArticulationLink* root = m.articulation->createLink( nullptr, PxTransform( PxVec3( 0.0f, 2.0f, 0.0f ) ) );
	if ( shapes )
	{
		PxRigidActorExt::createExclusiveShape( *root, PxBoxGeometry( 0.2f, 0.3f, 0.1f ), *g_material );
		PxRigidBodyExt::updateMassAndInertia( *root, 10.0f / ( 0.4f * 0.6f * 0.2f ) );
	}
	else
		set_mass( root, 10.0f, PxVec3( 0.0f ), box_inertia( 10.0f, PxVec3( 0.2f, 0.3f, 0.1f ) ) );
	m.links.push_back( root );
	float capsule_density = 2.0f / ( PxPi * 0.05f * 0.05f * 0.1f + 4.0f / 3.0f * PxPi * 0.05f * 0.05f * 0.05f );
	std::vector<std::pair<PxArticulationJointReducedCoordinate*, PxVec3>> spins;
	for ( int limb = 0; limb < 4; ++limb )
	{
		PxArticulationLink* parent = root;
		PxVec3 offset( 0.2f * ( limb % 2 ) - 0.1f, 0.3f * ( limb / 2 ) - 0.15f, 0.0f );
		if ( spread ) offset = PxVec3( 0.5f * ( limb % 2 ) - 0.25f, 0.7f * ( limb / 2 ) - 0.35f, 0.0f );
		PxVec3 at = PxVec3( 0.0f, 2.0f, 0.0f ) + offset;
		for ( int k = 0; k < 6; ++k )
		{
			PxArticulationLink* link = m.articulation->createLink( parent, PxTransform( at ) );
			if ( shapes )
			{
				PxShape* capsule = PxRigidActorExt::createExclusiveShape( *link, PxCapsuleGeometry( 0.05f, 0.05f ), *g_material );
				capsule->setLocalPose( PxTransform( PxVec3( 0.0f, -0.1f, 0.0f ), PxQuat( PxHalfPi, PxVec3( 0.0f, 0.0f, 1.0f ) ) ) );
				PxRigidBodyExt::updateMassAndInertia( *link, capsule_density );
			}
			else
				set_mass( link, 2.0f, PxVec3( 0.0f, -0.1f, 0.0f ), box_inertia( 2.0f, PxVec3( 0.05f, 0.1f, 0.05f ) ) );
			PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
			joint->setJointType( PxArticulationJointType::eSPHERICAL );
			joint->setParentPose( PxTransform( offset, x_to_z() ) );
			joint->setChildPose( PxTransform( PxVec3( 0.0f ), x_to_z() ) );
			const PxArticulationAxis::Enum axes[3] = { PxArticulationAxis::eTWIST, PxArticulationAxis::eSWING1, PxArticulationAxis::eSWING2 };
			for ( PxArticulationAxis::Enum axis : axes )
			{
				if ( driven )
				{
					float limit = axis == PxArticulationAxis::eTWIST ? 0.5f : 1.0f;
					joint->setMotion( axis, PxArticulationMotion::eLIMITED );
					joint->setLimitParams( axis, PxArticulationLimit( -limit, limit ) );
					joint->setDriveParams( axis, PxArticulationDrive( 400.0f, 40.0f, PxPerformanceEnvelope( 1000.0f ), PxArticulationDriveType::eFORCE ) );
					joint->setDriveTarget( axis, 0.0f );
				}
				else
					joint->setMotion( axis, PxArticulationMotion::eFREE );
			}
			// The aephysics rate (0.3 k, 0.1, -0.2) in the child frame: twist
			// on its z, swing 1 on its y, swing 2 on its -x.
			spins.push_back( { joint, PxVec3( 0.3f * k, 0.1f, -0.2f ) } );
			m.links.push_back( link );
			parent = link;
			at += PxVec3( 0.0f, -0.2f, 0.0f );
			offset = PxVec3( 0.0f, -0.2f, 0.0f );
		}
	}
	scene->addArticulation( *m.articulation );
	for ( auto& spin : spins )
	{
		spin.first->setJointVelocity( PxArticulationAxis::eTWIST, spin.second.z );
		spin.first->setJointVelocity( PxArticulationAxis::eSWING1, spin.second.y );
		spin.first->setJointVelocity( PxArticulationAxis::eSWING2, -spin.second.x );
	}
	m.articulation->updateKinematic( PxArticulationKinematicFlag::ePOSITION | PxArticulationKinematicFlag::eVELOCITY );
	return m;
}

// The tree's kinetic and potential energy.
static double energy( PxScene* scene, const Model& m )
{
	double e = 0.0;
	PxVec3 g = scene->getGravity();
	for ( PxArticulationLink* link : m.links )
	{
		PxTransform c = link->getGlobalPose() * link->getCMassLocalPose();
		PxVec3 v = link->getLinearVelocity();
		PxVec3 w = c.q.rotateInv( link->getAngularVelocity() );
		PxVec3 inertia = link->getMassSpaceInertiaTensor();
		e += 0.5 * link->getMass() * v.dot( v ) + 0.5 * ( inertia.x * w.x * w.x + inertia.y * w.y * w.y + inertia.z * w.z * w.z ) - link->getMass() * g.dot( c.p );
	}
	return e;
}

static void run( const char* name, PxScene* scene, Model m )
{
	float dt = 1.0f / 60.0f / (float)g_substeps;
	int links = (int)m.links.size();
	// PhysX gives a link 0.05 linear and angular damping and caps it at
	// 100 m/s and 50 rad/s (Sc::BodyCore); a rigid dynamic gets neither
	// damping nor the linear cap, and aephysics's links get none of them.
	// Matched here, so both libraries step the same equations.
	for ( PxArticulationLink* link : m.links )
	{
		link->setLinearDamping( 0.0f );
		link->setAngularDamping( 0.0f );
		link->setMaxLinearVelocity( 1e16f );
		link->setMaxAngularVelocity( 1e16f );
	}
	double start = now_ms();
	// A tree that blows up is stopped at the first pose that is not finite
	// (stepped on, PhysX's broad phase faults on it).
	int failed = -1;
	// The energy after the first 100 steps and at the end (#315): a tree
	// held only by the joints' speed cap (100 rad/s by default, left on
	// here as PhysX ships it) gains energy that its poses do not show.
	double early = 0.0;
	for ( int i = 0; i < STEPS && failed < 0; ++i )
		for ( int s = 0; s < g_substeps && failed < 0; ++s )
		{
			scene->simulate( dt );
			scene->fetchResults( true );
			for ( PxArticulationLink* link : m.links )
				if ( !link->getGlobalPose().p.isFinite() || link->getGlobalPose().p.magnitude() > 1e6f ) failed = i;
			if ( i == 99 && s == g_substeps - 1 ) early = energy( scene, m );
		}
	double took = now_ms() - start;
	if ( failed >= 0 )
	{
		printf( "physx articulation: %s: %d links, blew up at step %d (a link's pose past 1e6 m or not finite)\n", name, (int)m.links.size(), failed );
		return;
	}
	PxArticulationLink* tip = m.links.back();
	float height = ( tip->getGlobalPose() * tip->getCMassLocalPose() ).p.y;
	printf( "physx articulation: %s: %d links, %d steps %.3f ms, %.6f ms per step, %.2f ns per link per sub-step (tip height %.6f; energy gained after step 100 %.6g J)\n", name, links, STEPS,
			took, took / STEPS, 1e6 * took / ( (double)STEPS * g_substeps * links ), height, energy( scene, m ) - early );
}

static void scene_run( const char* name, Model ( *build )( PxScene* ), bool with_ground )
{
	PxScene* scene = make_scene();
	if ( with_ground ) ground( scene );
	Model m = build( scene );
	run( name, scene, m );
	scene->release();
}

static Model chain_100( PxScene* s ) { return chain( s, 100, 1.0f, false ); }
static Model chain_heavy( PxScene* s ) { return chain( s, 40, 100.0f, false ); }
static Model chain_limited( PxScene* s ) { return chain( s, 100, 1.0f, true ); }
static Model tree_alone( PxScene* s ) { return tree( s, false, false, false, false ); }
static Model tree_driven( PxScene* s ) { return tree( s, false, false, true, false ); }
static Model tree_ground( PxScene* s ) { return tree( s, false, true, false, false ); }
static Model tree_self( PxScene* s ) { return tree( s, true, true, false, true ); }
static Model tree_ground_driven( PxScene* s ) { return tree( s, false, true, true, false ); }

// One inverse-dynamics computation on the tree, `calls` times, each after
// commonInit (as aephysics takes the kinematics each call): microseconds a call.
static void time_calls()
{
	PxScene* scene = make_scene();
	Model m = tree( scene, false, false, false, false );
	scene->simulate( 1.0f / 60.0f );
	scene->fetchResults( true );
	PxArticulationReducedCoordinate* a = m.articulation;
	PxArticulationCache* cache = a->createCache();
	a->copyInternalStateToCache( *cache, PxArticulationCacheFlag::eALL );
	PxU32 dofs = a->getDofs();
	for ( PxU32 k = 0; k < dofs; ++k ) cache->jointAcceleration[k] = 0.1f * k;
	const int calls = 20000;
	const char* names[5] = { "joint forces for accelerations (computeJointForce)", "mass matrix (computeMassMatrix)", "Jacobian (computeDenseJacobian)",
							 "gravity compensation (computeGravityCompensation)", "Coriolis compensation (computeCoriolisCompensation)" };
	for ( int kind = 0; kind < 5; ++kind )
	{
		double start = now_ms();
		for ( int i = 0; i < calls; ++i )
		{
			a->commonInit();
			if ( kind == 0 ) a->computeJointForce( *cache );
			if ( kind == 1 ) a->computeMassMatrix( *cache );
			if ( kind == 2 )
			{
				PxU32 rows, cols;
				a->computeDenseJacobian( *cache, rows, cols );
			}
			if ( kind == 3 ) a->computeGravityCompensation( *cache );
			if ( kind == 4 ) a->computeCoriolisCompensation( *cache );
		}
		double took = now_ms() - start;
		printf( "physx articulation: %s, tree: %u dofs (+6 root), %.3f us a call\n", names[kind], dofs, 1000.0 * took / calls );
	}
	cache->release();
	scene->release();
}

// bench/articulation.ae's gear train (#290): `count` wheels of 0.5 kg m^2
// about z on a fixed carrier, each meshed with the next by a mimic joint
// (gear 1), a torque of 1 N m on the first; its angle after 1 s, the worst
// coupling over the run, the cost per step.
static void gears_run( int count )
{
	PxScene* scene = make_scene();
	PxArticulationReducedCoordinate* a = new_articulation( true );
	PxArticulationLink* carrier = a->createLink( nullptr, PxTransform( PxIdentity ) );
	set_mass( carrier, 1.0f, PxVec3( 0.0f ), PxVec3( 0.1f ) );
	std::vector<PxArticulationLink*> wheels;
	for ( int k = 0; k < count; ++k )
	{
		PxArticulationLink* link = a->createLink( carrier, PxTransform( PxVec3( 0.5f * k, 0.0f, 0.0f ) ) );
		set_mass( link, 1.0f, PxVec3( 0.0f ), PxVec3( 0.5f ) );
		link->setLinearDamping( 0.0f );
		link->setAngularDamping( 0.0f );
		link->setMaxLinearVelocity( 1e16f );
		link->setMaxAngularVelocity( 1e16f );
		PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
		joint->setJointType( PxArticulationJointType::eREVOLUTE );
		joint->setMotion( PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE );
		joint->setParentPose( PxTransform( PxVec3( 0.5f * k, 0.0f, 0.0f ), x_to_z() ) );
		joint->setChildPose( PxTransform( PxVec3( 0.0f ), x_to_z() ) );
		wheels.push_back( link );
	}
	// Before the articulation is in a scene: PhysX ignores a mimic joint made after.
	for ( int k = 0; k + 1 < count; ++k )
		a->createMimicJoint( *wheels[k]->getInboundJoint(), PxArticulationAxis::eTWIST, *wheels[k + 1]->getInboundJoint(), PxArticulationAxis::eTWIST, 1.0f, 0.0f );
	scene->addArticulation( *a );
	PxArticulationCache* cache = a->createCache();
	for ( PxU32 d = 0; d < a->getDofs(); ++d ) cache->jointForce[d] = 0.0f;
	cache->jointForce[wheels[0]->getLinkIndex() - 1] = 1.0f;
	a->applyCache( *cache, PxArticulationCacheFlag::eFORCE );
	float dt = 1.0f / 60.0f / (float)g_substeps;
	float worst = 0.0f, first = 0.0f;
	double start = now_ms();
	for ( int i = 0; i < STEPS; ++i )
	{
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene->simulate( dt );
			scene->fetchResults( true );
		}
		if ( i == 59 ) first = wheels[0]->getInboundJoint()->getJointPosition( PxArticulationAxis::eTWIST );
		for ( int k = 0; k + 1 < count; ++k )
			worst = PxMax( worst, PxAbs( wheels[k]->getInboundJoint()->getJointPosition( PxArticulationAxis::eTWIST ) +
										  wheels[k + 1]->getInboundJoint()->getJointPosition( PxArticulationAxis::eTWIST ) ) );
	}
	double took = now_ms() - start;
	printf( "physx articulation: gear train: %d wheels, %d mimic joints, %d steps %.3f ms, %.6f ms per step (first wheel at 1 s %.6f rad, closed form %.6f; worst coupling %g rad)\n",
			count, count - 1, STEPS, took, took / STEPS, first, 0.5f / ( 0.5f * count ), worst );
	cache->release();
	scene->release();
}

// bench/articulation.ae's gear train of free bodies (#335): the same
// wheels as rigid bodies on revolute joints to the world, each geared to
// the next by a PxGearJoint (its hinges set), a torque of 1 N m on the
// first (PhysX's ratio +1 turns these neighbours opposite ways, as
// aephysics's -1 does); the angles unwound, the first's after 1 s, the worst coupling
// over the run, the cost of the simulate calls per step.
static void gears_rigid_run( int count, float ratio )
{
	PxScene* scene = make_scene();
	std::vector<PxRigidDynamic*> wheels;
	std::vector<PxRevoluteJoint*> hinges;
	for ( int k = 0; k < count; ++k )
	{
		PxRigidDynamic* wheel = g_physics->createRigidDynamic( PxTransform( PxVec3( 0.5f * k, 0.0f, 0.0f ) ) );
		wheel->setMass( 1.0f );
		wheel->setMassSpaceInertiaTensor( PxVec3( 0.5f ) );
		wheel->setLinearDamping( 0.0f );
		wheel->setAngularDamping( 0.0f );
		wheel->setMaxAngularVelocity( 1e16f );
		wheel->setSleepThreshold( 0.0f );
		wheel->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
		scene->addActor( *wheel );
		PxRevoluteJoint* hinge = PxRevoluteJointCreate( *g_physics, nullptr, PxTransform( PxVec3( 0.5f * k, 0.0f, 0.0f ), x_to_z() ), wheel, PxTransform( PxVec3( 0.0f ), x_to_z() ) );
		if ( k > 0 )
		{
			PxGearJoint* gear = PxGearJointCreate( *g_physics, wheels[k - 1], PxTransform( PxVec3( 0.0f ), x_to_z() ), wheel, PxTransform( PxVec3( 0.0f ), x_to_z() ) );
			gear->setHinges( hinges[k - 1], hinge );
			gear->setGearRatio( ratio );
		}
		wheels.push_back( wheel );
		hinges.push_back( hinge );
	}
	std::vector<float> total( count, 0.0f ), seen( count );
	for ( int k = 0; k < count; ++k ) seen[k] = hinges[k]->getAngle();
	float dt = 1.0f / 60.0f / (float)g_substeps;
	float worst = 0.0f, first = 0.0f;
	double took = 0.0;
	for ( int i = 0; i < STEPS; ++i )
	{
		double start = now_ms();
		for ( int s = 0; s < g_substeps; ++s )
		{
			wheels[0]->addTorque( PxVec3( 0.0f, 0.0f, 1.0f ) );
			scene->simulate( dt );
			scene->fetchResults( true );
		}
		took += now_ms() - start;
		for ( int k = 0; k < count; ++k )
		{
			float now = hinges[k]->getAngle();
			float d = now - seen[k];
			if ( d > PxPi ) d -= PxTwoPi;
			if ( d < -PxPi ) d += PxTwoPi;
			total[k] += d;
			seen[k] = now;
		}
		if ( i == 59 ) first = total[0];
		for ( int k = 0; k + 1 < count; ++k )
			worst = PxMax( worst, PxAbs( total[k] + total[k + 1] ) );
	}
	printf( "physx joints: gear train of free bodies: %d wheels, %d gear joints (ratio %g), %d steps %.3f ms, %.6f ms per step (first wheel at 1 s %.6f rad, closed form %.6f; worst coupling %g rad)\n",
			count, count - 1, ratio, STEPS, took, took / STEPS, first, 0.5f / ( 0.5f * count ), worst );
	scene->release();
}

// bench/articulation.ae's tendon train (#252 part F): the gear train with
// a fixed tendon for each mimic joint, L = q_k + q_k+1 pulled to 0 by a
// spring of `stiffness` N m/rad, critically damped for two wheels. The
// tendon's root joint sits on the carrier (it adds no length), the two
// wheels its children, coefficient and its reciprocal 1.
static void tendons_run( int count, float stiffness )
{
	PxScene* scene = make_scene();
	PxArticulationReducedCoordinate* a = new_articulation( true );
	PxArticulationLink* carrier = a->createLink( nullptr, PxTransform( PxIdentity ) );
	set_mass( carrier, 1.0f, PxVec3( 0.0f ), PxVec3( 0.1f ) );
	std::vector<PxArticulationLink*> wheels;
	for ( int k = 0; k < count; ++k )
	{
		PxArticulationLink* link = a->createLink( carrier, PxTransform( PxVec3( 0.5f * k, 0.0f, 0.0f ) ) );
		set_mass( link, 1.0f, PxVec3( 0.0f ), PxVec3( 0.5f ) );
		link->setLinearDamping( 0.0f );
		link->setAngularDamping( 0.0f );
		link->setMaxLinearVelocity( 1e16f );
		link->setMaxAngularVelocity( 1e16f );
		PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
		joint->setJointType( PxArticulationJointType::eREVOLUTE );
		joint->setMotion( PxArticulationAxis::eTWIST, PxArticulationMotion::eFREE );
		joint->setParentPose( PxTransform( PxVec3( 0.5f * k, 0.0f, 0.0f ), x_to_z() ) );
		joint->setChildPose( PxTransform( PxVec3( 0.0f ), x_to_z() ) );
		wheels.push_back( link );
	}
	float damping = 2.0f * PxSqrt( stiffness * 0.25f );
	// Before the articulation is in a scene: PhysX refuses a tendon made after.
	for ( int k = 0; k + 1 < count; ++k )
	{
		PxArticulationFixedTendon* t = a->createFixedTendon();
		t->setStiffness( stiffness );
		t->setDamping( damping );
		t->setLimitStiffness( 0.0f );
		t->setRestLength( 0.0f );
		t->setOffset( 0.0f );
		PxArticulationTendonJoint* root = t->createTendonJoint( nullptr, PxArticulationAxis::eTWIST, 1.0f, 1.0f, carrier );
		t->createTendonJoint( root, PxArticulationAxis::eTWIST, 1.0f, 1.0f, wheels[k] );
		t->createTendonJoint( root, PxArticulationAxis::eTWIST, 1.0f, 1.0f, wheels[k + 1] );
	}
	scene->addArticulation( *a );
	PxArticulationCache* cache = a->createCache();
	for ( PxU32 d = 0; d < a->getDofs(); ++d ) cache->jointForce[d] = 0.0f;
	cache->jointForce[wheels[0]->getLinkIndex() - 1] = 1.0f;
	a->applyCache( *cache, PxArticulationCacheFlag::eFORCE );
	float dt = 1.0f / 60.0f / (float)g_substeps;
	float worst = 0.0f, first = 0.0f;
	double start = now_ms();
	for ( int i = 0; i < STEPS; ++i )
	{
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene->simulate( dt );
			scene->fetchResults( true );
		}
		if ( i == 59 ) first = wheels[0]->getInboundJoint()->getJointPosition( PxArticulationAxis::eTWIST );
		for ( int k = 0; k + 1 < count; ++k )
			worst = PxMax( worst, PxAbs( wheels[k]->getInboundJoint()->getJointPosition( PxArticulationAxis::eTWIST ) +
										  wheels[k + 1]->getInboundJoint()->getJointPosition( PxArticulationAxis::eTWIST ) ) );
	}
	double took = now_ms() - start;
	printf( "physx articulation: tendon train: %d wheels, %d fixed tendons of %g N m/rad, %d steps %.3f ms, %.6f ms per step (first wheel at 1 s %.6f rad, closed form %.6f; worst |L| %g rad, static deflection %g)\n",
			count, count - 1, stiffness, STEPS, took, took / STEPS, first, 0.5f / ( 0.5f * count ), worst, (float)( count - 1 ) / (float)count / stiffness );
	cache->release();
	scene->release();
}

// bench/articulation.ae's block and tackle: `count` weights of 1 kg on
// vertical sliders (prismatic, the joint's x turned onto y), each hung on
// its own spatial tendon from a point on the carrier 1 m to its side over
// a pulley 3 m above it, the last segment's coefficient 2, rest length 4;
// the slider's drive damps it critically. At rest L = 4 + m g / (2 k).
// PhysX's leaf row runs from the root's link to the leaf's along the last
// segment, so where the cable turns over a pulley its pull is not the
// length's gradient.
static void spatial_run( int count, float stiffness )
{
	PxScene* scene = make_scene();
	PxArticulationReducedCoordinate* a = new_articulation( true );
	PxArticulationLink* carrier = a->createLink( nullptr, PxTransform( PxIdentity ) );
	set_mass( carrier, 1.0f, PxVec3( 0.0f ), PxVec3( 0.1f ) );
	PxQuat x_to_y( PxHalfPi, PxVec3( 0.0f, 0.0f, 1.0f ) );
	float damping = 2.0f * PxSqrt( 4.0f * stiffness * 1.0f );
	std::vector<PxArticulationLink*> weights;
	for ( int k = 0; k < count; ++k )
	{
		float x = 0.5f * k;
		PxArticulationLink* link = a->createLink( carrier, PxTransform( PxVec3( x, 0.0f, 0.0f ) ) );
		set_mass( link, 1.0f, PxVec3( 0.0f ), PxVec3( 0.1f ) );
		link->setLinearDamping( 0.0f );
		link->setAngularDamping( 0.0f );
		link->setMaxLinearVelocity( 1e16f );
		link->setMaxAngularVelocity( 1e16f );
		PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
		joint->setJointType( PxArticulationJointType::ePRISMATIC );
		joint->setMotion( PxArticulationAxis::eX, PxArticulationMotion::eFREE );
		joint->setParentPose( PxTransform( PxVec3( x, 0.0f, 0.0f ), x_to_y ) );
		joint->setChildPose( PxTransform( PxVec3( 0.0f ), x_to_y ) );
		joint->setDriveParams( PxArticulationAxis::eX, PxArticulationDrive( 0.0f, damping, PxPerformanceEnvelope( 1e30f ), PxArticulationDriveType::eFORCE ) );
		weights.push_back( link );
	}
	for ( int k = 0; k < count; ++k )
	{
		float x = 0.5f * k;
		PxArticulationSpatialTendon* t = a->createSpatialTendon();
		t->setStiffness( stiffness );
		t->setDamping( 0.0f );
		t->setLimitStiffness( 0.0f );
		t->setOffset( 0.0f );
		PxArticulationAttachment* root = t->createAttachment( nullptr, 1.0f, PxVec3( x - 1.0f, 3.0f, 0.0f ), carrier );
		PxArticulationAttachment* pulley = t->createAttachment( root, 1.0f, PxVec3( x, 3.0f, 0.0f ), carrier );
		PxArticulationAttachment* leaf = t->createAttachment( pulley, 2.0f, PxVec3( 0.0f ), weights[k] );
		leaf->setRestLength( 4.0f );
		leaf->setLimitParameters( PxArticulationTendonLimit{ -1e30f, 1e30f } );
	}
	scene->addArticulation( *a );
	float dt = 1.0f / 60.0f / (float)g_substeps;
	double start = now_ms();
	for ( int i = 0; i < STEPS; ++i )
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene->simulate( dt );
			scene->fetchResults( true );
		}
	double took = now_ms() - start;
	float expected = 4.0f + 10.0f / ( 2.0f * stiffness );
	float worst = 0.0f;
	for ( int k = 0; k < count; ++k )
	{
		PxVec3 w = weights[k]->getGlobalPose().p;
		float length = 1.0f + 2.0f * ( PxVec3( 0.5f * k, 3.0f, 0.0f ) - w ).magnitude();
		worst = PxMax( worst, PxAbs( length - expected ) );
	}
	printf( "physx articulation: block and tackle: %d weights on spatial tendons of %g N/m, %d steps %.3f ms, %.6f ms per step (length at rest %g, worst error %g m)\n",
			count, stiffness, STEPS, took, took / STEPS, expected, worst );
	scene->release();
}

int main( int argc, char** argv )
{
	setvbuf( stdout, nullptr, _IONBF, 0 );
	if ( argc > 1 ) g_substeps = atoi( argv[1] );
	if ( argc > 2 ) g_tgs = strcmp( argv[2], "tgs" ) == 0;
	if ( argc > 3 ) g_position_iterations = (PxU32)atoi( argv[3] );
	if ( argc > 4 ) g_velocity_iterations = (PxU32)atoi( argv[4] );
	PxFoundation* foundation = PxCreateFoundation( PX_PHYSICS_VERSION, g_allocator, g_error );
	g_physics = PxCreatePhysics( PX_PHYSICS_VERSION, *foundation, PxTolerancesScale() );
	g_dispatcher = PxDefaultCpuDispatcherCreate( 0 );   // 0: tasks run on the calling thread
	g_material = g_physics->createMaterial( 0.6f, 0.6f, 0.0f );
	printf( "physx articulation: %s, %d sub-steps, %u/%u iterations\n", g_tgs ? "tgs" : "pgs", g_substeps, g_position_iterations, g_velocity_iterations );

	scene_run( "chain", chain_100, false );
	scene_run( "tree", tree_alone, false );
	scene_run( "heavy chain", chain_heavy, false );
	scene_run( "tree in a world, on the ground", tree_ground, true );
	scene_run( "tree in a world, colliding with itself", tree_self, true );
	scene_run( "tree, driven and limited", tree_driven, false );
	scene_run( "chain, every joint limited", chain_limited, false );
	time_calls();
	scene_run( "tree in a world, driven and limited", tree_ground_driven, true );
	gears_run( 32 );
	gears_rigid_run( 32, 1.0f );
	tendons_run( 32, 10000.0f );
	spatial_run( 32, 1000.0f );

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
