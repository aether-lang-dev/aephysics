// The bake-off scenes on PhysX 5 (CPU), single thread: the same scenes as
// bake_box3d.c and bake_jolt.cpp, body for body. PhysX's recommended game
// setting is one simulate() per 1/60 s frame with the PGS solver at its
// default 4 position and 1 velocity iterations; TGS is its newer solver,
// the default for articulations and robotics. Sleeping off: every body is
// simulated every step. Timing excludes the first step.
//
//   bake_physx pile|pyramid|chain [steps] [sub-steps] [pgs|tgs] [position iterations] [velocity iterations]
//
// PhysX is built with MSVC (its supported Windows toolchain), the other
// two with GCC: compare ratios with that in mind.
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

static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxScene* g_scene = nullptr;
static PxMaterial* g_material = nullptr;
static PxU32 g_position_iterations = 4;
static PxU32 g_velocity_iterations = 1;

// Shapes whose filter word0 has bit 2 do not collide with each other: the
// spheres of the chain grid, as in the reference scene.
static PxFilterFlags filter_shader( PxFilterObjectAttributes, PxFilterData a, PxFilterObjectAttributes, PxFilterData b,
									PxPairFlags& flags, const void*, PxU32 )
{
	if ( ( a.word0 & 2 ) && ( b.word0 & 2 ) ) return PxFilterFlag::eKILL;
	flags = PxPairFlag::eCONTACT_DEFAULT;
	return PxFilterFlag::eDEFAULT;
}

static void ground()
{
	PxRigidStatic* body = g_physics->createRigidStatic( PxTransform( PxVec3( 0.0f, -1.0f, 0.0f ) ) );
	PxRigidActorExt::createExclusiveShape( *body, PxBoxGeometry( 400.0f, 1.0f, 400.0f ), *g_material );
	g_scene->addActor( *body );
}

static PxRigidDynamic* dynamic_box( const PxVec3& p, float half, float density )
{
	PxRigidDynamic* body = g_physics->createRigidDynamic( PxTransform( p ) );
	PxRigidActorExt::createExclusiveShape( *body, PxBoxGeometry( half, half, half ), *g_material );
	PxRigidBodyExt::updateMassAndInertia( *body, density );
	body->setSleepThreshold( 0.0f );
	body->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
	g_scene->addActor( *body );
	return body;
}

static std::vector<PxRigidDynamic*> g_pile;
static void create_pile()
{
	ground();
	for ( int y = 0; y < 25; ++y )
		for ( int x = 0; x < 20; ++x )
			for ( int z = 0; z < 20; ++z )
				g_pile.push_back( dynamic_box( PxVec3( 1.1f * ( x - 10 ), 2.0f + 1.1f * y, 1.1f * ( z - 10 ) ), 0.5f, 1000.0f ) );
}
static double measure_pile()
{
	double lowest = 1e9;
	for ( PxRigidDynamic* b : g_pile )
	{
		double y = b->getGlobalPose().p.y;
		if ( y < lowest ) lowest = y;
	}
	return lowest;
}

static std::vector<PxRigidDynamic*> g_pyr;
static std::vector<PxVec3> g_pyr_start;
static void create_pyramid()
{
	ground();
	int baseCount = 100;
	float h = 0.5f;
	float shift = 1.0f * h;
	for ( int i = 0; i < baseCount; ++i )
	{
		float y = ( 2.0f * i + 1.0f ) * shift;
		for ( int j = i; j < baseCount; ++j )
		{
			float x = ( i + 1.0f ) * shift + 2.0f * ( j - i ) * shift - h * baseCount;
			PxVec3 p( x, y, 0.0f );
			g_pyr.push_back( dynamic_box( p, h, 100.0f ) );
			g_pyr_start.push_back( p );
		}
	}
}
static double measure_pyramid()
{
	double worst = 0.0;
	for ( size_t i = 0; i < g_pyr.size(); ++i )
	{
		double d = ( g_pyr[i]->getGlobalPose().p - g_pyr_start[i] ).magnitudeSquared();
		if ( d > worst ) worst = d;
	}
	return std::sqrt( worst );
}

static PxRigidDynamic* g_chain_last = nullptr;
static void create_chain()
{
	int n = 100;
	std::vector<PxRigidActor*> bodies;
	bodies.reserve( n * n );
	PxFilterData filter;
	filter.word0 = 2;
	for ( int k = 0; k < n; ++k )
		for ( int i = 0; i < n; ++i )
		{
			PxTransform pose( PxVec3( (float)k, -(float)i, 0.0f ) );
			PxRigidActor* body;
			if ( i == 0 )
				body = g_physics->createRigidStatic( pose );
			else
			{
				PxRigidDynamic* d = g_physics->createRigidDynamic( pose );
				d->setSleepThreshold( 0.0f );
				d->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
				body = d;
			}
			PxShape* shape = PxRigidActorExt::createExclusiveShape( *body, PxSphereGeometry( 0.4f ), *g_material );
			shape->setSimulationFilterData( filter );
			if ( i > 0 ) PxRigidBodyExt::updateMassAndInertia( *static_cast<PxRigidDynamic*>( body ), 1000.0f );
			g_scene->addActor( *body );
			if ( i > 0 )
				PxSphericalJointCreate( *g_physics, bodies[bodies.size() - 1], PxTransform( PxVec3( 0.0f, -0.5f, 0.0f ) ), body, PxTransform( PxVec3( 0.0f, 0.5f, 0.0f ) ) );
			if ( k > 0 )
				PxSphericalJointCreate( *g_physics, bodies[bodies.size() - n], PxTransform( PxVec3( 0.5f, 0.0f, 0.0f ) ), body, PxTransform( PxVec3( -0.5f, 0.0f, 0.0f ) ) );
			bodies.push_back( body );
		}
	g_chain_last = static_cast<PxRigidDynamic*>( bodies.back() );
}
static double measure_chain()
{
	return -99.0 - g_chain_last->getGlobalPose().p.y;
}

int main( int argc, char** argv )
{
	const char* scene = argc > 1 ? argv[1] : "pile";
	int steps = argc > 2 ? atoi( argv[2] ) : 300;
	int substeps = argc > 3 ? atoi( argv[3] ) : 1;
	bool tgs = argc > 4 && strcmp( argv[4], "tgs" ) == 0;
	if ( argc > 5 ) g_position_iterations = (PxU32)atoi( argv[5] );
	if ( argc > 6 ) g_velocity_iterations = (PxU32)atoi( argv[6] );

	PxFoundation* foundation = PxCreateFoundation( PX_PHYSICS_VERSION, g_allocator, g_error );
	g_physics = PxCreatePhysics( PX_PHYSICS_VERSION, *foundation, PxTolerancesScale() );
	PxDefaultCpuDispatcher* dispatcher = PxDefaultCpuDispatcherCreate( 0 );   // 0: tasks run on the calling thread

	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = dispatcher;
	desc.filterShader = filter_shader;
	desc.solverType = tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	g_scene = g_physics->createScene( desc );
	g_material = g_physics->createMaterial( 0.6f, 0.6f, 0.0f );

	double ( *measure )() = nullptr;
	if ( strcmp( scene, "pile" ) == 0 ) { create_pile(); measure = measure_pile; }
	else if ( strcmp( scene, "pyramid" ) == 0 ) { create_pyramid(); measure = measure_pyramid; }
	else if ( strcmp( scene, "chain" ) == 0 ) { create_chain(); measure = measure_chain; }
	else { fprintf( stderr, "scene?\n" ); return 2; }

	float dt = 1.0f / 60.0f / (float)substeps;
	for ( int s = 0; s < substeps; ++s ) { g_scene->simulate( dt ); g_scene->fetchResults( true ); }
	double start = now_ms();
	for ( int i = 1; i < steps; ++i )
		for ( int s = 0; s < substeps; ++s ) { g_scene->simulate( dt ); g_scene->fetchResults( true ); }
	double ms = now_ms() - start;
	printf( "physx %s %s %u/%u, %d sub-steps: %d steps in %.1f ms, %.3f ms/step, measure %.4f\n", scene, tgs ? "tgs" : "pgs",
			g_position_iterations, g_velocity_iterations, substeps, steps, ms, ms / ( steps - 1 ), measure() );

	g_scene->release();
	dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
