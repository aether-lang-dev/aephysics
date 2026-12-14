// bench/ellipsoid.ae's scenes on PhysX 5.13's convex core ellipsoid (CPU,
// single thread): 256 eggs of radii 0.3, 0.2 and 0.2 m (500 kg/m^3) in a
// 16 by 16 grid on a box ground, 600 steps of 1/60 s with sleep off:
// rolling along z at 3 m/s about their long axis, resting, and a pile of
// four layers dropped 0.5 m apart, each egg turned as there. Printed as
// there: the time per step, the mean and largest distance of an egg's
// lowest point from the ground over the last 300 steps and the fastest an
// egg moved up, or the pile's lowest centre.
//
//   ellipsoid_physx [sub-steps] [pgs|tgs] [position iterations] [velocity iterations]
//
// PhysX's ground is a plane (see run()).
//
// The default is PhysX's recommended setting: TGS, one simulate() a frame,
// 4 position and 1 velocity iterations; "4 tgs 1 1" is the aephysics
// budget. PhysX is built with MSVC, aephysics with GCC: compare ratios
// with that in mind.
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
static const int SIDE = 16;
static const PxVec3 RADII( 0.3f, 0.2f, 0.2f );
static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;
static bool g_tgs = true;
static int g_substeps = 1;
static PxU32 g_position_iterations = 4;
static PxU32 g_velocity_iterations = 1;

// The lowest point of the egg: its centre less |R q^-1 (0, 1, 0)|.
static float bottom( PxRigidDynamic* body )
{
	PxTransform pose = body->getGlobalPose();
	PxVec3 d = pose.q.rotateInv( PxVec3( 0.0f, 1.0f, 0.0f ) );
	return pose.p.y - PxVec3( RADII.x * d.x, RADII.y * d.y, RADII.z * d.z ).magnitude();
}

// bench/ellipsoid.ae's turned().
static PxQuat turned( int i )
{
	PxQuat a( PxIdentity );
	if ( i % 3 == 0 ) a = PxQuat( 0.25881904510252074f, 0.0f, 0.0f, 0.9659258262890683f );
	if ( i % 3 == 1 ) a = PxQuat( 0.0f, 0.25881904510252074f, 0.0f, 0.9659258262890683f );
	if ( i % 3 == 2 ) a = PxQuat( 0.0f, 0.0f, 0.25881904510252074f, 0.9659258262890683f );
	PxQuat b( PxIdentity );
	if ( i % 4 == 1 ) b = PxQuat( 0.0f, 0.0f, 0.7071067811865476f, 0.7071067811865476f );
	if ( i % 4 == 2 ) b = PxQuat( 0.7071067811865476f, 0.0f, 0.0f, 0.7071067811865476f );
	if ( i % 4 == 3 ) b = PxQuat( 0.0f, 0.7071067811865476f, 0.0f, 0.7071067811865476f );
	return a * b;
}

// scene 0 rolling, 1 resting, 2 the pile.
static void run( const char* name, int scene )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = PxDefaultSimulationFilterShader;
	desc.solverType = g_tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	PxScene* scene_ = g_physics->createScene( desc );

	// A plane, not bench/ellipsoid.ae's 800 m box: PhysX's convex core
	// contacts weld points closer than 1% of a shape's bounds' widest
	// extent, 8 m on that box, and the eggs fall through its 2 m (as the
	// wheels of bench/cylinder_physx.cpp do).
	scene_->addActor( *PxCreatePlane( *g_physics, PxPlane( 0.0f, 1.0f, 0.0f, 0.0f ), *g_material ) );

	PxConvexCoreGeometry egg{ PxConvexCore::Ellipsoid( RADII ) };
	int layers = scene == 2 ? 4 : 1;
	std::vector<PxRigidDynamic*> bodies;
	for ( int i = 0; i < SIDE * SIDE * layers; ++i )
	{
		int cell = i % ( SIDE * SIDE ), layer = i / ( SIDE * SIDE );
		PxTransform pose( PxVec3( ( float( cell % SIDE ) - 7.5f ) * 1.0f, 0.2f, ( float( cell / SIDE ) - 7.5f ) * 1.0f ) );
		if ( scene == 0 ) pose.p.z -= 150.0f;
		if ( scene == 2 )
			pose = PxTransform( PxVec3( ( float( cell % SIDE ) - 7.5f ) * 0.5f, 0.5f + 0.5f * float( layer ), ( float( cell / SIDE ) - 7.5f ) * 0.5f ), turned( i ) );
		PxRigidDynamic* body = g_physics->createRigidDynamic( pose );
		PxRigidActorExt::createExclusiveShape( *body, egg, *g_material );
		PxRigidBodyExt::updateMassAndInertia( *body, 500.0f );
		body->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
		body->setSleepThreshold( 0.0f );
		if ( scene == 0 )
		{
			body->setLinearVelocity( PxVec3( 0.0f, 0.0f, 3.0f ) );
			body->setAngularVelocity( PxVec3( 3.0f / 0.2f, 0.0f, 0.0f ) );
		}
		scene_->addActor( *body );
		bodies.push_back( body );
	}

	double sum = 0.0;
	long samples = 0;
	float worst = 0.0f, up = 0.0f;
	float dt = 1.0f / ( 60.0f * float( g_substeps ) );
	double start = now_ms();
	for ( int step = 0; step < STEPS; ++step )
	{
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene_->simulate( dt );
			scene_->fetchResults( true );
		}
		if ( step >= STEPS / 2 && scene != 2 )
		{
			for ( PxRigidDynamic* body : bodies )
			{
				float gap = fabsf( bottom( body ) );
				sum += gap;
				samples += 1;
				worst = PxMax( worst, gap );
				up = PxMax( up, body->getLinearVelocity().y );
			}
		}
	}
	double elapsed = now_ms() - start;
	if ( scene == 2 )
	{
		float lowest = 1.0f;
		for ( PxRigidDynamic* body : bodies ) lowest = PxMin( lowest, body->getGlobalPose().p.y );
		printf( "%s: %.4f ms per step; the lowest centre at %.4f m\n", name, elapsed / STEPS, lowest );
	}
	else
		printf( "%s: %.4f ms per step; off the ground %.3f mm on average, %.3f mm at worst; up at %.4f m/s at most\n", name,
				elapsed / STEPS, 1000.0 * sum / double( samples ), 1000.0f * worst, up );
	scene_->release();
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
	g_dispatcher = PxDefaultCpuDispatcherCreate( 0 ); // 0: tasks run on the calling thread
	g_material = g_physics->createMaterial( 0.6f, 0.6f, 0.0f );
	printf( "physx ellipsoid: %s, %d sub-steps, %u/%u iterations\n", g_tgs ? "tgs" : "pgs", g_substeps, g_position_iterations, g_velocity_iterations );

	run( "ellipsoid, rolling", 0 );
	run( "ellipsoid, resting", 1 );
	run( "ellipsoid, pile of 1024", 2 );

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
