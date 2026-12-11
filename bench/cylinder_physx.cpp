// bench/cylinder.ae's scene on PhysX 5.13's convex core cylinder (CPU,
// single thread): 256 wheels (radius 0.33 m, 0.24 m wide, 500 kg/m^3) in a
// 16 by 16 grid, rolling at 10 m/s along z on a box ground, 600 steps of
// 1/60 s with sleep off, then the same with every wheel spinning against
// the road at 148 rad/s. Printed as there: the time per step, the mean and
// largest distance of a wheel's lowest point from the ground over the last
// 300 steps, and the fastest a wheel moved up. Then both again on a plane,
// because on the box PhysX's wheels hop and most fall through it. Its
// convex core contacts weld points closer than 1% of the widest extent of
// a shape's bounds, 4 m on this box, more than its 2 m thickness; on a box
// 20 m thick fewer fall through, but wheels are still thrown (measured
// 2026-12-11: 13.9 mm off the ground on average, 172 m at worst, up at
// 1435 m/s), so the weld is not the whole cause.
//
//   cylinder_physx [sub-steps] [pgs|tgs] [position iterations] [velocity iterations]
//
// The default is PhysX's recommended setting: TGS, one simulate() a frame,
// 4 position and 1 velocity iterations; "4 tgs 1 1" is the aephysics
// budget. PhysX's cylinder axis is its local x, as the aephysics wheels'
// axles are. A body's angular speed cap (100 rad/s by default) is raised
// so the spinning wheels are not slowed by it; aephysics has none.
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
static const int SIDE = 16;
static const float R = 0.33f;
static const float H = 0.12f;
static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;
static bool g_tgs = true;
static int g_substeps = 1;
static PxU32 g_position_iterations = 4;
static PxU32 g_velocity_iterations = 1;

// The lowest point of a wheel whose axle is along its body's x.
static float bottom( PxRigidDynamic* body )
{
	PxTransform pose = body->getGlobalPose();
	PxVec3 a = pose.q.rotate( PxVec3( 1.0f, 0.0f, 0.0f ) );
	return pose.p.y - H * fabsf( a.y ) - R * sqrtf( PxMax( 0.0f, 1.0f - a.y * a.y ) );
}

static void run( const char* name, float spin, bool plane )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = PxDefaultSimulationFilterShader;
	desc.solverType = g_tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	PxScene* scene = g_physics->createScene( desc );

	if ( plane )
		scene->addActor( *PxCreatePlane( *g_physics, PxPlane( 0.0f, 1.0f, 0.0f, 0.0f ), *g_material ) );
	else
	{
		PxRigidStatic* ground = g_physics->createRigidStatic( PxTransform( PxVec3( 0.0f, -1.0f, 0.0f ) ) );
		PxRigidActorExt::createExclusiveShape( *ground, PxBoxGeometry( 200.0f, 1.0f, 200.0f ), *g_material );
		scene->addActor( *ground );
	}

	PxConvexCoreGeometry wheel( PxConvexCore::Cylinder( 2.0f * H, R ) );
	std::vector<PxRigidDynamic*> bodies;
	for ( int i = 0; i < SIDE * SIDE; ++i )
	{
		PxVec3 p( ( float( i % SIDE ) - 7.5f ) * 1.5f, R, ( float( i / SIDE ) - 7.5f ) * 1.5f - 150.0f );
		PxRigidDynamic* body = g_physics->createRigidDynamic( PxTransform( p ) );
		PxRigidActorExt::createExclusiveShape( *body, wheel, *g_material );
		PxRigidBodyExt::updateMassAndInertia( *body, 500.0f );
		body->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
		body->setMaxAngularVelocity( 1000.0f );
		body->setSleepThreshold( 0.0f );
		body->setLinearVelocity( PxVec3( 0.0f, 0.0f, 10.0f ) );
		body->setAngularVelocity( PxVec3( 10.0f / R + spin, 0.0f, 0.0f ) );
		scene->addActor( *body );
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
			scene->simulate( dt );
			scene->fetchResults( true );
		}
		if ( step >= STEPS / 2 )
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
	printf( "%s: %.4f ms per step; off the ground %.3f mm on average, %.3f mm at worst; up at %.4f m/s at most\n", name,
			elapsed / STEPS, 1000.0 * sum / double( samples ), 1000.0f * worst, up );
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
	g_dispatcher = PxDefaultCpuDispatcherCreate( 0 ); // 0: tasks run on the calling thread
	g_material = g_physics->createMaterial( 0.6f, 0.6f, 0.0f );
	printf( "physx cylinder: %s, %d sub-steps, %u/%u iterations\n", g_tgs ? "tgs" : "pgs", g_substeps, g_position_iterations, g_velocity_iterations );

	run( "cylinder, rolling", 0.0f, false );
	run( "cylinder, spinning against the road", -2.0f * 10.0f / R - 148.0f, false );
	run( "cylinder on a plane, rolling", 0.0f, true );
	run( "cylinder on a plane, spinning against the road", -2.0f * 10.0f / R - 148.0f, true );

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
