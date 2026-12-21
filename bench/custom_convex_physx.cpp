// bench/custom_convex.ae's scenes on PhysX 5.13 (CPU, single thread): its
// custom geometry cylinder (PxCustomGeometryExt::CylinderCallbacks, a
// support function whose contact turns into a substitute box or capsule
// on a cap or the side) and its convex core cylinder, 256 wheels (radius
// 0.33 m, 0.24 m wide, 500 kg/m^3) in a 16 by 16 grid, 600 steps of 1/60 s
// with sleep off: rolling at 10 m/s along z, lying on their sides, and
// standing on their caps, on a box ground. Printed as there.
//
//   custom_convex_physx [sub-steps] [pgs|tgs] [position iterations] [velocity iterations]
//
// The default is PhysX's recommended setting: TGS, one simulate() a frame,
// 4 position and 1 velocity iterations; "4 tgs 1 1" is the aephysics
// budget. PhysX is built with MSVC, aephysics with GCC: compare ratios
// with that in mind.
#include "PxPhysicsAPI.h"
#include "extensions/PxCustomGeometryExt.h"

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
static const int ROLLING = 0;
static const int LYING = 1;
static const int STANDING = 2;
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

static float tilt( PxRigidDynamic* body, int scene )
{
	PxVec3 a = body->getGlobalPose().q.rotate( PxVec3( 1.0f, 0.0f, 0.0f ) );
	float along = PxMin( fabsf( a.y ), 1.0f );
	if ( scene == STANDING ) return acosf( along ) * 180.0f / PxPi;
	return asinf( along ) * 180.0f / PxPi;
}

static void run( const char* name, bool custom, int scene )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = PxDefaultSimulationFilterShader;
	desc.solverType = g_tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	PxScene* scene_ = g_physics->createScene( desc );

	PxRigidStatic* ground = g_physics->createRigidStatic( PxTransform( PxVec3( 0.0f, -1.0f, 0.0f ) ) );
	PxRigidActorExt::createExclusiveShape( *ground, PxBoxGeometry( 200.0f, 1.0f, 200.0f ), *g_material );
	scene_->addActor( *ground );

	PxCustomGeometryExt::CylinderCallbacks callbacks( 2.0f * H, R, 0, 0.0f );
	PxConvexCoreGeometry core( PxConvexCore::Cylinder( 2.0f * H, R ) );
	PxCustomGeometry geometry( callbacks );
	std::vector<PxRigidDynamic*> bodies;
	for ( int i = 0; i < SIDE * SIDE; ++i )
	{
		PxVec3 p( ( float( i % SIDE ) - 7.5f ) * 1.5f, R, ( float( i / SIDE ) - 7.5f ) * 1.5f );
		PxQuat q( PxIdentity );
		if ( scene == ROLLING ) p.z -= 150.0f;
		if ( scene == STANDING )
		{
			p.y = H;
			q = PxQuat( PxPiDivTwo, PxVec3( 0.0f, 0.0f, 1.0f ) );
		}
		PxRigidDynamic* body = g_physics->createRigidDynamic( PxTransform( p, q ) );
		if ( custom ) PxRigidActorExt::createExclusiveShape( *body, geometry, *g_material );
		else PxRigidActorExt::createExclusiveShape( *body, core, *g_material );
		PxRigidBodyExt::updateMassAndInertia( *body, 500.0f );
		body->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
		body->setMaxAngularVelocity( 1000.0f );
		body->setSleepThreshold( 0.0f );
		if ( scene == ROLLING )
		{
			body->setLinearVelocity( PxVec3( 0.0f, 0.0f, 10.0f ) );
			body->setAngularVelocity( PxVec3( 10.0f / R, 0.0f, 0.0f ) );
		}
		scene_->addActor( *body );
		bodies.push_back( body );
	}

	double sum = 0.0;
	long samples = 0;
	float worst = 0.0f, up = 0.0f, turned = 0.0f;
	float dt = 1.0f / ( 60.0f * float( g_substeps ) );
	double start = now_ms();
	for ( int step = 0; step < STEPS; ++step )
	{
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene_->simulate( dt );
			scene_->fetchResults( true );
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
				if ( scene != ROLLING ) turned = PxMax( turned, tilt( body, scene ) );
			}
		}
	}
	double elapsed = now_ms() - start;
	if ( scene == ROLLING )
		printf( "%s: %.4f ms per step; off the ground %.3f mm on average, %.3f mm at worst; up at %.4f m/s at most\n", name,
				elapsed / STEPS, 1000.0 * sum / double( samples ), 1000.0f * worst, up );
	else
		printf( "%s: %.4f ms per step; off the ground %.3f mm on average, %.3f mm at worst; tilted %.4f degrees at most\n", name,
				elapsed / STEPS, 1000.0 * sum / double( samples ), 1000.0f * worst, turned );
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
	printf( "physx custom geometry: %s, %d sub-steps, %u/%u iterations\n", g_tgs ? "tgs" : "pgs", g_substeps, g_position_iterations, g_velocity_iterations );

	run( "custom cylinder, rolling", true, ROLLING );
	run( "cylinder, rolling", false, ROLLING );
	run( "custom cylinder, lying on its side", true, LYING );
	run( "cylinder, lying on its side", false, LYING );
	run( "custom cylinder, standing on its cap", true, STANDING );
	run( "cylinder, standing on its cap", false, STANDING );

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
