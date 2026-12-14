// bench/rounded_box.ae's scenes on PhysX 5.13 (CPU, single thread): its
// box convex core with a margin of 4 cm (the rounded box) and its
// PxBoxGeometry (the sharp box on its own contact path), boxes of half
// extents 0.3, 0.2 and 0.15 m (500 kg/m^3), 600 steps of 1/60 s with
// sleep off: 256 boxes slid at 3 m/s at a 3 mm step, 64 columns of four,
// and a pile of four layers of 256 dropped 0.6 m apart, each box turned
// as there. Printed as there.
//
//   rounded_box_physx [sub-steps] [pgs|tgs] [position iterations] [velocity iterations]
//
// PhysX's ground is a plane (see run()). Its box core takes the core's
// full extents and grows by the margin: the outer half extents less the
// margin, doubled.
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
static const float HX = 0.3f;
static const float HY = 0.2f;
static const float HZ = 0.15f;
static const float ROUNDING = 0.04f;
static const float STEP_HEIGHT = 0.003f;
static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;
static PxMaterial* g_slippery = nullptr;
static bool g_tgs = true;
static int g_substeps = 1;
static PxU32 g_position_iterations = 4;
static PxU32 g_velocity_iterations = 1;

// bench/cone.ae's turned().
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

static PxRigidDynamic* add_box( PxScene* scene, bool rounded, const PxTransform& pose, PxMaterial* material )
{
	PxRigidDynamic* body = g_physics->createRigidDynamic( pose );
	if ( rounded )
	{
		PxConvexCoreGeometry core{ PxConvexCore::Box( 2.0f * ( HX - ROUNDING ), 2.0f * ( HY - ROUNDING ), 2.0f * ( HZ - ROUNDING ) ), ROUNDING };
		PxRigidActorExt::createExclusiveShape( *body, core, *material );
	}
	else
		PxRigidActorExt::createExclusiveShape( *body, PxBoxGeometry( HX, HY, HZ ), *material );
	PxRigidBodyExt::updateMassAndInertia( *body, 500.0f );
	body->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
	body->setSleepThreshold( 0.0f );
	scene->addActor( *body );
	return body;
}

// scene 0 the step, 1 the stacks, 2 the pile.
static void run( const char* name, bool rounded, int scene )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = PxDefaultSimulationFilterShader;
	desc.solverType = g_tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	PxScene* scene_ = g_physics->createScene( desc );
	PxMaterial* material = scene == 0 ? g_slippery : g_material;

	// A plane, not bench/rounded_box.ae's 800 m box: PhysX's convex core
	// contacts weld points closer than 1% of a shape's bounds' widest
	// extent, 8 m on that box (as bench/ellipsoid_physx.cpp's).
	scene_->addActor( *PxCreatePlane( *g_physics, PxPlane( 0.0f, 1.0f, 0.0f, 0.0f ), *material ) );
	PxRigidStatic* steps = g_physics->createRigidStatic( PxTransform( PxIdentity ) );

	int count = scene == 2 ? SIDE * SIDE * 4 : SIDE * SIDE;
	std::vector<PxRigidDynamic*> bodies;
	for ( int i = 0; i < count; ++i )
	{
		int cell = i % ( SIDE * SIDE ), layer = i / ( SIDE * SIDE );
		float gx = float( cell % SIDE ) - 7.5f, gz = float( cell / SIDE ) - 7.5f;
		if ( scene == 0 )
		{
			PxVec3 at( 2.0f * gx, HY, 2.0f * gz );
			PxShape* step = PxRigidActorExt::createExclusiveShape( *steps, PxBoxGeometry( 0.5f, 0.5f * STEP_HEIGHT, 0.5f ), *material );
			step->setLocalPose( PxTransform( PxVec3( at.x + 1.0f + 0.5f, 0.5f * STEP_HEIGHT, at.z ) ) );
			bodies.push_back( add_box( scene_, rounded, PxTransform( at ), material ) );
		}
		else if ( scene == 1 )
		{
			int column = i / 4, level = i % 4;
			PxVec3 at( 2.0f * ( float( column % 8 ) - 3.5f ), HY + 2.0f * HY * float( level ), 2.0f * ( float( column / 8 ) - 3.5f ) );
			bodies.push_back( add_box( scene_, rounded, PxTransform( at ), material ) );
		}
		else
		{
			PxVec3 at( 0.8f * gx, 0.5f + 0.6f * float( layer ), 0.8f * gz );
			bodies.push_back( add_box( scene_, rounded, PxTransform( at, turned( i ) ), material ) );
		}
	}
	scene_->addActor( *steps );

	float dt = 1.0f / ( 60.0f * float( g_substeps ) );
	if ( scene == 0 )
	{
		for ( int k = 0; k < 12 * g_substeps; ++k )
		{
			scene_->simulate( dt );
			scene_->fetchResults( true );
		}
		for ( PxRigidDynamic* body : bodies ) body->setLinearVelocity( PxVec3( 3.0f, 0.0f, 0.0f ) );
	}
	double start = now_ms();
	for ( int step = 0; step < STEPS; ++step )
	{
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene_->simulate( dt );
			scene_->fetchResults( true );
		}
	}
	double per_step = ( now_ms() - start ) / STEPS;
	if ( scene == 0 )
	{
		int over = 0;
		for ( int i = 0; i < count; ++i )
		{
			float start_x = 2.0f * ( float( i % SIDE ) - 7.5f );
			if ( bodies[i]->getGlobalPose().p.x > start_x + 1.0f + HX ) over += 1;
		}
		printf( "%s: %.4f ms per step; %d of %d rode up onto the 3 mm step\n", name, per_step, over, count );
	}
	else if ( scene == 1 )
	{
		double wander = 0.0, worst_wander = 0.0, height = 0.0, worst_height = 0.0;
		for ( int c = 0; c < count / 4; ++c )
		{
			PxVec3 bottom = bodies[4 * c]->getGlobalPose().p, top = bodies[4 * c + 3]->getGlobalPose().p;
			double off = PxVec3( top.x - bottom.x, 0.0f, top.z - bottom.z ).magnitude();
			wander += off;
			worst_wander = PxMax( worst_wander, off );
			double error = fabs( top.y - 7.0 * HY );
			height += error;
			worst_height = PxMax( worst_height, error );
		}
		double n = double( count / 4 );
		printf( "%s: %.4f ms per step; the top wandered %.3f mm (%.3f at worst), its height off %.3f mm (%.3f at worst)\n", name, per_step,
				1000.0 * wander / n, 1000.0 * worst_wander, 1000.0 * height / n, 1000.0 * worst_height );
	}
	else
	{
		float lowest = 1.0f;
		for ( PxRigidDynamic* body : bodies ) lowest = PxMin( lowest, body->getGlobalPose().p.y );
		printf( "%s: %.4f ms per step; the lowest centre at %.4f m\n", name, per_step, lowest );
	}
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
	g_slippery = g_physics->createMaterial( 0.05f, 0.05f, 0.0f );
	printf( "physx rounded box: %s, %d sub-steps, %u/%u iterations\n", g_tgs ? "tgs" : "pgs", g_substeps, g_position_iterations, g_velocity_iterations );

	run( "box core with a margin, step", true, 0 );
	run( "PxBoxGeometry, step", false, 0 );
	run( "box core with a margin, stacks", true, 1 );
	run( "PxBoxGeometry, stacks", false, 1 );
	run( "box core with a margin, pile of 1024", true, 2 );
	run( "PxBoxGeometry, pile of 1024", false, 2 );

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
