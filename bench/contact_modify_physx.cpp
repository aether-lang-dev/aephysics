// bench/contact_modify.ae's pile on PhysX 5.13 (CPU, single thread), with
// its PxContactModifyCallback: four layers of a 16 by 16 grid of box
// convex cores with a margin of 4 cm (half extents 0.3, 0.2 and 0.15 m,
// 500 kg/m^3) dropped 0.6 m apart, each turned as there, 600 steps of
// 1/60 s with sleep off. Each run: no pair flagged; every pair flagged
// eMODIFY_CONTACTS with a callback that changes nothing; and one that
// sets every point's friction to 0.6, which the material already gives.
// Printed as there (calls are pairs handed over per step).
//
//   contact_modify_physx [sub-steps] [pgs|tgs] [position iterations] [velocity iterations]
//
// The default is PhysX's recommended setting: TGS, one simulate() a frame,
// 4 position and 1 velocity iterations; "4 tgs 1 1" is the aephysics
// budget. PhysX is built with MSVC, aephysics with GCC: compare ratios
// with that in mind.
#include "PxPhysicsAPI.h"

#include <chrono>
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
static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;
static bool g_tgs = true;
static int g_substeps = 1;
static PxU32 g_position_iterations = 4;
static PxU32 g_velocity_iterations = 1;

enum Mode
{
	NONE,
	UNCHANGED,
	FRICTION
};

static Mode g_mode = NONE;
static long long g_calls = 0;

static PxFilterFlags shader( PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData, PxPairFlags& flags, const void*, PxU32 )
{
	flags = PxPairFlag::eCONTACT_DEFAULT;
	if ( g_mode != NONE ) flags |= PxPairFlag::eMODIFY_CONTACTS;
	return PxFilterFlag::eDEFAULT;
}

struct Modify : PxContactModifyCallback
{
	void onContactModify( PxContactModifyPair* const pairs, PxU32 count ) override
	{
		g_calls += count;
		if ( g_mode != FRICTION ) return;
		for ( PxU32 p = 0; p < count; ++p )
		{
			PxContactSet& set = pairs[p].contacts;
			for ( PxU32 i = 0; i < set.size(); ++i )
			{
				set.setDynamicFriction( i, 0.6f );
				set.setStaticFriction( i, 0.6f );
			}
		}
	}
};

static Modify g_modify;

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

static void run( const char* name, Mode mode )
{
	g_mode = mode;
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = shader;
	desc.contactModifyCallback = &g_modify;
	desc.solverType = g_tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	PxScene* scene = g_physics->createScene( desc );
	// A plane, as bench/rounded_box_physx.cpp's (it says why).
	scene->addActor( *PxCreatePlane( *g_physics, PxPlane( 0.0f, 1.0f, 0.0f, 0.0f ), *g_material ) );
	int count = SIDE * SIDE * 4;
	std::vector<PxRigidDynamic*> bodies;
	for ( int i = 0; i < count; ++i )
	{
		int cell = i % ( SIDE * SIDE ), layer = i / ( SIDE * SIDE );
		float gx = float( cell % SIDE ) - 7.5f, gz = float( cell / SIDE ) - 7.5f;
		PxRigidDynamic* body = g_physics->createRigidDynamic( PxTransform( PxVec3( 0.8f * gx, 0.5f + 0.6f * float( layer ), 0.8f * gz ), turned( i ) ) );
		PxConvexCoreGeometry core{ PxConvexCore::Box( 2.0f * ( HX - ROUNDING ), 2.0f * ( HY - ROUNDING ), 2.0f * ( HZ - ROUNDING ) ), ROUNDING };
		PxRigidActorExt::createExclusiveShape( *body, core, *g_material );
		PxRigidBodyExt::updateMassAndInertia( *body, 500.0f );
		body->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
		body->setSleepThreshold( 0.0f );
		scene->addActor( *body );
		bodies.push_back( body );
	}
	g_calls = 0;
	float dt = 1.0f / ( 60.0f * float( g_substeps ) );
	double start = now_ms();
	for ( int step = 0; step < STEPS; ++step )
	{
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene->simulate( dt );
			scene->fetchResults( true );
		}
	}
	double per_step = ( now_ms() - start ) / STEPS;
	float lowest = 1.0f;
	for ( PxRigidDynamic* body : bodies ) lowest = PxMin( lowest, body->getGlobalPose().p.y );
	printf( "%s: %.4f ms per step; %.1f calls per step; the lowest centre at %.4f m\n", name, per_step, double( g_calls ) / STEPS, lowest );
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
	printf( "physx contact modify: %s, %d sub-steps, %u/%u iterations\n", g_tgs ? "tgs" : "pgs", g_substeps, g_position_iterations, g_velocity_iterations );

	run( "pile of 1024, no callback", NONE );
	run( "pile of 1024, a callback that changes nothing", UNCHANGED );
	run( "pile of 1024, a callback that sets the friction", FRICTION );

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
