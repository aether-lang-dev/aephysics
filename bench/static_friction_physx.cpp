// tests/test_static_friction.ae's ramp on PhysX 5.13 (CPU, single thread):
// a box of 0.5 m half extents (1000 kg/m^3) on a static box floor, both
// materials static friction 0.6 and dynamic 0.4 (multiply combine off:
// PhysX's default average, which for equal materials is the same), settled
// for 30 frames of 1/60 s, then gravity tilted to make the floor a ramp.
// Printed: at 25 and 28 degrees how far it moved in 2 s, with the static
// friction and with one coefficient of 0.4; at 35 degrees its
// acceleration from 0.5 s to 1.5 s; sliding at 35 degrees for 1 s then
// tilted back to 15, its deceleration and how far it crept in the last 2
// of 5.2 s.
//
//   static_friction_physx [pgs|tgs] [position iterations] [velocity iterations]
#include "PxPhysicsAPI.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>

using namespace physx;

static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static bool g_tgs = true;
static bool g_gradual = false;
static PxU32 g_pos = 4, g_vel = 1;
static const double PI = 3.14159265358979323846;
static const float STEP = 1.0f / 60.0f;

static PxVec3 gravity_at( double degrees )
{
	double a = degrees * PI / 180.0;
	return PxVec3( (float)( 10.0 * std::sin( a ) ), (float)( -10.0 * std::cos( a ) ), 0.0f );
}

struct Run
{
	PxScene* scene;
	PxRigidDynamic* box;
};

static Run start( double degrees, float static_friction )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = PxDefaultSimulationFilterShader;
	desc.solverType = g_tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	PxScene* scene = g_physics->createScene( desc );
	PxMaterial* m = g_physics->createMaterial( static_friction, 0.4f, 0.0f );
	PxRigidStatic* ground = PxCreateStatic( *g_physics, PxTransform( PxVec3( 0.0f, -0.5f, 0.0f ) ), PxBoxGeometry( 50.0f, 0.5f, 5.0f ), *m );
	scene->addActor( *ground );
	PxRigidDynamic* box = PxCreateDynamic( *g_physics, PxTransform( PxVec3( 0.3f, 0.5f, 0.2f ) ), PxBoxGeometry( 0.5f, 0.5f, 0.5f ), *m, 1000.0f );
	box->setSolverIterationCounts( g_pos, g_vel );
	box->setSleepThreshold( 0.0f );
	scene->addActor( *box );
	for ( int i = 0; i < 30; ++i )
	{
		scene->simulate( STEP );
		scene->fetchResults( true );
	}
	if ( g_gradual )
	{
		// Tilted over half a second, as aephysics's test does.
		for ( int i = 1; i <= 30; ++i )
		{
			scene->setGravity( gravity_at( degrees * i / 30.0 ) );
			scene->simulate( STEP );
			scene->fetchResults( true );
		}
	}
	else
	{
		scene->setGravity( gravity_at( degrees ) );
	}
	return Run{ scene, box };
}

static void run_for( Run& r, double seconds )
{
	int steps = (int)( seconds / STEP + 0.5 );
	for ( int i = 0; i < steps; ++i )
	{
		r.scene->simulate( STEP );
		r.scene->fetchResults( true );
	}
}

int main( int argc, char** argv )
{
	if ( argc > 1 ) g_tgs = std::strcmp( argv[1], "pgs" ) != 0;
	if ( argc > 2 ) g_pos = (PxU32)std::atoi( argv[2] );
	if ( argc > 3 ) g_vel = (PxU32)std::atoi( argv[3] );
	PxFoundation* foundation = PxCreateFoundation( PX_PHYSICS_VERSION, g_allocator, g_error );
	g_physics = PxCreatePhysics( PX_PHYSICS_VERSION, *foundation, PxTolerancesScale() );
	g_dispatcher = PxDefaultCpuDispatcherCreate( 0 );

	float x0 = 0.0f;
	const double angles[2] = { 25.0, 28.0 };
	for ( int pass = 0; pass < 2; ++pass )
	for ( double degrees : angles )
	{
		g_gradual = pass == 1;
		std::printf( "%s tilt: ", g_gradual ? "gradual" : "sudden" );
		Run held = start( degrees, 0.6f );
		x0 = held.box->getGlobalPose().p.x;
		run_for( held, 2.0 );
		std::printf( "%g deg, static 0.6: moved %g m in 2 s\n", degrees, held.box->getGlobalPose().p.x - x0 );
		held.scene->release();
		Run one = start( degrees, 0.4f );
		x0 = one.box->getGlobalPose().p.x;
		run_for( one, 2.0 );
		std::printf( "%g deg, one coefficient 0.4: moved %g m in 2 s\n", degrees, one.box->getGlobalPose().p.x - x0 );
		one.scene->release();
	}
	g_gradual = false;

	Run one = start( 28.0, 0.4f );
	run_for( one, 0.5 );
	float v0 = one.box->getLinearVelocity().x;
	run_for( one, 1.0 );
	std::printf( "28 deg, one coefficient 0.4: %g m/s^2 (closed %g)\n", one.box->getLinearVelocity().x - v0, 10.0 * ( std::sin( 28.0 * PI / 180.0 ) - 0.4 * std::cos( 28.0 * PI / 180.0 ) ) );
	one.scene->release();

	Run steep = start( 35.0, 0.6f );
	run_for( steep, 0.5 );
	v0 = steep.box->getLinearVelocity().x;
	run_for( steep, 1.0 );
	std::printf( "35 deg, static 0.6: %g m/s^2 (closed %g)\n", steep.box->getLinearVelocity().x - v0, 10.0 * ( std::sin( 35.0 * PI / 180.0 ) - 0.4 * std::cos( 35.0 * PI / 180.0 ) ) );
	steep.scene->release();

	Run slip = start( 35.0, 0.6f );
	run_for( slip, 1.0 );
	float fast = slip.box->getLinearVelocity().x;
	slip.scene->setGravity( gravity_at( 15.0 ) );
	run_for( slip, 0.2 );
	v0 = slip.box->getLinearVelocity().x;
	run_for( slip, 0.5 );
	float v1 = slip.box->getLinearVelocity().x;
	run_for( slip, 3.0 );
	x0 = slip.box->getGlobalPose().p.x;
	run_for( slip, 2.0 );
	std::printf( "stick-slip: slid to %g m/s, slowing at %g m/s^2 (closed %g), crept %g m in 2 s\n", fast, ( v0 - v1 ) / 0.5,
				 10.0 * ( 0.4 * std::cos( 15.0 * PI / 180.0 ) - std::sin( 15.0 * PI / 180.0 ) ), slip.box->getGlobalPose().p.x - x0 );
	slip.scene->release();

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
