// bench/max_velocity.ae's scenes on PhysX 5.13 (CPU, single thread), with
// PxRigidBody::setMaxLinearVelocity and setMaxAngularVelocity, 60 Hz, TGS,
// 4 position and 1 velocity iterations, one simulate() a frame (PhysX's
// recommended setting), or as the arguments say:
//
//   max_velocity_physx [sub-steps]
//
// The pile is bench/rounded_box_physx.cpp's (box convex cores with a 4 cm
// margin on a plane), with no caps and with each box capped at 100 m/s
// and 100 rad/s: PhysX's dynamic default is no linear cap and 100 rad/s,
// so the second sets only the linear one. Printed as there.
#include "PxPhysicsAPI.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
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
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;
static int g_substeps = 1;

static PxScene* scene_with( float gravity )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -gravity, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = PxDefaultSimulationFilterShader;
	desc.solverType = PxSolverType::eTGS;
	return g_physics->createScene( desc );
}

static PxRigidDynamic* ball( PxScene* scene, float linear_cap, float angular_cap, const PxVec3& w )
{
	PxRigidDynamic* body = g_physics->createRigidDynamic( PxTransform( PxIdentity ) );
	PxRigidActorExt::createExclusiveShape( *body, PxSphereGeometry( 0.25f ), *g_material );
	PxRigidBodyExt::updateMassAndInertia( *body, 1000.0f );
	body->setAngularDamping( 0.0f );
	body->setSleepThreshold( 0.0f );
	body->setMaxLinearVelocity( linear_cap );
	body->setMaxAngularVelocity( angular_cap );
	scene->addActor( *body );
	body->setAngularVelocity( w );
	return body;
}

static void steps( PxScene* scene, int count, PxRigidDynamic* body, const PxVec3& force )
{
	float dt = 1.0f / ( 60.0f * float( g_substeps ) );
	for ( int i = 0; i < count; ++i )
		for ( int s = 0; s < g_substeps; ++s )
		{
			body->addForce( force );
			scene->simulate( dt );
			scene->fetchResults( true );
		}
}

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

static void pile( const char* name, bool capped )
{
	PxScene* scene = scene_with( 10.0f );
	scene->addActor( *PxCreatePlane( *g_physics, PxPlane( 0.0f, 1.0f, 0.0f, 0.0f ), *g_material ) );
	std::vector<PxRigidDynamic*> bodies;
	for ( int i = 0; i < 1024; ++i )
	{
		int cell = i % 256, layer = i / 256;
		PxVec3 at( 0.8f * ( float( cell % 16 ) - 7.5f ), 0.5f + 0.6f * float( layer ), 0.8f * ( float( cell / 16 ) - 7.5f ) );
		PxRigidDynamic* body = g_physics->createRigidDynamic( PxTransform( at, turned( i ) ) );
		PxConvexCoreGeometry core{ PxConvexCore::Box( 2.0f * 0.26f, 2.0f * 0.16f, 2.0f * 0.11f ), 0.04f };
		PxRigidActorExt::createExclusiveShape( *body, core, *g_material );
		PxRigidBodyExt::updateMassAndInertia( *body, 500.0f );
		body->setSolverIterationCounts( 4, 1 );
		body->setSleepThreshold( 0.0f );
		if ( capped )
		{
			body->setMaxLinearVelocity( 100.0f );
			body->setMaxAngularVelocity( 100.0f );
		}
		scene->addActor( *body );
		bodies.push_back( body );
	}
	float dt = 1.0f / ( 60.0f * float( g_substeps ) );
	double start = now_ms();
	for ( int i = 0; i < 600; ++i )
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene->simulate( dt );
			scene->fetchResults( true );
		}
	double per_step = ( now_ms() - start ) / 600.0;
	float lowest = 1.0f;
	for ( PxRigidDynamic* body : bodies ) lowest = PxMin( lowest, body->getGlobalPose().p.y );
	printf( "%s: %.4f ms per step; the lowest centre at %.4f m\n", name, per_step, lowest );
	scene->release();
}

int main( int argc, char** argv )
{
	setvbuf( stdout, nullptr, _IONBF, 0 );
	if ( argc > 1 ) g_substeps = atoi( argv[1] );
	PxFoundation* foundation = PxCreateFoundation( PX_PHYSICS_VERSION, g_allocator, g_error );
	g_physics = PxCreatePhysics( PX_PHYSICS_VERSION, *foundation, PxTolerancesScale() );
	g_dispatcher = PxDefaultCpuDispatcherCreate( 0 );
	g_material = g_physics->createMaterial( 0.6f, 0.6f, 0.0f );
	printf( "physx max velocity: tgs, %d sub-steps, 4/1 iterations\n", g_substeps );

	PxScene* scene = scene_with( 0.0f );
	PxRigidDynamic* b = ball( scene, PX_MAX_F32, 50.0f, PxVec3( 0.0f, 300.0f, 0.0f ) );
	steps( scene, 10, b, PxVec3( 0.0f ) );
	printf( "spin: 300 rad/s capped at 50: %g rad/s\n", b->getAngularVelocity().magnitude() );
	scene->release();
	scene = scene_with( 10.0f );
	b = ball( scene, 3.0f, 100.0f, PxVec3( 0.0f ) );
	steps( scene, 60, b, PxVec3( 0.0f ) );
	printf( "fall: capped at 3 m/s, after 1 s %g m/s, fell %g m\n", b->getLinearVelocity().y, -b->getGlobalPose().p.y );
	scene->release();
	scene = scene_with( 0.0f );
	b = ball( scene, 2.0f, 100.0f, PxVec3( 0.0f ) );
	steps( scene, 120, b, PxVec3( 1000.0f, 0.0f, 0.0f ) );
	printf( "push: 1000 N capped at 2 m/s, after 2 s %g m/s\n", b->getLinearVelocity().x );
	scene->release();

	pile( "pile of 1024, no caps", false );
	pile( "pile of 1024, every box capped at 100", true );

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
