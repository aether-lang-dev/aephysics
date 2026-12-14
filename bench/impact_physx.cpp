// bench/impact.ae's scene on PhysX 5.13 (#343): a box (0.1 x 0.3 x 0.3 half extents, 500 kg/m^3)
// thrown at a static wall 2 cm thick (near face at x = 3), no gravity, no
// restitution, 40 frames of 1/60 s. Where it ends, per speed, solver budget
// and CCD mode (none, speculative, sweep).
#include "PxPhysicsAPI.h"
#include <cstdio>

using namespace physx;

static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;

static PxFilterFlags ccd_shader( PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData, PxPairFlags& flags,
								 const void*, PxU32 )
{
	flags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eDETECT_CCD_CONTACT;
	return PxFilterFlag::eDEFAULT;
}

// ccd: 0 none, 1 speculative, 2 sweep
static void throw_at( float speed, int substeps, PxU32 pos_iters, PxU32 vel_iters, int ccd )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = ccd == 2 ? ccd_shader : PxDefaultSimulationFilterShader;
	desc.solverType = PxSolverType::eTGS;
	if ( ccd == 2 ) desc.flags |= PxSceneFlag::eENABLE_CCD;
	PxScene* scene = g_physics->createScene( desc );
	PxRigidStatic* wall = g_physics->createRigidStatic( PxTransform( PxVec3( 3.01f, 0.0f, 0.0f ) ) );
	PxRigidActorExt::createExclusiveShape( *wall, PxBoxGeometry( 0.01f, 2.0f, 2.0f ), *g_material );
	scene->addActor( *wall );
	PxRigidDynamic* body = g_physics->createRigidDynamic( PxTransform( PxVec3( 0.0f ) ) );
	PxRigidActorExt::createExclusiveShape( *body, PxBoxGeometry( 0.1f, 0.3f, 0.3f ), *g_material );
	PxRigidBodyExt::updateMassAndInertia( *body, 500.0f );
	body->setSolverIterationCounts( pos_iters, vel_iters );
	body->setLinearVelocity( PxVec3( speed, 0.0f, 0.0f ) );
	body->setMaxLinearVelocity( 1000.0f );
	body->setMaxDepenetrationVelocity( 3.0f );
	if ( ccd == 1 ) body->setRigidBodyFlag( PxRigidBodyFlag::eENABLE_SPECULATIVE_CCD, true );
	if ( ccd == 2 ) body->setRigidBodyFlag( PxRigidBodyFlag::eENABLE_CCD, true );
	scene->addActor( *body );
	float dt = 1.0f / ( 60.0f * float( substeps ) );
	for ( int k = 0; k < 40; ++k )
		for ( int s = 0; s < substeps; ++s )
		{
			scene->simulate( dt );
			scene->fetchResults( true );
		}
	PxVec3 p = body->getGlobalPose().p;
	PxVec3 v = body->getLinearVelocity();
	const char* mode = ccd == 0 ? "none" : ccd == 1 ? "speculative" : "sweep";
	printf( "speed %g, %d sub-steps, %u/%u, ccd %s: x %g vx %g\n", speed, substeps, pos_iters, vel_iters, mode, p.x, v.x );
	scene->release();
}

int main()
{
	PxFoundation* foundation = PxCreateFoundation( PX_PHYSICS_VERSION, g_allocator, g_error );
	g_physics = PxCreatePhysics( PX_PHYSICS_VERSION, *foundation, PxTolerancesScale() );
	g_dispatcher = PxDefaultCpuDispatcherCreate( 0 );
	g_material = g_physics->createMaterial( 0.6f, 0.6f, 0.0f );
	const float speeds[] = { 10.0f, 30.0f, 60.0f, 120.0f, 240.0f };
	for ( int ccd = 0; ccd < 3; ++ccd )
	{
		for ( float s : speeds )
			throw_at( s, 1, 4, 1, ccd );
		for ( float s : speeds )
			throw_at( s, 4, 1, 1, ccd );
	}
	return 0;
}
