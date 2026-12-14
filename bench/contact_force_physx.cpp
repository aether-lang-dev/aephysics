// bench/contact_force.ae's scenes on PhysX 5.13 (CPU, single thread), with
// PxRigidBody::setContactReportThreshold and the pair flags
// eNOTIFY_THRESHOLD_FORCE_FOUND, _PERSISTS and _LOST, 60 Hz, PGS, 4
// position and 1 velocity iterations, one simulate() a frame (PhysX's
// recommended setting), or as the arguments say. PGS, as PhysX gives the
// threshold reports only on its PGS solver (CPU only): its TGS writeback
// has none (DyTGSContactPrep.cpp, writeBackContact):
//
//   contact_force_physx [sub-steps]
//
// The force printed is the pair's contact impulses (extractContacts) over
// the frame's time; the scenes ask for contact points, the pile does not
// (it counts its reports). The pile is bench/rounded_box_physx.cpp's (box
// convex cores with a 4 cm margin on a plane), with the default filter
// shader and no thresholds, and with the threshold flags and every box at
// 1 N. Printed as there.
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
static bool g_points = true;

// The reports of the last simulate(): kinds and forces.
struct Report
{
	int kind; // 0 begin, 1 persist, 2 end
	float force;
};
static std::vector<Report> g_reports;
static float g_dt = 1.0f / 60.0f;

static PxFilterFlags threshold_shader( PxFilterObjectAttributes, PxFilterData, PxFilterObjectAttributes, PxFilterData, PxPairFlags& flags, const void*, PxU32 )
{
	flags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eNOTIFY_THRESHOLD_FORCE_FOUND | PxPairFlag::eNOTIFY_THRESHOLD_FORCE_PERSISTS |
			PxPairFlag::eNOTIFY_THRESHOLD_FORCE_LOST;
	if ( g_points ) flags |= PxPairFlag::eNOTIFY_CONTACT_POINTS;
	return PxFilterFlag::eDEFAULT;
}

struct Events : PxSimulationEventCallback
{
	void onConstraintBreak( PxConstraintInfo*, PxU32 ) override {}
	void onWake( PxActor**, PxU32 ) override {}
	void onSleep( PxActor**, PxU32 ) override {}
	void onTrigger( PxTriggerPair*, PxU32 ) override {}
	void onAdvance( const PxRigidBody* const*, const PxTransform*, const PxU32 ) override {}
	void onContact( const PxContactPairHeader&, const PxContactPair* pairs, PxU32 count ) override
	{
		for ( PxU32 i = 0; i < count; ++i )
		{
			const PxContactPair& pair = pairs[i];
			int kind = -1;
			if ( pair.events & PxPairFlag::eNOTIFY_THRESHOLD_FORCE_FOUND ) kind = 0;
			if ( pair.events & PxPairFlag::eNOTIFY_THRESHOLD_FORCE_PERSISTS ) kind = 1;
			if ( pair.events & PxPairFlag::eNOTIFY_THRESHOLD_FORCE_LOST ) kind = 2;
			if ( kind < 0 ) continue;
			float impulse = 0.0f;
			if ( g_points && pair.contactCount > 0 )
			{
				PxContactPairPoint points[64];
				PxU32 n = pair.extractContacts( points, 64 );
				for ( PxU32 k = 0; k < n; ++k ) impulse += points[k].impulse.magnitude();
			}
			g_reports.push_back( Report{ kind, impulse / g_dt } );
		}
	}
};
static Events g_events;

static PxScene* scene_with( bool reports )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = reports ? threshold_shader : PxDefaultSimulationFilterShader;
	desc.simulationEventCallback = &g_events;
	desc.solverType = PxSolverType::ePGS;
	PxScene* scene = g_physics->createScene( desc );
	scene->addActor( *PxCreatePlane( *g_physics, PxPlane( 0.0f, 1.0f, 0.0f, 0.0f ), *g_material ) );
	return scene;
}

static PxRigidDynamic* cube( PxScene* scene, float threshold )
{
	PxRigidDynamic* body = g_physics->createRigidDynamic( PxTransform( PxVec3( 0.0f, 0.5f, 0.0f ) ) );
	PxRigidActorExt::createExclusiveShape( *body, PxBoxGeometry( 0.5f, 0.5f, 0.5f ), *g_material );
	PxRigidBodyExt::updateMassAndInertia( *body, 1000.0f );
	body->setSolverIterationCounts( 4, 1 );
	body->setSleepThreshold( 0.0f );
	body->setContactReportThreshold( threshold );
	scene->addActor( *body );
	return body;
}

// A frame: its reports, those of its last sub-step.
static void frame( PxScene* scene, PxRigidDynamic* body, const PxVec3& force )
{
	g_dt = 1.0f / ( 60.0f * float( g_substeps ) );
	for ( int s = 0; s < g_substeps; ++s )
	{
		g_reports.clear();
		if ( body ) body->addForce( force );
		scene->simulate( g_dt );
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

static void pile( const char* name, bool thresholds )
{
	g_points = false;
	PxScene* scene = scene_with( thresholds );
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
		if ( thresholds ) body->setContactReportThreshold( 1.0f );
		scene->addActor( *body );
	}
	double start = now_ms();
	for ( int i = 0; i < 600; ++i ) frame( scene, nullptr, PxVec3( 0.0f ) );
	double per_step = ( now_ms() - start ) / 600.0;
	printf( "%s: %.4f ms per step; %d events on the last step\n", name, per_step, int( g_reports.size() ) );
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
	printf( "physx contact force: pgs, %d sub-steps, 4/1 iterations\n", g_substeps );

	PxScene* scene = scene_with( true );
	PxRigidDynamic* b = cube( scene, 9000.0f );
	int begins = 0, persists = 0, ends = 0;
	float force = 0.0f;
	for ( int i = 0; i < 60; ++i )
	{
		frame( scene, nullptr, PxVec3( 0.0f ) );
		for ( const Report& r : g_reports )
		{
			begins += r.kind == 0;
			persists += r.kind == 1;
			ends += r.kind == 2;
			force = r.force;
		}
	}
	printf( "rest: 10 kN on a floor, threshold 9 kN: %d begin, %d persists, %d ends in 1 s; %g N\n", begins, persists, ends, force );
	scene->release();
	scene = scene_with( true );
	b = cube( scene, 15000.0f );
	int begin_step = -1;
	float begin_force = 0.0f;
	for ( int i = 0; i < 90; ++i )
	{
		frame( scene, b, PxVec3( 0.0f, -5000.0f * float( i ) / 60.0f, 0.0f ) );
		if ( begin_step < 0 && !g_reports.empty() )
		{
			begin_step = i;
			begin_force = g_reports[0].force;
		}
	}
	printf( "press: 5 kN/s harder, threshold 15 kN: begin at step %d, %g N\n", begin_step, begin_force );
	scene->release();

	pile( "pile of 1024, no thresholds", false );
	pile( "pile of 1024, every box at 1 N", true );

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
