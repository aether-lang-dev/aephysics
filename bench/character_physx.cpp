// bench/character.ae's level and walkers on PhysX 5.13's
// PxCapsuleController (CPU, single thread), the same step height, slope
// limit and skin. A scene has one controller manager, and each move looks
// through all its controllers: without each other the walkers go one after
// the other, each the only one there.
// PhysX is built with MSVC, aephysics with GCC: compare ratios with that
// in mind.
#include "PxPhysicsAPI.h"
#include "characterkinematic/PxCapsuleController.h"
#include "characterkinematic/PxControllerManager.h"
#include "cooking/PxCooking.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace physx;

static double now_ns()
{
	using namespace std::chrono;
	return duration<double, std::nano>( steady_clock::now().time_since_epoch() ).count();
}

static const int WALKERS = 1000;
static const int MOVES = 600;
static const int CELLS = 200;
static const float DT = 1.0f / 60.0f;
static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;

static double ground_height( double x, double z ) { return 0.8 * sin( 0.25 * x ) * cos( 0.2 * z ); }

static PxTriangleMesh* ground_mesh()
{
	const int side = CELLS + 1;
	std::vector<PxVec3> vertices;
	std::vector<PxU32> indices;
	for ( int z = 0; z < side; ++z )
		for ( int x = 0; x < side; ++x )
		{
			double px = 0.5 * x - 50.0, pz = 0.5 * z - 50.0;
			vertices.push_back( PxVec3( float( px ), float( ground_height( px, pz ) ), float( pz ) ) );
		}
	for ( int z = 0; z < CELLS; ++z )
		for ( int x = 0; x < CELLS; ++x )
		{
			PxU32 a = PxU32( z * side + x ), s = PxU32( side );
			PxU32 t[6] = { a, a + s, a + s + 1, a, a + s + 1, a + 1 };
			indices.insert( indices.end(), t, t + 6 );
		}
	PxTriangleMeshDesc desc;
	desc.points.count = PxU32( vertices.size() );
	desc.points.stride = sizeof( PxVec3 );
	desc.points.data = vertices.data();
	desc.triangles.count = PxU32( indices.size() / 3 );
	desc.triangles.stride = 3 * sizeof( PxU32 );
	desc.triangles.data = indices.data();
	PxCookingParams params( g_physics->getTolerancesScale() );
	return PxCreateTriangleMesh( params, desc, g_physics->getPhysicsInsertionCallback() );
}

static void run( bool crowd, PxTriangleMesh* ground )
{
	PxSceneDesc sdesc( g_physics->getTolerancesScale() );
	sdesc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	sdesc.cpuDispatcher = g_dispatcher;
	sdesc.filterShader = PxDefaultSimulationFilterShader;
	PxScene* scene = g_physics->createScene( sdesc );
	PxRigidStatic* floor = g_physics->createRigidStatic( PxTransform( PxIdentity ) );
	PxRigidActorExt::createExclusiveShape( *floor, PxTriangleMeshGeometry( ground ), *g_material );
	scene->addActor( *floor );
	const double heights[4] = { 0.15, 0.3, 0.6, 2.0 };
	for ( int i = 0; i < 400; ++i )
	{
		double x = 5.0 * ( i % 20 ) - 47.5, z = 5.0 * ( i / 20 ) - 47.5;
		double top = heights[( i + i / 20 ) % 4];
		PxRigidStatic* block = g_physics->createRigidStatic( PxTransform( PxVec3( float( x ), float( ground_height( x, z ) + top - 1.5 ), float( z ) ) ) );
		PxRigidActorExt::createExclusiveShape( *block, PxBoxGeometry( 0.75f, 1.5f, 0.75f ), *g_material );
		scene->addActor( *block );
	}
	PxFilterData none;
	PxControllerFilters filters( &none );
	// The walkers' own actors are kinematic: they meet as controllers.
	filters.mFilterFlags = PxQueryFlag::eSTATIC;
	double spent = 0.0, way = 0.0, worst = 0.0;
	const int together = crowd ? WALKERS : 1;
	for ( int first = 0; first < WALKERS; first += together )
	{
		PxControllerManager* manager = PxCreateControllerManager( *scene );
		std::vector<PxController*> walkers;
		for ( int i = first; i < first + together; ++i )
		{
			double x = 2.5 * ( i % 32 ) - 40.0, z = 2.5 * ( i / 32 ) - 40.0;
			PxCapsuleControllerDesc desc;
			desc.radius = 0.3f;
			desc.height = 1.2f;
			desc.stepOffset = 0.35f;
			desc.slopeLimit = 0.7071f;
			desc.contactOffset = 0.02f;
			desc.material = g_material;
			desc.position = PxExtendedVec3( x, ground_height( x, z ) + 3.2, z );
			walkers.push_back( manager->createController( desc ) );
		}
		for ( int step = 0; step < MOVES; ++step )
		{
			double t0 = now_ns();
			for ( int k = 0; k < together; ++k )
			{
				int i = first + k;
				PxExtendedVec3 before = walkers[k]->getPosition();
				double turn = 0.7 * ( ( i * 7 + ( step / 60 ) * 13 ) % 97 );
				PxVec3 go;
				if ( fabs( before.x ) > 44.0 || fabs( before.z ) > 44.0 )
				{
					double back = 1.0 / sqrt( before.x * before.x + before.z * before.z );
					go = PxVec3( float( -0.05 * before.x * back ), -0.05f, float( -0.05 * before.z * back ) );
				}
				else
					go = PxVec3( float( 0.05 * cos( turn ) ), -0.05f, float( 0.05 * sin( turn ) ) );
				walkers[k]->move( go, 0.0001f, DT, filters );
				PxExtendedVec3 p = walkers[k]->getPosition();
				if ( step >= 60 ) way += sqrt( ( p.x - before.x ) * ( p.x - before.x ) + ( p.z - before.z ) * ( p.z - before.z ) );
				worst = fmin( worst, p.y - 0.9 - ground_height( p.x, p.z ) );
			}
			spent += now_ns() - t0;
			if ( crowd )
			{
				scene->simulate( DT );
				scene->fetchResults( true );
			}
		}
		manager->release();
	}
	printf( "physx character, crowd %s: %g us a move, %g m of 27 gone, lowest %g mm\n", crowd ? "true" : "false", spent / 1000.0 / ( WALKERS * MOVES ), way / WALKERS, 1000.0 * worst );
	scene->release();
}

int main()
{
	setvbuf( stdout, nullptr, _IONBF, 0 );
	PxFoundation* foundation = PxCreateFoundation( PX_PHYSICS_VERSION, g_allocator, g_error );
	g_physics = PxCreatePhysics( PX_PHYSICS_VERSION, *foundation, PxTolerancesScale() );
	g_dispatcher = PxDefaultCpuDispatcherCreate( 0 );
	g_material = g_physics->createMaterial( 0.6f, 0.6f, 0.0f );
	PxTriangleMesh* ground = ground_mesh();
	run( false, ground );
	run( true, ground );
	return 0;
}
