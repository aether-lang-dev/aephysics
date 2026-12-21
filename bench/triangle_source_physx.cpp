// bench/triangle_source.ae's scenes on PhysX 5.13 (CPU, single thread):
// its voxel ground (48 by 8 by 48 cells of 0.5 m, a plateau and terraces,
// the faces between solid and empty cells) cooked as a PxTriangleMesh
// (BVH34, PhysX's own edge data), and 256 bodies (boxes 0.5 by 0.3 by
// 0.4 m, balls of 0.2 m and convex core cylinders of 0.3 m radius and
// 0.2 m width, 500 kg/m^3, friction 0.6) dropped from a 16 by 16 grid,
// 600 steps of 1/60 s with sleep off; then thrown at 4 m/s along x (and
// 1.2 along z) from a grid 0.8 m apart, 120 steps. Printed as there.
// PhysX has no counterpart of a triangle source that keeps its own
// contacts (PxCustomGeometry leaves them to the program), so its mesh of
// the same triangles is the yardstick.
//
//   triangle_source_physx [sub-steps] [pgs|tgs] [position iterations] [velocity iterations]
//
// The default is PhysX's recommended setting: TGS, one simulate() a frame,
// 4 position and 1 velocity iterations; "4 tgs 1 1" is the aephysics
// budget. PhysX is built with MSVC, aephysics with GCC: compare ratios
// with that in mind.
#include "PxPhysicsAPI.h"
#include "cooking/PxCooking.h"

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

static const int SIDE = 16;
static const int NX = 48;
static const int NY = 8;
static const int NZ = 48;
static const float CELL = 0.5f;
static const int PLATEAU = 3;
static const int PLATEAU_X = 28;
static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;
static bool g_tgs = true;
static int g_substeps = 1;
static PxU32 g_position_iterations = 4;
static PxU32 g_velocity_iterations = 1;

static int column_height( int x, int z )
{
	if ( x < PLATEAU_X ) return PLATEAU;
	return PLATEAU + 1 + ( ( x - PLATEAU_X ) / 5 ) % 3 + ( z / 16 ) % 2;
}

static bool solid( int x, int y, int z )
{
	if ( x < 0 || y < 0 || z < 0 || x >= NX || y >= NY || z >= NZ ) return false;
	return y < column_height( x, z );
}

static PxU32 lattice_id( int x, int y, int z ) { return PxU32( ( x * ( NY + 1 ) + y ) * ( NZ + 1 ) + z ); }

// The exposed faces, two triangles each, counter-clockwise about their
// outward normals, on the shared lattice points.
static PxTriangleMesh* voxel_mesh( int* triangle_count )
{
	std::vector<PxVec3> vertices( ( NX + 1 ) * ( NY + 1 ) * ( NZ + 1 ) );
	PxVec3 origin( -0.5f * CELL * NX, -CELL * PLATEAU, -0.5f * CELL * NZ );
	for ( int x = 0; x <= NX; ++x )
		for ( int y = 0; y <= NY; ++y )
			for ( int z = 0; z <= NZ; ++z )
				vertices[lattice_id( x, y, z )] = origin + CELL * PxVec3( float( x ), float( y ), float( z ) );
	std::vector<PxU32> indices;
	for ( int x = 0; x < NX; ++x )
		for ( int y = 0; y < NY; ++y )
			for ( int z = 0; z < NZ; ++z )
			{
				if ( !solid( x, y, z ) ) continue;
				for ( int d = 0; d < 6; ++d )
				{
					int n = d / 2, s = d % 2 == 0 ? 1 : -1;
					int c[3] = { x, y, z };
					int m[3] = { x, y, z };
					m[n] += s;
					if ( solid( m[0], m[1], m[2] ) ) continue;
					int a = ( n + 1 ) % 3, b = ( n + 2 ) % 3;
					int base[3] = { c[0], c[1], c[2] };
					if ( s > 0 ) base[n] += 1;
					int p00[3] = { base[0], base[1], base[2] };
					int p10[3] = { base[0], base[1], base[2] };
					p10[a] += 1;
					int p11[3] = { p10[0], p10[1], p10[2] };
					p11[b] += 1;
					int p01[3] = { base[0], base[1], base[2] };
					p01[b] += 1;
					PxU32 i00 = lattice_id( p00[0], p00[1], p00[2] ), i10 = lattice_id( p10[0], p10[1], p10[2] );
					PxU32 i11 = lattice_id( p11[0], p11[1], p11[2] ), i01 = lattice_id( p01[0], p01[1], p01[2] );
					if ( s > 0 )
					{
						PxU32 t[6] = { i00, i10, i11, i00, i11, i01 };
						indices.insert( indices.end(), t, t + 6 );
					}
					else
					{
						PxU32 t[6] = { i00, i11, i10, i00, i01, i11 };
						indices.insert( indices.end(), t, t + 6 );
					}
				}
			}
	*triangle_count = int( indices.size() / 3 );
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

static void run( const char* name, PxTriangleMesh* ground_mesh, float speed, int steps )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = PxDefaultSimulationFilterShader;
	desc.solverType = g_tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	PxScene* scene = g_physics->createScene( desc );

	PxRigidStatic* ground = g_physics->createRigidStatic( PxTransform( PxIdentity ) );
	PxRigidActorExt::createExclusiveShape( *ground, PxTriangleMeshGeometry( ground_mesh ), *g_material );
	scene->addActor( *ground );

	PxConvexCoreGeometry wheel( PxConvexCore::Cylinder( 0.2f, 0.3f ) );
	std::vector<PxRigidDynamic*> bodies;
	for ( int i = 0; i < SIDE * SIDE; ++i )
	{
		float spacing = speed > 0.0f ? 0.8f : 1.4f;
		PxVec3 p( -10.5f + spacing * float( i % SIDE ), 2.5f, -10.5f + spacing * float( i / SIDE ) );
		PxQuat q( 0.03f * float( i % 7 ), 0.1f * float( i % 5 ), 0.02f, 1.0f );
		q.normalize();
		PxRigidDynamic* body = g_physics->createRigidDynamic( PxTransform( p, q ) );
		if ( i % 3 == 0 ) PxRigidActorExt::createExclusiveShape( *body, PxBoxGeometry( 0.25f, 0.15f, 0.2f ), *g_material );
		else if ( i % 3 == 1 ) PxRigidActorExt::createExclusiveShape( *body, PxSphereGeometry( 0.2f ), *g_material );
		else
		{
			// PhysX's cylinder core lies along x; aephysics' wheel along z.
			PxShape* shape = PxRigidActorExt::createExclusiveShape( *body, wheel, *g_material );
			shape->setLocalPose( PxTransform( PxQuat( PxPiDivTwo, PxVec3( 0.0f, 1.0f, 0.0f ) ) ) );
		}
		PxRigidBodyExt::updateMassAndInertia( *body, 500.0f );
		body->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
		body->setSleepThreshold( 0.0f );
		body->setLinearVelocity( PxVec3( speed, 0.0f, 0.3f * speed ) );
		scene->addActor( *body );
		bodies.push_back( body );
	}

	double height = 0.0;
	float dt = 1.0f / ( 60.0f * float( g_substeps ) );
	double start = now_ms();
	for ( int step = 0; step < steps; ++step )
	{
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene->simulate( dt );
			scene->fetchResults( true );
		}
		if ( step >= steps - 60 )
			for ( PxRigidDynamic* body : bodies ) height += body->getGlobalPose().p.y;
	}
	double elapsed = now_ms() - start;
	printf( "%s: %.4f ms per step; mean height %.5f m\n", name, elapsed / steps, height / ( 60.0 * bodies.size() ) );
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
	int triangles = 0;
	PxTriangleMesh* ground = voxel_mesh( &triangles );
	printf( "physx voxel ground: %d triangles; %s, %d sub-steps, %u/%u iterations\n", triangles, g_tgs ? "tgs" : "pgs", g_substeps,
			g_position_iterations, g_velocity_iterations );
	for ( int round = 0; round < 3; ++round )
	{
		run( "dropped, mesh", ground, 0.0f, 600 );
		run( "thrown, mesh", ground, 4.0f, 120 );
	}
	ground->release();
	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
