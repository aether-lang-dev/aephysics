// bench/penetration.ae's poses on PhysX 5.13's
// PxGeometryQuery::computePenetration (CPU, single thread): each pose's
// direction and depth, and the time of a query, the best of 5 runs of
// 100000. The cube and the slab are PxBoxGeometry, the meshes cooked
// PxTriangleMeshGeometry (BVH34). Printed as there.
#include "PxPhysicsAPI.h"
#include "cooking/PxCooking.h"

#include <chrono>
#include <cstdio>

using namespace physx;

static double now_ns()
{
	using namespace std::chrono;
	return duration<double, std::nano>( steady_clock::now().time_since_epoch() ).count();
}

static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;

static void measure( const char* name, const PxGeometry& a, const PxTransform& pose_a, const PxGeometry& b, const PxTransform& pose_b )
{
	PxVec3 direction( 0.0f );
	PxF32 depth = 0.0f;
	bool overlap = PxGeometryQuery::computePenetration( direction, depth, a, pose_a, b, pose_b );
	double best = 1e30;
	for ( int run = 0; run < 5; ++run )
	{
		double start = now_ns();
		for ( int i = 0; i < 100000; ++i ) PxGeometryQuery::computePenetration( direction, depth, a, pose_a, b, pose_b );
		double per = ( now_ns() - start ) / 100000.0;
		best = per < best ? per : best;
	}
	printf( "%s: %s depth %g, direction (%g, %g, %g), %.1f ns\n", name, overlap ? "" : "(no overlap)", depth, direction.x, direction.y, direction.z, best );
}

static PxTriangleMesh* cook( PxPhysics* physics, const PxVec3* vertices, int vertex_count, const PxU32* indices, int triangle_count )
{
	PxTriangleMeshDesc desc;
	desc.points.count = vertex_count;
	desc.points.stride = sizeof( PxVec3 );
	desc.points.data = vertices;
	desc.triangles.count = triangle_count;
	desc.triangles.stride = 3 * sizeof( PxU32 );
	desc.triangles.data = indices;
	PxCookingParams params( physics->getTolerancesScale() );
	return PxCreateTriangleMesh( params, desc, physics->getPhysicsInsertionCallback() );
}

int main()
{
	setvbuf( stdout, nullptr, _IONBF, 0 );
	PxFoundation* foundation = PxCreateFoundation( PX_PHYSICS_VERSION, g_allocator, g_error );
	PxPhysics* physics = PxCreatePhysics( PX_PHYSICS_VERSION, *foundation, PxTolerancesScale() );
	printf( "physx computePenetration\n" );

	PxBoxGeometry cube( 0.5f, 0.5f, 0.5f );
	PxBoxGeometry slab( 5.0f, 0.5f, 5.0f );
	PxTransform slab_pose( PxVec3( 0.0f, -0.5f, 0.0f ) );
	measure( "cube 0.1 into a slab", cube, PxTransform( PxVec3( 0.0f, 0.4f, 0.0f ) ), slab, slab_pose );
	PxQuat turned( 0.0f, 0.0f, 0.3826834323650898f, 0.9238795325112867f );
	measure( "cube on its edge 0.05 into a slab", cube, PxTransform( PxVec3( 2.0f, 0.7071067811865476f - 0.05f, 0.0f ), turned ), slab, slab_pose );
	measure( "ball 0.3 into a cube's face", PxSphereGeometry( 0.5f ), PxTransform( PxVec3( 20.7f, 0.0f, 0.0f ) ), cube, PxTransform( PxVec3( 20.0f, 0.0f, 0.0f ) ) );
	measure( "capsule lying 0.2 into a slab", PxCapsuleGeometry( 0.3f, 0.5f ), PxTransform( PxVec3( -2.0f, 0.1f, 0.0f ) ), slab, slab_pose );

	// The grid: 10 by 10 cells of 1 m, centred, two triangles a cell.
	PxVec3 grid_vertices[121];
	PxU32 grid_indices[600];
	for ( int z = 0; z <= 10; ++z )
		for ( int x = 0; x <= 10; ++x ) grid_vertices[z * 11 + x] = PxVec3( float( x ) - 5.0f, 0.0f, float( z ) - 5.0f );
	int k = 0;
	for ( int z = 0; z < 10; ++z )
		for ( int x = 0; x < 10; ++x )
		{
			PxU32 v = PxU32( z * 11 + x );
			grid_indices[k++] = v; grid_indices[k++] = v + 11; grid_indices[k++] = v + 1;
			grid_indices[k++] = v + 1; grid_indices[k++] = v + 11; grid_indices[k++] = v + 12;
		}
	PxTriangleMesh* grid = cook( physics, grid_vertices, 121, grid_indices, 200 );
	measure( "cube 0.1 into a mesh floor", cube, PxTransform( PxVec3( 100.3f, 0.4f, 0.2f ) ), PxTriangleMeshGeometry( grid ), PxTransform( PxVec3( 100.0f, 0.0f, 0.0f ) ) );

	PxVec3 crease_vertices[6] = { PxVec3( -5, 5, -5 ), PxVec3( 0, 0, -5 ), PxVec3( 5, 5, -5 ), PxVec3( -5, 5, 5 ), PxVec3( 0, 0, 5 ), PxVec3( 5, 5, 5 ) };
	PxU32 crease_indices[12] = { 0, 3, 4, 0, 4, 1, 1, 4, 5, 1, 5, 2 };
	PxTriangleMesh* crease = cook( physics, crease_vertices, 6, crease_indices, 4 );
	measure( "ball 0.3 down into a 90 degree crease", PxSphereGeometry( 0.5f ), PxTransform( PxVec3( 300.0f, 0.7071067811865476f - 0.3f, 0.0f ) ),
			 PxTriangleMeshGeometry( crease ), PxTransform( PxVec3( 300.0f, 0.0f, 0.0f ) ) );

	grid->release();
	crease->release();
	physics->release();
	foundation->release();
	return 0;
}
