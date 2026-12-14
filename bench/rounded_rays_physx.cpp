// bench/rounded_rays.ae's rays on PhysX 5.13 (CPU): PxGeometryQuery::raycast
// against its convex cores with a margin (the rounded cylinder, cone and
// box, which it casts by GJK, PxGjkQuery::raycast) and with none (the
// sharp ones), and its PxBoxGeometry (the sharp box in closed form), the
// same 100,000 rays at each from the same generator. Printed as there:
// the time per ray, how many hit, and the sum of the hits' fractions.
//
//   rounded_rays_physx
//
// The cores take full lengths: the cylinder's height and radius less the
// rounding, the cone's moved in by it on every side (aephysics's
// cone_inset), the box's extents less it, each the margin around. PhysX
// is built with MSVC, aephysics with GCC: compare ratios with that in
// mind.
#include "PxPhysicsAPI.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

using namespace physx;

static const int RAYS = 100000;
static const double PUCK_R = 0.3, PUCK_H = 0.1, PUCK_M = 0.05;
static const double CONE_H = 0.4, CONE_R = 0.2, CONE_M = 0.03;
static const double BOX_M = 0.04;
static const double PI = 3.14159265358979323846;

static int64_t g_seed = 12345;

static double next_random()
{
	g_seed = ( g_seed * 1103515245 + 12345 ) & 0x7fffffff;
	return (double)g_seed / 2147483648.0;
}

static double now_ns()
{
	using namespace std::chrono;
	return duration<double, std::nano>( steady_clock::now().time_since_epoch() ).count();
}

static void run( const char* name, const PxGeometry& geom, const PxTransform& pose, double ex, double ey, double ez )
{
	g_seed = 12345;
	std::vector<PxVec3> origins( RAYS ), dirs( RAYS );
	std::vector<float> lengths( RAYS );
	for ( int i = 0; i < RAYS; ++i )
	{
		double u = 2.0 * next_random() - 1.0;
		double angle = 2.0 * PI * next_random();
		double s = std::sqrt( 1.0 - u * u );
		double ox = s * std::cos( angle ), oy = u, oz = s * std::sin( angle );
		double tx = 0.7 * ex * ( 2.0 * next_random() - 1.0 );
		double ty = 0.7 * ey * ( 2.0 * next_random() - 1.0 );
		double tz = 0.7 * ez * ( 2.0 * next_random() - 1.0 );
		double dx = 2.0 * ( tx - ox ), dy = 2.0 * ( ty - oy ), dz = 2.0 * ( tz - oz );
		double length = std::sqrt( dx * dx + dy * dy + dz * dz );
		origins[i] = PxVec3( (float)ox, (float)oy, (float)oz );
		dirs[i] = PxVec3( (float)( dx / length ), (float)( dy / length ), (float)( dz / length ) );
		lengths[i] = (float)length;
	}
	int hits = 0;
	double sum = 0.0;
	double start = now_ns();
	for ( int i = 0; i < RAYS; ++i )
	{
		PxGeomRaycastHit hit;
		if ( PxGeometryQuery::raycast( origins[i], dirs[i], geom, pose, lengths[i], PxHitFlag::eDEFAULT, 1, &hit ) )
		{
			++hits;
			sum += hit.distance / lengths[i];
		}
	}
	double elapsed = ( now_ns() - start ) / RAYS;
	std::printf( "%s: %g ns a ray, %d hits, fractions summed %g\n", name, elapsed, hits, sum );
}

int main()
{
	static PxDefaultAllocator allocator;
	static PxDefaultErrorCallback error;
	PxFoundation* foundation = PxCreateFoundation( PX_PHYSICS_VERSION, allocator, error );
	PxTransform identity( PxIdentity );

	PxConvexCoreGeometry round_cylinder{ PxConvexCore::Cylinder( (float)( 2.0 * ( PUCK_H - PUCK_M ) ), (float)( PUCK_R - PUCK_M ) ), (float)PUCK_M };
	PxConvexCoreGeometry sharp_cylinder{ PxConvexCore::Cylinder( (float)( 2.0 * PUCK_H ), (float)PUCK_R ) };
	run( "rounded cylinder", round_cylinder, identity, PUCK_H, PUCK_R, PUCK_R );
	run( "sharp cylinder", sharp_cylinder, identity, PUCK_H, PUCK_R, PUCK_R );

	// aephysics's cone_inset: the base up by m, the apex down by m over
	// the half angle's sine, the radius in proportion, centred where the
	// moved-in cone's middle is.
	double sine = CONE_R / std::sqrt( CONE_H * CONE_H + CONE_R * CONE_R );
	double inner = CONE_H - CONE_M - CONE_M / sine;
	double inner_r = CONE_R * inner / CONE_H;
	double offset = -0.5 * CONE_H + CONE_M + 0.5 * inner;
	PxConvexCoreGeometry round_cone{ PxConvexCore::Cone( (float)inner, (float)inner_r ), (float)CONE_M };
	PxConvexCoreGeometry sharp_cone{ PxConvexCore::Cone( (float)CONE_H, (float)CONE_R ) };
	run( "rounded cone", round_cone, PxTransform( PxVec3( (float)offset, 0.0f, 0.0f ) ), 0.5 * CONE_H, CONE_R, CONE_R );
	run( "sharp cone", sharp_cone, identity, 0.5 * CONE_H, CONE_R, CONE_R );

	PxConvexCoreGeometry round_box{ PxConvexCore::Box( (float)( 2.0 * ( 0.3 - BOX_M ) ), (float)( 2.0 * ( 0.2 - BOX_M ) ), (float)( 2.0 * ( 0.15 - BOX_M ) ) ), (float)BOX_M };
	PxConvexCoreGeometry core_box{ PxConvexCore::Box( 0.6f, 0.4f, 0.3f ) };
	PxBoxGeometry sharp_box( 0.3f, 0.2f, 0.15f );
	run( "rounded box", round_box, identity, 0.3, 0.2, 0.15 );
	run( "sharp box (core)", core_box, identity, 0.3, 0.2, 0.15 );
	run( "sharp box (PxBoxGeometry)", sharp_box, identity, 0.3, 0.2, 0.15 );

	foundation->release();
	return 0;
}
