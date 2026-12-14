// bench/cone.ae's scenes on PhysX 5.13's convex core cone (CPU, single
// thread): 256 cones of height 0.4 m and base radius 0.2 m (500 kg/m^3)
// in a 16 by 16 grid on the ground, 600 steps of 1/60 s with sleep off:
// lying on their sides and spun at 6 rad/s about the line they touch
// along, so they roll round their apexes; standing on their bases; and a
// pile of four layers dropped 0.5 m apart, each cone turned as there.
// Printed as there: the time per step; rolling, the energy left at the
// end, how far a cone went round, how far its apex wandered and how much
// its base's centre bumped; standing, its base's distance from the ground;
// the pile's lowest base centre.
//
//   cone_physx [sub-steps] [pgs|tgs] [position iterations] [velocity iterations]
//
// PhysX's ground is a plane (see run()). Its cone's frame is centred at
// half height with its axis along x; each shape here is placed so the
// body's origin is the base's centre and its y axis the axis, as there.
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
static const float H = 0.4f;
static const float R = 0.2f;
// Lying on its side with its apex at the origin: its base's centre h cos
// and h sin of the half angle across and up, its axis turned 90 degrees
// plus the half angle about z.
static const float LYING_ACROSS = 0.35777087639996635f;
static const float LYING_UP = 0.17888543819998318f;
static const PxQuat LYING( 0.0f, 0.0f, 0.8506508083520399f, 0.5257311121191336f );
static PxDefaultAllocator g_allocator;
static PxDefaultErrorCallback g_error;
static PxPhysics* g_physics = nullptr;
static PxDefaultCpuDispatcher* g_dispatcher = nullptr;
static PxMaterial* g_material = nullptr;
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

// Its kinetic energy and its height's (g = 10).
static double energy( PxRigidDynamic* body )
{
	PxVec3 v = body->getLinearVelocity();
	PxTransform frame = body->getGlobalPose() * body->getCMassLocalPose();
	PxVec3 w = frame.q.rotateInv( body->getAngularVelocity() );
	PxVec3 i = body->getMassSpaceInertiaTensor();
	double m = body->getMass();
	return 0.5 * m * v.dot( v ) + 0.5 * ( i.x * w.x * w.x + i.y * w.y * w.y + i.z * w.z * w.z ) + m * 10.0 * frame.p.y;
}

static PxVec3 apex_of( PxRigidDynamic* body ) { return body->getGlobalPose().transform( PxVec3( 0.0f, H, 0.0f ) ); }

// scene 0 rolling, 1 standing, 2 the pile.
static void run( const char* name, int scene )
{
	PxSceneDesc desc( g_physics->getTolerancesScale() );
	desc.gravity = PxVec3( 0.0f, -10.0f, 0.0f );
	desc.cpuDispatcher = g_dispatcher;
	desc.filterShader = PxDefaultSimulationFilterShader;
	desc.solverType = g_tgs ? PxSolverType::eTGS : PxSolverType::ePGS;
	PxScene* scene_ = g_physics->createScene( desc );

	// A plane, not bench/cone.ae's 800 m box: PhysX's convex core contacts
	// weld points closer than 1% of a shape's bounds' widest extent, 8 m on
	// that box (as bench/ellipsoid_physx.cpp's).
	scene_->addActor( *PxCreatePlane( *g_physics, PxPlane( 0.0f, 1.0f, 0.0f, 0.0f ), *g_material ) );

	PxConvexCoreGeometry cone{ PxConvexCore::Cone( H, R ) };
	// Centred at half height, its x axis along the body's y.
	PxTransform local( PxVec3( 0.0f, 0.5f * H, 0.0f ), PxQuat( 0.0f, 0.0f, 0.7071067811865476f, 0.7071067811865476f ) );
	int layers = scene == 2 ? 4 : 1;
	std::vector<PxRigidDynamic*> bodies;
	std::vector<PxVec3> apexes;
	std::vector<double> start_energy;
	for ( int i = 0; i < SIDE * SIDE * layers; ++i )
	{
		int cell = i % ( SIDE * SIDE ), layer = i / ( SIDE * SIDE );
		PxVec3 at( ( float( cell % SIDE ) - 7.5f ) * 1.0f, 0.0f, ( float( cell / SIDE ) - 7.5f ) * 1.0f );
		PxTransform pose( at );
		if ( scene == 0 ) pose = PxTransform( at + PxVec3( LYING_ACROSS, LYING_UP, 0.0f ), LYING );
		if ( scene == 2 )
			pose = PxTransform( PxVec3( ( float( cell % SIDE ) - 7.5f ) * 0.5f, 0.5f + 0.5f * float( layer ), ( float( cell / SIDE ) - 7.5f ) * 0.5f ), turned( i ) );
		PxRigidDynamic* body = g_physics->createRigidDynamic( pose );
		PxShape* shape = PxRigidActorExt::createExclusiveShape( *body, cone, *g_material );
		shape->setLocalPose( local );
		PxRigidBodyExt::updateMassAndInertia( *body, 500.0f );
		body->setSolverIterationCounts( g_position_iterations, g_velocity_iterations );
		body->setSleepThreshold( 0.0f );
		if ( scene == 0 )
		{
			// Spun about the line it touches along (+x from the apex), its
			// centre of mass moving as rolling says.
			PxVec3 w( 6.0f, 0.0f, 0.0f );
			PxVec3 centre = ( pose * body->getCMassLocalPose() ).p;
			body->setAngularVelocity( w );
			body->setLinearVelocity( w.cross( centre - apex_of( body ) ) );
		}
		scene_->addActor( *body );
		bodies.push_back( body );
		apexes.push_back( apex_of( body ) );
		start_energy.push_back( energy( body ) );
	}

	std::vector<float> low( bodies.size(), 1.0f ), high( bodies.size(), 0.0f ), last( bodies.size(), 0.0f ), turned_by( bodies.size(), 0.0f );
	for ( size_t k = 0; k < bodies.size(); ++k )
	{
		PxVec3 p = bodies[k]->getGlobalPose().p;
		last[k] = atan2f( p.z - apexes[k].z, p.x - apexes[k].x );
	}
	double drift = 0.0;
	double sum = 0.0;
	long samples = 0;
	float worst = 0.0f;
	float dt = 1.0f / ( 60.0f * float( g_substeps ) );
	double start = now_ms();
	for ( int step = 0; step < STEPS; ++step )
	{
		for ( int s = 0; s < g_substeps; ++s )
		{
			scene_->simulate( dt );
			scene_->fetchResults( true );
		}
		if ( scene == 0 )
		{
			for ( size_t k = 0; k < bodies.size(); ++k )
			{
				PxVec3 p = bodies[k]->getGlobalPose().p;
				float angle = atan2f( p.z - apexes[k].z, p.x - apexes[k].x );
				float d = angle - last[k];
				if ( d > PxPi ) d -= 2.0f * PxPi;
				if ( d < -PxPi ) d += 2.0f * PxPi;
				turned_by[k] += d;
				last[k] = angle;
				if ( step >= STEPS / 2 )
				{
					low[k] = PxMin( low[k], p.y );
					high[k] = PxMax( high[k], p.y );
				}
			}
		}
		if ( scene == 1 && step >= STEPS / 2 )
		{
			for ( PxRigidDynamic* body : bodies )
			{
				float gap = fabsf( body->getGlobalPose().p.y );
				sum += gap;
				samples += 1;
				worst = PxMax( worst, gap );
			}
		}
	}
	double elapsed = now_ms() - start;
	if ( scene == 0 )
	{
		double left = 0.0, round = 0.0, bump = 0.0, worst_bump = 0.0;
		for ( size_t k = 0; k < bodies.size(); ++k )
		{
			left += energy( bodies[k] ) / start_energy[k];
			round += turned_by[k];
			PxVec3 a = apex_of( bodies[k] );
			drift += PxVec3( a.x - apexes[k].x, 0.0f, a.z - apexes[k].z ).magnitude();
			bump += high[k] - low[k];
			worst_bump = PxMax( worst_bump, double( high[k] - low[k] ) );
		}
		double n = double( bodies.size() );
		printf( "%s: %.4f ms per step; energy left %.1f%%, went round %.2f rad, apex wandered %.1f mm, base bumped %.3f mm (%.3f at worst)\n",
				name, elapsed / STEPS, 100.0 * left / n, round / n, 1000.0 * drift / n, 1000.0 * bump / n, 1000.0 * worst_bump );
	}
	else if ( scene == 2 )
	{
		float lowest = 1.0f;
		for ( PxRigidDynamic* body : bodies ) lowest = PxMin( lowest, body->getGlobalPose().p.y );
		printf( "%s: %.4f ms per step; the lowest base centre at %.4f m\n", name, elapsed / STEPS, lowest );
	}
	else
		printf( "%s: %.4f ms per step; the base off the ground %.3f mm on average, %.3f mm at worst\n", name, elapsed / STEPS,
				1000.0 * sum / double( samples ), 1000.0f * worst );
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
	printf( "physx cone: %s, %d sub-steps, %u/%u iterations\n", g_tgs ? "tgs" : "pgs", g_substeps, g_position_iterations, g_velocity_iterations );

	run( "cone, rolling", 0 );
	run( "cone, standing", 1 );
	run( "cone, pile of 1024", 2 );

	g_dispatcher->release();
	g_physics->release();
	foundation->release();
	return 0;
}
