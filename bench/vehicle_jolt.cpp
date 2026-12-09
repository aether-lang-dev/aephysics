// bench/vehicle.ae's cars on Jolt, single thread: N cars driving circles
// on a flat ground, 600 steps of 1/60. Jolt's VehicleConstraint with a
// WheeledVehicleController (rays, its default tyre friction curves), on
// the same chassis (505 kg, the same centre of mass and inertia), wheels,
// springs (3 Hz, damping ratio 0.3), engine curve, gears, shift time,
// brakes (no handbrake) and an open differential. Jolt's recommended
// setting is one collision step a 60 Hz step, and that is the like for
// like figure: a Jolt collision step is a whole step (the wheels cast
// again, the solver's iterations again), where ours casts once a step and
// sub-steps its solve. It is also run at four, for reference.
//
//   vehicle_jolt [collision steps]
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>

#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace JPH;

namespace Layers
{
static constexpr ObjectLayer NON_MOVING = 0;
static constexpr ObjectLayer MOVING = 1;
} // namespace Layers

class ObjectLayerPairFilterImpl : public ObjectLayerPairFilter
{
public:
	bool ShouldCollide( ObjectLayer a, ObjectLayer b ) const override { return a == Layers::MOVING || b == Layers::MOVING; }
};

namespace BroadPhaseLayers
{
static constexpr BroadPhaseLayer NON_MOVING( 0 );
static constexpr BroadPhaseLayer MOVING( 1 );
} // namespace BroadPhaseLayers

class BPLayerInterfaceImpl final : public BroadPhaseLayerInterface
{
public:
	uint GetNumBroadPhaseLayers() const override { return 2; }
	BroadPhaseLayer GetBroadPhaseLayer( ObjectLayer layer ) const override
	{
		return layer == Layers::NON_MOVING ? BroadPhaseLayers::NON_MOVING : BroadPhaseLayers::MOVING;
	}
#if defined( JPH_EXTERNAL_PROFILE ) || defined( JPH_PROFILE_ENABLED )
	const char* GetBroadPhaseLayerName( BroadPhaseLayer ) const override { return "layer"; }
#endif
};

class ObjectVsBroadPhaseLayerFilterImpl : public ObjectVsBroadPhaseLayerFilter
{
public:
	bool ShouldCollide( ObjectLayer a, BroadPhaseLayer b ) const override { return a == Layers::MOVING || b == BroadPhaseLayers::MOVING; }
};

static double now_ms()
{
	using namespace std::chrono;
	return duration<double, std::milli>( steady_clock::now().time_since_epoch() ).count();
}

static const int STEPS = 600;
static const float RADIUS = 0.33f;

static WheelSettingsWV* wheel( float x, float z, bool front )
{
	WheelSettingsWV* w = new WheelSettingsWV;
	w->mPosition = Vec3( x, RADIUS + 0.05f, z );
	w->mSuspensionDirection = Vec3( 0, -1, 0 );
	w->mRadius = RADIUS;
	w->mWidth = 0.3f;
	w->mSuspensionMinLength = 0.0f;
	w->mSuspensionMaxLength = 0.07f;
	w->mSuspensionSpring.mFrequency = 3.0f;
	w->mSuspensionSpring.mDamping = 0.3f;
	w->mMaxSteerAngle = front ? 0.3f : 0.0f;
	w->mMaxBrakeTorque = front ? 2500.0f : 1500.0f;
	w->mMaxHandBrakeTorque = 0.0f;
	w->mInertia = 0.7f * ( front ? 17.0f : 22.0f ) * RADIUS * RADIUS;
	return w;
}

static void run( int count, int collisionSteps )
{
	TempAllocatorImpl temp_allocator( 256 * 1024 * 1024 );
	JobSystemSingleThreaded job_system( cMaxPhysicsJobs );
	BPLayerInterfaceImpl bp_layers;
	ObjectVsBroadPhaseLayerFilterImpl object_vs_bp;
	ObjectLayerPairFilterImpl object_vs_object;
	PhysicsSystem system;
	system.Init( 1024, 0, 4096, 4096, bp_layers, object_vs_bp, object_vs_object );
	system.SetGravity( Vec3( 0, -9.81f, 0 ) );
	BodyInterface& bodies = system.GetBodyInterface();
	BodyCreationSettings g( new BoxShape( Vec3( 2000.0f, 1.0f, 2000.0f ) ), RVec3( 0, -1, 0 ), Quat::sIdentity(), EMotionType::Static, Layers::NON_MOVING );
	bodies.CreateAndAddBody( g, EActivation::DontActivate );

	// The chassis box at (0, 0.55, -1.5), its centre of mass moved to (0, 0.34, -1.815).
	RefConst<Shape> box = RotatedTranslatedShapeSettings( Vec3( 0, 0.55f, -1.5f ), Quat::sIdentity(), new BoxShape( Vec3( 0.4f, 0.15f, 1.6f ) ) ).Create().Get();
	RefConst<Shape> chassis = OffsetCenterOfMassShapeSettings( Vec3( 0, 0.34f - 0.55f, -1.815f + 1.5f ), box ).Create().Get();
	int side = 1;
	while ( side * side < count ) ++side;
	std::vector<BodyID> cars;
	std::vector<Ref<VehicleConstraint>> constraints;
	for ( int i = 0; i < count; ++i )
	{
		RVec3 start( 60.0f * ( i % side ), 0.0f, 60.0f * ( i / side ) );
		BodyCreationSettings s( chassis, start, Quat::sIdentity(), EMotionType::Dynamic, Layers::MOVING );
		s.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
		s.mMassPropertiesOverride.mMass = 505.0f;
		s.mMassPropertiesOverride.mInertia = Mat44::sScale( Vec3( 678.9f, 764.8f, 116.5f ) );
		s.mAllowSleeping = true; // as ours; a car with throttle on keeps itself awake in both
		Body* body = bodies.CreateBody( s );
		bodies.AddBody( body->GetID(), EActivation::Activate );
		cars.push_back( body->GetID() );

		VehicleConstraintSettings vehicle;
		vehicle.mWheels = { wheel( 0.9f, 0.0f, true ), wheel( -0.9f, 0.0f, true ), wheel( 0.835f, -2.97f, false ), wheel( -0.835f, -2.97f, false ) };
		WheeledVehicleControllerSettings* controller = new WheeledVehicleControllerSettings;
		controller->mEngine.mMaxTorque = 390.0f;
		controller->mEngine.mMinRPM = 4000.0f;
		controller->mEngine.mMaxRPM = 13500.0f;
		controller->mEngine.mInertia = 0.06f;
		controller->mEngine.mNormalizedTorque.Clear();
		controller->mEngine.mNormalizedTorque.AddPoint( 0.0f, 250.0f / 390.0f ); // ours holds the first point's torque below it
		controller->mEngine.mNormalizedTorque.AddPoint( 4000.0f / 13500.0f, 250.0f / 390.0f );
		controller->mEngine.mNormalizedTorque.AddPoint( 7000.0f / 13500.0f, 330.0f / 390.0f );
		controller->mEngine.mNormalizedTorque.AddPoint( 10500.0f / 13500.0f, 1.0f );
		controller->mEngine.mNormalizedTorque.AddPoint( 12500.0f / 13500.0f, 370.0f / 390.0f );
		controller->mEngine.mNormalizedTorque.AddPoint( 1.0f, 340.0f / 390.0f );
		controller->mTransmission.mGearRatios = { 2.9f, 2.1f, 1.7f, 1.4f, 1.2f, 1.05f };
		controller->mTransmission.mShiftUpRPM = 12500.0f;
		controller->mTransmission.mShiftDownRPM = 7000.0f;
		// Ours: the clutch out for shift_time (0.1 s), then back in by the
		// engine's speed, and no wait before the next shift.
		controller->mTransmission.mSwitchTime = 0.1f;
		controller->mTransmission.mClutchReleaseTime = 0.0f;
		controller->mTransmission.mSwitchLatency = 0.0f;
		controller->mDifferentials.resize( 1 );
		controller->mDifferentials[0].mLeftWheel = 2;
		controller->mDifferentials[0].mRightWheel = 3;
		controller->mDifferentials[0].mDifferentialRatio = 3.8f;
		controller->mDifferentials[0].mLimitedSlipRatio = FLT_MAX; // open, as ours (Jolt's default is 1.4)
		vehicle.mController = controller;
		Ref<VehicleConstraint> c = new VehicleConstraint( *body, vehicle );
		c->SetVehicleCollisionTester( new VehicleCollisionTesterRay( Layers::MOVING ) );
		system.AddConstraint( c );
		system.AddStepListener( c );
		static_cast<WheeledVehicleController*>( c->GetController() )->SetDriverInput( 0.3f, 0.3f, 0.0f, 0.0f );
		constraints.push_back( c );
	}
	system.OptimizeBroadPhase();

	float dt = 1.0f / 60.0f;
	system.Update( dt, collisionSteps, &temp_allocator, &job_system );
	double start = now_ms();
	for ( int s = 1; s < STEPS; ++s ) system.Update( dt, collisionSteps, &temp_allocator, &job_system );
	double ms = now_ms() - start;
	double moved = 0.0;
	for ( int i = 0; i < count; ++i )
	{
		RVec3 p = bodies.GetPosition( cars[i] );
		double dx = p.GetX() - 60.0 * ( i % side ), dz = p.GetZ() - 60.0 * ( i / side );
		moved += std::sqrt( dx * dx + dz * dz );
	}
	double per = ms / ( STEPS - 1 );
	printf( "jolt %d cars, %d collision steps: %d steps in %.1f ms, %.4f ms/step, %.2f us per car-step, moved %.1f m\n", count, collisionSteps, STEPS, ms, per,
			per * 1000.0 / count, moved );
	for ( auto& c : constraints )
	{
		system.RemoveStepListener( c );
		system.RemoveConstraint( c );
	}
}

int main( int argc, char** argv )
{
	int collisionSteps = argc > 1 ? atoi( argv[1] ) : 1;
	RegisterDefaultAllocator();
	Factory::sInstance = new Factory();
	RegisterTypes();
	run( 1, collisionSteps );
	run( 16, collisionSteps );
	run( 64, collisionSteps );
	UnregisterTypes();
	delete Factory::sInstance;
	Factory::sInstance = nullptr;
	return 0;
}
