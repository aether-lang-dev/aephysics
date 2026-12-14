// bench/impact.ae's scene on Box3D: a box thrown at a 2 cm wall, no gravity,
// no restitution, 40 steps of 1/60 s; where it ends (#343).
#include "box3d/box3d.h"
#include "box3d/collision.h"
#include "box3d/math_functions.h"
#include <stdio.h>

static void throw_at( float speed, int subSteps, bool continuous )
{
	b3WorldDef wd = b3DefaultWorldDef();
	wd.gravity = (b3Vec3){ 0.0f, 0.0f, 0.0f };
	wd.enableContinuous = continuous;
	b3WorldId world = b3CreateWorld( &wd );
	b3BodyDef bd = b3DefaultBodyDef();
	b3BodyId wall = b3CreateBody( world, &bd );
	b3BoxHull wallHull = b3MakeOffsetBoxHull( 0.01f, 2.0f, 2.0f, (b3Vec3){ 3.01f, 0.0f, 0.0f } );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3CreateHullShape( wall, &sd, &wallHull.base );
	bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.linearVelocity = (b3Vec3){ speed, 0.0f, 0.0f };
	b3BodyId body = b3CreateBody( world, &bd );
	b3BoxHull cube = b3MakeBoxHull( 0.1f, 0.3f, 0.3f );
	sd = b3DefaultShapeDef();
	sd.density = 500.0f;
	b3CreateHullShape( body, &sd, &cube.base );
	for ( int k = 0; k < 40; ++k )
		b3World_Step( world, 1.0f / 60.0f, subSteps );
	b3Pos p = b3Body_GetPosition( body );
	b3Vec3 v = b3Body_GetLinearVelocity( body );
	printf( "speed %g sub-steps %d continuous %d: x %g vx %g\n", speed, subSteps, continuous, (double)p.x, (double)v.x );
	b3DestroyWorld( world );
}

int main( void )
{
	const float speeds[] = { 10.0f, 30.0f, 60.0f, 120.0f, 240.0f };
	for ( int s = 0; s < 2; ++s )
		for ( int i = 0; i < 5; ++i )
			throw_at( speeds[i], 4 - 3 * s, true );
	return 0;
}
