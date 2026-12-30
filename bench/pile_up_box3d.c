// bench/pile_up.ae's scene on Box3D, one worker, the same numbers told.
#include "box3d/box3d.h"
#include "box3d/collision.h"

#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#define LOTS 4
#define WALL 420.0f

static float knob( const char* name, float fallback )
{
	const char* s = getenv( name );
	return s == NULL ? fallback : (float)atof( s );
}

static double ms( void )
{
	struct timespec ts;
	timespec_get( &ts, TIME_UTC );
	return ts.tv_sec * 1000.0 + ts.tv_nsec / 1.0e6;
}

static void sheet( b3BodyId ground, int nx, int nz, float x, float z, bool upright )
{
	int count = ( nx + 1 ) * ( nz + 1 );
	b3Vec3* points = malloc( count * sizeof( b3Vec3 ) );
	for ( int i = 0; i < count; ++i )
	{
		float a = ( i % ( nx + 1 ) ) * x - 0.5f * nx * x, b = ( i / ( nx + 1 ) ) * z;
		points[i] = upright ? (b3Vec3){ a, b, WALL } : (b3Vec3){ a, 0.0f, b };
	}
	int32_t* n = malloc( 24 * nx * nz );
	for ( int i = 0; i < nx * nz; ++i )
	{
		int a = i / nx * ( nx + 1 ) + i % nx;
		n[6 * i] = a;
		n[6 * i + 1] = a + nx + 1;
		n[6 * i + 2] = a + 1;
		n[6 * i + 3] = a + 1;
		n[6 * i + 4] = a + nx + 1;
		n[6 * i + 5] = a + nx + 2;
	}
	b3MeshDef d = { 0 };
	d.vertices = points;
	d.indices = n;
	d.vertexCount = count;
	d.triangleCount = 2 * nx * nz;
	b3ShapeDef s = b3DefaultShapeDef();
	b3CreateMeshShape( ground, &s, b3CreateMesh( &d, NULL, 0 ), (b3Vec3){ 1.0f, 1.0f, 1.0f } );
	free( points );
	free( n );
}

static b3Transform place( int piece, int pieces )
{
	int along = ( pieces + 24 ) / 25;
	b3Transform t = b3Transform_identity;
	t.p = (b3Vec3){ 0.4f * ( piece % 5 - 2 ), 0.18f * ( piece / 5 % 5 - 2 ), 4.5f * ( ( piece / 25 + 0.5f ) / along - 0.5f ) };
	return t;
}

typedef struct
{
	int many, at, contacts;
	double all, worst, pairs, collide, solve;
	b3Profile p;
} Tally;

static void count_in( Tally* t, double took, int step, b3WorldId world )
{
	t->many += 1;
	t->all += took;
	b3Profile p = b3World_GetProfile( world );
	t->pairs += p.pairs;
	t->collide += p.collide;
	t->solve += p.solve;
	if ( took <= t->worst ) return;
	t->worst = took;
	t->at = step;
	t->p = p;
	t->contacts = b3World_GetCounters( world ).contactCount;
}

static void tell( const char* name, Tally* t )
{
	if ( t->many == 0 ) return;
	printf( "%s: %d steps, mean %g ms (pairs %g, collide %g, solve %g), worst %g at step %d (pairs %g, collide %g, solve %g of it transforms %g, bullets %g), %d contacts\n", name, t->many,
			t->all / t->many, t->pairs / t->many, t->collide / t->many, t->solve / t->many, t->worst, t->at, t->p.pairs, t->p.collide, t->p.solve, t->p.transforms, t->p.bullets, t->contacts );
}

int main( void )
{
	int cars = (int)knob( "CARS", 36 ), pieces = (int)knob( "PARTS", 100 ), substeps = (int)knob( "SUB", 4 ), breaks = (int)knob( "BREAK", 40 );
	float speed = knob( "SPEED", 60 ), hz = knob( "HZ", 120 );
	b3WorldDef def = b3DefaultWorldDef();
	def.enableSleep = false;
	def.gravity = (b3Vec3){ 0.0f, -10.0f, 0.0f };
	b3WorldId world = b3CreateWorld( &def );
	b3BodyDef b = b3DefaultBodyDef();
	b3BodyId ground = b3CreateBody( world, &b );
	sheet( ground, 24, 240, 1.0f, 2.0f, false );
	sheet( ground, 24, 4, 1.0f, 1.0f, true );
	b3BoxHull kinds[3] = { b3MakeBoxHull( 0.19f, 0.08f, 0.4f ), b3MakeBoxHull( 0.3f, 0.01f, 0.35f ), b3MakeBoxHull( 0.003f, 0.003f, 0.2f ) };
	b3BodyId* bodies = calloc( cars, sizeof( b3BodyId ) );
	b3ShapeId* shapes = calloc( cars * pieces, sizeof( b3ShapeId ) );
	b3ShapeDef s = b3DefaultShapeDef();
	s.density = 800.0f / ( pieces * 0.019f );
	s.baseMaterial.friction = 0.4f;
	b3Vec3 one = { 1.0f, 1.0f, 1.0f };
	for ( int c = 0; c < cars; ++c )
	{
		b = b3DefaultBodyDef();
		b.type = b3_dynamicBody;
		b.position = (b3Pos){ 3.2f * ( c % 3 - 1 ) + 0.4f * ( c / 3 % 3 - 1 ), 0.46f, WALL - 40.0f - 7.0f * ( c / 3 ) - 1.3f * ( c % 3 ) };
		b.linearVelocity = (b3Vec3){ 0.0f, 0.0f, speed };
		bodies[c] = b3CreateBody( world, &b );
		for ( int k = 0; k < pieces; ++k ) shapes[c * pieces + k] = b3CreateTransformedHullShape( bodies[c], &s, &kinds[k % 3].base, place( k, pieces ), one );
	}
	const char* from_file = getenv( "LOAD" );
	if ( from_file )
	{
		double* q = malloc( cars * 13 * 8 );
		FILE* f = fopen( from_file, "rb" );
		fread( q, 8, cars * 13, f );
		fclose( f );
		for ( int c = 0; c < cars; ++c, q += 13 )
		{
			b3Body_SetTransform( bodies[c], (b3Pos){ q[0], q[1], q[2] }, (b3Quat){ { (float)q[3], (float)q[4], (float)q[5] }, (float)q[6] } );
			b3Body_SetLinearVelocity( bodies[c], (b3Vec3){ (float)q[7], (float)q[8], (float)q[9] } );
			b3Body_SetAngularVelocity( bodies[c], (b3Vec3){ (float)q[10], (float)q[11], (float)q[12] } );
		}
	}
	Tally drives = { 0 }, piles = { 0 }, parts = { 0 };
	int struck = from_file ? 0 : -1, steps = (int)( knob( "SECONDS", 4 ) * hz );
	double left = 0.0;
	for ( int step = 0; step < steps; ++step )
	{
		for ( int c = 0; struck < 0 && c < cars; ++c )
		{
			b3Body_ApplyForceToCenter( bodies[c], (b3Vec3){ 0.0f, 10.0f * b3Body_GetMass( bodies[c] ), 0.0f }, true );
			if ( b3Body_GetLinearVelocity( bodies[c] ).z < 0.9f * speed ) struck = step;
		}
		bool broke = struck >= 0 && breaks > 0 && step == struck + breaks;
		if ( broke )
		{
			left = ms();
			for ( int c = 0; c < cars; ++c )
			{
				b3WorldTransform at = b3Body_GetTransform( bodies[c] );
				b3Vec3 v = b3Body_GetLinearVelocity( bodies[c] ), w = b3Body_GetAngularVelocity( bodies[c] );
				for ( int lot = 0; lot < LOTS; ++lot )
				{
					b = b3DefaultBodyDef();
					b.type = b3_dynamicBody;
					b.position = at.p;
					b.rotation = at.q;
					b.linearVelocity = v;
					b.angularVelocity = w;
					b3BodyId loose = b3CreateBody( world, &b );
					for ( int k = lot * pieces / 10; k < ( lot + 1 ) * pieces / 10; ++k )
					{
						b3DestroyShape( shapes[c * pieces + k], false );
						b3CreateTransformedHullShape( loose, &s, &kinds[k % 3].base, place( k, pieces ), one );
					}
				}
				b3Body_ApplyMassFromShapes( bodies[c] );
			}
			left = ms() - left;
		}
		double from = ms();
		b3World_Step( world, 1.0f / hz, substeps );
		double took = ms() - from;
		count_in( struck < 0 ? &drives : broke ? &parts : &piles, took, step, world );
	}
	printf( "Box3D: %d cars of %d pieces at %g m/s, %g Hz, %d sub-steps, 1 worker\n", cars, pieces, speed, hz, substeps );
	tell( "driving", &drives );
	tell( "piling up", &piles );
	tell( "the step the parts leave", &parts );
	if ( parts.many > 0 ) printf( "making %d bodies of them took %g ms besides\n", LOTS * cars, left );
	return 0;
}
