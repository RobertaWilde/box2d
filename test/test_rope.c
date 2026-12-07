#include "test_macros.h"

#include "box2d/box2d.h"
#include "box2d/math_functions.h"
#include "box2d/rope.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>

static bool RopeNear( float actual, float expected, float tolerance )
{
	return fabsf( actual - expected ) <= tolerance;
}

static float RopeEndpointDistance( const b2RopeEndpoint* first, const b2RopeEndpoint* second )
{
	return b2Distance( first->position, second->position );
}

static int RopeCoincidentEndpoints( void )
{
	b2RopeTable table;
	ENSURE( b2RopeTable_Init( &table, 4 ) );

	int rowIndex = b2RopeTable_Add( &table, 7, 0, 1, 1.0f );
	ENSURE( rowIndex == 0 );

	b2RopeEndpoint endpoints[2] = {
		{ { 2.0f, 3.0f }, { 0.0f, 0.0f }, 1.0f },
		{ { 2.0f, 3.0f }, { 0.0f, 0.0f }, 1.0f },
	};

	int iterations = b2RopeTable_Solve( &table, endpoints, 2, B2_ROPE_DEFAULT_ITERATIONS );
	ENSURE( iterations == 8 );

	const b2RopeRecord* rope = b2RopeTable_GetRecord( &table, 0 );
	ENSURE( rope != NULL );
	ENSURE( RopeNear( rope->currentLength, 0.0f, 1.0e-6f ) );
	ENSURE( RopeNear( rope->correction, 0.0f, 1.0e-6f ) );
	ENSURE( rope->overLength == false );
	ENSURE( table.stats.overLengthCount == 0 );
	ENSURE( RopeNear( endpoints[0].position.x, 2.0f, 1.0e-6f ) );
	ENSURE( RopeNear( endpoints[0].position.y, 3.0f, 1.0e-6f ) );
	ENSURE( b2IsValidVec2( endpoints[0].velocity ) );
	ENSURE( b2IsValidVec2( endpoints[1].velocity ) );

	b2RopeTable_Destroy( &table );
	return 0;
}

static int RopeZeroMaximumLength( void )
{
	b2RopeTable table;
	ENSURE( b2RopeTable_Init( &table, 1 ) );
	ENSURE( b2RopeTable_Add( &table, 1, 0, 1, 0.0f ) == 0 );

	b2RopeEndpoint endpoints[2] = {
		{ { 0.0f, 0.0f }, { 0.0f, 0.0f }, 1.0f },
		{ { 3.0f, 4.0f }, { 0.0f, 0.0f }, 1.0f },
	};

	ENSURE( b2RopeTable_Solve( &table, endpoints, 2, B2_ROPE_DEFAULT_ITERATIONS ) == 8 );

	ENSURE( RopeEndpointDistance( endpoints + 0, endpoints + 1 ) < 1.0e-5f );
	ENSURE( RopeNear( endpoints[0].position.x, 1.5f, 1.0e-5f ) );
	ENSURE( RopeNear( endpoints[0].position.y, 2.0f, 1.0e-5f ) );
	ENSURE( RopeNear( endpoints[1].position.x, 1.5f, 1.0e-5f ) );
	ENSURE( RopeNear( endpoints[1].position.y, 2.0f, 1.0e-5f ) );

	const b2RopeRecord* rope = b2RopeTable_GetRecord( &table, 0 );
	ENSURE( rope != NULL );
	ENSURE( RopeNear( rope->currentLength, 0.0f, 1.0e-5f ) );
	ENSURE( RopeNear( table.stats.totalCorrection, 5.0f, 1.0e-4f ) );
	ENSURE( table.stats.peakStretch >= 5.0f );

	b2RopeTable_Destroy( &table );

	b2RopeTable oneIterationTable;
	ENSURE( b2RopeTable_Init( &oneIterationTable, 1 ) );
	ENSURE( b2RopeTable_Add( &oneIterationTable, 1, 0, 1, 0.0f ) == 0 );

	b2RopeEndpoint oneIterationEndpoints[2] = {
		{ { 0.0f, 0.0f }, { 0.0f, 0.0f }, 1.0f },
		{ { 3.0f, 4.0f }, { 0.0f, 0.0f }, 1.0f },
	};

	ENSURE( b2RopeTable_Solve( &oneIterationTable, oneIterationEndpoints, 2, 1 ) == 1 );
	const b2RopeRecord* oneIterationRope = b2RopeTable_GetRecord( &oneIterationTable, 0 );
	ENSURE( oneIterationRope != NULL );
	ENSURE( RopeNear( oneIterationRope->correction, 5.0f, 1.0e-5f ) );
	ENSURE( RopeNear( oneIterationRope->currentLength, 0.0f, 1.0e-5f ) );
	ENSURE( oneIterationTable.stats.correctedCount == 1 );

	b2RopeTable_Destroy( &oneIterationTable );
	return 0;
}

static int RopeOppositeVelocities( void )
{
	b2RopeTable onePassTable;
	ENSURE( b2RopeTable_Init( &onePassTable, 1 ) );
	ENSURE( b2RopeTable_Add( &onePassTable, 1, 0, 1, 1.0f ) == 0 );

	b2RopeEndpoint outwardEndpoints[2] = {
		{ { -2.0f, 0.0f }, { -10.0f, 0.0f }, 1.0f },
		{ { 2.0f, 0.0f }, { 10.0f, 0.0f }, 1.0f },
	};

	ENSURE( b2RopeTable_Solve( &onePassTable, outwardEndpoints, 2, 1 ) == 1 );
	const b2RopeRecord* onePassRope = b2RopeTable_GetRecord( &onePassTable, 0 );
	ENSURE( onePassRope != NULL );
	ENSURE( onePassRope->velocityProjected == true );
	ENSURE( onePassTable.stats.projectedCount == 1 );
	ENSURE( RopeNear( outwardEndpoints[0].velocity.x, 0.0f, 1.0e-4f ) );
	ENSURE( RopeNear( outwardEndpoints[1].velocity.x, 0.0f, 1.0e-4f ) );
	ENSURE( RopeNear( RopeEndpointDistance( outwardEndpoints + 0, outwardEndpoints + 1 ), 1.0f,
					  1.0e-4f ) );
	b2RopeTable_Destroy( &onePassTable );

	b2RopeTable eightPassTable;
	ENSURE( b2RopeTable_Init( &eightPassTable, 1 ) );
	ENSURE( b2RopeTable_Add( &eightPassTable, 1, 0, 1, 1.0f ) == 0 );

	b2RopeEndpoint flyingEndpoints[2] = {
		{ { -2.0f, 0.0f }, { -25.0f, 0.0f }, 1.0f },
		{ { 2.0f, 0.0f }, { 25.0f, 0.0f }, 1.0f },
	};

	ENSURE( b2RopeTable_Solve( &eightPassTable, flyingEndpoints, 2, 8 ) == 8 );
	ENSURE( RopeNear( RopeEndpointDistance( flyingEndpoints + 0, flyingEndpoints + 1 ), 1.0f,
					  1.0e-4f ) );
	float relativeRadialSpeed = flyingEndpoints[1].velocity.x - flyingEndpoints[0].velocity.x;
	ENSURE( RopeNear( relativeRadialSpeed, 0.0f, 1.0e-3f ) );
	ENSURE( b2IsValidVec2( flyingEndpoints[0].velocity ) );
	ENSURE( b2IsValidVec2( flyingEndpoints[1].velocity ) );
	ENSURE( fabsf( flyingEndpoints[0].velocity.x ) < 1.0e-3f );
	ENSURE( fabsf( flyingEndpoints[1].velocity.x ) < 1.0e-3f );
	b2RopeTable_Destroy( &eightPassTable );

	b2RopeTable approachingTable;
	ENSURE( b2RopeTable_Init( &approachingTable, 1 ) );
	ENSURE( b2RopeTable_Add( &approachingTable, 1, 0, 1, 2.0f ) == 0 );

	b2RopeEndpoint approachingEndpoints[2] = {
		{ { -1.0f, 0.0f }, { 10.0f, 0.0f }, 1.0f },
		{ { 1.0f, 0.0f }, { -10.0f, 0.0f }, 1.0f },
	};

	ENSURE( b2RopeTable_Solve( &approachingTable, approachingEndpoints, 2, 8 ) == 8 );
	ENSURE( RopeNear( approachingEndpoints[0].velocity.x, 10.0f, 1.0e-5f ) );
	ENSURE( RopeNear( approachingEndpoints[1].velocity.x, -10.0f, 1.0e-5f ) );
	ENSURE( RopeEndpointDistance( approachingEndpoints + 0, approachingEndpoints + 1 ) < 2.0f + 1.0e-5f );
	b2RopeTable_Destroy( &approachingTable );

	return 0;
}

static void RopeMakeChainEndpoints( b2RopeEndpoint endpoints[3] )
{
	endpoints[0] = ( b2RopeEndpoint ){ { -3.0f, 0.0f }, { 0.0f, 0.0f }, 1.0f };
	endpoints[1] = ( b2RopeEndpoint ){ { 0.0f, 0.0f }, { 0.0f, 0.0f }, 1.0f };
	endpoints[2] = ( b2RopeEndpoint ){ { 3.0f, 0.0f }, { 0.0f, 0.0f }, 1.0f };
}

static int RopeInsufficientIterations( void )
{
	b2RopeTable oneIterationTable;
	ENSURE( b2RopeTable_Init( &oneIterationTable, 2 ) );
	ENSURE( b2RopeTable_Add( &oneIterationTable, 1, 0, 1, 1.0f ) == 0 );
	ENSURE( b2RopeTable_Add( &oneIterationTable, 2, 1, 2, 1.0f ) == 1 );

	b2RopeEndpoint chainEndpoints[3];
	RopeMakeChainEndpoints( chainEndpoints );

	ENSURE( b2RopeTable_Solve( &oneIterationTable, chainEndpoints, 3, 1 ) == 1 );
	ENSURE( oneIterationTable.stats.iterationCount == 1 );
	ENSURE( oneIterationTable.stats.overLengthCount >= 1 );
	ENSURE( oneIterationTable.stats.maxStretch > 1.0f );

	const b2RopeRecord* firstRope = b2RopeTable_GetRecord( &oneIterationTable, 0 );
	const b2RopeRecord* secondRope = b2RopeTable_GetRecord( &oneIterationTable, 1 );
	ENSURE( firstRope != NULL && secondRope != NULL );
	ENSURE( firstRope->iteration == 1 && secondRope->iteration == 1 );
	b2RopeTable_Destroy( &oneIterationTable );

	b2RopeTable eightIterationTable;
	ENSURE( b2RopeTable_Init( &eightIterationTable, 2 ) );
	ENSURE( b2RopeTable_Add( &eightIterationTable, 1, 0, 1, 1.0f ) == 0 );
	ENSURE( b2RopeTable_Add( &eightIterationTable, 2, 1, 2, 1.0f ) == 1 );

	RopeMakeChainEndpoints( chainEndpoints );
	ENSURE( b2RopeTable_Solve( &eightIterationTable, chainEndpoints, 3, 8 ) == 8 );
	ENSURE( eightIterationTable.stats.maxStretch < 1.0e-3f );
	ENSURE( RopeNear( RopeEndpointDistance( chainEndpoints + 0, chainEndpoints + 1 ), 1.0f,
					  1.0e-3f ) );
	ENSURE( RopeNear( RopeEndpointDistance( chainEndpoints + 1, chainEndpoints + 2 ), 1.0f,
					  1.0e-3f ) );
	b2RopeTable_Destroy( &eightIterationTable );

	b2RopeTable zeroIterationTable;
	ENSURE( b2RopeTable_Init( &zeroIterationTable, 1 ) );
	ENSURE( b2RopeTable_Add( &zeroIterationTable, 1, 0, 1, 1.0f ) == 0 );

	b2RopeEndpoint zeroIterationEndpoints[2] = {
		{ { 0.0f, 0.0f }, { 0.0f, 0.0f }, 1.0f },
		{ { 2.0f, 0.0f }, { 0.0f, 0.0f }, 1.0f },
	};

	ENSURE( b2RopeTable_Solve( &zeroIterationTable, zeroIterationEndpoints, 2, 0 ) == 0 );
	ENSURE( zeroIterationTable.stats.iterationCount == 0 );
	ENSURE( RopeNear( zeroIterationEndpoints[1].position.x, 2.0f, 1.0e-6f ) );
	const b2RopeRecord* zeroIterationRope = b2RopeTable_GetRecord( &zeroIterationTable, 0 );
	ENSURE( zeroIterationRope != NULL );
	ENSURE( RopeNear( zeroIterationRope->currentLength, 2.0f, 1.0e-6f ) );
	ENSURE( RopeNear( zeroIterationRope->stretch, 1.0f, 1.0e-6f ) );
	b2RopeTable_Destroy( &zeroIterationTable );

	return 0;
}

static int RopePerformanceGate( void )
{
	const int ropeCount = 1000;
	const int endpointCount = ropeCount * 2;
	const int repeatCount = 7;

	b2RopeTable table;
	ENSURE( b2RopeTable_Init( &table, ropeCount ) );

	b2RopeEndpoint* endpoints = (b2RopeEndpoint*)malloc( (size_t)endpointCount * sizeof( b2RopeEndpoint ) );
	ENSURE( endpoints != NULL );

	for ( int ropeIndex = 0; ropeIndex < ropeCount; ++ropeIndex )
	{
		int endpointA = ropeIndex * 2;
		int endpointB = endpointA + 1;
		ENSURE( b2RopeTable_Add( &table, ropeIndex + 1, endpointA, endpointB, 1.0f ) == ropeIndex );
	}

	float bestMilliseconds = FLT_MAX;
	for ( int repeatIndex = 0; repeatIndex < repeatCount; ++repeatIndex )
	{
		for ( int ropeIndex = 0; ropeIndex < ropeCount; ++ropeIndex )
		{
			int endpointA = ropeIndex * 2;
			int endpointB = endpointA + 1;
			endpoints[endpointA].position = (b2Vec2){ 0.0f, 0.0f };
			endpoints[endpointA].velocity = (b2Vec2){ -1.0f, 0.0f };
			endpoints[endpointA].inverseMass = 1.0f;
			endpoints[endpointB].position = (b2Vec2){ 2.0f, 0.0f };
			endpoints[endpointB].velocity = (b2Vec2){ 1.0f, 0.0f };
			endpoints[endpointB].inverseMass = 1.0f;
		}

		uint64_t startTicks = b2GetTicks();
		int executedIterations = b2RopeTable_Solve( &table, endpoints, endpointCount, 8 );
		float elapsedMilliseconds = b2GetMilliseconds( startTicks );
		ENSURE( executedIterations == 8 );
		bestMilliseconds = fminf( bestMilliseconds, elapsedMilliseconds );
		printf( "  rope performance repeat %d: %.4f ms\n", repeatIndex + 1, elapsedMilliseconds );
	}

	printf( "  rope performance best: %.4f ms (limit 3.0000 ms for 1000 ropes x 8 iterations)\n",
			bestMilliseconds );
	ENSURE( bestMilliseconds < 3.0f );
	ENSURE( table.stats.overLengthCount == 0 );
	ENSURE( table.stats.maxStretch < 1.0e-5f );

	for ( int ropeIndex = 0; ropeIndex < ropeCount; ++ropeIndex )
	{
		int endpointA = ropeIndex * 2;
		int endpointB = endpointA + 1;
		ENSURE( RopeNear( RopeEndpointDistance( endpoints + endpointA, endpoints + endpointB ), 1.0f,
						  1.0e-5f ) );
		float radialSpeed = endpoints[endpointB].velocity.x - endpoints[endpointA].velocity.x;
		ENSURE( fabsf( radialSpeed ) < 1.0e-4f );
	}

	free( endpoints );
	b2RopeTable_Destroy( &table );
	return 0;
}

static int RopeBox2DWorldAdapter( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ 0.0f, -10.0f };
	worldDef.enableSleep = false;
	worldDef.workerCount = 1;

	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef anchorDef = b2DefaultBodyDef();
	anchorDef.position = (b2Pos){ 0.0f, 10.0f };
	b2BodyId anchorId = b2CreateBody( worldId, &anchorDef );

	b2BodyDef ballDef = b2DefaultBodyDef();
	ballDef.type = b2_dynamicBody;
	ballDef.position = (b2Pos){ 0.0f, 9.0f };
	ballDef.enableSleep = false;
	ballDef.fixedRotation = true;
	b2BodyId ballId = b2CreateBody( worldId, &ballDef );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2Circle circle = { b2Vec2_zero, 0.25f };
	b2CreateCircleShape( ballId, &shapeDef, &circle );

	b2MassData massData = b2Body_GetMassData( ballId );
	float ballInverseMass = massData.mass > 0.0f ? 1.0f / massData.mass : 0.0f;

	b2RopeTable ropeTable;
	ENSURE( b2RopeTable_Init( &ropeTable, 1 ) );
	ENSURE( b2RopeTable_Add( &ropeTable, 1, 0, 1, 1.0f ) == 0 );

	b2RopeEndpoint endpoints[2];

	for ( int frameIndex = 0; frameIndex < 120; ++frameIndex )
	{
		b2World_Step( worldId, 1.0f / 60.0f, 4 );

		b2Pos anchorPosition = b2Body_GetPosition( anchorId );
		b2Pos ballPosition = b2Body_GetPosition( ballId );
		b2Vec2 ballVelocity = b2Body_GetLinearVelocity( ballId );

		endpoints[0].position = (b2Vec2){ (float)anchorPosition.x, (float)anchorPosition.y };
		endpoints[0].velocity = b2Body_GetLinearVelocity( anchorId );
		endpoints[0].inverseMass = 0.0f;

		endpoints[1].position = (b2Vec2){ (float)ballPosition.x, (float)ballPosition.y };
		endpoints[1].velocity = ballVelocity;
		endpoints[1].inverseMass = ballInverseMass;

		ENSURE( b2RopeTable_Solve( &ropeTable, endpoints, 2, 8 ) == 8 );
		ENSURE( RopeNear( RopeEndpointDistance( endpoints + 0, endpoints + 1 ), 1.0f, 1.0e-4f ) );

		b2Body_SetTransform( ballId, (b2Pos){ endpoints[1].position.x, endpoints[1].position.y },
							 b2Body_GetRotation( ballId ) );
		b2Body_SetLinearVelocity( ballId, endpoints[1].velocity );

		b2Pos correctedPosition = b2Body_GetPosition( ballId );
		b2Vec2 correctedVelocity = b2Body_GetLinearVelocity( ballId );
		ENSURE( b2IsValidPos( correctedPosition ) );
		ENSURE( b2IsValidVec2( correctedVelocity ) );
		ENSURE( RopeNear( (float)correctedPosition.y, 9.0f, 0.02f ) );
		ENSURE( fabsf( correctedVelocity.y ) < 0.05f );
	}

	b2RopeTable_Destroy( &ropeTable );
	b2DestroyWorld( worldId );
	return 0;
}

int RopeTest( void )
{
	RUN_SUBTEST( RopeCoincidentEndpoints );
	RUN_SUBTEST( RopeZeroMaximumLength );
	RUN_SUBTEST( RopeOppositeVelocities );
	RUN_SUBTEST( RopeInsufficientIterations );
	RUN_SUBTEST( RopePerformanceGate );
	RUN_SUBTEST( RopeBox2DWorldAdapter );
	return 0;
}
