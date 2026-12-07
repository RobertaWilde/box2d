#include "box2d/base.h"
#include "box2d/math_functions.h"
#include "box2d/rope.h"

#include <stdio.h>

#define ROPE_COUNT 1000
#define ROPE_ITERATIONS 8
#define ROPE_REPEATS 21
#define ROPE_LIMIT_MS 3.0f

int main( void )
{
	b2RopeTable table;
	if ( b2RopeTable_Init( &table, ROPE_COUNT ) == false )
	{
		printf( "rope_perf: failed to initialize table\n" );
		return 1;
	}

	b2RopeEndpoint endpoints[ROPE_COUNT * 2];

	for ( int ropeIndex = 0; ropeIndex < ROPE_COUNT; ++ropeIndex )
	{
		int endpointA = ropeIndex * 2;
		int endpointB = endpointA + 1;
		if ( b2RopeTable_Add( &table, ropeIndex + 1, endpointA, endpointB, 1.0f ) != ropeIndex )
		{
			printf( "rope_perf: failed to add rope %d\n", ropeIndex );
			b2RopeTable_Destroy( &table );
			return 1;
		}
	}

	float bestMilliseconds = 1.0e30f;
	float worstMilliseconds = 0.0f;
	double totalMilliseconds = 0.0;
	float checksum = 0.0f;

	for ( int repeatIndex = 0; repeatIndex < ROPE_REPEATS; ++repeatIndex )
	{
		for ( int ropeIndex = 0; ropeIndex < ROPE_COUNT; ++ropeIndex )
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
		int executedIterations = b2RopeTable_Solve( &table, endpoints, ROPE_COUNT * 2,
													ROPE_ITERATIONS );
		float elapsedMilliseconds = b2GetMilliseconds( startTicks );

		if ( executedIterations != ROPE_ITERATIONS )
		{
			printf( "rope_perf: expected %d iterations, got %d\n", ROPE_ITERATIONS,
					executedIterations );
			b2RopeTable_Destroy( &table );
			return 1;
		}

		bestMilliseconds = b2MinFloat( bestMilliseconds, elapsedMilliseconds );
		worstMilliseconds = b2MaxFloat( worstMilliseconds, elapsedMilliseconds );
		totalMilliseconds += (double)elapsedMilliseconds;

		for ( int ropeIndex = 0; ropeIndex < ROPE_COUNT; ++ropeIndex )
		{
			checksum += endpoints[ropeIndex * 2].position.x + endpoints[ropeIndex * 2 + 1].position.x;
		}
	}

	float averageMilliseconds = (float)( totalMilliseconds / ROPE_REPEATS );
	printf(
		"rope_perf: %d ropes x %d iterations; best=%.4f ms average=%.4f ms worst=%.4f ms limit=%.3f ms checksum=%.1f\n",
		ROPE_COUNT, ROPE_ITERATIONS, bestMilliseconds, averageMilliseconds, worstMilliseconds,
		ROPE_LIMIT_MS, checksum );

	b2RopeTable_Destroy( &table );

	if ( bestMilliseconds >= ROPE_LIMIT_MS )
	{
		printf( "rope_perf: performance gate failed\n" );
		return 1;
	}

	printf( "rope_perf: performance gate passed\n" );
	return 0;
}
