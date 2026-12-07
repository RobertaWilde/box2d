#include "box2d/rope.h"

#include "core.h"
#include "box2d/math_functions.h"

#include <math.h>

#define B2_ROPE_STRETCH_EPSILON ( 1.0e-6f )
#define B2_ROPE_VELOCITY_EPSILON ( 1.0e-12f )

typedef struct b2RopeIterationResult
{
	int correctedCount;
	int projectedCount;
	float correction;
	float maxCorrection;
	float peakStretch;
} b2RopeIterationResult;

static float b2RopeMeasureLength( const b2RopeEndpoint* endpointA, const b2RopeEndpoint* endpointB )
{
	float dx = endpointB->position.x - endpointA->position.x;
	float dy = endpointB->position.y - endpointA->position.y;
	return sqrtf( dx * dx + dy * dy );
}

static b2Vec2 b2RopeGetAxis( const b2RopeEndpoint* endpointA, const b2RopeEndpoint* endpointB,
							  b2RopeRecord* rope, float* length )
{
	float dx = endpointB->position.x - endpointA->position.x;
	float dy = endpointB->position.y - endpointA->position.y;
	float lengthSquared = dx * dx + dy * dy;
	float currentLength = sqrtf( lengthSquared );
	*length = currentLength;

	if ( currentLength > 0.0f )
	{
		b2Vec2 axis = { dx / currentLength, dy / currentLength };
		rope->axis = axis;
		return axis;
	}

	b2Vec2 relativeVelocity = b2Sub( endpointB->velocity, endpointA->velocity );
	float velocitySquared = b2Dot( relativeVelocity, relativeVelocity );
	if ( velocitySquared > B2_ROPE_VELOCITY_EPSILON )
	{
		b2Vec2 axis = b2Normalize( relativeVelocity );
		rope->axis = axis;
		return axis;
	}

	if ( rope->axis.x != 0.0f || rope->axis.y != 0.0f )
	{
		return rope->axis;
	}

	b2Vec2 fallbackAxis = { 1.0f, 0.0f };
	rope->axis = fallbackAxis;
	return fallbackAxis;
}

bool b2RopeTable_Init( b2RopeTable* table, int capacity )
{
	if ( table == NULL || capacity < 0 )
	{
		return false;
	}

	*table = ( b2RopeTable ){ 0 };

	if ( capacity > 0 )
	{
		table->ropes = b2AllocZero( (size_t)capacity * sizeof( b2RopeRecord ) );
		if ( table->ropes == NULL )
		{
			return false;
		}
		table->capacity = capacity;
	}

	return true;
}

void b2RopeTable_Destroy( b2RopeTable* table )
{
	if ( table == NULL )
	{
		return;
	}

	if ( table->ropes != NULL )
	{
		b2Free( table->ropes, (size_t)table->capacity * sizeof( b2RopeRecord ) );
	}

	*table = ( b2RopeTable ){ 0 };
}

int b2RopeTable_Add( b2RopeTable* table, int ropeId, int endpointA, int endpointB, float maxLength )
{
	if ( table == NULL )
	{
		return -1;
	}

	if ( b2IsValidFloat( maxLength ) == false || maxLength < 0.0f )
	{
		return -1;
	}

	if ( endpointA < 0 || endpointB < 0 || endpointA == endpointB )
	{
		return -1;
	}

	if ( table->count == table->capacity )
	{
		int newCapacity = table->capacity == 0 ? 16 : table->capacity * 2;
		b2RopeRecord* newRopes = b2GrowAlloc( table->ropes,
											  (size_t)table->capacity * sizeof( b2RopeRecord ),
											  (size_t)newCapacity * sizeof( b2RopeRecord ) );
		if ( newRopes == NULL )
		{
			return -1;
		}

		table->ropes = newRopes;
		table->capacity = newCapacity;
	}

	int rowIndex = table->count;
	table->count += 1;

	b2RopeRecord* rope = table->ropes + rowIndex;
	*rope = ( b2RopeRecord ){ 0 };
	rope->ropeId = ropeId;
	rope->endpointA = endpointA;
	rope->endpointB = endpointB;
	rope->maxLength = maxLength;
	rope->axis = ( b2Vec2 ){ 1.0f, 0.0f };

	return rowIndex;
}

bool b2RopeTable_SetMaxLength( b2RopeTable* table, int rowIndex, float maxLength )
{
	if ( table == NULL || rowIndex < 0 || rowIndex >= table->count )
	{
		return false;
	}

	if ( b2IsValidFloat( maxLength ) == false || maxLength < 0.0f )
	{
		return false;
	}

	table->ropes[rowIndex].maxLength = maxLength;
	return true;
}

const b2RopeRecord* b2RopeTable_GetRecord( const b2RopeTable* table, int rowIndex )
{
	if ( table == NULL || table->ropes == NULL || rowIndex < 0 || rowIndex >= table->count )
	{
		return NULL;
	}

	return table->ropes + rowIndex;
}

const b2RopeStats* b2RopeTable_GetStats( const b2RopeTable* table )
{
	if ( table == NULL )
	{
		return NULL;
	}

	return &table->stats;
}

void b2RopeTable_ResetStats( b2RopeTable* table )
{
	if ( table == NULL )
	{
		return;
	}

	table->stats = ( b2RopeStats ){ 0 };

	for ( int i = 0; i < table->count; ++i )
	{
		b2RopeRecord* rope = table->ropes + i;
		rope->currentLength = 0.0f;
		rope->stretch = 0.0f;
		rope->correction = 0.0f;
		rope->peakStretch = 0.0f;
		rope->correctionA = b2Vec2_zero;
		rope->correctionB = b2Vec2_zero;
		rope->iteration = 0;
		rope->overLength = false;
		rope->velocityProjected = false;
	}
}

static void b2RopeSolveRow( b2RopeRecord* rope, b2RopeEndpoint* endpoints, int iteration,
							b2RopeIterationResult* result )
{
	b2RopeEndpoint* endpointA = endpoints + rope->endpointA;
	b2RopeEndpoint* endpointB = endpoints + rope->endpointB;

	float length;
	b2Vec2 axis = b2RopeGetAxis( endpointA, endpointB, rope, &length );
	float excess = length - rope->maxLength;
	float stretch = b2MaxFloat( 0.0f, excess );

	rope->currentLength = length;
	rope->stretch = stretch;
	rope->peakStretch = b2MaxFloat( rope->peakStretch, stretch );
	rope->correction = 0.0f;
	rope->correctionA = b2Vec2_zero;
	rope->correctionB = b2Vec2_zero;
	rope->iteration = iteration;
	rope->overLength = excess > 0.0f;
	rope->velocityProjected = false;

	result->peakStretch = b2MaxFloat( result->peakStretch, stretch );

	if ( excess > 0.0f )
	{
		float inverseMassSum = endpointA->inverseMass + endpointB->inverseMass;
		if ( inverseMassSum > 0.0f )
		{
			float weightA = endpointA->inverseMass / inverseMassSum;
			float weightB = endpointB->inverseMass / inverseMassSum;

			b2Vec2 correctionA = b2MulSV( excess * weightA, axis );
			b2Vec2 correctionB = b2MulSV( -excess * weightB, axis );

			endpointA->position = b2Add( endpointA->position, correctionA );
			endpointB->position = b2Add( endpointB->position, correctionB );

			rope->correctionA = correctionA;
			rope->correctionB = correctionB;
			rope->correction = excess;

			result->correction += excess;
			result->maxCorrection = b2MaxFloat( result->maxCorrection, excess );
			result->correctedCount += 1;
		}
	}

	float radialVelocity = b2Dot( b2Sub( endpointB->velocity, endpointA->velocity ), axis );
	if ( length >= rope->maxLength && radialVelocity > 0.0f )
	{
		float inverseMassSum = endpointA->inverseMass + endpointB->inverseMass;
		if ( inverseMassSum > 0.0f )
		{
			float impulse = radialVelocity / inverseMassSum;
			endpointA->velocity =
				b2Add( endpointA->velocity, b2MulSV( endpointA->inverseMass * impulse, axis ) );
			endpointB->velocity =
				b2Sub( endpointB->velocity, b2MulSV( endpointB->inverseMass * impulse, axis ) );

			rope->velocityProjected = true;
			result->projectedCount += 1;
		}
	}
}

static void b2RopeRefreshSnapshot( b2RopeTable* table, const b2RopeEndpoint* endpoints, int iteration,
								 const b2RopeIterationResult* result )
{
	b2RopeStats* stats = &table->stats;

	stats->iteration = iteration;
	stats->overLengthCount = 0;
	stats->currentStretch = 0.0f;
	stats->maxStretch = 0.0f;
	stats->correctedCount = result->correctedCount;
	stats->projectedCount = result->projectedCount;
	stats->correction = result->correction;
	stats->maxCorrection = result->maxCorrection;
	stats->peakStretch = b2MaxFloat( stats->peakStretch, result->peakStretch );

	for ( int i = 0; i < table->count; ++i )
	{
		b2RopeRecord* rope = table->ropes + i;
		const b2RopeEndpoint* endpointA = endpoints + rope->endpointA;
		const b2RopeEndpoint* endpointB = endpoints + rope->endpointB;
		float length = b2RopeMeasureLength( endpointA, endpointB );
		float stretch = b2MaxFloat( 0.0f, length - rope->maxLength );

		rope->currentLength = length;
		rope->stretch = stretch;
		rope->iteration = iteration;

		stats->currentStretch += stretch;
		stats->maxStretch = b2MaxFloat( stats->maxStretch, stretch );
		if ( stretch > B2_ROPE_STRETCH_EPSILON )
		{
			stats->overLengthCount += 1;
		}
	}
}

int b2RopeTable_Solve( b2RopeTable* table, b2RopeEndpoint* endpoints, int endpointCount, int iterations )
{
	if ( table == NULL || endpoints == NULL || endpointCount < 0 || iterations < 0 )
	{
		return 0;
	}

	if ( iterations > B2_ROPE_MAX_ITERATIONS )
	{
		iterations = B2_ROPE_MAX_ITERATIONS;
	}

	if ( table->count == 0 )
	{
		b2RopeTable_ResetStats( table );
		table->stats.ropeCount = 0;
		table->stats.iterationCount = iterations;
		return iterations;
	}

	for ( int i = 0; i < table->count; ++i )
	{
		const b2RopeRecord* rope = table->ropes + i;
		if ( rope->endpointA < 0 || rope->endpointA >= endpointCount || rope->endpointB < 0 ||
			 rope->endpointB >= endpointCount )
		{
			return 0;
		}
	}

	b2RopeTable_ResetStats( table );
	table->stats.ropeCount = table->count;
	table->stats.iterationCount = iterations;

	if ( iterations == 0 )
	{
		b2RopeIterationResult emptyResult = { 0 };
		b2RopeRefreshSnapshot( table, endpoints, 0, &emptyResult );
		return 0;
	}

	for ( int iteration = 1; iteration <= iterations; ++iteration )
	{
		b2RopeIterationResult result = { 0 };

		for ( int i = 0; i < table->count; ++i )
		{
			b2RopeSolveRow( table->ropes + i, endpoints, iteration, &result );
		}

		b2RopeRefreshSnapshot( table, endpoints, iteration, &result );
		table->stats.totalCorrection += result.correction;
	}

	return iterations;
}
