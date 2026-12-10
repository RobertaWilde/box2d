#include "box2d/box2d.h"

#include "aabb.h"
#include "dynamic_tree.h"
#include "physics_world.h"
#include "shape.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define QUERY_REENTRY_BENCH_SHAPES 2048
#define QUERY_REENTRY_BENCH_WARMUP 32
#define QUERY_REENTRY_BENCH_ROUNDS 15
#define QUERY_REENTRY_BENCH_QUERIES_PER_ROUND 256

#if defined( __GNUC__ ) || defined( __clang__ )
#define QUERY_REENTRY_BENCH_NOINLINE __attribute__( ( noinline ) )
#elif defined( _MSC_VER )
#define QUERY_REENTRY_BENCH_NOINLINE __declspec( noinline )
#else
#define QUERY_REENTRY_BENCH_NOINLINE
#endif

typedef struct BenchCallbackData
{
	int calls;
} BenchCallbackData;

static QUERY_REENTRY_BENCH_NOINLINE bool BenchQueryCallback( b2ShapeId shapeId, void* context )
{
	B2_UNUSED( shapeId );
	BenchCallbackData* data = (BenchCallbackData*)context;
	++data->calls;
	return true;
}

static double MeasureGuardedQueries( b2WorldId worldId, b2AABB queryBox, int queryCount, int* totalCalls )
{
	BenchCallbackData data = { 0 };
	uint64_t startTicks = b2GetTicks();

	for ( int i = 0; i < queryCount; ++i )
	{
		b2World_OverlapAABB( worldId, b2Pos_zero, queryBox, b2DefaultQueryFilter(), BenchQueryCallback,
							 &data );
	}

	uint64_t endTicks = b2GetTicks();
	*totalCalls += data.calls;
	return (double)( endTicks - startTicks ) / (double)queryCount;
}

typedef struct LegacyQueryContext
{
	b2World* world;
	b2QueryFilter filter;
	b2OverlapResultCallbackFcn* fcn;
	void* userContext;
} LegacyQueryContext;

static bool LegacyTreeCallback( int proxyId, uint64_t userData, void* context )
{
	B2_UNUSED( proxyId );

	int shapeId = (int)userData;
	LegacyQueryContext* queryContext = (LegacyQueryContext*)context;
	b2World* world = queryContext->world;
	b2Shape* shape = b2Array_Get( world->shapes, shapeId );

	if ( b2ShouldQueryCollide( shape->filter, queryContext->filter ) == false )
	{
		return true;
	}

	b2ShapeId id = { shapeId + 1, world->worldId, shape->generation };
	return queryContext->fcn( id, queryContext->userContext );
}

// Faithful copy of the pre-guard world overlap path: same AABB lift, three trees, shape lookup,
// filter, id construction, and indirect user callback. The only added work in the guarded path
// is the bounded reentrancy frame and an empty deferred-queue drain.
static b2TreeStats LegacyWorldOverlapAABB( b2World* world, b2AABB queryBox, b2QueryFilter filter,
										  b2OverlapResultCallbackFcn fcn, void* userContext )
{
	b2TreeStats stats = { 0 };
	b2AABB worldBox = b2OffsetAABB( queryBox, b2Pos_zero );
	LegacyQueryContext context = { world, filter, fcn, userContext };

	for ( int i = 0; i < b2_bodyTypeCount; ++i )
	{
		b2TreeStats treeResult =
			b2DynamicTree_OverlapAABB( world->broadPhase.trees + i, worldBox, filter.maskBits,
									  LegacyTreeCallback, &context );
		stats.nodeVisits += treeResult.nodeVisits;
		stats.leafVisits += treeResult.leafVisits;
	}

	return stats;
}

static double MeasureLegacyQueries( b2World* world, b2AABB queryBox, int queryCount, int* totalCalls )
{
	BenchCallbackData data = { 0 };
	b2QueryFilter filter = b2DefaultQueryFilter();
	uint64_t startTicks = b2GetTicks();

	for ( int i = 0; i < queryCount; ++i )
	{
		LegacyWorldOverlapAABB( world, queryBox, filter, BenchQueryCallback, &data );
	}

	uint64_t endTicks = b2GetTicks();
	*totalCalls += data.calls;
	return (double)( endTicks - startTicks ) / (double)queryCount;
}

static int CompareDoubles( const void* left, const void* right )
{
	double leftValue = *(const double*)left;
	double rightValue = *(const double*)right;
	return ( leftValue > rightValue ) - ( leftValue < rightValue );
}

static double Median( double* values, int count )
{
	qsort( values, (size_t)count, sizeof( double ), CompareDoubles );
	return values[count / 2];
}

int main( int argc, char** argv )
{
	bool enforceLimit = argc > 1 && strcmp( argv[1], "--check" ) == 0;

	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = ( b2Vec2 ){ 0.0f, 0.0f };
	worldDef.enableSleep = false;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	for ( int i = 0; i < QUERY_REENTRY_BENCH_SHAPES; ++i )
	{
		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_staticBody;
		bodyDef.position = ( b2Pos ){ (float)( i % 64 ) * 2.0f - 63.0f,
									   (float)( i / 64 ) * 2.0f - 31.0f };
		b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

		b2ShapeDef shapeDef = b2DefaultShapeDef();
		b2Polygon box = b2MakeBox( 0.25f, 0.25f );
		b2CreatePolygonShape( bodyId, &shapeDef, &box );
	}

	b2World* world = b2GetWorldFromId( worldId );
	b2AABB queryBox = { { -100.0f, -100.0f }, { 100.0f, 100.0f } };
	int callsPerPath = QUERY_REENTRY_BENCH_SHAPES * QUERY_REENTRY_BENCH_QUERIES_PER_ROUND;

	for ( int i = 0; i < QUERY_REENTRY_BENCH_WARMUP; ++i )
	{
		BenchCallbackData warmup = { 0 };
		b2World_OverlapAABB( worldId, b2Pos_zero, queryBox, b2DefaultQueryFilter(), BenchQueryCallback,
							 &warmup );
		LegacyWorldOverlapAABB( world, queryBox, b2DefaultQueryFilter(), BenchQueryCallback, &warmup );
	}

	double guardedNsPerQuery[QUERY_REENTRY_BENCH_ROUNDS];
	double legacyNsPerQuery[QUERY_REENTRY_BENCH_ROUNDS];
	int guardedCalls = 0;
	int legacyCalls = 0;

	for ( int round = 0; round < QUERY_REENTRY_BENCH_ROUNDS; ++round )
	{
		guardedNsPerQuery[round] = MeasureGuardedQueries( worldId, queryBox,
														 QUERY_REENTRY_BENCH_QUERIES_PER_ROUND, &guardedCalls );
		legacyNsPerQuery[round] = MeasureLegacyQueries( world, queryBox,
														QUERY_REENTRY_BENCH_QUERIES_PER_ROUND, &legacyCalls );
		printf( "round %2d: guarded=%8.1f ns/query legacy=%8.1f ns/query ratio=%.4f\n", round + 1,
				guardedNsPerQuery[round], legacyNsPerQuery[round],
				guardedNsPerQuery[round] / legacyNsPerQuery[round] );
	}

	double guardedMedian = Median( guardedNsPerQuery, QUERY_REENTRY_BENCH_ROUNDS );
	double legacyMedian = Median( legacyNsPerQuery, QUERY_REENTRY_BENCH_ROUNDS );
	double guardedMin = guardedNsPerQuery[0];
	double legacyMin = legacyNsPerQuery[0];
	double medianRatio = guardedMedian / legacyMedian;
	double bestRatio = guardedMin / legacyMin;

	printf( "shapes=%d queries_per_round=%d rounds=%d\n", QUERY_REENTRY_BENCH_SHAPES,
			QUERY_REENTRY_BENCH_QUERIES_PER_ROUND, QUERY_REENTRY_BENCH_ROUNDS );
	printf( "median guarded=%.1f legacy=%.1f ratio=%.4f\n", guardedMedian, legacyMedian, medianRatio );
	printf( "best  guarded=%.1f legacy=%.1f ratio=%.4f limit=1.05\n", guardedMin, legacyMin, bestRatio );
	printf( "callback calls guarded=%d legacy=%d expected_per_path=%d\n", guardedCalls, legacyCalls,
			callsPerPath * QUERY_REENTRY_BENCH_ROUNDS );

	b2DestroyWorld( worldId );

	if ( guardedCalls != callsPerPath * QUERY_REENTRY_BENCH_ROUNDS ||
		 legacyCalls != callsPerPath * QUERY_REENTRY_BENCH_ROUNDS )
	{
		fprintf( stderr, "query reentry benchmark call count mismatch\n" );
		return EXIT_FAILURE;
	}

	if ( enforceLimit && medianRatio > 1.05 && bestRatio > 1.05 )
	{
		fprintf( stderr, "query reentry overhead ratio median=%.4f best=%.4f exceeds 1.05\n", medianRatio,
				 bestRatio );
		return EXIT_FAILURE;
	}

	return EXIT_SUCCESS;
}
