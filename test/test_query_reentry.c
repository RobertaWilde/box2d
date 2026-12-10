#include "core.h"
#include "test_macros.h"

#include "box2d/box2d.h"
#include "query_reentry.h"

#include <stdio.h>
#include <string.h>

#define QUERY_TEST_SHAPE_COUNT 12
#define QUERY_TEST_THREAD_COUNT 8
#define QUERY_TEST_THREAD_ITERATIONS 100

static int g_queryReentryAssertCount;

static int QueryReentryAssertFcn( const char* condition, const char* fileName, int lineNumber )
{
	++g_queryReentryAssertCount;
	fprintf( stderr, "query reentry test assertion: %s at %s:%d\n", condition, fileName, lineNumber );
	return 0;
}

typedef struct QueryScene
{
	b2WorldId worldId;
	b2ShapeId targetShapeId;
} QueryScene;

static b2AABB QueryTestLargeAABB( void )
{
	b2AABB aabb = { { -30.0f, -30.0f }, { 30.0f, 30.0f } };
	return aabb;
}

static QueryScene CreateQueryScene( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = ( b2Vec2 ){ 0.0f, 0.0f };
	worldDef.enableSleep = false;

	QueryScene scene = { b2CreateWorld( &worldDef ), b2_nullShapeId };

	for ( int i = 0; i < QUERY_TEST_SHAPE_COUNT; ++i )
	{
		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_staticBody;
		bodyDef.position = ( b2Pos ){ (float)( i % 4 ) * 3.0f - 4.5f, (float)( i / 4 ) * 3.0f - 3.0f };
		b2BodyId bodyId = b2CreateBody( scene.worldId, &bodyDef );

		b2ShapeDef shapeDef = b2DefaultShapeDef();
		b2Polygon box = b2MakeBox( 0.4f, 0.4f );
		b2ShapeId shapeId = b2CreatePolygonShape( bodyId, &shapeDef, &box );
		if ( i == 0 )
		{
			scene.targetShapeId = shapeId;
		}
	}

	return scene;
}

static void DestroyQueryScene( QueryScene* scene )
{
	b2DestroyWorld( scene->worldId );
	scene->worldId = b2_nullWorldId;
	scene->targetShapeId = b2_nullShapeId;
}

typedef struct CountContext
{
	int calls;
} CountContext;

static bool CountOverlapCallback( b2ShapeId shapeId, void* context )
{
	B2_UNUSED( shapeId );
	CountContext* count = (CountContext*)context;
	++count->calls;
	return true;
}

static float CountCastCallback( b2ShapeId shapeId, b2Pos point, b2Vec2 normal, float fraction, void* context )
{
	B2_UNUSED( shapeId );
	B2_UNUSED( point );
	B2_UNUSED( normal );
	B2_UNUSED( fraction );
	CountContext* count = (CountContext*)context;
	++count->calls;
	return 1.0f;
}

static bool CountPlaneCallback( b2ShapeId shapeId, const b2PlaneResult* plane, void* context )
{
	B2_UNUSED( shapeId );
	B2_UNUSED( plane );
	CountContext* count = (CountContext*)context;
	++count->calls;
	return true;
}

static int GuardRecordLimitsTest( void )
{
	b2QueryReentry_ResetThreadState();

	b2QueryReentryFrame frames[B2_QUERY_REENTRY_CAPACITY];
	for ( int i = 0; i < B2_QUERY_REENTRY_CAPACITY; ++i )
	{
		ENSURE( b2QueryReentry_Begin( &frames[i], (uint32_t)i, b2QueryReentryOverlapAABB ) ==
				B2_QUERY_REENTRY_ALLOWED );
	}

	ENSURE( b2QueryReentry_ThreadDepth() == B2_QUERY_REENTRY_CAPACITY );

	b2QueryReentryFrame overflowFrame = { 0 };
	ENSURE( b2QueryReentry_Begin( &overflowFrame, B2_QUERY_REENTRY_CAPACITY, b2QueryReentryOverlapAABB ) ==
			B2_QUERY_REENTRY_REJECT_CAPACITY );
	ENSURE( overflowFrame.active == false );
	ENSURE( b2QueryReentry_GetThreadStats().capacityRejections == 1 );

	for ( int i = B2_QUERY_REENTRY_CAPACITY - 1; i >= 0; --i )
	{
		b2QueryReentry_End( &frames[i] );
	}

	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	b2QueryReentry_End( &overflowFrame );
	b2QueryReentry_End( NULL );

	return 0;
}

static int GuardWorldDepthAndInvalidInputTest( void )
{
	b2QueryReentry_ResetThreadState();

	b2QueryReentryFrame frames[B2_QUERY_REENTRY_MAX_WORLD_DEPTH];
	for ( int i = 0; i < B2_QUERY_REENTRY_MAX_WORLD_DEPTH; ++i )
	{
		ENSURE( b2QueryReentry_Begin( &frames[i], 17, b2QueryReentryCastRay ) == B2_QUERY_REENTRY_ALLOWED );
		ENSURE( b2QueryReentry_WorldDepth( 17 ) == i + 1 );
	}

	b2QueryReentryFrame depthFrame = { 0 };
	ENSURE( b2QueryReentry_Begin( &depthFrame, 17, b2QueryReentryCastRay ) ==
			B2_QUERY_REENTRY_REJECT_DEPTH );
	ENSURE( b2QueryReentry_GetThreadStats().depthRejections == 1 );

	b2QueryReentryFrame otherWorldFrame = { 0 };
	ENSURE( b2QueryReentry_Begin( &otherWorldFrame, 18, b2QueryReentryCastRay ) ==
			B2_QUERY_REENTRY_ALLOWED );
	ENSURE( b2QueryReentry_WorldDepth( 17 ) == B2_QUERY_REENTRY_MAX_WORLD_DEPTH );
	ENSURE( b2QueryReentry_WorldDepth( 18 ) == 1 );
	b2QueryReentry_End( &otherWorldFrame );

	for ( int i = B2_QUERY_REENTRY_MAX_WORLD_DEPTH - 1; i >= 0; --i )
	{
		b2QueryReentry_End( &frames[i] );
	}

	b2QueryReentryFrame invalidFrame = { 0 };
	ENSURE( b2QueryReentry_Begin( NULL, 0, b2QueryReentryOverlapAABB ) == B2_QUERY_REENTRY_INVALID );
	ENSURE( b2QueryReentry_Begin( &invalidFrame, (uint32_t)B2_MAX_WORLDS, b2QueryReentryOverlapAABB ) ==
			B2_QUERY_REENTRY_INVALID );
	ENSURE( invalidFrame.status == B2_QUERY_REENTRY_INVALID );
	b2QueryReentry_DrainDeferred( NULL, NULL );
	b2QueryReentry_End( &invalidFrame );

	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	return 0;
}

typedef struct DeferredDrainRecord
{
	int count;
	uint32_t kinds[64];
} DeferredDrainRecord;

static void DeferredDrainCallback( const b2QueryDeferredOperation* operation, void* context )
{
	DeferredDrainRecord* record = (DeferredDrainRecord*)context;
	if ( record->count < (int)( sizeof( record->kinds ) / sizeof( record->kinds[0] ) ) )
	{
		record->kinds[record->count++] = (uint32_t)operation->kind;
	}
}

static int DeferredOperationQueueTest( void )
{
	b2QueryReentry_ResetThreadState();

	b2QueryReentryFrame frame = { 0 };
	ENSURE( b2QueryReentry_Begin( &frame, 5, b2QueryReentryCollideMover ) == B2_QUERY_REENTRY_ALLOWED );

	b2QueryDeferredOperation operations[3] = {
		{ .kind = b2QueryDeferredShape, .worldIndex = 5, .worldGeneration = 1 },
		{ .kind = b2QueryDeferredBody, .worldIndex = 5, .worldGeneration = 1 },
		{ .kind = b2QueryDeferredWorld, .worldIndex = 5, .worldGeneration = 1 },
	};
	for ( int i = 0; i < 3; ++i )
	{
		ENSURE( b2QueryReentry_DeferOperation( &operations[i] ) == true );
	}
	ENSURE( b2QueryReentry_GetThreadStats().deferredOperations == 3 );
	ENSURE( b2QueryReentry_DeferOperation( NULL ) == false );

	DeferredDrainRecord record = { 0 };
	b2QueryReentry_DrainDeferred( DeferredDrainCallback, &record );
	ENSURE( record.count == 3 );
	ENSURE( record.kinds[0] == (uint32_t)b2QueryDeferredShape );
	ENSURE( record.kinds[1] == (uint32_t)b2QueryDeferredBody );
	ENSURE( record.kinds[2] == (uint32_t)b2QueryDeferredWorld );

	record.count = 0;
	b2QueryReentry_DrainDeferred( DeferredDrainCallback, &record );
	ENSURE( record.count == 0 );

	for ( int i = 0; i < 40; ++i )
	{
		b2QueryDeferredOperation operation = {
			.kind = (b2QueryDeferredOperationKind)( i % 3 ),
			.worldIndex = 5,
			.worldGeneration = 1,
		};
		ENSURE( b2QueryReentry_DeferOperation( &operation ) == true );
	}

	DeferredDrainRecord largeRecord = { 0 };
	b2QueryReentry_DrainDeferred( DeferredDrainCallback, &largeRecord );
	ENSURE( largeRecord.count == 40 );
	for ( int i = 0; i < 40; ++i )
	{
		ENSURE( largeRecord.kinds[i] == (uint32_t)( i % 3 ) );
	}
	ENSURE( b2QueryReentry_GetThreadStats().deferredOperations == 43 );

	ENSURE( b2QueryReentry_End( &frame ) == true );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	return 0;
}

static int SingleLayerAllQueryKindsTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();
	b2QueryFilter filter = b2DefaultQueryFilter();
	b2AABB largeBox = QueryTestLargeAABB();
	CountContext count = { 0 };

	b2TreeStats overlapAabb =
		b2World_OverlapAABB( scene.worldId, b2Pos_zero, largeBox, filter, CountOverlapCallback, &count );
	ENSURE( count.calls == QUERY_TEST_SHAPE_COUNT );
	ENSURE( overlapAabb.leafVisits == QUERY_TEST_SHAPE_COUNT );

	b2Polygon hugePolygon = b2MakeBox( 20.0f, 20.0f );
	b2ShapeProxy hugeProxy = b2MakeProxy( hugePolygon.vertices, hugePolygon.count, hugePolygon.radius );
	count.calls = 0;
	b2TreeStats overlapShape =
		b2World_OverlapShape( scene.worldId, b2Pos_zero, &hugeProxy, filter, CountOverlapCallback, &count );
	ENSURE( count.calls == QUERY_TEST_SHAPE_COUNT );
	ENSURE( overlapShape.leafVisits == QUERY_TEST_SHAPE_COUNT );

	count.calls = 0;
	b2TreeStats rayStats = b2World_CastRay( scene.worldId, ( b2Pos ){ -10.0f, 0.0f }, ( b2Vec2 ){ 20.0f, 0.0f },
										 filter, CountCastCallback, &count );
	ENSURE( count.calls == 4 );
	ENSURE( rayStats.leafVisits >= 4 );

	b2RayResult closest = b2World_CastRayClosest( scene.worldId, ( b2Pos ){ -10.0f, 0.0f },
												 ( b2Vec2 ){ 20.0f, 0.0f }, filter );
	ENSURE( closest.hit == true );
	ENSURE( closest.fraction > 0.0f && closest.fraction <= 1.0f );

	b2Circle castCircle = { b2Vec2_zero, 0.1f };
	b2ShapeProxy circleProxy = b2MakeProxy( &castCircle.center, 1, castCircle.radius );
	count.calls = 0;
	b2TreeStats shapeCastStats =
		b2World_CastShape( scene.worldId, ( b2Pos ){ -10.0f, 0.0f }, &circleProxy, ( b2Vec2 ){ 20.0f, 0.0f },
						  filter, CountCastCallback, &count );
	ENSURE( count.calls == 4 );
	ENSURE( shapeCastStats.leafVisits >= 4 );

	b2Capsule mover = { ( b2Vec2 ){ -5.0f, 0.6f }, ( b2Vec2 ){ -4.0f, 0.6f }, 0.3f };
	count.calls = 0;
	b2World_CollideMover( scene.worldId, b2Pos_zero, &mover, filter, CountPlaneCallback, &count );
	ENSURE( count.calls == 1 );

	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	b2QueryReentryStats stats = b2QueryReentry_GetThreadStats();
	ENSURE( stats.acquired == stats.released );
	ENSURE( stats.depthRejections == 0 );
	ENSURE( stats.capacityRejections == 0 );

	DestroyQueryScene( &scene );
	return 0;
}

typedef struct NestedQueryContext
{
	b2WorldId worldId;
	int outerCalls;
	int innerCalls;
	bool nestedStarted;
} NestedQueryContext;

static bool NestedOuterCallback( b2ShapeId shapeId, void* context )
{
	B2_UNUSED( shapeId );
	NestedQueryContext* nested = (NestedQueryContext*)context;
	++nested->outerCalls;

	if ( nested->nestedStarted == false )
	{
		nested->nestedStarted = true;
		CountContext inner = { 0 };
		b2TreeStats stats = b2World_OverlapAABB( nested->worldId, b2Pos_zero, QueryTestLargeAABB(),
												b2DefaultQueryFilter(), CountOverlapCallback, &inner );
		nested->innerCalls = inner.calls;
		ENSURE( stats.leafVisits == QUERY_TEST_SHAPE_COUNT );
	}

	return true;
}

static int BoundedNestedQueryTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();
	NestedQueryContext context = { .worldId = scene.worldId };

	b2TreeStats stats = b2World_OverlapAABB( scene.worldId, b2Pos_zero, QueryTestLargeAABB(),
											 b2DefaultQueryFilter(), NestedOuterCallback, &context );
	ENSURE( stats.leafVisits == QUERY_TEST_SHAPE_COUNT );
	ENSURE( context.outerCalls == QUERY_TEST_SHAPE_COUNT );
	ENSURE( context.innerCalls == QUERY_TEST_SHAPE_COUNT );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	ENSURE( b2QueryReentry_GetThreadStats().depthRejections == 0 );

	DestroyQueryScene( &scene );
	return 0;
}

typedef struct DeepReentryContext
{
	b2WorldId worldId;
	b2ShapeId targetShapeId;
	int requestedDepth;
	int currentDepth;
} DeepReentryContext;

static bool DeepReentryCallback( b2ShapeId shapeId, void* context )
{
	DeepReentryContext* deep = (DeepReentryContext*)context;
	if ( B2_ID_EQUALS( shapeId, deep->targetShapeId ) )
	{
		++deep->currentDepth;
		if ( deep->currentDepth <= deep->requestedDepth )
		{
			(void)b2World_OverlapAABB( deep->worldId, b2Pos_zero, QueryTestLargeAABB(),
									  b2DefaultQueryFilter(), DeepReentryCallback, deep );
		}
		--deep->currentDepth;
	}

	return true;
}

static int UltraDeepNestingIsRejectedObservationallyTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();
	DeepReentryContext context = {
		.worldId = scene.worldId,
		.targetShapeId = scene.targetShapeId,
		.requestedDepth = 10000,
	};

	b2TreeStats stats = b2World_OverlapAABB( scene.worldId, b2Pos_zero, QueryTestLargeAABB(),
											 b2DefaultQueryFilter(), DeepReentryCallback, &context );
	ENSURE( stats.leafVisits == QUERY_TEST_SHAPE_COUNT );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	ENSURE( b2QueryReentry_GetThreadStats().depthRejections > 0 );

	DestroyQueryScene( &scene );
	return 0;
}

typedef enum DestroyInCallbackKind
{
	DESTROY_SHAPE_IN_CALLBACK = 0,
	DESTROY_BODY_IN_CALLBACK = 1,
	DESTROY_WORLD_IN_CALLBACK = 2,
} DestroyInCallbackKind;

typedef struct DestroyInCallbackContext
{
	b2WorldId worldId;
	DestroyInCallbackKind kind;
	int calls;
	bool handled;
	bool worldDestroyed;
} DestroyInCallbackContext;

static bool DestroyInCallback( b2ShapeId shapeId, void* context )
{
	DestroyInCallbackContext* destroy = (DestroyInCallbackContext*)context;
	++destroy->calls;

	if ( destroy->handled )
	{
		return true;
	}
	destroy->handled = true;

	switch ( destroy->kind )
	{
		case DESTROY_SHAPE_IN_CALLBACK:
			b2DestroyShape( shapeId, true );
			break;

		case DESTROY_BODY_IN_CALLBACK:
			b2DestroyBody( b2Shape_GetBody( shapeId ) );
			break;

		case DESTROY_WORLD_IN_CALLBACK:
			b2DestroyWorld( destroy->worldId );
			destroy->worldDestroyed = true;
			break;
	}

	return true;
}

static int DestroyShapeInCallbackTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();
	DestroyInCallbackContext context = { .worldId = scene.worldId, .kind = DESTROY_SHAPE_IN_CALLBACK };

	b2TreeStats stats = b2World_OverlapAABB( scene.worldId, b2Pos_zero, QueryTestLargeAABB(),
											 b2DefaultQueryFilter(), DestroyInCallback, &context );
	ENSURE( context.calls == QUERY_TEST_SHAPE_COUNT );
	ENSURE( context.handled == true );
	ENSURE( stats.leafVisits == QUERY_TEST_SHAPE_COUNT );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	ENSURE( b2QueryReentry_GetThreadStats().deferredOperations == 1 );

	CountContext count = { 0 };
	b2TreeStats followUp = b2World_OverlapAABB( scene.worldId, b2Pos_zero, QueryTestLargeAABB(),
												b2DefaultQueryFilter(), CountOverlapCallback, &count );
	ENSURE( count.calls == QUERY_TEST_SHAPE_COUNT - 1 );
	ENSURE( followUp.leafVisits == QUERY_TEST_SHAPE_COUNT - 1 );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );

	DestroyQueryScene( &scene );
	return 0;
}

static int DestroyBodyInCallbackTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();
	DestroyInCallbackContext context = { .worldId = scene.worldId, .kind = DESTROY_BODY_IN_CALLBACK };

	b2TreeStats stats = b2World_OverlapAABB( scene.worldId, b2Pos_zero, QueryTestLargeAABB(),
											 b2DefaultQueryFilter(), DestroyInCallback, &context );
	ENSURE( context.calls == QUERY_TEST_SHAPE_COUNT );
	ENSURE( stats.leafVisits == QUERY_TEST_SHAPE_COUNT );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	ENSURE( b2QueryReentry_GetThreadStats().deferredOperations == 1 );

	CountContext count = { 0 };
	b2TreeStats followUp = b2World_OverlapAABB( scene.worldId, b2Pos_zero, QueryTestLargeAABB(),
												b2DefaultQueryFilter(), CountOverlapCallback, &count );
	ENSURE( count.calls == QUERY_TEST_SHAPE_COUNT - 1 );
	ENSURE( followUp.leafVisits == QUERY_TEST_SHAPE_COUNT - 1 );

	DestroyQueryScene( &scene );
	return 0;
}

static int DestroyWorldInCallbackTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();
	DestroyInCallbackContext context = { .worldId = scene.worldId, .kind = DESTROY_WORLD_IN_CALLBACK };

	b2TreeStats stats = b2World_OverlapAABB( scene.worldId, b2Pos_zero, QueryTestLargeAABB(),
											 b2DefaultQueryFilter(), DestroyInCallback, &context );
	ENSURE( context.calls == QUERY_TEST_SHAPE_COUNT );
	ENSURE( context.worldDestroyed == true );
	ENSURE( stats.leafVisits == QUERY_TEST_SHAPE_COUNT );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	ENSURE( b2QueryReentry_GetThreadStats().deferredOperations == 1 );

	return 0;
}

typedef struct MutableConditionContext
{
	b2ShapeProxy* proxy;
	b2QueryFilter* filter;
	int calls;
	bool mutated;
} MutableConditionContext;

static bool MutableConditionCallback( b2ShapeId shapeId, void* context )
{
	B2_UNUSED( shapeId );
	MutableConditionContext* mutable = (MutableConditionContext*)context;
	++mutable->calls;

	if ( mutable->mutated == false )
	{
		mutable->mutated = true;
		mutable->proxy->count = 1000000;
		mutable->proxy->points[0] = ( b2Vec2 ){ 1.0e30f, 1.0e30f };
		mutable->filter->categoryBits = 0;
		mutable->filter->maskBits = 0;
	}

	return true;
}

static int CallbackMutatesQueryConditionsTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();

	b2Polygon hugePolygon = b2MakeBox( 20.0f, 20.0f );
	b2ShapeProxy mutableProxy = b2MakeProxy( hugePolygon.vertices, hugePolygon.count, hugePolygon.radius );
	b2QueryFilter mutableFilter = b2DefaultQueryFilter();
	MutableConditionContext context = {
		.proxy = &mutableProxy,
		.filter = &mutableFilter,
	};

	b2TreeStats stats = b2World_OverlapShape( scene.worldId, b2Pos_zero, &mutableProxy, mutableFilter,
											  MutableConditionCallback, &context );
	ENSURE( context.calls == QUERY_TEST_SHAPE_COUNT );
	ENSURE( context.mutated == true );
	ENSURE( stats.leafVisits == QUERY_TEST_SHAPE_COUNT );
	ENSURE( mutableProxy.count == 1000000 );
	ENSURE( mutableFilter.maskBits == 0 );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );

	DestroyQueryScene( &scene );
	return 0;
}

static bool StopAfterOneCallback( b2ShapeId shapeId, void* context )
{
	B2_UNUSED( shapeId );
	CountContext* count = (CountContext*)context;
	++count->calls;
	return false;
}

static int CallbackReturnsFailureAndGuardBalancesTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();
	CountContext count = { 0 };

	b2TreeStats stats = b2World_OverlapAABB( scene.worldId, b2Pos_zero, QueryTestLargeAABB(),
											 b2DefaultQueryFilter(), StopAfterOneCallback, &count );
	ENSURE( count.calls == 1 );
	ENSURE( stats.leafVisits == 1 );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );

	b2QueryReentryStats guardStats = b2QueryReentry_GetThreadStats();
	ENSURE( guardStats.acquired == guardStats.released );

	DestroyQueryScene( &scene );
	return 0;
}

typedef struct ConcurrentQueryData
{
	const QueryScene* scene;
	b2Semaphore* start;
	int iterations;
	int callbacks;
	bool ok;
	b2QueryReentryStats guardStats;
} ConcurrentQueryData;

static void ConcurrentQueryWorker( void* context )
{
	ConcurrentQueryData* data = (ConcurrentQueryData*)context;
	b2WaitSemaphore( data->start );

	b2QueryFilter filter = b2DefaultQueryFilter();
	b2AABB aabb = QueryTestLargeAABB();

	for ( int i = 0; i < data->iterations; ++i )
	{
		CountContext count = { 0 };
		b2TreeStats stats =
			b2World_OverlapAABB( data->scene->worldId, b2Pos_zero, aabb, filter, CountOverlapCallback, &count );

		if ( count.calls != QUERY_TEST_SHAPE_COUNT || stats.leafVisits != QUERY_TEST_SHAPE_COUNT )
		{
			data->ok = false;
		}

		data->callbacks += count.calls;
	}

	data->guardStats = b2QueryReentry_GetThreadStats();
	if ( b2QueryReentry_ThreadDepth() != 0 || data->guardStats.depthRejections != 0 ||
		 data->guardStats.capacityRejections != 0 || data->guardStats.acquired != data->guardStats.released )
	{
		data->ok = false;
	}
}

static int ConcurrentQueriesTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();
	b2Semaphore* start = b2CreateSemaphore( 0 );

	b2Thread* threads[QUERY_TEST_THREAD_COUNT];
	ConcurrentQueryData data[QUERY_TEST_THREAD_COUNT];

	for ( int i = 0; i < QUERY_TEST_THREAD_COUNT; ++i )
	{
		data[i] = (ConcurrentQueryData){
			.scene = &scene,
			.start = start,
			.iterations = QUERY_TEST_THREAD_ITERATIONS,
			.ok = true,
		};

		char name[32];
		snprintf( name, sizeof( name ), "query reentry %d", i );
		threads[i] = b2CreateThread( ConcurrentQueryWorker, &data[i], name );
	}

	for ( int i = 0; i < QUERY_TEST_THREAD_COUNT; ++i )
	{
		b2SignalSemaphore( start );
	}

	for ( int i = 0; i < QUERY_TEST_THREAD_COUNT; ++i )
	{
		b2JoinThread( threads[i] );
		ENSURE( data[i].ok == true );
		ENSURE( data[i].callbacks == QUERY_TEST_THREAD_ITERATIONS * QUERY_TEST_SHAPE_COUNT );
		ENSURE( data[i].guardStats.acquired == QUERY_TEST_THREAD_ITERATIONS );
		ENSURE( data[i].guardStats.released == QUERY_TEST_THREAD_ITERATIONS );
	}

	b2DestroySemaphore( start );
	DestroyQueryScene( &scene );
	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	return 0;
}

static int GuardOverheadSmokeTest( void )
{
	b2QueryReentry_ResetThreadState();
	QueryScene scene = CreateQueryScene();
	b2QueryFilter filter = b2DefaultQueryFilter();
	b2AABB aabb = QueryTestLargeAABB();

	uint64_t startTicks = b2GetTicks();
	for ( int i = 0; i < 2000; ++i )
	{
		CountContext count = { 0 };
		b2TreeStats stats = b2World_OverlapAABB( scene.worldId, b2Pos_zero, aabb, filter,
												 CountOverlapCallback, &count );
		ENSURE( count.calls == QUERY_TEST_SHAPE_COUNT );
		ENSURE( stats.leafVisits == QUERY_TEST_SHAPE_COUNT );
	}
	float milliseconds = b2GetMilliseconds( startTicks );
	printf( "query reentry guarded query smoke: 2000 queries in %.2f ms\n", milliseconds );

	ENSURE( b2QueryReentry_ThreadDepth() == 0 );
	DestroyQueryScene( &scene );
	return 0;
}

int QueryReentryTest( void )
{
	b2SetAssertCallback( QueryReentryAssertFcn );
	g_queryReentryAssertCount = 0;

	RUN_SUBTEST( GuardRecordLimitsTest );
	RUN_SUBTEST( GuardWorldDepthAndInvalidInputTest );
	RUN_SUBTEST( DeferredOperationQueueTest );
	RUN_SUBTEST( SingleLayerAllQueryKindsTest );
	RUN_SUBTEST( BoundedNestedQueryTest );
	RUN_SUBTEST( UltraDeepNestingIsRejectedObservationallyTest );
	RUN_SUBTEST( DestroyShapeInCallbackTest );
	RUN_SUBTEST( DestroyBodyInCallbackTest );
	RUN_SUBTEST( DestroyWorldInCallbackTest );
	RUN_SUBTEST( CallbackMutatesQueryConditionsTest );
	RUN_SUBTEST( CallbackReturnsFailureAndGuardBalancesTest );
	RUN_SUBTEST( ConcurrentQueriesTest );
	RUN_SUBTEST( GuardOverheadSmokeTest );

	b2SetAssertCallback( TestAssertFcn );
	ENSURE( g_queryReentryAssertCount == 0 );
	return 0;
}
