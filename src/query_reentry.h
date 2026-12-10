#pragma once

#include "box2d/constants.h"
#include "box2d/id.h"

#include <stdbool.h>
#include <stdint.h>

#if defined( _MSC_VER )
#define B2_QUERY_REENTRY_TLS __declspec( thread )
#else
#define B2_QUERY_REENTRY_TLS _Thread_local
#endif

// Hard upper bound on active query records kept for one thread. The frame array is embedded in
// thread-local storage, so nested call chains can never grow it dynamically or index past it.
#define B2_QUERY_REENTRY_CAPACITY 32

// Maximum number of simultaneously active physical queries for the same world on one thread.
// This permits bounded useful nesting while keeping the fixed BVH stack and C call chain safe.
#define B2_QUERY_REENTRY_MAX_WORLD_DEPTH 8

typedef enum b2QueryReentryKind
{
	b2QueryReentryOverlapAABB = 0,
	b2QueryReentryOverlapShape = 1,
	b2QueryReentryCastRay = 2,
	b2QueryReentryCastRayClosest = 3,
	b2QueryReentryCastShape = 4,
	b2QueryReentryCastMover = 5,
	b2QueryReentryCollideMover = 6,
} b2QueryReentryKind;

typedef enum b2QueryReentryStatus
{
	B2_QUERY_REENTRY_ALLOWED = 0,
	B2_QUERY_REENTRY_REJECT_DEPTH = 1,
	B2_QUERY_REENTRY_REJECT_CAPACITY = 2,
	B2_QUERY_REENTRY_INVALID = 3,
} b2QueryReentryStatus;

typedef struct b2QueryReentryRecord
{
	uint32_t worldIndex;
	uint32_t sequence;
	uint8_t kind;
	uint8_t sameWorldDepth;
	uint16_t reserved;
} b2QueryReentryRecord;

typedef struct b2QueryReentryStats
{
	uint64_t beginCalls;
	uint64_t acquired;
	uint64_t released;
	uint64_t depthRejections;
	uint64_t capacityRejections;
	uint64_t invalidCalls;
	uint64_t deferredOperations;
	uint64_t deferredAllocationFailures;
} b2QueryReentryStats;

// One frame is stored on the C stack of each physical query.
typedef struct b2QueryReentryFrame
{
	bool active;
	uint32_t slot;
	uint32_t worldIndex;
	b2QueryReentryStatus status;
} b2QueryReentryFrame;

typedef enum b2QueryDeferredOperationKind
{
	b2QueryDeferredShape = 0,
	b2QueryDeferredBody = 1,
	b2QueryDeferredWorld = 2,
} b2QueryDeferredOperationKind;

// A destruction requested from inside a query callback. Operations are thread-local and drained
// after the outermost query frame on that thread has released its reentrancy record.
typedef struct b2QueryDeferredOperation
{
	b2QueryDeferredOperationKind kind;
	uint32_t worldIndex;
	uint16_t worldGeneration;
	b2ShapeId shapeId;
	b2BodyId bodyId;
	b2WorldId worldId;
	int updateBodyMass;
} b2QueryDeferredOperation;

typedef void ( *b2QueryDeferredDrainCallback )( const b2QueryDeferredOperation* operation, void* context );

// Acquire a bounded reentrancy record for the calling thread. A non-ALLOWED status means the
// physical query must return its empty/zero result without traversing the world.
b2QueryReentryStatus b2QueryReentry_Begin( b2QueryReentryFrame* frame, uint32_t worldIndex,
										  b2QueryReentryKind kind );

// Release the frame. Returns true when this was the outermost active query on the thread, which
// is when deferred callback mutations may safely be applied.
bool b2QueryReentry_End( b2QueryReentryFrame* frame );

// Queue a callback-requested destruction. The queue grows only for deferred operations and is
// drained in FIFO order by b2QueryReentry_DrainDeferred. Returns false on allocation failure.
bool b2QueryReentry_DeferOperation( const b2QueryDeferredOperation* operation );

void b2QueryReentry_DrainDeferred( b2QueryDeferredDrainCallback callback, void* context );

int b2QueryReentry_ThreadDepth( void );
int b2QueryReentry_WorldDepth( uint32_t worldIndex );

b2QueryReentryStats b2QueryReentry_GetThreadStats( void );
void b2QueryReentry_ResetThreadState( void );

const char* b2QueryReentry_StatusName( b2QueryReentryStatus status );
