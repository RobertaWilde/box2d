#include "query_reentry.h"

#include "core.h"

#include <string.h>

typedef struct b2QueryDeferredQueue
{
	b2QueryDeferredOperation* items;
	int count;
	int capacity;
} b2QueryDeferredQueue;

typedef struct b2QueryReentryThreadState
{
	b2QueryReentryRecord records[B2_QUERY_REENTRY_CAPACITY];
	b2QueryDeferredQueue deferred;
	b2QueryReentryStats stats;
	int count;
	uint32_t sequence;
} b2QueryReentryThreadState;

static B2_QUERY_REENTRY_TLS b2QueryReentryThreadState g_queryReentryState;

static b2QueryReentryThreadState* b2QueryReentryThreadStateGet( void )
{
	return &g_queryReentryState;
}

static int b2QueryReentryCountWorld( const b2QueryReentryThreadState* state, uint32_t worldIndex )
{
	int depth = 0;
	for ( int i = 0; i < state->count; ++i )
	{
		if ( state->records[i].worldIndex == worldIndex )
		{
			++depth;
		}
	}
	return depth;
}

const char* b2QueryReentry_StatusName( b2QueryReentryStatus status )
{
	switch ( status )
	{
		case B2_QUERY_REENTRY_ALLOWED:
			return "allowed";
		case B2_QUERY_REENTRY_REJECT_DEPTH:
			return "rejected-depth";
		case B2_QUERY_REENTRY_REJECT_CAPACITY:
			return "rejected-capacity";
		case B2_QUERY_REENTRY_INVALID:
			return "invalid";
		default:
			return "unknown";
	}
}

b2QueryReentryStatus b2QueryReentry_Begin( b2QueryReentryFrame* frame, uint32_t worldIndex,
										  b2QueryReentryKind kind )
{
	if ( frame == NULL || worldIndex >= (uint32_t)B2_MAX_WORLDS )
	{
		if ( frame != NULL )
		{
			*frame = (b2QueryReentryFrame){ 0 };
			frame->status = B2_QUERY_REENTRY_INVALID;
		}

		++b2QueryReentryThreadStateGet()->stats.invalidCalls;
		return B2_QUERY_REENTRY_INVALID;
	}

	*frame = (b2QueryReentryFrame){ 0 };

	b2QueryReentryThreadState* state = b2QueryReentryThreadStateGet();
	b2QueryReentryStats* stats = &state->stats;
	++stats->beginCalls;

	int sameWorldDepth = b2QueryReentryCountWorld( state, worldIndex );

	if ( state->count >= B2_QUERY_REENTRY_CAPACITY )
	{
		frame->status = B2_QUERY_REENTRY_REJECT_CAPACITY;
		++stats->capacityRejections;
		b2Log( "query reentrancy rejected: record capacity %d reached for world %u\n",
			   B2_QUERY_REENTRY_CAPACITY, worldIndex );
		return B2_QUERY_REENTRY_REJECT_CAPACITY;
	}

	if ( sameWorldDepth >= B2_QUERY_REENTRY_MAX_WORLD_DEPTH )
	{
		frame->status = B2_QUERY_REENTRY_REJECT_DEPTH;
		++stats->depthRejections;
		b2Log( "query reentrancy rejected: world %u depth %d exceeds limit %d\n", worldIndex,
			   sameWorldDepth, B2_QUERY_REENTRY_MAX_WORLD_DEPTH );
		return B2_QUERY_REENTRY_REJECT_DEPTH;
	}

	uint32_t slot = (uint32_t)state->count;
	b2QueryReentryRecord* record = &state->records[slot];
	*record = (b2QueryReentryRecord){
		.worldIndex = worldIndex,
		.sequence = ++state->sequence,
		.kind = (uint8_t)kind,
		.sameWorldDepth = (uint8_t)( sameWorldDepth + 1 ),
	};
	++state->count;

	frame->active = true;
	frame->slot = slot;
	frame->worldIndex = worldIndex;
	frame->status = B2_QUERY_REENTRY_ALLOWED;

	++stats->acquired;
	return B2_QUERY_REENTRY_ALLOWED;
}

bool b2QueryReentry_End( b2QueryReentryFrame* frame )
{
	if ( frame == NULL || frame->active == false )
	{
		return b2QueryReentryThreadStateGet()->count == 0;
	}

	b2QueryReentryThreadState* state = b2QueryReentryThreadStateGet();

	// Physical queries are synchronous and nested LIFO. Keep the implementation defensive if a
	// caller manually reuses a frame or an unusual non-local exit bypassed the normal scope.
	if ( frame->slot < (uint32_t)state->count )
	{
		int top = state->count - 1;
		if ( (int)frame->slot < top )
		{
			memmove( &state->records[frame->slot], &state->records[frame->slot + 1],
					 (size_t)( top - (int)frame->slot ) * sizeof( b2QueryReentryRecord ) );
		}
		state->records[top] = (b2QueryReentryRecord){ 0 };
		state->count = top;
	}

	frame->active = false;
	frame->slot = 0;
	++state->stats.released;

	return state->count == 0;
}

bool b2QueryReentry_DeferOperation( const b2QueryDeferredOperation* operation )
{
	if ( operation == NULL )
	{
		++b2QueryReentryThreadStateGet()->stats.deferredAllocationFailures;
		return false;
	}

	b2QueryReentryThreadState* state = b2QueryReentryThreadStateGet();
	b2QueryDeferredQueue* queue = &state->deferred;

	if ( queue->count >= queue->capacity )
	{
		int newCapacity = queue->capacity == 0 ? 16 : queue->capacity * 2;
		size_t oldSize = (size_t)queue->capacity * sizeof( b2QueryDeferredOperation );
		size_t newSize = (size_t)newCapacity * sizeof( b2QueryDeferredOperation );
		b2QueryDeferredOperation* newItems =
			b2GrowAlloc( queue->items, oldSize, newSize );
		if ( newItems == NULL )
		{
			++state->stats.deferredAllocationFailures;
			return false;
		}

		queue->items = newItems;
		queue->capacity = newCapacity;
	}

	queue->items[queue->count++] = *operation;
	++state->stats.deferredOperations;
	return true;
}

void b2QueryReentry_DrainDeferred( b2QueryDeferredDrainCallback callback, void* context )
{
	if ( callback == NULL )
	{
		return;
	}

	b2QueryDeferredQueue* queue = &b2QueryReentryThreadStateGet()->deferred;
	for ( int i = 0; i < queue->count; ++i )
	{
		callback( &queue->items[i], context );
	}
	queue->count = 0;
}

int b2QueryReentry_ThreadDepth( void )
{
	return b2QueryReentryThreadStateGet()->count;
}

int b2QueryReentry_WorldDepth( uint32_t worldIndex )
{
	if ( worldIndex >= (uint32_t)B2_MAX_WORLDS )
	{
		return 0;
	}

	return b2QueryReentryCountWorld( b2QueryReentryThreadStateGet(), worldIndex );
}

b2QueryReentryStats b2QueryReentry_GetThreadStats( void )
{
	return b2QueryReentryThreadStateGet()->stats;
}

void b2QueryReentry_ResetThreadState( void )
{
	b2QueryDeferredQueue* queue = &g_queryReentryState.deferred;
	if ( queue->items != NULL )
	{
		b2Free( queue->items, (size_t)queue->capacity * sizeof( b2QueryDeferredOperation ) );
	}
	memset( &g_queryReentryState, 0, sizeof( g_queryReentryState ) );
}
