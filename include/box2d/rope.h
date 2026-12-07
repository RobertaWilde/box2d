#pragma once

#include "base.h"
#include "math_types.h"

#include <stdbool.h>

/// Number of Gauss-Seidel passes used by the rope length solver.
#define B2_ROPE_DEFAULT_ITERATIONS 8

/// Maximum accepted iteration count. Larger values are clamped to this limit.
#define B2_ROPE_MAX_ITERATIONS 1024

/// One rope endpoint. Positions and velocities are in world space.
/// Set inverseMass to zero for a static or kinematic endpoint.
typedef struct b2RopeEndpoint
{
	b2Vec2 position;
	b2Vec2 velocity;
	float inverseMass;
} b2RopeEndpoint;

/// One row in the rope table. The row is refreshed after every solver iteration.
typedef struct b2RopeRecord
{
	/// User supplied rope identifier.
	int ropeId;

	/// Index of the first endpoint in the endpoint array.
	int endpointA;

	/// Index of the second endpoint in the endpoint array.
	int endpointB;

	/// Maximum allowed distance between the two endpoints. Zero is a valid rigid tie length.
	float maxLength;

	/// Distance between the endpoints after the latest table refresh.
	float currentLength;

	/// Remaining amount by which the rope exceeds its maximum length.
	float stretch;

	/// Position correction applied to this row during the latest iteration.
	float correction;

	/// Largest over-length observed for this rope during the current solve.
	float peakStretch;

	/// Unit direction from endpoint A to endpoint B used by the latest solve.
	b2Vec2 axis;

	/// Position displacement applied to endpoint A during the latest iteration.
	b2Vec2 correctionA;

	/// Position displacement applied to endpoint B during the latest iteration.
	b2Vec2 correctionB;

	/// Iteration index that last updated this row, starting at one.
	int iteration;

	/// True when the row was over its maximum length at the start of the latest pass.
	bool overLength;

	/// True when outward radial velocity was projected during the latest pass.
	bool velocityProjected;
} b2RopeRecord;

/// Aggregate stretch and correction statistics for a rope table.
typedef struct b2RopeStats
{
	int ropeCount;
	int iterationCount;
	int iteration;
	int overLengthCount;
	int correctedCount;
	int projectedCount;

	/// Sum of residual stretch after the latest iteration.
	float currentStretch;

	/// Largest residual stretch after the latest iteration.
	float maxStretch;

	/// Largest pre-correction stretch observed during the current solve.
	float peakStretch;

	/// Sum of position correction applied in the latest iteration.
	float correction;

	/// Largest position correction applied to one rope in the latest iteration.
	float maxCorrection;

	/// Sum of position correction across all iterations in the current solve.
	float totalCorrection;
} b2RopeStats;

/// Compact dense table containing all rope constraints and their live diagnostics.
typedef struct b2RopeTable
{
	b2RopeRecord* ropes;
	int count;
	int capacity;
	b2RopeStats stats;
} b2RopeTable;

/// Initialize a rope table. A capacity of zero creates a growable empty table.
B2_API bool b2RopeTable_Init( b2RopeTable* table, int capacity );

/// Release the table's dense row storage.
B2_API void b2RopeTable_Destroy( b2RopeTable* table );

/// Add a rope. Returns the table row index, or -1 when the definition is invalid.
B2_API int b2RopeTable_Add( b2RopeTable* table, int ropeId, int endpointA, int endpointB,
							 float maxLength );

/// Change the maximum length of an existing row.
B2_API bool b2RopeTable_SetMaxLength( b2RopeTable* table, int rowIndex, float maxLength );

/// Get a read-only rope row. Returns NULL for an invalid row index.
B2_API const b2RopeRecord* b2RopeTable_GetRecord( const b2RopeTable* table, int rowIndex );

/// Get the latest aggregate statistics.
B2_API const b2RopeStats* b2RopeTable_GetStats( const b2RopeTable* table );

/// Reset per-solve statistics while retaining rope definitions and cached axes.
B2_API void b2RopeTable_ResetStats( b2RopeTable* table );

/// Run Gauss-Seidel length clamping, mass-weighted position correction, and radial velocity
/// projection. Every iteration refreshes every rope row and the aggregate statistics.
/// Returns the number of iterations executed.
B2_API int b2RopeTable_Solve( b2RopeTable* table, b2RopeEndpoint* endpoints, int endpointCount,
							  int iterations );
