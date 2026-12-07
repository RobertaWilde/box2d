// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "box2d/box2d.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>

static int frictionCallCount;
static int restitutionCallCount;
static uint64_t lastFrictionMaterialA;
static uint64_t lastFrictionMaterialB;

static float TestFrictionCallback( float frictionA, uint64_t userMaterialIdA, float frictionB,
								   uint64_t userMaterialIdB )
{
	frictionCallCount += 1;
	lastFrictionMaterialA = userMaterialIdA;
	lastFrictionMaterialB = userMaterialIdB;
	return userMaterialIdA < userMaterialIdB ? frictionA : frictionB;
}

static float TestRestitutionCallback( float restitutionA, uint64_t userMaterialIdA, float restitutionB,
									  uint64_t userMaterialIdB )
{
	restitutionCallCount += 1;
	return userMaterialIdA < userMaterialIdB ? restitutionA : restitutionB;
}

static bool NearlyEqual( float a, float b )
{
	return fabsf( a - b ) < 1.0e-6f;
}

typedef struct PairWorld
{
	b2WorldId worldId;
	b2BodyId groundId;
	b2BodyId boxIds[2];
} PairWorld;

static PairWorld CreatePairWorld( b2FrictionCallbackFcn* frictionCallback,
								  b2RestitutionCallbackFcn* restitutionCallback )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ 0.0f, -10.0f };
	worldDef.frictionCallback = frictionCallback;
	worldDef.restitutionCallback = restitutionCallback;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef groundBodyDef = b2DefaultBodyDef();
	groundBodyDef.position = (b2Vec2){ 0.0f, -1.0f };
	b2BodyId groundId = b2CreateBody( worldId, &groundBodyDef );

	b2ShapeDef groundShapeDef = b2DefaultShapeDef();
	groundShapeDef.material.friction = 0.2f;
	groundShapeDef.material.restitution = 0.0f;
	groundShapeDef.material.userMaterialId = 10;
	b2Polygon groundBox = b2MakeBox( 8.0f, 1.0f );
	b2CreatePolygonShape( groundId, &groundShapeDef, &groundBox );

	PairWorld pairWorld = { .worldId = worldId, .groundId = groundId };
	for ( int i = 0; i < 2; ++i )
	{
		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_dynamicBody;
		bodyDef.position = (b2Vec2){ i == 0 ? -1.0f : 1.0f, 0.49f };
		b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

		b2ShapeDef shapeDef = b2DefaultShapeDef();
		shapeDef.material.friction = 0.8f;
		shapeDef.material.restitution = 0.0f;
		shapeDef.material.userMaterialId = 20;
		b2Polygon box = b2MakeBox( 0.5f, 0.5f );
		b2CreatePolygonShape( bodyId, &shapeDef, &box );
		pairWorld.boxIds[i] = bodyId;
	}

	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	return pairWorld;
}

static int MaterialDefaultRules( void )
{
	ENSURE( NearlyEqual( b2MixFriction( 0.2f, 0.8f ), 0.4f ) );
	ENSURE( b2MixRestitution( 0.0f, 0.0f ) == 0.0f );
	ENSURE( b2MixRestitution( 0.2f, 0.8f ) == 0.8f );

	PairWorld pairWorld = CreatePairWorld( NULL, NULL );

	b2ContactData contactData;
	ENSURE( b2Body_GetContactData( pairWorld.boxIds[0], &contactData, 1 ) == 1 );

	// The query is deliberately reversed and must still return the same mixed material.
	b2ContactMaterial material =
		b2ShapePair_GetContactMaterial( contactData.shapeIdB, contactData.shapeIdA );
	ENSURE( NearlyEqual( material.friction, 0.4f ) );
	ENSURE( material.restitution == 0.0f );
	ENSURE( material.source == b2_contactMaterialSourceDefault );

	b2ContactMaterial viaContact = b2Contact_GetMaterial( contactData.contactId );
	ENSURE( NearlyEqual( viaContact.friction, material.friction ) );
	ENSURE( viaContact.restitution == material.restitution );
	ENSURE( viaContact.source == material.source );
	ENSURE( NearlyEqual( contactData.material.friction, material.friction ) );
	ENSURE( contactData.material.restitution == material.restitution );
	ENSURE( contactData.material.source == material.source );

	b2DestroyWorld( pairWorld.worldId );
	return 0;
}

static int MaterialMissing( void )
{
	b2SurfaceMaterial material = b2DefaultSurfaceMaterial();
	material.friction = 0.35f;
	material.restitution = 0.45f;

	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.material = material;
	b2Circle circle = { b2Vec2_zero, 0.5f };
	b2ShapeId shapeId = b2CreateCircleShape( bodyId, &shapeDef, &circle );

	b2ContactMaterial missingB = b2ShapePair_GetContactMaterial( shapeId, b2_nullShapeId );
	ENSURE( missingB.friction == material.friction );
	ENSURE( missingB.restitution == material.restitution );
	ENSURE( missingB.source == b2_contactMaterialSourceMissingB );

	b2ContactMaterial missingA = b2ShapePair_GetContactMaterial( b2_nullShapeId, shapeId );
	ENSURE( missingA.friction == material.friction );
	ENSURE( missingA.restitution == material.restitution );
	ENSURE( missingA.source == b2_contactMaterialSourceMissingA );

	b2SurfaceMaterial defaults = b2DefaultSurfaceMaterial();
	b2ContactMaterial missingBoth = b2ShapePair_GetContactMaterial( b2_nullShapeId, b2_nullShapeId );
	ENSURE( missingBoth.friction == defaults.friction );
	ENSURE( missingBoth.restitution == defaults.restitution );
	ENSURE( missingBoth.source == b2_contactMaterialSourceBothMissing );

	b2DestroyWorld( worldId );
	return 0;
}

static int MaterialPairCache( void )
{
	frictionCallCount = 0;
	restitutionCallCount = 0;
	lastFrictionMaterialA = 0;
	lastFrictionMaterialB = 0;
	PairWorld pairWorld = CreatePairWorld( TestFrictionCallback, TestRestitutionCallback );

	// Both boxes share the same ground material pair. The first pair synthesizes it once and the
	// second contact plus subsequent steps must reuse the cached row.
	ENSURE( frictionCallCount == 1 );
	ENSURE( restitutionCallCount == 1 );
	ENSURE( lastFrictionMaterialA == 10 );
	ENSURE( lastFrictionMaterialB == 20 );

	b2ContactData contactData;
	ENSURE( b2Body_GetContactData( pairWorld.boxIds[0], &contactData, 1 ) == 1 );

	b2ContactMaterial material =
		b2ShapePair_GetContactMaterial( contactData.shapeIdA, contactData.shapeIdB );
	ENSURE( material.source == b2_contactMaterialSourceBothCallbacks );
	ENSURE( NearlyEqual( material.friction, 0.2f ) );
	ENSURE( material.restitution == 0.0f );
	ENSURE( frictionCallCount == 1 );
	ENSURE( restitutionCallCount == 1 );

	b2World_Step( pairWorld.worldId, 1.0f / 60.0f, 4 );
	ENSURE( frictionCallCount == 1 );
	ENSURE( restitutionCallCount == 1 );

	b2DestroyWorld( pairWorld.worldId );
	return 0;
}

static int MaterialRuntimeReplacement( void )
{
	frictionCallCount = 0;
	restitutionCallCount = 0;
	lastFrictionMaterialA = 0;
	lastFrictionMaterialB = 0;
	PairWorld pairWorld = CreatePairWorld( TestFrictionCallback, TestRestitutionCallback );

	b2BodyId boxId = pairWorld.boxIds[0];
	b2BodyId groundId = pairWorld.groundId;
	ENSURE( b2Body_GetContactCapacity( boxId ) == 1 );

	b2ContactData contactData;
	ENSURE( b2Body_GetContactData( boxId, &contactData, 1 ) == 1 );
	b2ContactMaterial before = b2Contact_GetMaterial( contactData.contactId );
	ENSURE( NearlyEqual( before.friction, 0.2f ) );

	b2ShapeId boxShapeId =
		b2Shape_GetUserMaterial( contactData.shapeIdA ) == 20 ? contactData.shapeIdA : contactData.shapeIdB;
	b2ShapeId otherShapeId =
		boxShapeId.index1 == contactData.shapeIdA.index1 ? contactData.shapeIdB : contactData.shapeIdA;
	b2SurfaceMaterial replacement = b2Shape_GetSurfaceMaterial( boxShapeId );
	replacement.friction = 0.05f;
	replacement.restitution = 0.75f;
	replacement.userMaterialId = 5;
	b2Shape_SetSurfaceMaterial( boxShapeId, &replacement );

	b2ContactMaterial after = b2Contact_GetMaterial( contactData.contactId );
	ENSURE( NearlyEqual( after.friction, 0.05f ) );
	ENSURE( after.restitution == 0.75f );
	ENSURE( after.source == b2_contactMaterialSourceBothCallbacks );

	b2ContactMaterial pair = b2ShapePair_GetContactMaterial( boxShapeId, otherShapeId );
	ENSURE( NearlyEqual( pair.friction, after.friction ) );
	ENSURE( pair.restitution == after.restitution );

	ENSURE( frictionCallCount == 2 );
	ENSURE( restitutionCallCount == 2 );

	b2World_Step( pairWorld.worldId, 1.0f / 60.0f, 2 );
	b2ContactMaterial stepped = b2Contact_GetMaterial( contactData.contactId );
	ENSURE( NearlyEqual( stepped.friction, after.friction ) );
	ENSURE( stepped.restitution == after.restitution );
	ENSURE( frictionCallCount == 2 );
	ENSURE( restitutionCallCount == 2 );

	// The material setters must update both shapes in this pair-capable world; touching ground
	// contact data remains queryable.
	ENSURE( b2Body_GetContactCapacity( groundId ) >= 1 );

	b2DestroyWorld( pairWorld.worldId );
	return 0;
}

static int MaterialRuntimeSetters( void )
{
	PairWorld pairWorld = CreatePairWorld( NULL, NULL );

	b2ContactData contactData;
	ENSURE( b2Body_GetContactData( pairWorld.boxIds[0], &contactData, 1 ) == 1 );
	b2ShapeId boxShapeId =
		b2Shape_GetUserMaterial( contactData.shapeIdA ) == 20 ? contactData.shapeIdA : contactData.shapeIdB;
	b2ShapeId otherShapeId =
		boxShapeId.index1 == contactData.shapeIdA.index1 ? contactData.shapeIdB : contactData.shapeIdA;

	b2Shape_SetFriction( boxShapeId, 0.05f );
	b2Shape_SetRestitution( boxShapeId, 0.75f );

	b2ContactMaterial after = b2Contact_GetMaterial( contactData.contactId );
	ENSURE( NearlyEqual( after.friction, sqrtf( 0.2f * 0.05f ) ) );
	ENSURE( after.restitution == 0.75f );
	ENSURE( after.source == b2_contactMaterialSourceDefault );

	b2ContactMaterial pair = b2ShapePair_GetContactMaterial( otherShapeId, boxShapeId );
	ENSURE( NearlyEqual( pair.friction, after.friction ) );
	ENSURE( pair.restitution == after.restitution );

	b2World_Step( pairWorld.worldId, 1.0f / 60.0f, 2 );
	b2ContactMaterial stepped = b2Contact_GetMaterial( contactData.contactId );
	ENSURE( NearlyEqual( stepped.friction, after.friction ) );
	ENSURE( stepped.restitution == after.restitution );

	b2DestroyWorld( pairWorld.worldId );
	return 0;
}

static int MaterialPairOrder( void )
{
	frictionCallCount = 0;
	restitutionCallCount = 0;
	lastFrictionMaterialA = 0;
	lastFrictionMaterialB = 0;
	PairWorld pairWorld = CreatePairWorld( TestFrictionCallback, TestRestitutionCallback );
	ENSURE( frictionCallCount == 1 );
	ENSURE( lastFrictionMaterialA == 10 );
	ENSURE( lastFrictionMaterialB == 20 );

	b2ContactData contactData;
	ENSURE( b2Body_GetContactData( pairWorld.boxIds[0], &contactData, 1 ) == 1 );

	b2ContactMaterial forward =
		b2ShapePair_GetContactMaterial( contactData.shapeIdA, contactData.shapeIdB );
	b2ContactMaterial reverse =
		b2ShapePair_GetContactMaterial( contactData.shapeIdB, contactData.shapeIdA );
	ENSURE( NearlyEqual( forward.friction, reverse.friction ) );
	ENSURE( forward.restitution == reverse.restitution );
	ENSURE( forward.source == reverse.source );
	ENSURE( frictionCallCount == 1 );

	b2DestroyWorld( pairWorld.worldId );
	return 0;
}

static int MaterialSourceVariants( void )
{
	frictionCallCount = 0;
	restitutionCallCount = 0;
	PairWorld frictionWorld = CreatePairWorld( TestFrictionCallback, NULL );
	b2ContactData contactData;
	ENSURE( b2Body_GetContactData( frictionWorld.boxIds[0], &contactData, 1 ) == 1 );
	ENSURE( b2Contact_GetMaterial( contactData.contactId ).source ==
			b2_contactMaterialSourceFrictionCallback );
	b2DestroyWorld( frictionWorld.worldId );

	frictionCallCount = 0;
	restitutionCallCount = 0;
	PairWorld restitutionWorld = CreatePairWorld( NULL, TestRestitutionCallback );
	ENSURE( b2Body_GetContactData( restitutionWorld.boxIds[0], &contactData, 1 ) == 1 );
	ENSURE( b2Contact_GetMaterial( contactData.contactId ).source ==
			b2_contactMaterialSourceRestitutionCallback );
	b2DestroyWorld( restitutionWorld.worldId );

	return 0;
}

#if defined( NDEBUG )
static int MaterialQueryPerformance( void )
{
	const int shapeCount = 100000;
	const int queryCount = 100000;

	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = b2Vec2_zero;
	worldDef.enableSleep = false;
	worldDef.capacity.contactCount = shapeCount;
	worldDef.capacity.dynamicShapeCount = shapeCount;
	worldDef.capacity.dynamicBodyCount = 1;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef groundBodyDef = b2DefaultBodyDef();
	groundBodyDef.position = (b2Vec2){ 0.5f, -1.0f };
	b2BodyId groundId = b2CreateBody( worldId, &groundBodyDef );
	b2ShapeDef groundShapeDef = b2DefaultShapeDef();
	b2Polygon groundBox = b2MakeBox( 1.0f, 1.0f );
	b2CreatePolygonShape( groundId, &groundShapeDef, &groundBox );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.updateBodyMass = false;
	b2Circle circle = { b2Vec2_zero, 0.05f };
	for ( int i = 0; i < shapeCount; ++i )
	{
		b2Vec2 center = { -0.4f + 1.6f * (float)i / (float)( shapeCount - 1 ), 0.04f };
		circle.center = center;
		b2CreateCircleShape( bodyId, &shapeDef, &circle );
	}
	b2Body_UpdateMassFromShapes( bodyId );

	b2World_Step( worldId, 1.0f / 60.0f, 1 );

	b2ContactData* contactData = malloc( shapeCount * sizeof( b2ContactData ) );
	ENSURE( contactData != NULL );
	int contactCount = b2Body_GetContactData( bodyId, contactData, shapeCount );
	ENSURE( contactCount >= queryCount );

	volatile float sum = 0.0f;
	for ( int i = 0; i < contactCount; ++i )
	{
		sum += b2Contact_GetMaterial( contactData[i].contactId ).friction;
	}

	float best = FLT_MAX;
	for ( int run = 0; run < 5; ++run )
	{
		uint64_t ticks = b2GetTicks();
		float localSum = 0.0f;
		for ( int i = 0; i < contactCount; ++i )
		{
			localSum += b2Contact_GetMaterial( contactData[i].contactId ).friction;
		}
		sum += localSum;
		float ms = b2GetMilliseconds( ticks );
		best = ms < best ? ms : best;
	}

	printf( "    material query: %d contacts, best %.3f ms, checksum %.3f\n", contactCount, best, sum );
	ENSURE( best <= 2.0f );

	free( contactData );
	b2DestroyWorld( worldId );
	return 0;
}
#endif

int MaterialTest( void )
{
	RUN_SUBTEST( MaterialDefaultRules );
	RUN_SUBTEST( MaterialMissing );
	RUN_SUBTEST( MaterialPairCache );
	RUN_SUBTEST( MaterialRuntimeReplacement );
	RUN_SUBTEST( MaterialRuntimeSetters );
	RUN_SUBTEST( MaterialPairOrder );
	RUN_SUBTEST( MaterialSourceVariants );
#if defined( NDEBUG )
	RUN_SUBTEST( MaterialQueryPerformance );
#else
	printf( "  subtest skipped: MaterialQueryPerformance (requires an optimized build)\n" );
#endif
	return 0;
}
