// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "box2d/box2d.h"

#include <math.h>

#define FIXED_TIME_STEP ( 1.0f / 60.0f )
#define SUB_STEP_COUNT 4

typedef struct BounceScene
{
	b2WorldId worldId;
	b2BodyId bodyId;
} BounceScene;

static BounceScene CreateBounceScene( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = ( b2Vec2 ){ 0.0f, -10.0f };
	worldDef.enableSleep = false;
	worldDef.restitutionThreshold = 0.0f;
	worldDef.maximumLinearSpeed = 100.0f;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef groundDef = b2DefaultBodyDef();
	groundDef.position = ( b2Pos ){ 0.0f, -0.5f };
	b2BodyId groundId = b2CreateBody( worldId, &groundDef );

	b2ShapeDef groundShapeDef = b2DefaultShapeDef();
	groundShapeDef.material.restitution = 0.8f;
	groundShapeDef.material.friction = 0.3f;
	b2Polygon groundBox = b2MakeBox( 2000.0f, 0.5f );
	b2CreatePolygonShape( groundId, &groundShapeDef, &groundBox );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.position = ( b2Pos ){ 0.3f, 10.0f };
	bodyDef.rotation = b2MakeRot( 0.2f );
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

	b2ShapeDef bodyShapeDef = b2DefaultShapeDef();
	bodyShapeDef.density = 1.0f;
	bodyShapeDef.material.restitution = 0.8f;
	bodyShapeDef.material.friction = 0.3f;
	b2Polygon bodyBox = b2MakeBox( 0.6f, 0.35f );
	b2CreatePolygonShape( bodyId, &bodyShapeDef, &bodyBox );

	return (BounceScene){ worldId, bodyId };
}

static int CheckMatchingTransform( b2BodyId bodyA, b2BodyId bodyB, float initialHeight )
{
	b2Pos positionA = b2Body_GetPosition( bodyA );
	b2Pos positionB = b2Body_GetPosition( bodyB );
	b2Rot rotationA = b2Body_GetRotation( bodyA );
	b2Rot rotationB = b2Body_GetRotation( bodyB );

	ENSURE( b2AbsFloat( positionA.x - positionB.x ) <= 0.01f * initialHeight );
	ENSURE( b2AbsFloat( positionA.y - positionB.y ) <= 0.01f * initialHeight );
	ENSURE( b2AbsFloat( rotationA.s - rotationB.s ) <= 0.01f );
	ENSURE( b2AbsFloat( rotationA.c - rotationB.c ) <= 0.01f );
	return 0;
}

// Feeding frame time directly to b2World_Step must produce the same physical timeline at 60 Hz,
// 20 Hz, and 120 Hz. Sampling the common 20 Hz instants catches both integration and contact drift.
static int FixedStepTrajectoryTest( void )
{
	BounceScene scene60 = CreateBounceScene();
	BounceScene scene20 = CreateBounceScene();
	BounceScene scene120 = CreateBounceScene();

	float initialHeight = 10.0f;
	int sampleCount = 100;

	for ( int i = 0; i < sampleCount; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			b2World_Step( scene60.worldId, FIXED_TIME_STEP, SUB_STEP_COUNT );
		}

		b2World_Step( scene20.worldId, 1.0f / 20.0f, SUB_STEP_COUNT );

		for ( int j = 0; j < 6; ++j )
		{
			b2World_Step( scene120.worldId, 1.0f / 120.0f, SUB_STEP_COUNT );
		}

		if ( CheckMatchingTransform( scene60.bodyId, scene20.bodyId, initialHeight ) != 0 )
		{
			return 1;
		}

		if ( CheckMatchingTransform( scene60.bodyId, scene120.bodyId, initialHeight ) != 0 )
		{
			return 1;
		}
	}

	b2DestroyWorld( scene60.worldId );
	b2DestroyWorld( scene20.worldId );
	b2DestroyWorld( scene120.worldId );
	return 0;
}

// Exercise the pull-model path independently of the inline b2World_Step driver. The 20 Hz begin
// must queue three 60 Hz steps, with ContinueStep starting each queued step after the previous one.
static int FixedStepPullTest( void )
{
	BounceScene inlineScene = CreateBounceScene();
	BounceScene pullScene = CreateBounceScene();

	float initialHeight = 10.0f;
	int sampleCount = 100;

	for ( int i = 0; i < sampleCount; ++i )
	{
		for ( int j = 0; j < 3; ++j )
		{
			b2World_Step( inlineScene.worldId, FIXED_TIME_STEP, SUB_STEP_COUNT );
		}

		b2TaskBatch batch = b2World_BeginStep( pullScene.worldId, 1.0f / 20.0f, SUB_STEP_COUNT );
		while ( batch.count > 0 )
		{
			for ( int k = 0; k < batch.count; ++k )
			{
				batch.tasks[k].fcn( batch.tasks[k].context );
			}

			batch = b2World_ContinueStep( pullScene.worldId );
		}

		if ( CheckMatchingTransform( inlineScene.bodyId, pullScene.bodyId, initialHeight ) != 0 )
		{
			return 1;
		}
	}

	b2DestroyWorld( inlineScene.worldId );
	b2DestroyWorld( pullScene.worldId );
	return 0;
}

static double ComputeEnergy( b2BodyId bodyId, float mass, float inertia )
{
	b2Pos position = b2Body_GetPosition( bodyId );
	b2Vec2 velocity = b2Body_GetLinearVelocity( bodyId );
	float angularVelocity = b2Body_GetAngularVelocity( bodyId );
	return 0.5 * mass * ( (double)velocity.x * velocity.x + (double)velocity.y * velocity.y ) +
		   0.5 * inertia * (double)angularVelocity * angularVelocity + mass * 10.0 * position.y;
}

// A recording made at a low frame rate must replay from its fixed-step log, including on a
// different worker count. This catches the common failure where the original frame delta is recorded
// but replay consumes a different number of physics steps.
static int VariableFrameRecordingTest( void )
{
	BounceScene scene = CreateBounceScene();
	b2Recording* recording = b2CreateRecording( 0 );
	b2World_StartRecording( scene.worldId, recording );

	for ( int i = 0; i < 100; ++i )
	{
		b2World_Step( scene.worldId, 1.0f / 20.0f, SUB_STEP_COUNT );
	}

	b2World_StopRecording( scene.worldId );
	b2DestroyWorld( scene.worldId );

	const uint8_t* data = b2Recording_GetData( recording );
	int size = b2Recording_GetSize( recording );
	ENSURE( size > 0 );
	ENSURE( b2ValidateRecording( data, size, 0 ) );
	ENSURE( b2ValidateRecording( data, size, 4 ) );

	b2DestroyRecording( recording );
	return 0;
}

// A spinning body with high restitution is a good case for detecting an energy injector.
// Run far beyond the usual test duration and require finite state and no energy above the initial
// level.
static int LongRunStabilityTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = ( b2Vec2 ){ 0.0f, -10.0f };
	worldDef.enableSleep = false;
	worldDef.restitutionThreshold = 0.0f;
	worldDef.maximumLinearSpeed = 100.0f;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef groundDef = b2DefaultBodyDef();
	groundDef.position = ( b2Pos ){ 0.0f, -0.5f };
	b2BodyId groundId = b2CreateBody( worldId, &groundDef );
	b2ShapeDef groundShapeDef = b2DefaultShapeDef();
	groundShapeDef.material.restitution = 0.85f;
	groundShapeDef.material.friction = 0.4f;
	b2Polygon groundBox = b2MakeBox( 2000.0f, 0.5f );
	b2CreatePolygonShape( groundId, &groundShapeDef, &groundBox );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = b2_dynamicBody;
	bodyDef.position = ( b2Pos ){ 0.2f, 10.0f };
	bodyDef.rotation = b2MakeRot( 0.25f );
	bodyDef.linearVelocity = ( b2Vec2 ){ 2.0f, 0.0f };
	bodyDef.angularVelocity = 4.0f;
	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );
	b2ShapeDef bodyShapeDef = b2DefaultShapeDef();
	bodyShapeDef.density = 1.0f;
	bodyShapeDef.material.restitution = 0.85f;
	bodyShapeDef.material.friction = 0.4f;
	b2Polygon bodyBox = b2MakeBox( 0.7f, 0.35f );
	b2CreatePolygonShape( bodyId, &bodyShapeDef, &bodyBox );

	float mass = b2Body_GetMass( bodyId );
	float inertia = b2Body_GetRotationalInertia( bodyId );
	double initialEnergy = ComputeEnergy( bodyId, mass, inertia );
	double maxEnergy = initialEnergy;
	double maxDistanceSquared = 0.0;
	bool finite = true;

	for ( int i = 0; i < 100000; ++i )
	{
		b2World_Step( worldId, FIXED_TIME_STEP, SUB_STEP_COUNT );

		double energy = ComputeEnergy( bodyId, mass, inertia );
		b2Pos position = b2Body_GetPosition( bodyId );
		b2Vec2 velocity = b2Body_GetLinearVelocity( bodyId );
		float angularVelocity = b2Body_GetAngularVelocity( bodyId );
		double distanceSquared = (double)position.x * position.x + (double)position.y * position.y;

		if ( isfinite( energy ) == false || isfinite( distanceSquared ) == false ||
			 isfinite( velocity.x ) == false || isfinite( velocity.y ) == false ||
			 isfinite( angularVelocity ) == false )
		{
			finite = false;
			break;
		}

		if ( energy > maxEnergy )
		{
			maxEnergy = energy;
		}

		if ( distanceSquared > maxDistanceSquared )
		{
			maxDistanceSquared = distanceSquared;
		}
	}

	ENSURE( finite );
	ENSURE( maxEnergy <= 1.0001 * initialEnergy );
	ENSURE( maxDistanceSquared < 100.0 * 100.0 );

	b2DestroyWorld( worldId );
	return 0;
}

int TimeStepTest( void )
{
	RUN_SUBTEST( FixedStepTrajectoryTest );
	RUN_SUBTEST( FixedStepPullTest );
	RUN_SUBTEST( VariableFrameRecordingTest );
	RUN_SUBTEST( LongRunStabilityTest );
	return 0;
}
