use bevy::math::{DQuat, DVec3};
use bevy::prelude::*;
use bevy::time::{TimePlugin, TimeUpdateStrategy};
use bevy_rapier3d_f64::prelude::*;
use std::time::Duration;

fn fixed_app() -> (App, Entity) {
    const DT: f64 = 1.0 / 64.0;
    let mut app = App::new();
    app.add_plugins((
        TransformPlugin,
        TimePlugin,
        RapierPhysicsPlugin::<NoUserData>::default().in_fixed_schedule(),
    ))
    .insert_resource(Time::<Fixed>::from_hz(64.0))
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        DT,
    )))
    .insert_resource(TimestepMode::Fixed {
        dt: DT,
        substeps: 1,
    });
    app.finish();
    app.update();

    let world = app.world_mut();
    let context = world
        .query_filtered::<Entity, With<DefaultRapierContext>>()
        .single(world)
        .unwrap();
    (app, context)
}

#[test]
fn sub_f32_closing_speed_reaches_rapier_and_writes_back_after_impact() {
    let (mut app, context) = fixed_app();
    let world = app.world_mut();
    world
        .get_mut::<RapierConfiguration>(context)
        .unwrap()
        .gravity = DVec3::ZERO;
    world
        .get_mut::<RapierContextSimulation>(context)
        .unwrap()
        .integration_parameters
        .normalized_max_linear_velocity = f64::MAX;

    let boost = 0.99 * 299_792_458.0;
    let initial = [boost + 1.5, boost - 1.5];
    assert_eq!(initial[0] as f32, initial[1] as f32);
    let bodies = [(0.0, initial[0]), (1.4, initial[1])].map(|(x, vx)| {
        world
            .spawn((
                RigidBody::Dynamic,
                PhysicsTransform {
                    translation: DVec3::X * x,
                    ..default()
                },
                Collider::ball(0.5),
                ColliderMassProperties::Mass(1.0),
                Velocity::linear(DVec3::X * vx),
            ))
            .id()
    });

    let mut total_impulse = 0.0;
    for tick in 1..=24 {
        app.update();
        let world = app.world();
        let set = world.get::<RapierRigidBodySet>(context).unwrap();
        let velocities = bodies.map(|entity| {
            let native = &set.bodies[set.entity2body()[&entity]];
            let velocity = world.get::<Velocity>(entity).unwrap().linear;
            assert_eq!(velocity, native.linvel());
            assert_eq!(
                world.get::<PhysicsTransform>(entity).unwrap().translation,
                native.translation()
            );
            velocity.x
        });
        if tick == 1 {
            assert_eq!(velocities, initial);
        }
        let colliders = world.get::<RapierContextColliders>(context).unwrap();
        let [rear, front] = bodies.map(|e| colliders.entity2collider()[&e]);
        let simulation = world.get::<RapierContextSimulation>(context).unwrap();
        if let Some(pair) = simulation
            .narrow_phase
            .contact_pair(rear, front)
            .filter(|pair| pair.has_any_active_contact())
        {
            total_impulse += pair.total_impulse_magnitude();
        }
    }
    let [rear, front] = bodies.map(|e| app.world().get::<Velocity>(e).unwrap().linear.x);
    assert!((total_impulse - 1.5).abs() < 0.1, "impulse {total_impulse}");
    assert!((front - initial[1] - total_impulse).abs() < 1e-4);
    assert!((initial[0] - rear - total_impulse).abs() < 1e-4);
}

#[test]
fn moving_deck_carries_passenger_across_context_round_trip() {
    let (mut app, a) = fixed_app();
    let world = app.world_mut();
    let b = world.spawn(RapierContextSimulation::default()).id();
    let origin = DVec3::new(1.0e12 + 0.125, 0.0, -1.0e12 - 0.375);
    let yaw = DQuat::from_rotation_y(0.375);
    let offset = DVec3::new(0.5, 0.25, 0.0);
    let passenger_start = origin + yaw * offset + DVec3::Y * 0.38;
    let deck = world
        .spawn((
            RapierContextEntityLink(a),
            RigidBody::KinematicVelocityBased,
            Velocity::linear(DVec3::Y * 0.5),
            PhysicsTransform {
                translation: origin,
                rotation: yaw,
            },
            Transform::default(),
        ))
        .id();
    let surface = world
        .spawn((
            ChildOf(deck),
            Collider::cuboid(2.0, 0.125, 2.0),
            Transform::from_translation(offset.as_vec3()),
        ))
        .id();
    let passenger = world
        .spawn((
            RapierContextEntityLink(a),
            RigidBody::Dynamic,
            Collider::ball(0.25),
            Velocity::zero(),
            PhysicsTransform {
                translation: passenger_start,
                ..default()
            },
            Transform::default(),
        ))
        .id();
    // This tall wall overlaps the passenger on its side throughout the ride.
    let wall = world
        .spawn((
            RapierContextEntityLink(b),
            RigidBody::Fixed,
            Collider::cuboid(0.25, 4.0, 2.0),
            PhysicsTransform {
                translation: passenger_start + DVec3::X * 0.375,
                ..default()
            },
            Transform::default(),
        ))
        .id();

    for (phase, (active, other)) in [(a, b), (b, a), (a, b)].into_iter().enumerate() {
        let world = app.world_mut();
        let start_y = world.get::<PhysicsTransform>(deck).unwrap().translation.y;
        if phase != 0 {
            // The plugin must also migrate the child collider when its parent switches.
            world
                .entity_mut(deck)
                .insert(RapierContextEntityLink(active));
            world
                .entity_mut(passenger)
                .insert(RapierContextEntityLink(active));
            world
                .entity_mut(wall)
                .insert(RapierContextEntityLink(other));
        }
        for _ in 0..64 {
            app.update();
        }
        let world = app.world();
        let bodies = world.get::<RapierRigidBodySet>(active).unwrap();
        let colliders = world.get::<RapierContextColliders>(active).unwrap();
        let other_bodies = world.get::<RapierRigidBodySet>(other).unwrap();
        let other_colliders = world.get::<RapierContextColliders>(other).unwrap();
        for entity in [deck, passenger] {
            assert!(!other_bodies.entity2body().contains_key(&entity));
        }
        for entity in [surface, passenger] {
            assert!(!other_colliders.entity2collider().contains_key(&entity));
        }
        assert!(other_bodies.entity2body().contains_key(&wall));
        assert!(other_colliders.entity2collider().contains_key(&wall));
        assert!(!bodies.entity2body().contains_key(&wall));
        assert!(!colliders.entity2collider().contains_key(&wall));

        let deck_handle = bodies.entity2body()[&deck];
        let surface_handle = colliders.entity2collider()[&surface];
        let passenger_handle = colliders.entity2collider()[&passenger];
        let native_deck = &bodies.bodies[deck_handle];
        let pose = world.get::<PhysicsTransform>(deck).unwrap();
        assert!(
            (pose.translation.y - start_y - 0.5).abs() < 0.012,
            "phase {phase}: {pose:?}"
        );
        assert_eq!(
            (pose.translation.x, pose.translation.z),
            (origin.x, origin.z)
        );
        assert!(pose.rotation.angle_between(yaw).abs() < 1e-7);
        assert!(pose.translation.distance(native_deck.translation()) < 1e-6);
        assert!(pose.rotation.angle_between(*native_deck.rotation()).abs() < 1e-7);

        let native_surface = &colliders.colliders[surface_handle];
        assert_eq!(native_surface.parent(), Some(deck_handle));
        assert!(
            native_surface
                .translation()
                .distance(pose.translation + yaw * offset)
                < 0.001
        );
        let expected = passenger_start + DVec3::Y * pose.translation.y;
        let passenger_pose = world.get::<PhysicsTransform>(passenger).unwrap();
        assert!(
            passenger_pose.translation.distance(expected) < 0.025,
            "phase {phase}: {passenger_pose:?}"
        );
        let native_passenger = &bodies.bodies[bodies.entity2body()[&passenger]];
        assert!(
            passenger_pose
                .translation
                .distance(native_passenger.translation())
                < 1e-6
        );
        let simulation = world.get::<RapierContextSimulation>(active).unwrap();
        assert!(simulation
            .narrow_phase
            .contact_pair(surface_handle, passenger_handle)
            .is_some_and(|pair| pair.has_any_active_contact()));
    }
}
