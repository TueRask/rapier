use rapier3d_f64::prelude::*;

const DT: f64 = 1.0 / (64.0 * 12.0);
const CAPSULE_MASS: f64 = 80.0;
const HULL_MASS: f64 = 2025.0;
const CAPSULE_RADIUS: f64 = 0.3;

fn world() -> PhysicsWorld {
    PhysicsWorld {
        gravity: Vector::ZERO,
        integration_parameters: IntegrationParameters {
            dt: DT,
            normalized_max_linear_velocity: f64::MAX,
            ..Default::default()
        },
        ..Default::default()
    }
}

fn capsule(
    world: &mut PhysicsWorld,
    position: Vector,
    velocity: Vector,
) -> (RigidBodyHandle, ColliderHandle) {
    world.insert(
        RigidBodyBuilder::dynamic()
            .translation(position)
            .linvel(velocity)
            .ccd_enabled(true),
        ColliderBuilder::capsule_y(0.6, CAPSULE_RADIUS)
            .mass(CAPSULE_MASS)
            .friction(0.0),
    )
}

fn moving_hull(world: &mut PhysicsWorld, speed: f64) -> (RigidBodyHandle, ColliderHandle) {
    // Two bulkheads belong to one triangle mesh, as they do on the ship. Its broad-phase box
    // contains the open space between them. The capsule starts at x=2, with no contact.
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for x in [0.0, 10.0] {
        let i = vertices.len() as u32;
        vertices.extend([
            Vector::new(x, -2.0, -2.0),
            Vector::new(x, 2.0, -2.0),
            Vector::new(x, 2.0, 2.0),
            Vector::new(x, -2.0, 2.0),
        ]);
        indices.extend([[i, i + 1, i + 2], [i, i + 2, i + 3]]);
    }
    world.insert(
        RigidBodyBuilder::dynamic()
            .linvel(Vector::X * speed)
            .additional_mass(HULL_MASS),
        ColliderBuilder::trimesh(vertices, indices)
            .unwrap()
            .density(0.0)
            .friction(0.0),
    )
}

#[test]
fn co_moving_capsule_keeps_its_gap_inside_a_moving_mesh() {
    for speed in [0.0, 5000.0] {
        let mut world = world();
        let (hull, walls) = moving_hull(&mut world, speed);
        let (player, shape) = capsule(&mut world, Vector::X * 2.0, Vector::X * speed);
        for step in 1..=24 {
            world.step();
            let gap = world.bodies[player].translation().x - world.bodies[hull].translation().x;
            assert!(
                (gap - 2.0).abs() < 1e-8,
                "speed={speed}, step={step}, gap={gap}"
            );
            assert_eq!(world.bodies[player].linvel(), world.bodies[hull].linvel());
            assert!(
                world
                    .narrow_phase
                    .contact_pair(walls, shape)
                    .is_none_or(|p| !p.has_any_active_contact())
            );
        }
    }
}

#[test]
fn riding_and_walking_on_a_rotating_deck_need_no_additional_ccd_pair_checks() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    struct Count(AtomicUsize);
    impl PhysicsHooks for Count {
        fn filter_contact_pair(&self, _: &PairFilterContext) -> Option<SolverFlags> {
            self.0.fetch_add(1, Ordering::Relaxed);
            Some(SolverFlags::COMPUTE_RIGID_IMPULSES)
        }
    }

    for speed in [0.0, 5000.0] {
        let run = |ccd: bool, spin: f64, walk: f64, prediction: f64| {
            let mut world = world();
            world.integration_parameters.normalized_prediction_distance = prediction;
            let (vertices, indices) = Cuboid::new(Vector::new(1.0, 0.1, 1.0)).to_trimesh();
            let (_, deck) = world.insert(
                RigidBodyBuilder::kinematic_velocity_based()
                    .linvel(Vector::X * speed)
                    .angvel(Vector::Y * spin)
                    .additional_mass_properties(MassProperties::new(
                        Vector::ZERO,
                        HULL_MASS,
                        Vector::ONE,
                    )),
                ColliderBuilder::trimesh(vertices, indices)
                    .unwrap()
                    .translation(Vector::X * 5.0)
                    .density(0.0)
                    .active_hooks(ActiveHooks::FILTER_CONTACT_PAIRS),
            );
            let (actor, shape) = capsule(
                &mut world,
                Vector::new(5.0, 0.998, 0.0),
                Vector::X * (speed + walk),
            );
            world.bodies[actor].enable_ccd(ccd);
            let calls = Count(AtomicUsize::new(0));
            for _ in 0..4 {
                world.step_with_events(&calls, &());
                assert!(
                    world
                        .narrow_phase
                        .contact_pair(deck, shape)
                        .unwrap()
                        .has_any_active_contact()
                );
            }
            calls.0.load(Ordering::Relaxed)
        };
        for walk in [0.0, 4.5, 8.5] {
            assert_eq!(
                run(true, 0.0001, walk, 0.02),
                run(false, 0.0001, walk, 0.02),
                "only the ordinary contact filter should run at {walk} m/s"
            );
        }
        assert!(
            run(true, 8.0, 0.0, 0.02) > run(false, 8.0, 0.0, 0.02),
            "the offset deck moves beyond the prediction distance when spun up"
        );
        assert!(
            run(true, 0.0001, 8.5, 0.005) > run(false, 0.0001, 8.5, 0.005),
            "the solver's configured range must cover the entire step"
        );
    }
}

#[test]
fn sprinting_along_a_deck_triggers_a_sensor_and_stops_at_a_thin_bulkhead() {
    let floor = [
        Vector::new(-3.0, 0.0, -2.0),
        Vector::new(-3.0, 0.0, 2.0),
        Vector::new(3.0, 0.0, 2.0),
        Vector::new(3.0, 0.0, -2.0),
    ];
    let bulkhead = [
        Vector::new(0.0, 0.0, -2.0),
        Vector::new(0.0, 0.0, 2.0),
        Vector::new(0.0, 3.0, 2.0),
        Vector::new(0.0, 3.0, -2.0),
    ];
    let triangles = |i| [[i, i + 1, i + 2], [i, i + 2, i + 3]];
    for shared_mesh in [false, true] {
        let mut world = world();
        world.gravity = -Vector::Y * 9.81;
        let mut vertices = floor.to_vec();
        let mut indices = triangles(0).to_vec();
        if shared_mesh {
            vertices.extend(bulkhead);
            indices.extend(triangles(4));
        }
        let (carrier, deck) = world.insert(
            RigidBodyBuilder::kinematic_velocity_based().angvel(Vector::Y * 0.0001),
            ColliderBuilder::trimesh(vertices, indices)
                .unwrap()
                .friction(0.0),
        );
        let wall = if shared_mesh {
            deck
        } else {
            world.colliders.insert_with_parent(
                ColliderBuilder::trimesh(bulkhead.to_vec(), triangles(0).to_vec())
                    .unwrap()
                    .friction(0.0),
                carrier,
                &mut world.bodies,
            )
        };
        let sensor = world.colliders.insert_with_parent(
            ColliderBuilder::cuboid(0.001, 2.0, 2.0)
                .translation(-Vector::X * 0.94)
                .sensor(true),
            carrier,
            &mut world.bodies,
        );
        let (actor, shape) = capsule(&mut world, Vector::new(-1.35, 0.9, 0.0), Vector::X * 8.5);
        world.bodies[actor].lock_rotations(true, true);
        let mut saw_sensor = false;
        let mut saw_wall = false;
        for _ in 0..180 {
            world.step();
            saw_sensor |= world.narrow_phase.intersection_pair(shape, sensor) == Some(true);
            saw_wall |= world
                .narrow_phase
                .contact_pair(shape, wall)
                .is_some_and(|p| {
                    p.solver_manifolds()
                        .iter()
                        .any(|m| m.data.normal.x.abs() > 0.95 && !m.data.solver_contacts.is_empty())
                });
            assert!(
                world.bodies[actor].translation().x
                    <= -CAPSULE_RADIUS + world.integration_parameters.allowed_linear_error()
            );
        }
        assert!(saw_sensor && world.narrow_phase.intersection_pair(shape, sensor) != Some(true));
        assert!(saw_wall && world.bodies[actor].linvel().x.abs() < 0.1);
        assert!(
            world
                .narrow_phase
                .contact_pair(shape, deck)
                .unwrap()
                .has_any_active_contact()
        );
    }
}

#[test]
fn genuine_fast_closure_against_a_moving_mesh_transfers_momentum() {
    let closing_speed = 5000.0;
    let expected_impulse = closing_speed / (1.0 / CAPSULE_MASS + 1.0 / HULL_MASS);
    // At 0 the capsule runs into a stationary wall. At 5000 the wall runs into a stationary
    // capsule. In either frame the entire initial 1.7 m gap closes within one 6.51 m substep.
    for speed in [0.0, 5000.0, 10_000.0] {
        let mut world = world();
        let slop = world.integration_parameters.allowed_linear_error();
        let (hull, walls) = moving_hull(&mut world, speed);
        let (player, shape) = capsule(
            &mut world,
            Vector::X * 2.0,
            Vector::X * (speed - closing_speed),
        );
        let mut hit = false;
        for step in 1..=12 {
            world.step();
            hit |= world
                .narrow_phase
                .contact_pair(walls, shape)
                .is_some_and(|p| p.has_any_active_contact());
            let gap = world.bodies[player].translation().x - world.bodies[hull].translation().x;
            if step == 1 {
                // CCD clamps this first substep. The regular impulse solver handles the contact later.
                let roundoff =
                    f64::EPSILON * world.bodies[player].translation().x.abs().max(1.0) * 4.0;
                assert!(
                    (gap - CAPSULE_RADIUS).abs() <= slop + roundoff,
                    "wrong first impact placement: speed={speed}, gap={gap}, linear slop={slop}"
                );
            }
            assert!(
                gap > 0.0,
                "capsule crossed the wall: speed={speed}, step={step}, gap={gap}"
            );
        }
        let player_impulse =
            CAPSULE_MASS * (world.bodies[player].linvel().x - (speed - closing_speed));
        let hull_impulse = HULL_MASS * (world.bodies[hull].linvel().x - speed);
        assert!(hit, "no active contact at speed={speed}");
        assert!(
            (player_impulse + hull_impulse).abs() < 1e-3,
            "speed={speed}, impulses={player_impulse}/{hull_impulse}"
        );
        assert!(
            (player_impulse - expected_impulse).abs() < 0.01 * expected_impulse,
            "speed={speed}, impulse={player_impulse}, expected inelastic impact={expected_impulse}"
        );
    }
}

#[test]
fn a_rotating_offset_panel_hits_the_capsule_between_its_endpoint_poses() {
    let radius = 6.0;
    let angular_speed = 160.0;
    let half_angle: f64 = angular_speed * DT * 0.5;
    let character = Vector::new(radius * half_angle.cos(), 0.0, -radius * half_angle.sin());
    // The panel center sweeps through the capsule halfway through the first substep. Each
    // endpoint is over 0.6 m away, clear of the capsule and the panel's 0.06 m half-width.
    assert!(2.0 * radius * (half_angle / 2.0).sin() > CAPSULE_RADIUS + 0.06 * 2.0_f64.sqrt());
    for speed in [0.0, 5000.0] {
        let half_extents = Vector::new(0.06, 1.0, 0.06);
        let (vertices, indices) = Cuboid::new(half_extents).to_trimesh();
        for panel_shape in [
            ColliderBuilder::new(SharedShape::new(Cuboid::new(half_extents))),
            ColliderBuilder::trimesh(vertices, indices).unwrap(),
        ] {
            let mut world = world();
            let (rotor, panel) = world.insert(
                RigidBodyBuilder::kinematic_velocity_based()
                    .linvel(Vector::X * speed)
                    .angvel(Vector::Y * angular_speed)
                    .additional_mass_properties(MassProperties::new(
                        Vector::ZERO,
                        HULL_MASS,
                        Vector::ONE,
                    )),
                panel_shape.translation(Vector::X * radius).density(0.0),
            );
            let (player, shape) = capsule(&mut world, character, Vector::X * speed);
            let mut hit = false;
            for step in 1..=4 {
                world.step();
                assert_eq!(world.bodies[rotor].local_center_of_mass(), Vector::ZERO);
                if step == 1 {
                    let center =
                        world.colliders[panel].translation() - world.bodies[rotor].translation();
                    assert!(
                        center.z < character.z - CAPSULE_RADIUS
                            && (center.length() - radius).abs() < 1e-8,
                        "offset panel must sweep past the character: center={center:?}, character={character:?}"
                    );
                }
                hit |= world
                    .narrow_phase
                    .contact_pair(panel, shape)
                    .is_some_and(|p| p.has_any_active_contact());
            }
            let velocity = world.bodies[player].linvel();
            assert!(
                hit && velocity.z < 0.0,
                "swept panel missed capsule: speed={speed}, hit={hit}, velocity={velocity:?}"
            );
        }
    }
}

fn piston_and_ball(
    ball_z_speed: f64,
    wall_z_speed: f64,
    wall_spin: f64,
) -> (PhysicsWorld, RigidBodyHandle) {
    let mut world = world();
    world.integration_parameters.dt = 1.0 / 64.0;
    let (ball, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .ccd_enabled(true)
            .lock_rotations()
            .linvel(Vector::Z * ball_z_speed),
        ColliderBuilder::ball(0.1).friction(0.0),
    );
    world.insert(
        RigidBodyBuilder::kinematic_velocity_based()
            .translation(Vector::X * -2.0)
            .linvel(Vector::X * 320.0 + Vector::Z * wall_z_speed)
            .angvel(Vector::X * wall_spin),
        ColliderBuilder::cuboid(0.1, 10.0, 10.0).friction(0.0),
    );
    (world, ball)
}

#[test]
fn stationary_bullet_only_substeps_when_the_wall_moves() {
    let (mut world, ball) = piston_and_ball(0.0, 0.0, 0.0);
    world.integration_parameters.max_ccd_substeps = 4;
    let (wall, _) = world.bodies.iter().find(|(_, b)| b.is_kinematic()).unwrap();
    world.bodies[wall].set_linvel(Vector::ZERO, true);
    world.step();
    assert_eq!(world.physics_pipeline.counters.ccd.num_substeps, 0);
    assert!(!world.bodies[ball].is_ccd_active());

    world.bodies[wall].set_linvel(Vector::X * 320.0, true);
    world.step();
    assert!(world.physics_pipeline.counters.ccd.num_substeps > 1);
    assert!(world.bodies[ball].translation().x > 0.0);
}

#[test]
fn moving_wall_pushes_only_along_its_normal() {
    for (ball_z_speed, wall_z_speed, wall_spin) in
        [(0.0, 100.0, 0.0), (100.0, 0.0, 0.0), (0.0, 0.0, 15.0)]
    {
        let (mut world, ball) = piston_and_ball(ball_z_speed, wall_z_speed, wall_spin);
        world.step();
        let ball = &world.bodies[ball];
        let pos = ball.translation();
        // The leading face reaches x=3.1. A frictionless sphere retains its original tangential motion.
        assert!((pos.x - 3.2).abs() <= world.integration_parameters.allowed_linear_error());
        assert!(
            (pos.z - ball_z_speed * world.integration_parameters.dt).abs() < 1e-8,
            "wall_z_speed={wall_z_speed}, ball_z_speed={ball_z_speed}, pos={pos:?}"
        );
        assert!(
            ball.rotation().xyz().length() < 1e-8,
            "locked rotation changed under wall spin {wall_spin}: {:?}",
            ball.rotation()
        );
    }
}

#[test]
fn moving_wall_cannot_push_a_ball_through_a_second_fixed_wall() {
    let (mut world, ball) = piston_and_ball(0.0, 0.0, 0.0);
    world.insert(
        RigidBodyBuilder::fixed().translation(Vector::X),
        ColliderBuilder::cuboid(0.05, 2.0, 2.0).friction(0.0),
    );
    // The piston would sweep the center to 3.2 m. The second wall's near face is at 0.95 m.
    for _ in 0..2 {
        world.step();
        let x = world.bodies[ball].translation().x;
        assert!(
            x > 0.0 && x <= 0.85 + world.integration_parameters.allowed_linear_error(),
            "piston must push the ball up to the fixed wall: x={x}"
        );
    }
}
