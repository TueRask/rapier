use rapier3d_f64::prelude::*;
use std::sync::atomic::{AtomicUsize, Ordering};

struct TerrainPolicy {
    result: Option<SolverFlags>,
    filtered: AtomicUsize,
    modified: AtomicUsize,
}

impl PhysicsHooks for TerrainPolicy {
    fn filter_contact_pair(&self, _: &PairFilterContext) -> Option<SolverFlags> {
        self.filtered.fetch_add(1, Ordering::Relaxed);
        self.result
    }

    fn modify_solver_contacts(&self, _: &mut ContactModificationContext) {
        self.modified.fetch_add(1, Ordering::Relaxed);
    }
}

#[test]
fn resting_contact_rechecks_policy_and_regenerates_after_invalidation() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let (_, floor) = world.insert(
        RigidBodyBuilder::fixed(),
        ColliderBuilder::cuboid(5.0, 0.1, 5.0)
            .active_hooks(ActiveHooks::FILTER_CONTACT_PAIRS | ActiveHooks::MODIFY_SOLVER_CONTACTS),
    );
    world.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::Y * 0.59)
            .lock_translations()
            .lock_rotations()
            .can_sleep(false),
        ColliderBuilder::ball(0.5),
    );
    let opt_in = SolverFlags::COMPUTE_RIGID_IMPULSES | SolverFlags::ALLOW_CONTACT_RECYCLING;
    let mut policy = TerrainPolicy {
        result: Some(opt_in),
        filtered: AtomicUsize::new(0),
        modified: AtomicUsize::new(0),
    };
    for _ in 0..12 {
        world.step_with_events(&policy, &());
    }
    let touching = |world: &PhysicsWorld| {
        world
            .contact_pairs()
            .any(|pair| pair.has_any_active_contact())
    };
    assert!(touching(&world));
    assert_eq!(policy.filtered.load(Ordering::Relaxed), 12);
    assert_eq!(policy.modified.load(Ordering::Relaxed), 1);

    policy.result = None;
    world.step_with_events(&policy, &());
    assert!(!touching(&world));
    policy.result = Some(opt_in);
    world.step_with_events(&policy, &());
    assert!(touching(&world));
    assert_eq!(policy.modified.load(Ordering::Relaxed), 2);

    policy.result = Some(SolverFlags::ALLOW_CONTACT_RECYCLING);
    world.step_with_events(&policy, &());
    assert!(
        world
            .contact_pairs()
            .flat_map(|p| p.solver_manifolds())
            .all(|m| !m
                .data
                .solver_flags
                .contains(SolverFlags::COMPUTE_RIGID_IMPULSES))
    );
    assert_eq!(policy.modified.load(Ordering::Relaxed), 3);

    policy.result = Some(SolverFlags::COMPUTE_RIGID_IMPULSES);
    for _ in 0..3 {
        world.step_with_events(&policy, &());
    }
    assert_eq!(
        policy.modified.load(Ordering::Relaxed),
        6,
        "ordinary modifiers run on every update"
    );

    policy.result = Some(opt_in);
    world.step_with_events(&policy, &());
    world.colliders[floor].set_shape(SharedShape::cuboid(5.0, 0.01, 5.0));
    world.step_with_events(&policy, &());
    assert!(
        !touching(&world),
        "the previous floor surface must disappear"
    );
}

#[test]
fn distant_patch_bounds_do_not_refresh_a_rotating_hull_until_it_approaches() {
    for terrain_first in [true, false] {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::ZERO;
        // The hull is well inside the sloped patch's AABB and just above its triangles.
        let half = 20_000.0;
        let ground = ColliderBuilder::trimesh(
            vec![
                Vector::new(-half, -100.0, -half),
                Vector::new(-half, -100.0, half),
                Vector::new(half, 100.0, 0.0),
            ],
            vec![[0, 1, 2]],
        )
        .unwrap()
        .active_hooks(ActiveHooks::FILTER_CONTACT_PAIRS | ActiveHooks::MODIFY_SOLVER_CONTACTS);
        let insert_hull = |world: &mut PhysicsWorld| {
            world
                .insert(
                    RigidBodyBuilder::dynamic()
                        .translation(Vector::Y * 0.3)
                        .soft_ccd_prediction(1.0)
                        .can_sleep(false),
                    ColliderBuilder::cuboid(0.13, 0.2, 0.14),
                )
                .0
        };
        let body = if terrain_first {
            world.insert(RigidBodyBuilder::fixed(), ground);
            insert_hull(&mut world)
        } else {
            let body = insert_hull(&mut world);
            world.insert(RigidBodyBuilder::fixed(), ground);
            body
        };
        let policy = TerrainPolicy {
            result: Some(
                SolverFlags::COMPUTE_RIGID_IMPULSES | SolverFlags::ALLOW_CONTACT_RECYCLING,
            ),
            filtered: AtomicUsize::new(0),
            modified: AtomicUsize::new(0),
        };
        world.step_with_events(&policy, &());
        let cold_manifolds = policy.modified.load(Ordering::Relaxed);
        assert!(
            cold_manifolds > 0,
            "the native triangles must produce candidates"
        );
        for i in 1..12 {
            world.bodies[body].set_rotation(Rotation::from_rotation_y(i as f64 * 0.0001), true);
            world.step_with_events(&policy, &());
        }
        assert_eq!(policy.filtered.load(Ordering::Relaxed), 12);
        assert_eq!(policy.modified.load(Ordering::Relaxed), cold_manifolds);
        assert!(
            world
                .contact_pairs()
                .all(|pair| !pair.has_any_active_contact())
        );

        // The pose is unchanged. Extending the soft-CCD horizon must still create
        // a speculative solver contact immediately, while the hull is above the floor.
        world.bodies[body].set_linvel(-Vector::Y * 12.0, true);
        world.step_with_events(&policy, &());
        assert!(
            world
                .contact_pairs()
                .flat_map(|p| p.solver_manifolds())
                .flat_map(|m| &m.data.solver_contacts)
                .any(|contact| contact.dist > 0.02)
        );

        // A slow approach accumulates drift across substeps. It must gain
        // contacts before the hull travels through the terrain surface.
        world.bodies[body].set_linvel(Vector::ZERO, true);
        let mut first_height = None;
        for millimeter in 0..=110 {
            let height = 0.3 - f64::from(millimeter) * 0.001;
            world.bodies[body].set_translation(Vector::Y * height, true);
            world.step_with_events(&policy, &());
            if world
                .contact_pairs()
                .any(|pair| pair.has_any_active_contact())
            {
                first_height = Some(height);
                break;
            }
        }
        assert!(
            first_height.is_some_and(|height| (0.2..=0.221).contains(&height)),
            "{first_height:?}"
        );
    }
}

#[test]
fn stationary_contact_refreshes_after_material_skin_teleport_and_mass_changes() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    let (fixed, floor) = world.insert(
        RigidBodyBuilder::fixed(),
        ColliderBuilder::cuboid(5.0, 0.1, 5.0)
            .active_hooks(ActiveHooks::FILTER_CONTACT_PAIRS | ActiveHooks::MODIFY_SOLVER_CONTACTS),
    );
    let (moving, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::Y * 0.59)
            .lock_translations()
            .lock_rotations()
            .can_sleep(false),
        ColliderBuilder::ball(0.5),
    );
    let policy = TerrainPolicy {
        result: Some(SolverFlags::COMPUTE_RIGID_IMPULSES | SolverFlags::ALLOW_CONTACT_RECYCLING),
        filtered: AtomicUsize::new(0),
        modified: AtomicUsize::new(0),
    };
    world.step_with_events(&policy, &());
    world.step_with_events(&policy, &());
    assert_eq!(policy.modified.load(Ordering::Relaxed), 1);
    world.bodies[moving].sleep();
    assert!(world.bodies[moving].is_sleeping());
    world.colliders[floor].set_friction(0.0);
    world.colliders[floor].set_friction_combine_rule(CoefficientCombineRule::Min);
    world.colliders[floor].set_restitution(0.75);
    world.colliders[floor].set_restitution_combine_rule(CoefficientCombineRule::Max);
    world.step_with_events(&policy, &());
    let material = &world.contact_pairs().next().unwrap().solver_manifolds()[0].data;
    assert_eq!((material.friction, material.restitution), (0.0, 0.75));
    world.colliders[floor].set_contact_skin(0.08);
    world.step_with_events(&policy, &());
    assert!(
        world.contact_pairs().next().unwrap().solver_manifolds()[0]
            .data
            .solver_contacts[0]
            .dist
            < -0.08
    );
    world.bodies[fixed].set_translation(Vector::X * 500.0, true);
    world.bodies[moving].set_translation(Vector::new(500.0, 0.59, 0.0), true);
    world.step_with_events(&policy, &());
    assert_eq!(
        policy.modified.load(Ordering::Relaxed),
        4,
        "fixed anchor must move"
    );
    world.bodies[moving].set_additional_mass_properties(
        MassProperties::new(Vector::X * 0.25, 2.0, Vector::ONE),
        true,
    );
    world.step_with_events(&policy, &());
    assert!(world.bodies[moving].local_center_of_mass().x > 0.0);
    assert_eq!(
        policy.modified.load(Ordering::Relaxed),
        5,
        "moving anchor must use its updated center of mass"
    );
}

fn sloped_triangle_floor() -> ColliderBuilder {
    ColliderBuilder::trimesh(
        vec![
            Vector::new(-1_000.0, -20.0, -1_000.0),
            Vector::new(-1_000.0, -20.0, 1_000.0),
            Vector::new(1_000.0, 20.0, 0.0),
        ],
        vec![[0, 1, 2]],
    )
    .unwrap()
    .active_hooks(ActiveHooks::FILTER_CONTACT_PAIRS | ActiveHooks::MODIFY_SOLVER_CONTACTS)
}

fn tetrahedral_hull(center: Vector, half_height: f64) -> ColliderBuilder {
    let vertices = [
        Vector::new(-0.2, -half_height, -0.2),
        Vector::new(0.2, -half_height, -0.2),
        Vector::new(0.0, -half_height, 0.2),
        Vector::new(0.0, half_height, 0.0),
    ]
    .map(|v| v + center);
    ColliderBuilder::trimesh(
        vertices.to_vec(),
        vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
    )
    .unwrap()
}

fn parallel_triangle_hull(tangent: Vector) -> ColliderBuilder {
    ColliderBuilder::trimesh(
        vec![-tangent - Vector::Z, tangent - Vector::Z, Vector::Z],
        vec![[0, 2, 1]],
    )
    .unwrap()
    .mass(1.0)
    .contact_skin(0.02)
}

fn mesh_policy(certify: bool) -> TerrainPolicy {
    let mut flags = SolverFlags::COMPUTE_RIGID_IMPULSES;
    if certify {
        flags |= SolverFlags::ALLOW_CONTACT_RECYCLING;
    }
    TerrainPolicy {
        result: Some(flags),
        filtered: 0.into(),
        modified: 0.into(),
    }
}

#[test]
fn terrain_mesh_bound_preserves_offset_rotated_hull_contacts_and_skin() {
    let up = Vector::new(-0.02, 1.0, 0.0).normalize();
    let rotation = Rotation::from_rotation_z(0.45);
    let local_center = Vector::new(73.0, -19.0, 4.0);
    for terrain_first in [true, false] {
        let run = |certify: bool| {
            let mut world = PhysicsWorld::new();
            world.gravity = Vector::ZERO;
            let terrain = sloped_triangle_floor().contact_skin(0.08);
            let insert_hull = |world: &mut PhysicsWorld| {
                world
                    .insert(
                        RigidBodyBuilder::dynamic()
                            .rotation(rotation.to_scaled_axis())
                            .lock_translations()
                            .lock_rotations()
                            .can_sleep(false),
                        tetrahedral_hull(local_center, 0.2).contact_skin(0.02),
                    )
                    .0
            };
            let body = if terrain_first {
                world.insert(RigidBodyBuilder::fixed(), terrain);
                insert_hull(&mut world)
            } else {
                let body = insert_hull(&mut world);
                world.insert(RigidBodyBuilder::fixed(), terrain);
                body
            };
            let policy = mesh_policy(certify);
            let mut states = Vec::new();
            for height in [2.0, 0.32, 0.15, 2.0, 0.15] {
                world.bodies[body].set_translation(up * height - rotation * local_center, true);
                world.step_with_events(&policy, &());
                let pair = world
                    .contact_pairs()
                    .next()
                    .expect("bounds of craft and sloping terrain overlap");
                states.push((pair.has_any_active_contact(), pair.manifolds().len()));
            }
            states
        };
        let control = run(false);
        let filtered = run(true);
        assert!(
            control[0].1 > 0,
            "native mesh traversal has empty candidate manifolds"
        );
        assert_eq!(filtered[0], (false, 0));
        let expected = [false, true, true, false, true];
        assert_eq!(control.iter().map(|s| s.0).collect::<Vec<_>>(), expected);
        assert_eq!(filtered.iter().map(|s| s.0).collect::<Vec<_>>(), expected);
    }
}

#[test]
fn terrain_in_the_gap_between_hull_parts_does_not_generate_manifolds() {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    world.insert(RigidBodyBuilder::fixed(), sloped_triangle_floor());
    // The full hull box straddles the sloping patch. Each part's box clears it.
    let mut parts = Vec::new();
    for y in [-0.35, 0.35] {
        parts.extend([
            Vector::new(-1.0, y - 0.05, 0.0),
            Vector::new(1.0, y + 0.05, 0.0),
            Vector::new(0.0, y, 1.0),
        ]);
    }
    let (body, _) = world.insert(
        RigidBodyBuilder::dynamic()
            .lock_translations()
            .lock_rotations()
            .can_sleep(false),
        ColliderBuilder::trimesh(parts, vec![[0, 1, 2], [3, 4, 5]]).unwrap(),
    );
    let mut policy = TerrainPolicy {
        result: Some(SolverFlags::COMPUTE_RIGID_IMPULSES),
        filtered: 0.into(),
        modified: 0.into(),
    };
    world.step_with_events(&policy, &());
    let original = world.contact_pairs().next().unwrap();
    assert!(!original.has_any_active_contact());
    assert!(!original.manifolds().is_empty());
    policy.result =
        Some(SolverFlags::COMPUTE_RIGID_IMPULSES | SolverFlags::ALLOW_CONTACT_RECYCLING);
    world.step_with_events(&policy, &());
    assert!(world.contact_pairs().next().unwrap().manifolds().is_empty());
    world.bodies[body].set_translation(Vector::Y * 0.35, true);
    world.step_with_events(&policy, &());
    assert!(
        world
            .contact_pairs()
            .next()
            .unwrap()
            .has_any_active_contact()
    );
}

#[test]
fn terrain_mesh_bound_uses_the_new_soft_ccd_distance_before_the_hull_moves() {
    let run = |certify: bool| {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::ZERO;
        world.insert(RigidBodyBuilder::fixed(), sloped_triangle_floor());
        let (body, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::Y * 0.3)
                .soft_ccd_prediction(1.0)
                .can_sleep(false),
            tetrahedral_hull(Vector::ZERO, 0.1),
        );
        let policy = mesh_policy(certify);
        world.step_with_events(&policy, &());
        assert!(
            !world
                .contact_pairs()
                .next()
                .unwrap()
                .has_any_active_contact()
        );
        let pose = *world.bodies[body].position();
        world.bodies[body].set_linvel(-Vector::Y * 24.0, true);
        assert_eq!(*world.bodies[body].position(), pose);
        world.step_with_events(&policy, &());
        let mut distances: Vec<_> = world
            .contact_pairs()
            .flat_map(|p| p.solver_manifolds())
            .flat_map(|m| m.data.solver_contacts.iter().map(|contact| contact.dist))
            .collect();
        distances.sort_by(f64::total_cmp);
        distances
    };
    let native = run(false);
    assert!(
        native.iter().any(|&distance| distance > 0.1),
        "expected a speculative solver contact across the air gap"
    );
    let bounded = run(true);
    assert_eq!(bounded.len(), native.len());
    for (a, b) in bounded.iter().zip(native) {
        assert!((a - b).abs() <= 16.0 * f64::EPSILON);
    }
}

#[test]
fn terrain_mesh_bound_keeps_warm_witnesses_for_an_incoming_hull() {
    let normal = Vector::new(-0.02, 1.0, 0.0).normalize();
    let tangent = Vector::new(1.0, 0.02, 0.0).normalize();
    for (initial_gap, initially_active) in [(0.06, true), (0.12, false)] {
        let run = |certify| {
            let mut world = PhysicsWorld::new();
            world.gravity = Vector::ZERO;
            world.insert(
                RigidBodyBuilder::fixed(),
                sloped_triangle_floor().contact_skin(0.03),
            );
            let velocity = if initially_active {
                Vector::ZERO
            } else {
                tangent * 20.0
            };
            let (body, _) = world.insert(
                RigidBodyBuilder::dynamic()
                    .translation(normal * initial_gap)
                    .linvel(velocity)
                    .soft_ccd_prediction(1.0)
                    .can_sleep(false),
                parallel_triangle_hull(tangent),
            );
            let policy = mesh_policy(certify);
            world.step_with_events(&policy, &());
            let previous = world.contact_pairs().next().unwrap();
            assert!(previous.manifolds().iter().any(|m| !m.points.is_empty()));
            assert_eq!(previous.has_any_active_contact(), initially_active);

            // Move along the contact normal, keeping the previous witnesses valid.
            // With soft CCD disabled the 15 cm gap exceeds skins and prediction,
            // but native Rapier uses these witnesses to stop the returning hull.
            world.bodies[body].set_soft_ccd_prediction(0.0);
            world.bodies[body].set_translation(normal * 0.15, true);
            world.bodies[body].set_linvel(-normal * 20.0, true);
            world.step_with_events(&policy, &());
            let contacts: usize = world
                .contact_pairs()
                .flat_map(|p| p.solver_manifolds())
                .map(|m| m.data.solver_contacts.len())
                .sum();
            (contacts, world.bodies[body].linvel().dot(normal))
        };
        let control = run(false);
        assert!(control.0 > 0 && control.1.abs() < 1.0e-12);
        assert_eq!(run(true), control);
    }
}

fn check_velocity_reversal_at_rest(certified_terrain: bool) {
    let normal = Vector::new(-0.02, 1.0, 0.0).normalize();
    let tangent = Vector::new(1.0, 0.02, 0.0).normalize();
    let run = |recycling| {
        let mut world = PhysicsWorld::new();
        world.gravity = Vector::ZERO;
        world.integration_parameters.dt = 1.0 / (64.0 * 12.0);
        world.integration_parameters.contact_recycling = recycling;
        let mut floor = sloped_triangle_floor().contact_skin(0.03);
        if !certified_terrain {
            floor = floor.active_hooks(ActiveHooks::empty());
        }
        world.insert(RigidBodyBuilder::fixed(), floor);
        let (body, _) = world.insert(
            RigidBodyBuilder::dynamic()
                .translation(normal * 0.014)
                .can_sleep(false),
            parallel_triangle_hull(tangent),
        );
        let policy = mesh_policy(certified_terrain);
        world.step_with_events(&policy, &());
        assert!(
            world
                .contact_pairs()
                .next()
                .unwrap()
                .has_any_active_contact()
        );

        // Separate along the normal. Parry retains positive-distance witnesses at rest.
        world.bodies[body].set_translation(normal * 0.075, true);
        world.bodies[body].set_linvel(Vector::ZERO, true);
        world.step_with_events(&policy, &());
        let resting = world.contact_pairs().next().unwrap();
        assert!(!resting.has_any_active_contact());
        assert!(resting.manifolds().iter().any(|m| !m.points.is_empty()));
        let pose = *world.bodies[body].position();

        world.bodies[body].set_linvel(-normal * 100.0, true);
        assert_eq!(*world.bodies[body].position(), pose);
        world.step_with_events(&policy, &());
        let pair = world.contact_pairs().next().unwrap();
        (
            pair.has_any_active_contact(),
            world.bodies[body].linvel().dot(normal),
            world.bodies[body].translation().dot(normal),
        )
    };
    let control = run(false);
    assert!(control.0 && control.1.abs() < 1.0e-10 && control.2 > 0.0);
    assert_eq!(
        run(true),
        control,
        "the hull must stop on the impact substep"
    );
}

#[test]
fn terrain_cache_rechecks_a_velocity_reversal_at_rest() {
    check_velocity_reversal_at_rest(true);
}

#[test]
fn unhooked_cache_rechecks_a_velocity_reversal_at_rest() {
    check_velocity_reversal_at_rest(false);
}
