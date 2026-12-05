use rapier3d_f64::prelude::*;

// Equal masses close at 3 m/s while sharing a potentially much larger orbital velocity.
fn collide(boost: f64, substeps: usize) -> (usize, f64, f64) {
    let mut world = PhysicsWorld::new();
    world.gravity = Vector::ZERO;
    world.integration_parameters.dt = 1.0 / (64 * substeps) as f64;
    world.integration_parameters.normalized_max_linear_velocity = f64::MAX;
    let [(rear, rear_shape), (front, front_shape)] = [(0.0, 1.5), (1.4, -1.5)].map(|(x, vx)| {
        world.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::X * x)
                .linvel(Vector::X * (boost + vx)),
            ColliderBuilder::ball(0.5).mass(1.0).restitution(0.0),
        )
    });
    let mut first_contact = None;
    let mut total_impulse = 0.0;
    for tick in 1..=24 {
        for _ in 0..substeps {
            world.step();
            if let Some(pair) = world
                .narrow_phase
                .contact_pair(rear_shape, front_shape)
                .filter(|pair| pair.has_any_active_contact())
            {
                first_contact.get_or_insert(tick);
                total_impulse += pair.total_impulse_magnitude();
            }
        }
    }
    let rear_delta = world.bodies[rear].linvel().x - (boost + 1.5);
    let front_delta = world.bodies[front].linvel().x - (boost - 1.5);
    let distance = world.bodies[front].translation().x - world.bodies[rear].translation().x;
    assert!((rear_delta + front_delta).abs() < 1e-5);
    assert!((front_delta - 1.5).abs() < 0.1);
    assert!((total_impulse - front_delta).abs() < 1e-4);
    assert!((distance - 1.0).abs() <= world.integration_parameters.allowed_linear_error());
    (
        first_contact.expect("the gap must close"),
        front_delta,
        distance,
    )
}

#[test]
fn contact_at_near_light_speed_matches_the_rest_frame() {
    for substeps in [1, 12] {
        let rest = collide(0.0, substeps);
        let boosted = collide(0.99 * 299_792_458.0, substeps);
        assert_eq!(rest.0, boosted.0);
        assert!((8..=11).contains(&rest.0));
        assert!((rest.1 - boosted.1).abs() < 1e-4);
        assert!(
            (rest.2 - boosted.2).abs() <= IntegrationParameters::default().allowed_linear_error()
        );
    }
}
