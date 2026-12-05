use super::*;
use crate::math::Rotation;
use parry::query::DefaultQueryDispatcher;
use parry::shape::{Capsule, Cuboid, TriMesh};

#[test]
fn rotating_cabin_skips_empty_space_and_preserves_a_wall_impact() {
    let (vertices, indices) = Cuboid::new(Vector::splat(4.0)).to_trimesh();
    let shell = TriMesh::new(vertices, indices).unwrap();
    let capsule = Capsule::new_y(0.6, 0.3);
    let boost = Vector::X * 5000.0;
    let cabin = NonlinearRigidMotion::new(Pose::IDENTITY, Vector::Y, boost, Vector::Y * 0.01);
    for travel in [0.0, 8.0] {
        let actor = NonlinearRigidMotion::new(
            Pose::IDENTITY,
            Vector::ZERO,
            boost + Vector::X * travel,
            Vector::ZERO,
        );
        let mut casts = 0;
        let hit = cast_rotating_mesh(&capsule, &actor, &shell, &cabin, 1.0, |triangle| {
            casts += 1;
            DefaultQueryDispatcher
                .cast_shapes_nonlinear(&cabin, triangle, &actor, &capsule, 0.0, 1.0, false)
                .unwrap()
        });
        if travel == 0.0 {
            assert_eq!(
                casts, 0,
                "coasting in the clear cabin should reach no triangle"
            );
            assert!(hit.is_none());
        } else {
            assert!(casts > 0 && casts < shell.num_triangles());
            let expected = DefaultQueryDispatcher
                .cast_shapes_nonlinear(&actor, &capsule, &cabin, &shell, 0.0, 1.0, false)
                .unwrap()
                .unwrap();
            assert!((hit.unwrap().time_of_impact - expected.time_of_impact).abs() < 1e-6);
        }
    }
}

#[test]
fn each_candidate_triangle_receives_the_full_rotation_interval() {
    // The tilted capsule is touching one panel and sweeping towards another.
    // Parry needs the full interval to classify the initial closing contact.
    let (vertices, indices) = Cuboid::new(Vector::new(1.7, 2.1, 2.4)).to_trimesh();
    let shell = TriMesh::new(vertices, indices).unwrap();
    let capsule = Capsule::new_y(0.6, 0.3);
    let actor = NonlinearRigidMotion::new(
        Pose::from_parts(
            Vector::new(2.18, -1.25, 0.34),
            Rotation::from_xyzw(-0.10, 0.03, 0.33, 0.94).normalize(),
        ),
        Vector::new(-1.53, 0.73, -1.54),
        Vector::new(-2.78, 0.19, 3.84),
        Vector::new(0.65, -0.14, -0.87),
    );
    let cabin = NonlinearRigidMotion::new(
        Pose::from_parts(
            Vector::new(0.39, -1.20, -0.07),
            Rotation::from_xyzw(0.19, -0.43, 0.17, 0.87).normalize(),
        ),
        Vector::new(-2.13, 0.60, -0.47),
        Vector::ZERO,
        Vector::new(-0.99, 0.31, -0.78),
    );
    let limit = 0.5;
    let expected = DefaultQueryDispatcher
        .cast_shapes_nonlinear(&actor, &capsule, &cabin, &shell, 0.0, limit, false)
        .unwrap()
        .unwrap();
    let result = cast_rotating_mesh(&capsule, &actor, &shell, &cabin, limit, |triangle| {
        DefaultQueryDispatcher
            .cast_shapes_nonlinear(&cabin, triangle, &actor, &capsule, 0.0, limit, false)
            .unwrap()
    })
    .unwrap();
    assert!(expected.time_of_impact < 1e-6);
    assert!((result.time_of_impact - expected.time_of_impact).abs() < 1e-6);
}
