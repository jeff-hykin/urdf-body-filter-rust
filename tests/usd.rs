use std::collections::HashMap;

use urdf_body_filter::{Body, Options, Transform};

const M20: &str = include_str!("fixtures/m20.usda");

fn m20() -> Body {
    Body::from_usd(M20, &Options { padding_m: 0.0, links: None }).unwrap()
}

fn close(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-6)
}

fn pose<'a>(poses: &'a [(&str, Transform)], link: &str) -> &'a Transform {
    &poses.iter().find(|(name, _)| *name == link).unwrap().1
}

#[test]
fn the_m20_usd_loads_its_bodies_collision_prims_and_joints() {
    let body = m20();
    assert_eq!(body.root_link(), "base_link");
    // 9 Cubes and 18 Cylinders carry PhysicsCollisionAPI; the visual meshes and sites do not
    assert_eq!(body.shape_count(), 27);
    let mut joints: Vec<&str> = body.needed_joints().collect();
    joints.sort();
    let mut expected: Vec<String> = ["fl", "fr", "hl", "hr"]
        .iter()
        .flat_map(|leg| ["hipx", "hipy", "knee", "wheel"].map(|part| format!("{leg}_{part}_joint")))
        .collect();
    expected.sort();
    assert_eq!(joints, expected);
}

#[test]
fn at_zero_the_joints_put_each_body_where_the_usd_rests_it() {
    let body = m20();
    let poses = body.link_poses(|_| Some(0.0)).unwrap();
    // the rest translations of the fl leg's nested body Xforms, summed (their rotations are identity)
    let rest = [
        ("fl_hipx", [0.3141, 0.0685, 0.0]),
        ("fl_hipy", [0.3141, 0.0685, 0.0]),
        ("fl_knee", [0.3141, 0.1669, -0.25]),
        ("fl_wheel", [0.3141, 0.226576, -0.5]),
    ];
    for (link, at) in rest {
        let p = pose(&poses, link);
        assert!(close(p.translation, at), "{link} at {:?}, the USD rests it at {at:?}", p.translation);
        assert!(close(p.apply([1.0, 0.0, 0.0]), [at[0] + 1.0, at[1], at[2]]), "{link} is turned at rest");
    }
}

#[test]
fn a_hip_x_turn_swings_the_leg_about_the_body_x_axis() {
    let body = m20();
    let q = 0.3;
    let positions = HashMap::from([("fl_hipx_joint".to_string(), q)]);
    let poses = body.link_poses(|j| Some(positions.get(j).copied().unwrap_or(0.0))).unwrap();
    let wheel = pose(&poses, "fl_wheel").translation;
    // the wheel's offset from the hip (0.158076, -0.5) turns about x through the hip, so its distance is kept
    let (dy, dz) = (wheel[1] - 0.0685, wheel[2]);
    assert!((wheel[0] - 0.3141).abs() < 1e-6);
    assert!(((dy * dy + dz * dz).sqrt() - (0.158076_f64.powi(2) + 0.25_f64).sqrt()).abs() < 1e-6);
    let turned = dz.atan2(dy) - (-0.5_f64).atan2(0.158076);
    assert!((turned.abs() - q).abs() < 1e-6, "turned {turned}");
}

#[test]
fn a_cube_is_its_size_times_its_scale_and_a_cylinder_lies_along_its_axis() {
    let usda = r#"#usda 1.0
def Xform "r" (
    apiSchemas = ["PhysicsRigidBodyAPI"]
)
{
    def Cube "box" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {
        double size = 2
        float3 xformOp:scale = (0.5, 0.1, 0.1)
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }

    def Cylinder "bar" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {
        uniform token axis = "Y"
        double height = 2
        double radius = 0.1
    }
}
"#;
    let body = Body::from_usd(usda, &Options { padding_m: 0.0, links: None }).unwrap();
    assert_eq!(body.root_link(), "r");
    let posed = body.pose(|_| None, &Transform::IDENTITY).unwrap();
    assert!(posed.contains([1.45, 0.0, 0.0]));
    assert!(!posed.contains([1.55, 0.0, 0.0]));
    assert!(posed.contains([0.0, 0.95, 0.0]));
    assert!(!posed.contains([0.0, 0.0, 0.95]));
}
