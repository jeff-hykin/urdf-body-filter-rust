//! A USD layer's physics (openusd's UsdPhysics parse): rigid bodies' collision prims and the joints between them.

use openusd::{gf, sdf, usd};
use openusd_schemas::geom::Axis;
use openusd_schemas::physics::{self, desc, JointAxis};

use crate::shape::Shape;
use crate::transform::Transform;
use crate::urdf::{Collision, Joint, JointKind, Urdf};
use crate::Error;

fn usd_error(error: impl std::fmt::Display) -> Error {
    Error::Usd(error.to_string())
}

fn frame(pos: gf::Vec3f, rot: gf::Quatf) -> Transform {
    let xyzw = [rot.x, rot.y, rot.z, rot.w].map(f64::from);
    Transform::from_translation_quaternion([pos.x, pos.y, pos.z].map(f64::from), xyzw)
}

/// The turn that puts a shape's own z (the filter's cylinder axis) on `axis`.
fn along(axis: [f64; 3]) -> Transform {
    if axis[0] == 1.0 {
        Transform::from_axis_angle([0.0, 1.0, 0.0], std::f64::consts::FRAC_PI_2)
    } else if axis[1] == 1.0 {
        Transform::from_axis_angle([1.0, 0.0, 0.0], -std::f64::consts::FRAC_PI_2)
    } else {
        Transform::IDENTITY
    }
}

fn geom_axis(axis: &Axis) -> [f64; 3] {
    match axis {
        Axis::X => [1.0, 0.0, 0.0],
        Axis::Y => [0.0, 1.0, 0.0],
        Axis::Z => [0.0, 0.0, 1.0],
    }
}

fn joint_axis(axis: &JointAxis) -> [f64; 3] {
    match axis {
        JointAxis::X => [1.0, 0.0, 0.0],
        JointAxis::Y => [0.0, 1.0, 0.0],
        JointAxis::Z => [0.0, 0.0, 1.0],
    }
}

/// A collider's shape in the filter's terms and the turn onto its axis, or the geometry's name when unsupported.
fn shape(geometry: &desc::Geometry) -> Result<(Shape, Transform), String> {
    let f = f64::from;
    Ok(match geometry {
        desc::Geometry::Cube { half_extents } => {
            (Shape::Box { half: [half_extents.x, half_extents.y, half_extents.z].map(|h| f(h).abs()) }, Transform::IDENTITY)
        }
        desc::Geometry::Cylinder { radius, half_height, axis } => {
            (Shape::Cylinder { radius: f(*radius), half_length: f(*half_height) }, along(geom_axis(axis)))
        }
        // the caps reach a radius past the half height
        desc::Geometry::Capsule { radius, half_height, axis } => (
            Shape::Cylinder { radius: f(*radius), half_length: f(*half_height) + f(*radius) },
            along(geom_axis(axis)),
        ),
        desc::Geometry::Sphere { radius } => (Shape::Sphere { radius: f(*radius) }, Transform::IDENTITY),
        other => return Err(format!("{other:?}").split([' ', '{', '(']).next().unwrap_or("unknown").to_string()),
    })
}

/// The last element of a prim path: the name links and joints go by.
fn name(path: &sdf::Path) -> String {
    let text = path.to_string();
    text.rsplit('/').next().unwrap_or(&text).to_string()
}

pub(crate) fn parse(usda: &str) -> Result<Urdf, Error> {
    let layer = sdf::Layer::from_bytes("hardware.usda", usda.as_bytes().to_vec()).map_err(usd_error)?;
    let stage = usd::Stage::builder()
        .schema_registry(openusd_schemas::schema_registry())
        .open_layer(layer)
        .map_err(usd_error)?;
    let options = physics::ParseOptions { include: vec![sdf::Path::abs_root()], ..Default::default() };
    let parsed = physics::parse(&stage, &options).map_err(usd_error)?;
    let mut model = Urdf::default();
    for body in &parsed.rigid_bodies {
        let link = name(&body.path);
        if model.links.contains(&link) {
            return Err(Error::Usd(format!("two rigid bodies named {link:?}")));
        }
        model.links.push(link);
    }
    for collider in &parsed.shapes {
        // a static collider (no body) is not part of the robot
        let Some(body) = &collider.rigid_body else {
            continue;
        };
        let body_from_collider = frame(collider.local_pos, collider.local_rot);
        model.collisions.push(match shape(&collider.geometry) {
            Ok((shape, turn)) => Collision { link: name(body), origin: body_from_collider.then(&turn), shape: Ok(shape) },
            Err(geometry) => Collision { link: name(body), origin: body_from_collider, shape: Err(geometry) },
        });
    }
    for joint in &parsed.joints {
        let joint_name = name(&joint.path);
        let what = format!("joint {joint_name:?}");
        let (kind, axis) = match &joint.kind {
            desc::JointKind::Revolute { axis, .. } => (JointKind::Revolute, joint_axis(axis)),
            desc::JointKind::Prismatic { axis, .. } => (JointKind::Prismatic, joint_axis(axis)),
            desc::JointKind::Fixed => (JointKind::Fixed, [1.0, 0.0, 0.0]),
            _ => (JointKind::Unsupported, [1.0, 0.0, 0.0]),
        };
        let body = |path: &Option<sdf::Path>, which: &str| {
            path.as_ref().map(name).ok_or_else(|| Error::Usd(format!("{what}: no {which}")))
        };
        if model.joints.iter().any(|j| j.name == joint_name) {
            return Err(Error::Usd(format!("two joints named {joint_name:?}")));
        }
        model.joints.push(Joint {
            type_name: format!("{:?}", joint.kind).split([' ', '{']).next().unwrap_or("").to_string(),
            kind,
            parent: body(&joint.body0, "body0")?,
            child: body(&joint.body1, "body1")?,
            origin: frame(joint.local_pos0, joint.local_rot0),
            child_offset: frame(joint.local_pos1, joint.local_rot1).inverse(),
            axis,
            mimic: None,
            name: joint_name,
        });
    }
    Ok(model)
}
