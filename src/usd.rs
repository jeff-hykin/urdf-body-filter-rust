//! The parts of a USD layer (.usda text) the filter reads: rigid bodies' collision primitives and the physics joints.

use std::collections::HashMap;

use crate::shape::Shape;
use crate::transform::Transform;
use crate::urdf::{Collision, Joint, JointKind, Urdf};
use crate::Error;

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Word(String),
    Text(String),
    Path(String),
    Asset(String),
    Punct(char),
    Newline,
}

fn tokens(text: &str) -> Result<Vec<Token>, Error> {
    let mut out = Vec::new();
    let mut chars = text.chars().peekable();
    let until = |chars: &mut std::iter::Peekable<std::str::Chars>, end: char, what: &str| -> Result<String, Error> {
        let mut s = String::new();
        loop {
            match chars.next() {
                Some(c) if c == end => return Ok(s),
                Some('\\') if end == '"' => s.extend(chars.next()),
                Some(c) => s.push(c),
                None => return Err(Error::Usd(format!("unterminated {what}"))),
            }
        }
    };
    while let Some(c) = chars.next() {
        match c {
            '\n' => out.push(Token::Newline),
            c if c.is_whitespace() => {}
            '#' => {
                while chars.peek().is_some_and(|&c| c != '\n') {
                    chars.next();
                }
            }
            '"' => out.push(Token::Text(until(&mut chars, '"', "string")?)),
            '<' => out.push(Token::Path(until(&mut chars, '>', "path")?)),
            '@' => out.push(Token::Asset(until(&mut chars, '@', "asset path")?)),
            '(' | ')' | '{' | '}' | '[' | ']' | '=' | ',' => out.push(Token::Punct(c)),
            c => {
                let mut word = String::from(c);
                while let Some(&n) = chars.peek() {
                    if n.is_whitespace() || "()[]{}=,\"<@#".contains(n) {
                        break;
                    }
                    word.push(n);
                    chars.next();
                }
                out.push(Token::Word(word));
            }
        }
    }
    Ok(out)
}

#[derive(Debug, Default)]
struct Prim {
    kind: String,
    name: String,
    schemas: Vec<String>,
    attributes: HashMap<String, Vec<Token>>,
    children: Vec<Prim>,
}

struct Parser {
    tokens: Vec<Token>,
    at: usize,
}

impl Parser {
    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.at)
    }

    fn next(&mut self) -> Option<Token> {
        let t = self.tokens.get(self.at).cloned();
        self.at += 1;
        t
    }

    fn skip_newlines(&mut self) {
        while self.peek() == Some(&Token::Newline) {
            self.at += 1;
        }
    }

    /// A value up to the newline (or `stop`) outside brackets.
    fn value(&mut self, stop: Option<char>) -> Vec<Token> {
        let mut depth = 0usize;
        let mut value = Vec::new();
        while let Some(t) = self.peek() {
            match t {
                Token::Newline if depth == 0 => break,
                Token::Punct(c) if depth == 0 && Some(*c) == stop => break,
                Token::Punct('(' | '[' | '{') => depth += 1,
                Token::Punct(')' | ']' | '}') => {
                    if depth == 0 {
                        break;
                    }
                    depth -= 1;
                }
                _ => {}
            }
            value.extend(self.next());
        }
        value
    }

    /// `( key = value ... )` after a prim's name: only apiSchemas is kept.
    fn metadata(&mut self, prim: &mut Prim) {
        loop {
            self.skip_newlines();
            match self.peek() {
                Some(Token::Punct(')')) | None => {
                    self.next();
                    return;
                }
                _ => {}
            }
            let mut key = Vec::new();
            while let Some(Token::Word(w)) = self.peek() {
                key.push(w.clone());
                self.next();
            }
            if self.peek() == Some(&Token::Punct('=')) {
                self.next();
            }
            let value = self.value(Some(')'));
            if key.last().is_some_and(|k| k == "apiSchemas") {
                prim.schemas.extend(value.into_iter().filter_map(|t| match t {
                    Token::Text(s) => Some(s),
                    _ => None,
                }));
            }
        }
    }

    /// Items up to `}` (or the end): child prims and attributes.
    fn body(&mut self, prim: &mut Prim) -> Result<(), Error> {
        loop {
            self.skip_newlines();
            match self.peek() {
                None => return Ok(()),
                Some(Token::Punct('}')) => {
                    self.next();
                    return Ok(());
                }
                Some(Token::Word(w)) if matches!(w.as_str(), "def" | "over" | "class") => {
                    self.next();
                    prim.children.push(self.prim()?);
                }
                Some(Token::Punct('(')) => {
                    // the layer's own metadata
                    self.next();
                    let mut ignored = Prim::default();
                    self.metadata(&mut ignored);
                }
                _ => {
                    let mut words = Vec::new();
                    loop {
                        match self.peek() {
                            Some(Token::Word(w)) => {
                                words.push(w.clone());
                                self.next();
                            }
                            // an array type's [] (token[], double[])
                            Some(Token::Punct('[')) if self.tokens.get(self.at + 1) == Some(&Token::Punct(']')) => {
                                self.at += 2;
                            }
                            _ => break,
                        }
                    }
                    let value = if self.peek() == Some(&Token::Punct('=')) {
                        self.next();
                        self.value(None)
                    } else {
                        self.value(None);
                        Vec::new()
                    };
                    match words.last() {
                        Some(name) => {
                            prim.attributes.insert(name.clone(), value);
                        }
                        // a stray token: skip it so the parse moves on
                        None => {
                            self.next();
                        }
                    }
                }
            }
        }
    }

    /// `def [Type] "name" [( metadata )] { body }`, after `def`.
    fn prim(&mut self) -> Result<Prim, Error> {
        let mut prim = Prim::default();
        if let Some(Token::Word(kind)) = self.peek() {
            prim.kind = kind.clone();
            self.next();
        }
        match self.next() {
            Some(Token::Text(name)) => prim.name = name,
            other => return Err(Error::Usd(format!("a prim without a name ({other:?})"))),
        }
        self.skip_newlines();
        if self.peek() == Some(&Token::Punct('(')) {
            self.next();
            self.metadata(&mut prim);
        }
        self.skip_newlines();
        match self.next() {
            Some(Token::Punct('{')) => self.body(&mut prim)?,
            other => return Err(Error::Usd(format!("prim {:?}: expected {{, got {other:?}", prim.name))),
        }
        Ok(prim)
    }
}

fn numbers(value: &[Token]) -> Vec<f64> {
    value
        .iter()
        .filter_map(|t| match t {
            Token::Word(w) => w.parse().ok(),
            _ => None,
        })
        .collect()
}

fn fixed<const N: usize>(prim: &Prim, attribute: &str) -> Result<Option<[f64; N]>, Error> {
    let Some(value) = prim.attributes.get(attribute) else {
        return Ok(None);
    };
    let values = numbers(value);
    let n = values.len();
    values
        .try_into()
        .map(Some)
        .map_err(|_| Error::Usd(format!("prim {:?} {attribute}: expected {N} numbers, got {n}", prim.name)))
}

fn text(prim: &Prim, attribute: &str) -> Option<String> {
    prim.attributes.get(attribute)?.iter().find_map(|t| match t {
        Token::Text(s) | Token::Path(s) => Some(s.clone()),
        _ => None,
    })
}

fn axis(prim: &Prim, attribute: &str) -> Result<[f64; 3], Error> {
    match text(prim, attribute).as_deref().unwrap_or("Z") {
        "X" => Ok([1.0, 0.0, 0.0]),
        "Y" => Ok([0.0, 1.0, 0.0]),
        "Z" => Ok([0.0, 0.0, 1.0]),
        other => Err(Error::Usd(format!("prim {:?} {attribute}: unknown axis {other:?}", prim.name))),
    }
}

/// `(w, x, y, z)` as USD writes a quatf / quatd.
fn rotation(wxyz: [f64; 4]) -> Transform {
    let [w, x, y, z] = wxyz;
    Transform::from_translation_quaternion([0.0; 3], [x, y, z, w])
}

/// The prim's local transform (its xformOpOrder, first op outermost) and the scale it ends with.
fn local(prim: &Prim) -> Result<(Transform, [f64; 3]), Error> {
    let order: Vec<String> = prim
        .attributes
        .get("xformOpOrder")
        .map(|v| {
            v.iter()
                .filter_map(|t| match t {
                    Token::Text(s) => Some(s.clone()),
                    _ => None,
                })
                .collect()
        })
        .unwrap_or_default();
    let mut transform = Transform::IDENTITY;
    let mut scale = [1.0; 3];
    for op in &order {
        let base = op.split(':').take(2).collect::<Vec<_>>().join(":");
        let step = match base.as_str() {
            "xformOp:transform" => {
                let m = numbers(prim.attributes.get(op.as_str()).map_or(&[][..], |v| v));
                if m.len() != 16 {
                    return Err(Error::Usd(format!("prim {:?} {op}: expected 16 numbers", prim.name)));
                }
                // USD matrices act on row vectors: the rotation is the transpose, the translation the last row
                Transform {
                    rotation: std::array::from_fn(|i| std::array::from_fn(|j| m[j * 4 + i])),
                    translation: [m[12], m[13], m[14]],
                }
            }
            "xformOp:translate" => Transform::from_translation(fixed(prim, op)?.unwrap_or([0.0; 3])),
            "xformOp:orient" => rotation(fixed(prim, op)?.unwrap_or([1.0, 0.0, 0.0, 0.0])),
            "xformOp:scale" => {
                let s: [f64; 3] = fixed(prim, op)?.unwrap_or([1.0; 3]);
                scale = std::array::from_fn(|i| scale[i] * s[i]);
                continue;
            }
            _ => return Err(Error::Usd(format!("prim {:?}: unsupported {op}", prim.name))),
        };
        transform = transform.then(&step);
    }
    Ok((transform, scale))
}

fn size(prim: &Prim, value: f64, name: &str) -> Result<f64, Error> {
    if value.is_finite() && value >= 0.0 {
        Ok(value)
    } else {
        Err(Error::Usd(format!("prim {:?}: {name} must be finite and >= 0, got {value}", prim.name)))
    }
}

/// A collision prim's shape in its own frame, and the turn that puts the shape's z on the prim's axis.
fn shape(prim: &Prim, scale: [f64; 3]) -> Result<Result<(Shape, Transform), String>, Error> {
    let number = |name: &str, default: f64| -> Result<f64, Error> {
        Ok(fixed::<1>(prim, name)?.map_or(default, |[v]| v))
    };
    let along = |axis: [f64; 3]| -> Transform {
        // the shape's z onto the axis: x by +90 deg about y, y by -90 deg about x
        if axis[0] == 1.0 {
            Transform::from_axis_angle([0.0, 1.0, 0.0], std::f64::consts::FRAC_PI_2)
        } else if axis[1] == 1.0 {
            Transform::from_axis_angle([1.0, 0.0, 0.0], -std::f64::consts::FRAC_PI_2)
        } else {
            Transform::IDENTITY
        }
    };
    Ok(match prim.kind.as_str() {
        "Cube" => {
            let half = size(prim, number("size", 2.0)?, "size")? / 2.0;
            Ok((Shape::Box { half: scale.map(|s| s.abs() * half) }, Transform::IDENTITY))
        }
        "Cylinder" | "Capsule" => {
            let axis = axis(prim, "axis")?;
            let radius = size(prim, number("radius", 1.0)?, "radius")?;
            let height = size(prim, number("height", 2.0)?, "height")?;
            // a capsule's caps reach radius past its height
            let half_length = if prim.kind == "Capsule" { height / 2.0 + radius } else { height / 2.0 };
            let along_axis = |s: [f64; 3]| s.iter().zip(axis).map(|(s, a)| s.abs() * a).sum::<f64>();
            let across = scale.iter().zip(axis).filter(|(_, a)| *a == 0.0).map(|(s, _)| s.abs()).fold(0.0, f64::max);
            Ok((
                Shape::Cylinder { radius: radius * across, half_length: half_length * along_axis(scale) },
                along(axis),
            ))
        }
        "Sphere" => {
            let radius = size(prim, number("radius", 1.0)?, "radius")?;
            Ok((Shape::Sphere { radius: radius * scale.iter().map(|s| s.abs()).fold(0.0, f64::max) }, Transform::IDENTITY))
        }
        other => Err(other.to_string()),
    })
}

fn is_link(prim: &Prim) -> bool {
    prim.schemas.iter().any(|s| s == "PhysicsRigidBodyAPI" || s == "PhysicsArticulationRootAPI")
}

fn last(path: &str) -> String {
    path.rsplit('/').next().unwrap_or(path).to_string()
}

fn walk(prim: &Prim, link: Option<&str>, link_from_prim: Transform, model: &mut Urdf) -> Result<(), Error> {
    let (local, scale) = local(prim)?;
    let (link, link_from_prim): (Option<String>, Transform) = if is_link(prim) {
        if model.links.contains(&prim.name) {
            return Err(Error::Usd(format!("two rigid bodies named {:?}", prim.name)));
        }
        model.links.push(prim.name.clone());
        (Some(prim.name.clone()), Transform::IDENTITY)
    } else {
        (link.map(str::to_string), link_from_prim.then(&local))
    };
    if prim.schemas.iter().any(|s| s == "PhysicsCollisionAPI") {
        if let Some(link) = &link {
            let placed = shape(prim, scale)?;
            model.collisions.push(match placed {
                Ok((shape, turn)) => Collision { link: link.clone(), origin: link_from_prim.then(&turn), shape: Ok(shape) },
                Err(kind) => Collision { link: link.clone(), origin: link_from_prim, shape: Err(kind) },
            });
        }
    }
    let kind = match prim.kind.as_str() {
        "PhysicsRevoluteJoint" => Some(JointKind::Revolute),
        "PhysicsPrismaticJoint" => Some(JointKind::Prismatic),
        "PhysicsFixedJoint" => Some(JointKind::Fixed),
        "PhysicsSphericalJoint" | "PhysicsDistanceJoint" | "PhysicsJoint" => Some(JointKind::Unsupported),
        _ => None,
    };
    if let Some(kind) = kind {
        let what = format!("joint {:?}", prim.name);
        let body = |rel: &str| text(prim, rel).map(|p| last(&p)).ok_or_else(|| Error::Usd(format!("{what}: no {rel}")));
        let frame = |pos: &str, rot: &str| -> Result<Transform, Error> {
            let translation = Transform::from_translation(fixed(prim, pos)?.unwrap_or([0.0; 3]));
            Ok(translation.then(&rotation(fixed(prim, rot)?.unwrap_or([1.0, 0.0, 0.0, 0.0]))))
        };
        if model.joints.iter().any(|j| j.name == prim.name) {
            return Err(Error::Usd(format!("two joints named {:?}", prim.name)));
        }
        model.joints.push(Joint {
            name: prim.name.clone(),
            type_name: prim.kind.clone(),
            kind,
            parent: body("physics:body0")?,
            child: body("physics:body1")?,
            origin: frame("physics:localPos0", "physics:localRot0")?,
            child_offset: frame("physics:localPos1", "physics:localRot1")?.inverse(),
            axis: axis(prim, "physics:axis")?,
            mimic: None,
        });
    }
    for child in &prim.children {
        walk(child, link.as_deref(), link_from_prim, model)?;
    }
    Ok(())
}

pub(crate) fn parse(text: &str) -> Result<Urdf, Error> {
    let mut parser = Parser { tokens: tokens(text)?, at: 0 };
    let mut root = Prim::default();
    parser.body(&mut root)?;
    let mut model = Urdf::default();
    for prim in &root.children {
        walk(prim, None, Transform::IDENTITY, &mut model)?;
    }
    Ok(model)
}
