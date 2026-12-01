//! A body kept posed from a stream of joint states, for masking clouds taken at any instant.

use std::collections::{HashMap, VecDeque};

use crate::{Body, Error, Transform};

/// Joint positions over time: each state's stamp (s) and its named positions.
#[derive(Debug, Clone)]
pub struct JointHistory {
    states: VecDeque<(f64, HashMap<String, f64>)>,
    keep_s: f64,
}

impl JointHistory {
    /// Keeps states back to `keep_s` before the newest one (the newest is always kept).
    pub fn new(keep_s: f64) -> JointHistory {
        JointHistory {
            states: VecDeque::new(),
            keep_s: keep_s.max(0.0),
        }
    }

    /// Adds a state; false (and nothing kept) for a non-finite stamp or no finite position.
    pub fn push(&mut self, stamp: f64, positions: impl IntoIterator<Item = (String, f64)>) -> bool {
        if !stamp.is_finite() {
            return false;
        }
        let positions: HashMap<String, f64> = positions.into_iter().filter(|(_, q)| q.is_finite()).collect();
        if positions.is_empty() {
            return false;
        }
        // states arrive in order; a late one is placed where it belongs
        let at = self.states.partition_point(|(t, _)| *t <= stamp);
        self.states.insert(at, (stamp, positions));
        let newest = self.states.back().map_or(stamp, |(t, _)| *t);
        while self.states.len() > 1 && self.states.front().is_some_and(|(t, _)| *t < newest - self.keep_s) {
            self.states.pop_front();
        }
        true
    }

    pub fn len(&self) -> usize {
        self.states.len()
    }

    pub fn is_empty(&self) -> bool {
        self.states.is_empty()
    }

    /// Positions at `stamp`: interpolated between the states around it, else the nearest end (a robot that only
    /// republishes a fixed pose now and then is still posed); None with no state at all.
    pub fn at(&self, stamp: f64) -> Option<HashMap<String, f64>> {
        let after = self.states.partition_point(|(t, _)| *t < stamp);
        let next = self.states.get(after);
        let Some((t0, q0)) = after.checked_sub(1).and_then(|i| self.states.get(i)) else {
            return next.or(self.states.back()).map(|(_, q)| q.clone());
        };
        let Some((t1, q1)) = next else {
            return Some(q0.clone());
        };
        if *t1 <= *t0 {
            return Some(q1.clone());
        }
        let along = ((stamp - t0) / (t1 - t0)).clamp(0.0, 1.0);
        let mut out = q0.clone();
        for (name, b) in q1 {
            out.entry(name.clone())
                .and_modify(|a| *a += (b - *a) * along)
                .or_insert(*b);
        }
        Some(out)
    }
}

/// A body masked in one frame (the cloud's), posed at the joint state of each cloud's instant.
#[derive(Debug, Clone)]
pub struct BodyMask {
    body: Body,
    root_from_frame: Transform,
    joints: JointHistory,
}

impl BodyMask {
    /// `root_from_frame`: the clouds' frame in the URDF root link (identity when they are in the root).
    pub fn new(body: Body, root_from_frame: Transform, keep_s: f64) -> BodyMask {
        BodyMask {
            body,
            root_from_frame,
            joints: JointHistory::new(keep_s),
        }
    }

    pub fn body(&self) -> &Body {
        &self.body
    }

    pub fn joints(&self) -> &JointHistory {
        &self.joints
    }

    pub fn push_joint_state(&mut self, stamp: f64, positions: impl IntoIterator<Item = (String, f64)>) -> bool {
        self.joints.push(stamp, positions)
    }

    /// One flag per point (in the clouds' frame at `stamp`), true where it is on the body. A body that needs
    /// joints is posed only once a joint state has arrived; one that needs none is posed at once.
    pub fn on_body(&self, stamp: f64, points: &[[f64; 3]]) -> Result<Vec<bool>, Error> {
        let positions = self.joints.at(stamp);
        if positions.is_none() && self.body.needed_joints().next().is_some() {
            return Err(Error::MissingJoint("(no joint state yet)".into()));
        }
        let positions = positions.unwrap_or_default();
        let posed = self.body.pose(|j| positions.get(j).copied(), &self.root_from_frame)?;
        Ok(posed.mask(points, |p| *p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Options;

    fn state(q: f64) -> Vec<(String, f64)> {
        vec![("hip".to_string(), q)]
    }

    #[test]
    fn history_interpolates_between_states_and_holds_the_ends() {
        let mut h = JointHistory::new(10.0);
        assert!(h.at(0.0).is_none());
        assert!(h.push(1.0, state(0.0)));
        assert!(h.push(2.0, state(1.0)));
        assert_eq!(h.at(1.5).unwrap()["hip"], 0.5);
        // after the newest (a pose republished once a second): the newest
        assert_eq!(h.at(9.0).unwrap()["hip"], 1.0);
        // before the oldest: the oldest
        assert_eq!(h.at(0.0).unwrap()["hip"], 0.0);
    }

    #[test]
    fn history_prunes_but_keeps_the_newest_and_refuses_junk() {
        let mut h = JointHistory::new(1.0);
        for t in 0..10 {
            h.push(t as f64, state(t as f64));
        }
        assert_eq!(h.len(), 2);
        assert!(!h.push(f64::NAN, state(0.0)));
        assert!(!h.push(11.0, state(f64::INFINITY)));
        // a late state is put in order
        h.push(8.5, state(100.0));
        assert_eq!(h.at(8.5).unwrap()["hip"], 100.0);
    }

    const LEG: &str = r#"<robot name="r">
      <link name="base"/>
      <link name="leg"><collision><origin xyz="0 0 -0.5"/><geometry><box size="0.2 0.2 1"/></geometry></collision></link>
      <joint name="hip" type="revolute"><parent link="base"/><child link="leg"/><axis xyz="0 1 0"/>
        <limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
    </robot>"#;

    #[test]
    fn mask_poses_the_leg_at_the_cloud_instant() {
        let body = Body::from_urdf(LEG, &Options { padding_m: 0.0, links: None }).unwrap();
        let mut mask = BodyMask::new(body, Transform::IDENTITY, 10.0);
        // needs the hip: nothing until a joint state arrives
        assert!(mask.on_body(0.0, &[[0.0, 0.0, -0.5]]).is_err());
        mask.push_joint_state(0.0, state(0.0));
        mask.push_joint_state(1.0, state(std::f64::consts::FRAC_PI_2));
        // leg straight down at t=0, swung a quarter turn about +y (to -x) at t=1
        assert_eq!(mask.on_body(0.0, &[[0.0, 0.0, -0.5], [0.5, 0.0, 0.0]]).unwrap(), [true, false]);
        assert_eq!(mask.on_body(1.0, &[[0.0, 0.0, -0.5], [-0.5, 0.0, 0.0]]).unwrap(), [false, true]);
    }
}
