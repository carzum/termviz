use crate::ros::types::{Quaternion, Time, Transform, TransformStamped, Vector3};
use crate::transformation::ros_transform_to_isometry;
use nalgebra::geometry::Isometry3;
use std::collections::HashMap;
use std::sync::RwLock;
use std::time::Instant;

#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct TfError(pub String);

pub trait TfClient: Send + Sync {
    fn lookup_transform(
        &self,
        target_frame: &str,
        source_frame: &str,
        time: Time,
    ) -> Result<TransformStamped, TfError>;
}

/// ROS 1 nodes sometimes write `/map` for the frame `map`.
fn without_slash(frame: &str) -> &str {
    frame.strip_prefix('/').unwrap_or(frame)
}

struct TfEdge {
    parent: String,
    child_to_parent: Isometry3<f64>,
    /// None for a static transform, which never gets old.
    received_at: Option<Instant>,
}

/// Keeps the last transform between each frame and its parent.
pub struct TfBuffer {
    /// The key is the child frame. A frame has only one parent, so the last one wins.
    edges: RwLock<HashMap<String, TfEdge>>,
}

/// A frame seen from another one, with the arrival time of the oldest transform between them.
type TfLink = (String, Isometry3<f64>, Option<Instant>);

fn oldest(a: Option<Instant>, b: Option<Instant>) -> Option<Instant> {
    match (a, b) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    }
}

impl TfBuffer {
    pub fn new() -> Self {
        Self {
            edges: RwLock::new(HashMap::new()),
        }
    }

    /// Stores transforms given as (parent, child, transform).
    /// `received_at` is None for static transforms.
    pub fn insert(
        &self,
        transforms: impl Iterator<Item = (String, String, Transform)>,
        received_at: Option<Instant>,
    ) {
        let mut edges = self.edges.write().unwrap();
        for (parent, child, transform) in transforms {
            let edge = TfEdge {
                parent: without_slash(&parent).to_string(),
                child_to_parent: ros_transform_to_isometry(&transform),
                received_at,
            };
            edges.insert(without_slash(&child).to_string(), edge);
        }
    }

    /// Returns the frame and all its ancestors, with the transforms from the frame to them.
    fn ancestors(edges: &HashMap<String, TfEdge>, frame: &str) -> Vec<TfLink> {
        let mut chain: Vec<TfLink> = vec![(
            without_slash(frame).to_string(),
            Isometry3::identity(),
            None,
        )];
        while let Some(edge) = edges.get(&chain[chain.len() - 1].0) {
            if chain.iter().any(|(name, _, _)| name == &edge.parent) {
                break; // A loop is not a valid TF tree.
            }
            let (_, iso, received_at) = &chain[chain.len() - 1];
            let link = (
                edge.parent.clone(),
                edge.child_to_parent * iso,
                oldest(*received_at, edge.received_at),
            );
            chain.push(link);
        }
        chain
    }

    fn lookup_iso(&self, target: &str, source: &str) -> Option<(Isometry3<f64>, Option<Instant>)> {
        let edges = self.edges.read().unwrap();
        let from_target = Self::ancestors(&edges, target);
        // The first common ancestor connects the two frames.
        Self::ancestors(&edges, source)
            .iter()
            .find_map(|(name, source_to_common, source_time)| {
                let (_, target_to_common, target_time) =
                    from_target.iter().find(|(other, _, _)| other == name)?;
                Some((
                    target_to_common.inverse() * source_to_common,
                    oldest(*source_time, *target_time),
                ))
            })
    }
}

impl TfClient for TfBuffer {
    fn lookup_transform(
        &self,
        target_frame: &str,
        source_frame: &str,
        _time: Time,
    ) -> Result<TransformStamped, TfError> {
        let (iso, received_at) = self
            .lookup_iso(target_frame, source_frame)
            .ok_or_else(|| TfError(format!("No transform {source_frame} -> {target_frame}")))?;

        // Convert isometry back to Transform
        let t = iso.translation.vector;
        let q = iso.rotation.quaternion();

        Ok(TransformStamped {
            parent_frame: target_frame.to_string(),
            child_frame: source_frame.to_string(),
            stamp: Time::zero(),
            age: received_at.map(|time| time.elapsed()),
            transform: Transform {
                translation: Vector3 {
                    x: t.x,
                    y: t.y,
                    z: t.z,
                },
                rotation: Quaternion {
                    x: q.i,
                    y: q.j,
                    z: q.k,
                    w: q.w,
                },
            },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn add(tf: &TfBuffer, parent: &str, child: &str, x: f64, received_at: Option<Instant>) {
        let mut transform = Transform::default();
        transform.translation.x = x;
        transform.rotation.w = 1.0;
        let link = (parent.to_string(), child.to_string(), transform);
        tf.insert(std::iter::once(link), received_at);
    }

    #[test]
    fn lookup_follows_the_tree_and_reports_the_oldest_transform() {
        let tf = TfBuffer::new();
        let old = Instant::now();
        let new = old + std::time::Duration::from_secs(1);
        add(&tf, "map", "odom", 10.0, Some(old));
        add(&tf, "odom", "base", 1.0, Some(new));
        add(&tf, "base", "laser", 0.5, None);
        add(&tf, "base", "camera", 0.25, None);
        let x = |target: &str, source: &str| {
            tf.lookup_iso(target, source)
                .map(|(iso, time)| (iso.translation.x, time))
        };
        assert_eq!(x("map", "map"), Some((0.0, None)));
        assert_eq!(x("map", "laser"), Some((11.5, Some(old))));
        assert_eq!(x("laser", "map"), Some((-11.5, Some(old))));
        assert_eq!(x("odom", "base"), Some((1.0, Some(new))));
        assert_eq!(x("camera", "laser"), Some((0.25, None)));
        assert_eq!(x("map", "unknown"), None);
        assert_eq!(x("/map", "/laser"), x("map", "laser"));

        add(&tf, "map", "base", 7.0, Some(new)); // new parent
        assert_eq!(x("map", "laser"), Some((7.5, Some(new))));
        assert_eq!(x("odom", "laser"), Some((-2.5, Some(old))));

        add(&tf, "laser", "map", 0.0, None); // loop
        assert_eq!(x("map", "unknown"), None);
    }
}
