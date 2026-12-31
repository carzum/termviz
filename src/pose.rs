use crate::config::{Color, PoseListenerConfig};
use crate::ros;
use crate::ros::tf::TfClient;
use crate::ros::types;
use crate::transformation::{ros_pose_to_isometry, ros_transform_to_isometry};
use nalgebra::geometry::{Isometry3, Point3};
use ratatui::style;
use ratatui::widgets::canvas::Line;
use std::option::Option;
use std::sync::{Arc, RwLock};

/// Returns the poses in the static frame, or None if TF does not know their frame.
fn to_static_frame<'a>(
    tf: &dyn TfClient,
    static_frame: &str,
    header: &types::Header,
    poses: impl Iterator<Item = &'a types::Pose>,
) -> Option<Vec<Isometry3<f64>>> {
    // Some publishers leave the frame empty. Their poses are taken as they are.
    let frame_to_static = if header.frame_id.is_empty() {
        Isometry3::identity()
    } else {
        let tf = tf.lookup_transform(static_frame, &header.frame_id, header.stamp);
        ros_transform_to_isometry(&tf.ok()?.transform)
    };
    Some(
        poses
            .map(|pose| frame_to_static * ros_pose_to_isometry(pose))
            .collect(),
    )
}

fn pose_to_arrow(pose: &Isometry3<f64>, length: f64, color: &Color) -> Vec<Line> {
    let mut lines: Vec<Line> = Vec::new();
    let tui_color = style::Color::Rgb(color.r, color.g, color.b);
    let pt1 = pose.transform_point(&Point3::new(0.0, 0.0, 0.0));
    let pt2 = pose.transform_point(&Point3::new(length, 0.0, 0.0));
    lines.push(Line {
        x1: pt1.x,
        y1: pt1.y,
        x2: pt2.x,
        y2: pt2.y,
        color: tui_color,
    });
    let pt_left = pose.transform_point(&Point3::new(length / 4.0 * 2.0, length / 4.0, 0.0));
    lines.push(Line {
        x1: pt2.x,
        y1: pt2.y,
        x2: pt_left.x,
        y2: pt_left.y,
        color: tui_color,
    });
    let pt_right = pose.transform_point(&Point3::new(length / 4.0 * 2.0, -length / 4.0, 0.0));
    lines.push(Line {
        x1: pt2.x,
        y1: pt2.y,
        x2: pt_right.x,
        y2: pt_right.y,
        color: tui_color,
    });
    lines
}

fn pose_to_axes(pose: &Isometry3<f64>, length: f64) -> Vec<Line> {
    let mut lines: Vec<Line> = Vec::new();
    let origin = pose.transform_point(&Point3::new(0.0, 0.0, 0.0));
    let x_axis = pose.transform_point(&Point3::new(length, 0.0, 0.0));
    let y_axis = pose.transform_point(&Point3::new(0.0, length, 0.0));
    let z_axis = pose.transform_point(&Point3::new(0.0, 0.0, length));
    lines.push(Line {
        x1: origin.x,
        y1: origin.y,
        x2: x_axis.x,
        y2: x_axis.y,
        color: style::Color::Red,
    });
    lines.push(Line {
        x1: origin.x,
        y1: origin.y,
        x2: y_axis.x,
        y2: y_axis.y,
        color: style::Color::Green,
    });
    lines.push(Line {
        x1: origin.x,
        y1: origin.y,
        x2: z_axis.x,
        y2: z_axis.y,
        color: style::Color::Blue,
    });
    lines
}

fn poses_to_lines(poses: &[Isometry3<f64>], color: &Color) -> Vec<Line> {
    poses
        .windows(2)
        .map(|w| {
            let p0 = w[0].transform_point(&Point3::new(0.0, 0.0, 0.0));
            let p1 = w[1].transform_point(&Point3::new(0.0, 0.0, 0.0));
            Line {
                x1: p0.x,
                y1: p0.y,
                x2: p1.x,
                y2: p1.y,
                color: style::Color::Rgb(color.r, color.g, color.b),
            }
        })
        .collect()
}

fn poses_in_style(poses: &[Isometry3<f64>], config: &PoseListenerConfig) -> Vec<Line> {
    match config.style.as_str() {
        "arrow" => poses
            .iter()
            .flat_map(|p| pose_to_arrow(p, config.length, &config.color))
            .collect(),
        // Older versions accepted only "axes" for PoseStamped.
        "axis" | "axes" => poses
            .iter()
            .flat_map(|p| pose_to_axes(p, config.length))
            .collect(),
        "line" => poses_to_lines(poses, &config.color),
        _ => Vec::new(),
    }
}

pub struct PoseStampedListener {
    config: PoseListenerConfig,
    pose: Arc<RwLock<Option<Isometry3<f64>>>>,
    _subscriber: ros::SubscriptionHandle,
}

impl PoseStampedListener {
    pub fn new(
        config: PoseListenerConfig,
        tf: Arc<dyn TfClient>,
        static_frame: String,
    ) -> PoseStampedListener {
        let pose = Arc::new(RwLock::new(None));
        let cb_pose = pose.clone();
        let sub =
            ros::subscribe_pose_stamped(&config.topic, 2, move |pose_msg: types::PoseStamped| {
                let poses = std::iter::once(&pose_msg.pose);
                if let Some(poses) = to_static_frame(&*tf, &static_frame, &pose_msg.header, poses) {
                    *cb_pose.write().unwrap() = poses.first().copied();
                }
            })
            .unwrap();

        PoseStampedListener {
            config: config,
            pose: pose,
            _subscriber: sub,
        }
    }

    pub fn get_lines(&self) -> Vec<Line> {
        poses_in_style(self.pose.read().unwrap().as_slice(), &self.config)
    }
}

pub struct PoseArrayListener {
    config: PoseListenerConfig,
    poses: Arc<RwLock<Vec<Isometry3<f64>>>>,
    _subscriber: ros::SubscriptionHandle,
}

impl PoseArrayListener {
    pub fn new(
        config: PoseListenerConfig,
        tf: Arc<dyn TfClient>,
        static_frame: String,
    ) -> PoseArrayListener {
        let poses = Arc::new(RwLock::new(Vec::<Isometry3<f64>>::new()));
        let cb_poses = poses.clone();
        let sub =
            ros::subscribe_pose_array(&config.topic, 2, move |pose_array: types::PoseArray| {
                let poses = pose_array.poses.iter();
                if let Some(poses) = to_static_frame(&*tf, &static_frame, &pose_array.header, poses)
                {
                    *cb_poses.write().unwrap() = poses;
                }
            })
            .unwrap();

        PoseArrayListener {
            config: config,
            poses: poses,
            _subscriber: sub,
        }
    }

    pub fn get_lines(&self) -> Vec<Line> {
        poses_in_style(&self.poses.read().unwrap(), &self.config)
    }
}

pub struct PathListener {
    config: PoseListenerConfig,
    poses: Arc<RwLock<Vec<Isometry3<f64>>>>,
    _subscriber: ros::SubscriptionHandle,
}

impl PathListener {
    pub fn new(
        config: PoseListenerConfig,
        tf: Arc<dyn TfClient>,
        static_frame: String,
    ) -> PathListener {
        let poses = Arc::new(RwLock::new(Vec::<Isometry3<f64>>::new()));
        let cb_poses = poses.clone();
        let sub = ros::subscribe_path(&config.topic, 2, move |path: types::Path| {
            let poses = path.poses.iter().map(|p| &p.pose);
            if let Some(poses) = to_static_frame(&*tf, &static_frame, &path.header, poses) {
                *cb_poses.write().unwrap() = poses;
            }
        })
        .unwrap();

        PathListener {
            config: config,
            poses: poses,
            _subscriber: sub,
        }
    }

    pub fn get_lines(&self) -> Vec<Line> {
        poses_in_style(&self.poses.read().unwrap(), &self.config)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app_modes::viewport::tests::tf_at;
    use crate::config::TermvizConfig;
    use crate::ros::tf::TfError;

    #[test]
    fn default_styles_are_drawn() {
        let config = TermvizConfig::default();
        let poses = [Isometry3::identity(), Isometry3::translation(1.0, 0.0, 0.0)];
        for topic in [
            &config.pose_stamped_topics[0],
            &config.pose_array_topics[0],
            &config.path_topics[0],
        ] {
            assert!(!poses_in_style(&poses, topic).is_empty(), "{}", topic.topic);
        }
    }

    #[test]
    fn poses_are_moved_to_the_static_frame() {
        let tf = tf_at(10.0, 0.0);
        let mut pose = types::Pose::default();
        pose.position.x = 1.0;
        pose.orientation.w = 1.0;
        let mut header = types::Header::default();
        let x = |header: &types::Header| {
            to_static_frame(&*tf, "map", header, std::iter::once(&pose))
                .map(|poses| poses[0].translation.x)
        };
        assert_eq!(x(&header), Some(1.0));
        header.frame_id = "odom".to_string();
        assert_eq!(x(&header), Some(11.0));
        *tf.0.lock().unwrap() = Err(TfError("unknown".to_string()));
        assert_eq!(x(&header), None);
    }
}
