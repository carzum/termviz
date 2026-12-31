//! Module dealing with the reception, projection and lifecycle of visualization markers.
//!
//! ROS has a type of message dedicated to visualization: visualization_msgs::Marker.
//! This module allows to subsribe to topics that publish them and project them into the
//! 2D plane. Finally, it takes care of their lifecycle: ADD, DELETE and timeout.
use crate::config::ListenerConfig;
use crate::ros;
use crate::ros::tf::TfClient;
use crate::ros::types;
use crate::transformation::{ros_pose_to_isometry, ros_transform_to_isometry};
use nalgebra::base::Vector3;
use nalgebra::geometry::Isometry3;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::{Arc, RwLock};
use std::time::Instant;

use nalgebra::geometry::Point3;

use ratatui::style::Color;
use ratatui::widgets::canvas::Line;

struct TermvizMarker {
    pub lines: Vec<Line>,
    /// None if the marker stays until it is deleted.
    pub expires_at: Option<Instant>,
}

impl TermvizMarker {
    fn is_alive(&self) -> bool {
        self.expires_at.map_or(true, |time| Instant::now() < time)
    }
}

/// Creates a list of lines from N line strips.
/// # Arguments
/// - `strips`: A vector of vector of points. Each element is a strip, i.e. a single
///             broken line. Each strip has N points that form N-1 lines.
fn from_point_strips(strips: &Vec<Vec<Point3<f64>>>, color: &Color) -> Vec<Line> {
    let mut lines: Vec<Line> = Vec::new();

    for strip in strips {
        let mut previous_point: Option<&Point3<f64>> = None;
        for point in strip {
            if previous_point.is_some() {
                let pp = previous_point.unwrap();
                lines.push(Line {
                    x1: pp.x,
                    y1: pp.y,
                    x2: point.x,
                    y2: point.y,
                    color: *color,
                });
            }
            previous_point = Some(point);
        }
    }

    lines
}

/// Creates the visible lines for a cube.
///
/// If the cube is parallel to the plan, the visible lines are simoffset.y + dimension.y / 2.0y the 4 top ones.
/// Else, we draw all 12 edges.
/// # Arguments:
/// - `dimension`: size of the cube as width, length, height.
/// - `offset`: Offset of the center of the cube in the iso transformation.
/// - `color`: Color of the cube.
/// - `iso`: Base transformation of the cube.
fn parse_cube(
    dimension: &types::Vector3,
    offset: &types::Point,
    color: &ratatui::style::Color,
    iso: &Isometry3<f64>,
) -> Vec<Line> {
    let angles = iso.rotation.euler_angles();

    let mut points_strips: Vec<Vec<Point3<f64>>> = Vec::new();

    let face_top = vec![
        iso.transform_point(&Point3::new(
            offset.x + dimension.x / 2.0,
            offset.y + dimension.y / 2.0,
            offset.z + dimension.z / 2.0,
        )),
        iso.transform_point(&Point3::new(
            offset.x + dimension.x / 2.0,
            offset.y - dimension.y / 2.0,
            offset.z + dimension.z / 2.0,
        )),
        iso.transform_point(&Point3::new(
            offset.x - dimension.x / 2.0,
            offset.y - dimension.y / 2.0,
            offset.z + dimension.z / 2.0,
        )),
        iso.transform_point(&Point3::new(
            offset.x - dimension.x / 2.0,
            offset.y + dimension.y / 2.0,
            offset.z + dimension.z / 2.0,
        )),
        iso.transform_point(&Point3::new(
            offset.x + dimension.x / 2.0,
            offset.y + dimension.y / 2.0,
            offset.z + dimension.z / 2.0,
        )),
    ];
    points_strips.push(face_top);

    if angles.0.abs() > 0.0001 || angles.1.abs() > 0.0001 {
        // Other faces may be visible, render all of them
        let face_bottom = vec![
            iso.transform_point(&Point3::new(
                offset.x + dimension.x / 2.0,
                offset.y + dimension.y / 2.0,
                offset.z - dimension.z / 2.0,
            )),
            iso.transform_point(&Point3::new(
                offset.x + dimension.x / 2.0,
                offset.y - dimension.y / 2.0,
                offset.z - dimension.z / 2.0,
            )),
            iso.transform_point(&Point3::new(
                offset.x - dimension.x / 2.0,
                offset.y - dimension.y / 2.0,
                offset.z - dimension.z / 2.0,
            )),
            iso.transform_point(&Point3::new(
                offset.x - dimension.x / 2.0,
                offset.y + dimension.y / 2.0,
                offset.z - dimension.z / 2.0,
            )),
            iso.transform_point(&Point3::new(
                offset.x + dimension.x / 2.0,
                offset.y + dimension.y / 2.0,
                offset.z - dimension.z / 2.0,
            )),
        ];
        let a = vec![
            iso.transform_point(&Point3::new(
                offset.x + dimension.x / 2.0,
                offset.y + dimension.y / 2.0,
                offset.z + dimension.z / 2.0,
            )),
            iso.transform_point(&Point3::new(
                offset.x + dimension.x / 2.0,
                offset.y + dimension.y / 2.0,
                offset.z - dimension.z / 2.0,
            )),
        ];
        let b = vec![
            iso.transform_point(&Point3::new(
                offset.x - dimension.x / 2.0,
                offset.y + dimension.y / 2.0,
                offset.z + dimension.z / 2.0,
            )),
            iso.transform_point(&Point3::new(
                offset.x - dimension.x / 2.0,
                offset.y + dimension.y / 2.0,
                offset.z - dimension.z / 2.0,
            )),
        ];
        let c = vec![
            iso.transform_point(&Point3::new(
                offset.x + dimension.x / 2.0,
                offset.y - dimension.y / 2.0,
                offset.z + dimension.z / 2.0,
            )),
            iso.transform_point(&Point3::new(
                offset.x + dimension.x / 2.0,
                offset.y - dimension.y / 2.0,
                offset.z - dimension.z / 2.0,
            )),
        ];
        let d = vec![
            iso.transform_point(&Point3::new(
                offset.x - dimension.x / 2.0,
                offset.y - dimension.y / 2.0,
                offset.z + dimension.z / 2.0,
            )),
            iso.transform_point(&Point3::new(
                offset.x - dimension.x / 2.0,
                offset.y - dimension.y / 2.0,
                offset.z - dimension.z / 2.0,
            )),
        ];
        points_strips.extend([face_bottom, a, b, c, d]);
    }

    return from_point_strips(&points_strips, color);
}

fn parse_arrow_msg(
    msg: &types::Marker,
    color: &ratatui::style::Color,
    iso: &Isometry3<f64>,
) -> Vec<Line> {
    let lines = match msg.points.len() {
        0 => {
            let mut lines: Vec<Line> = Vec::new();
            // method 1: Position/Orientation -> scale is the arrow dimension
            let p1 = iso.transform_point(&Point3::new(0.0, 0.0, 0.0));
            let p2 = iso.transform_point(&Point3::new(msg.scale.x, 0.0, 0.0));
            lines.push(Line {
                x1: p1.x,
                y1: p1.y,
                x2: p2.x,
                y2: p2.y,
                color: *color,
            });
            //calculate 2 points representing the end of the head
            let angle = PI / 4.0;
            let r = msg.scale.y / 2.0 / angle.cos();
            let a = PI - angle;
            let b = PI + angle;
            // transform points
            let p3_right =
                iso.transform_point(&Point3::new(msg.scale.x + r * a.cos(), r * a.sin(), 0.0));
            let p3_left =
                iso.transform_point(&Point3::new(msg.scale.x + r * b.cos(), r * b.sin(), 0.0));
            lines.push(Line {
                x1: p2.x,
                y1: p2.y,
                x2: p3_right.x,
                y2: p3_right.y,
                color: *color,
            });
            lines.push(Line {
                x1: p2.x,
                y1: p2.y,
                x2: p3_left.x,
                y2: p3_left.y,
                color: *color,
            });
            lines
        }
        2 => {
            // method 2: Start/End Pose -> 2 points controling the size
            // scale x is arrow width (not used), y head width, z head length
            let start = &msg.points[0];
            let end = &msg.points[1];

            let p1 = iso.transform_point(&Point3::new(start.x, start.y, start.z));
            let p2 = iso.transform_point(&Point3::new(end.x, end.y, end.z));

            let mut lines: Vec<Line> = Vec::new();
            lines.push(Line {
                x1: p1.x,
                y1: p1.y,
                x2: p2.x,
                y2: p2.y,
                color: *color,
            });

            // get angle at the head of the arrow and calculate head's lines in head transform
            let head_trafo = Isometry3::face_towards(&p2, &p1, &Vector3::y());
            let half_head_width = msg.scale.y / 2.0;
            let angle = half_head_width.atan2(msg.scale.z);
            let r = (half_head_width.powi(2) + msg.scale.z.powi(2)).sqrt();

            let p3_right =
                head_trafo.transform_point(&Point3::new(0.0, r * angle.sin(), r * angle.cos()));
            let p3_left =
                head_trafo.transform_point(&Point3::new(0.0, -r * angle.sin(), r * angle.cos()));
            lines.push(Line {
                x1: p2.x,
                y1: p2.y,
                x2: p3_right.x,
                y2: p3_right.y,
                color: *color,
            });
            lines.push(Line {
                x1: p2.x,
                y1: p2.y,
                x2: p3_left.x,
                y2: p3_left.y,
                color: *color,
            });

            lines
        }
        _ => Vec::new(),
    };

    lines
}

fn parse_cube_msg(
    msg: &types::Marker,
    color: &ratatui::style::Color,
    iso: &Isometry3<f64>,
) -> Vec<Line> {
    let center_offset_msg = msg.points.get(0);
    if center_offset_msg.is_none() {
        return parse_cube(
            &msg.scale,
            &types::Point {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            color,
            iso,
        );
    }
    return parse_cube(&msg.scale, &center_offset_msg.unwrap(), color, iso);
}

fn parse_cube_list_msg(
    msg: &types::Marker,
    color: &ratatui::style::Color,
    iso: &Isometry3<f64>,
) -> Vec<Line> {
    let mut lines = Vec::new();

    for point in msg.points.iter() {
        lines.extend(parse_cube(&msg.scale, &point, color, iso));
    }

    lines
}

fn parse_points_msg(
    msg: &types::Marker,
    color: &ratatui::style::Color,
    iso: &Isometry3<f64>,
) -> Vec<Line> {
    return parse_cube_list_msg(msg, color, iso);
}

fn parse_line_strip_msg(
    msg: &types::Marker,
    color: &ratatui::style::Color,
    iso: &Isometry3<f64>,
) -> Vec<Line> {
    let mut points: Vec<Point3<f64>> = Vec::new();

    for point in msg.points.iter() {
        points.push(iso.transform_point(&Point3::new(point.x, point.y, point.z)));
    }

    return from_point_strips(&vec![points], color);
}

fn parse_line_list_msg(
    msg: &types::Marker,
    color: &ratatui::style::Color,
    iso: &Isometry3<f64>,
) -> Vec<Line> {
    let mut lines: Vec<Line> = Vec::new();

    // The colors come in pairs too, but I currently don't see the necessity to implement gradients.
    let mut color_it = msg.colors.iter().step_by(2);

    // An odd last point has no partner, so it is ignored.
    for pair in msg.points.chunks_exact(2) {
        let (msg_p1, msg_p2) = (&pair[0], &pair[1]);
        let local_color = match color_it.next() {
            Some(x) => Color::Rgb(
                (x.r * 255.0) as u8,
                (x.g * 255.0) as u8,
                (x.b * 255.0) as u8,
            ),
            None => *color,
        };

        let p1 = iso.transform_point(&Point3::new(msg_p1.x, msg_p1.y, msg_p1.z));
        let p2 = iso.transform_point(&Point3::new(msg_p2.x, msg_p2.y, msg_p2.z));

        lines.push(Line {
            x1: p1.x,
            y1: p1.y,
            x2: p2.x,
            y2: p2.y,
            color: local_color,
        });
    }
    lines
}

fn parse_sphere_msg(
    msg: &types::Marker,
    color: &ratatui::style::Color,
    iso: &Isometry3<f64>,
) -> Vec<Line> {
    let mut lines: Vec<Line> = Vec::new();

    let scale = &Point3::new(msg.scale.x, msg.scale.y, msg.scale.z);

    let p1 = iso.transform_point(&Point3::new(-scale.x * 0.5, 0.0, 0.0));
    let p2 = iso.transform_point(&Point3::new(scale.x * 0.5, 0.0, 0.0));
    let p3 = iso.transform_point(&Point3::new(0.0, -scale.y * 0.5, 0.0));
    let p4 = iso.transform_point(&Point3::new(0.0, scale.y * 0.5, 0.0));
    let p5 = iso.transform_point(&Point3::new(0.0, 0.0, -scale.z * 0.5));
    let p6 = iso.transform_point(&Point3::new(0.0, 0.0, scale.z * 0.5));

    //central "cross" showing the main axes and the center
    lines.push(Line {
        x1: p1.x,
        y1: p1.y,
        x2: p2.x,
        y2: p2.y,
        color: *color,
    });
    lines.push(Line {
        x1: p3.x,
        y1: p3.y,
        x2: p4.x,
        y2: p4.y,
        color: *color,
    });
    lines.push(Line {
        x1: p5.x,
        y1: p5.y,
        x2: p6.x,
        y2: p6.y,
        color: *color,
    });

    let segment_count = 20; //number of segments of each ellipse for a pair of axes
    let step = (2.0 * PI) / (segment_count as f64);
    for i in 0..segment_count {
        //ellipse around XY cut
        let ifl = i as f64; //iteration number as float
        let pa = iso.transform_point(&Point3::new(
            0.5 * scale.x * (ifl * (step)).sin(),
            0.5 * scale.y * (ifl * (step)).cos(),
            0.0,
        ));
        let pb = iso.transform_point(&Point3::new(
            0.5 * scale.x * ((ifl + 1.0) * (step)).sin(),
            0.5 * scale.y * ((ifl + 1.0) * (step)).cos(),
            0.0,
        ));
        lines.push(Line {
            x1: pa.x,
            y1: pa.y,
            x2: pb.x,
            y2: pb.y,
            color: *color,
        });
    }
    for i in 0..segment_count {
        //ellipse around XZ cut
        let ifl = i as f64; //iteration number as float
        let pa = iso.transform_point(&Point3::new(
            0.5 * scale.x * (ifl * (step)).sin(),
            0.0,
            0.5 * scale.z * (ifl * (step)).cos(),
        ));
        let pb = iso.transform_point(&Point3::new(
            0.5 * scale.x * ((ifl + 1.0) * (step)).sin(),
            0.0,
            0.5 * scale.z * ((ifl + 1.0) * (step)).cos(),
        ));
        lines.push(Line {
            x1: pa.x,
            y1: pa.y,
            x2: pb.x,
            y2: pb.y,
            color: *color,
        });
    }
    for i in 0..segment_count {
        //ellipse around YZ cut
        let ifl = i as f64; //iteration number as float
        let pa = iso.transform_point(&Point3::new(
            0.0,
            0.5 * scale.y * ((ifl * (step)).cos()),
            0.5 * scale.z * ((ifl * (step)).sin()),
        ));
        let pb = iso.transform_point(&Point3::new(
            0.0,
            0.5 * scale.y * (((ifl + 1.0) * (step)).cos()),
            0.5 * scale.z * (((ifl + 1.0) * (step)).sin()),
        ));
        lines.push(Line {
            x1: pa.x,
            y1: pa.y,
            x2: pb.x,
            y2: pb.y,
            color: *color,
        });
    }

    lines
}

fn parse_marker_msg(msg: &types::Marker, tf: &types::Transform) -> TermvizMarker {
    let trans_marker_to_static_frame = ros_transform_to_isometry(tf);
    let trans_to_marker = ros_pose_to_isometry(&msg.pose);

    let iso = trans_marker_to_static_frame.inverse() * trans_to_marker;

    let color = Color::Rgb(
        (msg.color.r * 255.0) as u8,
        (msg.color.g * 255.0) as u8,
        (msg.color.b * 255.0) as u8,
    );

    let res = match msg.type_ {
        types::Marker::ARROW => parse_arrow_msg(msg, &color, &iso),
        types::Marker::CUBE => parse_cube_msg(msg, &color, &iso),
        types::Marker::CUBE_LIST => parse_cube_list_msg(msg, &color, &iso),
        types::Marker::POINTS => parse_points_msg(msg, &color, &iso),
        types::Marker::LINE_STRIP => parse_line_strip_msg(msg, &color, &iso),
        types::Marker::LINE_LIST => parse_line_list_msg(msg, &color, &iso),
        types::Marker::SPHERE => parse_sphere_msg(msg, &color, &iso),
        _ => Vec::new(),
    };

    let lifetime = msg.lifetime.to_std().filter(|time| !time.is_zero());
    TermvizMarker {
        lines: res,
        expires_at: lifetime.and_then(|time| Instant::now().checked_add(time)),
    }
}

/// Class that holds all the markers of one topic that are currently active.
///
/// The key is the namespace and the ID, so markers with the same ID can exist in different
/// namespaces. As in RViz, each topic has its own markers: a DELETEALL on one topic does not
/// remove the markers of another one.
struct TermvizMarkerContainer {
    markers: HashMap<(String, i32), TermvizMarker>,
    static_frame: String,
    tf: Arc<dyn TfClient>,
}

impl TermvizMarkerContainer {
    pub fn new(tf: Arc<dyn TfClient>, static_frame: String) -> TermvizMarkerContainer {
        Self {
            markers: HashMap::new(),
            static_frame,
            tf,
        }
    }

    /// Applies the action of a marker message.
    fn handle_marker(&mut self, marker: &types::Marker) {
        match marker.action {
            types::Marker::ADD => self.add_marker(marker),
            types::Marker::DELETE => {
                self.markers.remove(&(marker.ns.clone(), marker.id));
            }
            types::Marker::DELETEALL => self.markers.clear(),
            _ => (),
        }
    }

    fn add_marker(&mut self, marker: &types::Marker) {
        self.markers.retain(|_, marker| marker.is_alive());
        if let Ok(transform) = self.tf.lookup_transform(
            &marker.header.frame_id,
            &self.static_frame,
            marker.header.stamp,
        ) {
            self.markers.insert(
                (marker.ns.clone(), marker.id),
                parse_marker_msg(marker, &transform.transform),
            );
        }
    }

    fn get_lines(&self) -> Vec<Line> {
        self.markers
            .values()
            .filter(|marker| marker.is_alive())
            .flat_map(|marker| marker.lines.iter().cloned())
            .collect()
    }
}

pub struct MarkersListener {
    tf: Arc<dyn TfClient>,
    static_frame: String,
    containers: Vec<Arc<RwLock<TermvizMarkerContainer>>>,
    subscribers: Vec<ros::SubscriptionHandle>,
}

impl MarkersListener {
    pub fn new(tf: Arc<dyn TfClient>, static_frame: String) -> MarkersListener {
        Self {
            tf,
            static_frame,
            containers: Vec::new(),
            subscribers: Vec::new(),
        }
    }

    fn add_container(&mut self) -> Arc<RwLock<TermvizMarkerContainer>> {
        let container = Arc::new(RwLock::new(TermvizMarkerContainer::new(
            self.tf.clone(),
            self.static_frame.clone(),
        )));
        self.containers.push(container.clone());
        container
    }

    /// Gets all the lines currently active, to render.
    pub fn get_lines(&self) -> Vec<Line> {
        self.containers
            .iter()
            .flat_map(|container| container.read().unwrap().get_lines())
            .collect()
    }

    /// Adds a subscriber for a marker topic.
    ///
    /// # Arguments
    /// - `config`: Configuration containing the topic name.
    pub fn add_marker_listener(&mut self, config: &ListenerConfig) {
        let container = self.add_container();
        let sub = ros::subscribe_marker(&config.topic, 2, move |msg: types::Marker| {
            container.write().unwrap().handle_marker(&msg);
        })
        .unwrap();

        self.subscribers.push(sub);
    }

    /// Adds a subscriber for a marker array message topic.
    ///
    /// # Arguments
    /// * `config` - Configuration containing the topic.
    pub fn add_marker_array_listener(&mut self, config: &ListenerConfig) {
        let container = self.add_container();
        let sub = ros::subscribe_marker_array(&config.topic, 2, move |msg: types::MarkerArray| {
            let mut container = container.write().unwrap();
            for marker in &msg.markers {
                container.handle_marker(marker);
            }
        })
        .unwrap();

        self.subscribers.push(sub);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app_modes::viewport::tests::tf_at;
    use std::{thread::sleep, time::Duration};

    fn container() -> TermvizMarkerContainer {
        TermvizMarkerContainer::new(tf_at(0.0, 0.0), "map".to_string())
    }

    fn cube(id: i32, lifetime_ms: u32) -> types::Marker {
        let mut marker = types::Marker {
            ns: "test".to_string(),
            id,
            type_: types::Marker::CUBE,
            ..Default::default()
        };
        marker.pose.orientation.w = 1.0;
        marker.lifetime.nsec = lifetime_ms * 1_000_000;
        marker
    }

    fn with_action(action: i32) -> types::Marker {
        types::Marker {
            action,
            ..cube(1, 0)
        }
    }

    #[test]
    fn the_last_message_decides_the_lifetime() {
        let mut markers = container();
        markers.handle_marker(&cube(1, 20)); // replaced by a permanent one
        markers.handle_marker(&cube(1, 0));
        markers.handle_marker(&cube(2, 20)); // deleted and added again
        markers.handle_marker(&types::Marker {
            action: types::Marker::DELETE,
            ..cube(2, 0)
        });
        markers.handle_marker(&cube(2, 20));
        assert_eq!(markers.get_lines().len(), 8);
        sleep(Duration::from_millis(40));
        assert_eq!(markers.get_lines().len(), 4);
        markers.handle_marker(&cube(3, 0));
        assert_eq!(markers.markers.len(), 2, "expired markers must be freed");
    }

    #[test]
    fn delete_all_ignores_the_namespace() {
        let mut markers = container();
        markers.handle_marker(&cube(1, 0));
        markers.handle_marker(&types::Marker {
            ns: String::new(),
            ..with_action(types::Marker::DELETEALL)
        });
        assert!(markers.get_lines().is_empty());
    }

    #[test]
    fn odd_line_list_draws_the_complete_lines() {
        let mut markers = container();
        markers.handle_marker(&types::Marker {
            type_: types::Marker::LINE_LIST,
            points: vec![types::Point::default(); 3],
            ..cube(1, 0)
        });
        assert_eq!(markers.get_lines().len(), 1);
    }
}
