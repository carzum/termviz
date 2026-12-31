//! A viewport is where markers, maps and other information are shown.
//! A mode can borrow the viewport to draw whatever is needed.

use crate::app_modes::{input, AppMode, Drawable};
use crate::footprint::get_current_footprint;
use crate::listeners::Listeners;
use crate::ros;
use crate::ros::{tf::TfClient, types};
use crate::transformation::{self, iso2d_to_ros};
use nalgebra::Isometry2;
use ratatui::layout::{Constraint, Layout};
use ratatui::style::{Color, Modifier, Style};
use ratatui::text::{Line as TextLine, Span};
use ratatui::widgets::canvas::{Canvas, Context, Line, Points};
use ratatui::widgets::{Block, Borders};
use ratatui::Frame;
use std::sync::Arc;
use std::time::Duration;

/// A robot pose older than this is reported in the top bar.
const MAX_SILENT_TF_AGE: Duration = Duration::from_secs(2);

/// Represents modes that use the viewport.
pub trait UseViewport: AppMode {
    /// Draws in the viewport
    ///
    /// # Arguments
    /// - `ctx`: the tui context where to draw.
    fn draw_in_viewport(&self, ctx: &mut Context);

    /// Returns the horizontal bounds of the window.
    /// Useful for panning/zooming the view.
    fn x_bounds(&self) -> [f64; 2];

    /// Returns the vertical bounds of the window.
    /// Useful for panning/zooming the view.
    fn y_bounds(&self) -> [f64; 2];

    /// Returns additional information that will be displayed on the top bar of the viewport.
    fn info(&self) -> String;
}

impl<T: UseViewport> Drawable for T {
    fn draw(&self, f: &mut Frame) {
        let chunks = Layout::default()
            .constraints([Constraint::Percentage(100)].as_ref())
            .split(f.area());

        let canvas = Canvas::default()
            .block(
                Block::default()
                    .title(TextLine::from(vec![
                        Span::styled(
                            self.get_name(),
                            Style::default().fg(Color::Red).add_modifier(Modifier::BOLD),
                        ),
                        Span::raw(" - "),
                        Span::raw(self.info()),
                    ]))
                    .borders(Borders::NONE),
            )
            .x_bounds(self.x_bounds())
            .y_bounds(self.y_bounds())
            .paint(|ctx| {
                self.draw_in_viewport(ctx);
            });
        f.render_widget(canvas, chunks[0]);
    }
}

pub struct Viewport {
    pub static_frame: String,
    pub robot_frame: String,
    pub tf: Arc<dyn TfClient>,
    pub initial_bounds: Vec<f64>,
    pub footprint: Vec<(f64, f64)>,
    pub axis_length: f64,
    pub zoom: f64,
    pub zoom_factor: f64,
    pub terminal_size: (u16, u16),
    pub listeners: Listeners, // TODO split properly config and listeners
}

impl Viewport {
    pub fn new(
        static_frame: &String,
        robot_frame: &String,
        tf: Arc<dyn TfClient>,
        initial_bounds: &Vec<f64>,
        footprint: &Vec<(f64, f64)>,
        axis_length: f64,
        zoom_factor: f64,
        listeners: Listeners,
        terminal_size: (u16, u16),
    ) -> Viewport {
        Viewport {
            static_frame: static_frame.clone(),
            robot_frame: robot_frame.clone(),
            tf,
            initial_bounds: initial_bounds.clone(),
            zoom: 1.0,
            zoom_factor: zoom_factor,
            footprint: footprint.clone(),
            axis_length: axis_length,
            listeners: listeners,
            terminal_size: terminal_size,
        }
    }

    /// Returns the position of the robot, or the origin if it is unknown.
    fn robot_position(&self) -> types::Vector3 {
        self.tf
            .lookup_transform(&self.static_frame, &self.robot_frame, ros::now())
            .map(|tf| tf.transform.translation)
            .unwrap_or_default()
    }

    pub fn get_frame_lines(tf: &types::Transform, axis_length: f64) -> Vec<Line> {
        let mut result: Vec<Line> = Vec::new();
        let base_x = transformation::transform_relative_pt(&tf, (axis_length, 0.0));
        let base_y = transformation::transform_relative_pt(&tf, (0.0, axis_length));
        result.push(Line {
            x1: tf.translation.x,
            y1: tf.translation.y,
            x2: base_x.0,
            y2: base_x.1,
            color: Color::Red,
        });
        result.push(Line {
            x1: tf.translation.x,
            y1: tf.translation.y,
            x2: base_y.0,
            y2: base_y.1,
            color: Color::Green,
        });
        result
    }
}

impl AppMode for Viewport {
    fn run(&mut self) {}
    fn reset(&mut self) {}
    fn handle_input(&mut self, input: &String) {
        match input.as_str() {
            input::ZOOM_IN => self.zoom *= 1.0 + self.zoom_factor,
            input::ZOOM_OUT => self.zoom /= 1.0 + self.zoom_factor,
            _ => return,
        }
    }

    fn get_name(&self) -> String {
        "".to_string()
    }

    fn get_description(&self) -> Vec<String> {
        vec![]
    }

    fn get_keymap(&self) -> Vec<[String; 2]> {
        vec![
            [
                input::ZOOM_IN.to_string(),
                "Increases the zoom.".to_string(),
            ],
            [
                input::ZOOM_OUT.to_string(),
                "Decreases the zoom.".to_string(),
            ],
        ]
    }
}

impl UseViewport for Viewport {
    fn x_bounds(&self) -> [f64; 2] {
        let scale_factor = self.terminal_size.0 as f64 / self.terminal_size.1 as f64 * 0.5;
        let center = self.robot_position().x;
        [
            center + self.initial_bounds[0] / self.zoom * scale_factor,
            center + self.initial_bounds[1] / self.zoom * scale_factor,
        ]
    }

    fn y_bounds(&self) -> [f64; 2] {
        let center = self.robot_position().y;
        [
            center + self.initial_bounds[2] / self.zoom,
            center + self.initial_bounds[3] / self.zoom,
        ]
    }

    /// Returns a warning if the robot pose is missing or old, else an empty string.
    fn info(&self) -> String {
        match self
            .tf
            .lookup_transform(&self.static_frame, &self.robot_frame, ros::now())
        {
            Err(_) => ", NO ROBOT POSE ON TF".to_string(),
            Ok(tf) => match tf.age {
                Some(age) if age > MAX_SILENT_TF_AGE => {
                    format!(", ROBOT POSE IS {}s OLD", age.as_secs())
                }
                _ => "".to_string(),
            },
        }
    }
    fn draw_in_viewport(&self, ctx: &mut Context) {
        for map in &self.listeners.maps {
            ctx.draw(&Points {
                coords: &map.points.read().unwrap(),
                color: Color::Rgb(map.config.color.r, map.config.color.g, map.config.color.b),
            });
        }

        ctx.layer();
        for pointcloud in &self.listeners.pointclouds {
            let points = &pointcloud.points.read().unwrap().clone();
            for pt in points {
                ctx.draw(&Points {
                    coords: &[(pt.point.x, pt.point.y)],
                    color: pt.color,
                })
            }
        }

        ctx.layer();
        for line in self.listeners.markers.get_lines() {
            ctx.draw(&line);
        }

        ctx.layer();
        for laser in &self.listeners.lasers {
            ctx.draw(&Points {
                coords: &laser.points.read().unwrap(),
                color: Color::Rgb(
                    laser.config.color.r,
                    laser.config.color.g,
                    laser.config.color.b,
                ),
            });
        }

        ctx.layer();
        let base_link_pose =
            self.tf
                .lookup_transform(&self.static_frame, &self.robot_frame, ros::now());

        let robot_pose = if base_link_pose.is_ok() {
            base_link_pose.unwrap().transform
        } else {
            iso2d_to_ros(&Isometry2::identity())
        };

        for elem in get_current_footprint(&robot_pose, &self.footprint) {
            ctx.draw(&Line {
                x1: elem.0,
                y1: elem.1,
                x2: elem.2,
                y2: elem.3,
                color: Color::Blue,
            });
        }

        for line in Viewport::get_frame_lines(&robot_pose, self.axis_length) {
            ctx.draw(&line);
        }

        for pose_stamped in &self.listeners.pose_stamped {
            for line in pose_stamped.get_lines() {
                ctx.draw(&line);
            }
        }

        for polygon in &self.listeners.polygons {
            for line in polygon.get_lines() {
                ctx.draw(&line);
            }
        }

        for path in &self.listeners.paths {
            for line in path.get_lines() {
                ctx.draw(&line)
            }
        }

        for pose_array in &self.listeners.pose_array {
            for line in pose_array.get_lines() {
                ctx.draw(&line);
            }
        }

        ctx.layer();
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::ros::tf::TfError;
    use std::sync::Mutex;

    /// Returns the same answer for every lookup.
    pub struct FakeTf(pub Mutex<Result<types::TransformStamped, TfError>>);

    impl TfClient for FakeTf {
        fn lookup_transform(
            &self,
            _: &str,
            _: &str,
            _: types::Time,
        ) -> Result<types::TransformStamped, TfError> {
            self.0.lock().unwrap().clone()
        }
    }

    /// Returns a TF client that places every frame at (x, y) without rotation.
    pub fn tf_at(x: f64, y: f64) -> Arc<FakeTf> {
        let mut tf = types::TransformStamped::default();
        tf.transform.translation = types::Vector3 { x, y, z: 0.0 };
        tf.transform.rotation.w = 1.0;
        Arc::new(FakeTf(Mutex::new(Ok(tf))))
    }

    pub fn viewport(tf: Arc<dyn TfClient>) -> Viewport {
        let static_frame = "map".to_string();
        let listeners = Listeners {
            lasers: vec![],
            markers: crate::marker::MarkersListener::new(tf.clone(), static_frame.clone()),
            maps: vec![],
            pose_stamped: vec![],
            pose_array: vec![],
            pointclouds: vec![],
            polygons: vec![],
            paths: vec![],
        };
        Viewport::new(
            &static_frame,
            &"base_link".to_string(),
            tf,
            &vec![-5.0, 5.0, -5.0, 5.0],
            &vec![(0.0, 0.0)],
            0.5,
            0.1,
            listeners,
            (80, 24),
        )
    }

    #[test]
    fn zoom_never_inverts_the_view() {
        let mut viewport = viewport(tf_at(1.0, 2.0));
        let initial = viewport.x_bounds();
        for _ in 0..50 {
            viewport.handle_input(&input::ZOOM_OUT.to_string());
        }
        let [left, right] = viewport.x_bounds();
        assert!(left < initial[0] && right > initial[1]);
        for _ in 0..50 {
            viewport.handle_input(&input::ZOOM_IN.to_string());
        }
        assert!((viewport.x_bounds()[0] - initial[0]).abs() < 1e-6);
    }

    #[test]
    fn missing_or_old_robot_pose_is_reported() {
        let tf = tf_at(0.0, 0.0);
        let viewport = viewport(tf.clone());
        assert_eq!(viewport.info(), "");
        tf.0.lock().unwrap().as_mut().unwrap().age = Some(Duration::from_secs(7));
        assert!(viewport.info().contains("7s OLD"));
        *tf.0.lock().unwrap() = Err(TfError("gone".to_string()));
        assert!(viewport.info().contains("NO ROBOT POSE"));
    }
}
