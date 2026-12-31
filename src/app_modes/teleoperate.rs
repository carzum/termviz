use crate::app_modes::viewport::{UseViewport, Viewport};
use crate::app_modes::{input, AppMode, BaseMode};
use crate::config::{TeleopConfig, TeleopMode};
use crate::ros;
use crate::ros::types;
use ratatui::widgets::canvas::Context;
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::{Mutex, PoisonError};
use std::time::Duration;

/// The publisher of the last command, if that command moves the robot.
static DRIVING: Mutex<Option<ros::TwistPublisher>> = Mutex::new(None);

/// Stops the robot if termviz drives it. Any thread can call this, also while the UI is blocked.
pub fn stop_robot() {
    let publisher = DRIVING
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .take();
    if let Some(publisher) = publisher {
        // The process ends after this, so nobody resends a lost message. The pauses also give the
        // middleware time to send.
        for _ in 0..5 {
            ros::send_twist(&publisher, types::Twist::default());
            std::thread::sleep(Duration::from_millis(20));
        }
    }
}

pub struct Teleoperate {
    viewport: Rc<RefCell<Viewport>>,
    current_velocities: Velocities,
    cmd_vel_pub: Option<ros::TwistPublisher>, // None in unit tests, which run without ROS
    last_sent: Option<types::Twist>,
    increment: f64,
    increment_step: f64,
    publish_cmd_vel_when_idle: bool,
    mode: TeleopMode,
    max_vel: f64,
}

pub struct Velocities {
    x: f64,
    y: f64,
    theta: f64,
}

fn move_towards_zero(mut num: f64, increment: f64) -> f64 {
    if num > 0.0 {
        num = (num - increment).max(0.0);
    } else {
        num = (num + increment).min(0.0);
    }
    num
}

impl Teleoperate {
    pub fn new(viewport: Rc<RefCell<Viewport>>, config: TeleopConfig) -> Teleoperate {
        let publisher = ros::publish_twist(&config.cmd_vel_topic, 1).unwrap();
        Teleoperate::with_publisher(viewport, config, Some(publisher))
    }

    fn with_publisher(
        viewport: Rc<RefCell<Viewport>>,
        config: TeleopConfig,
        cmd_vel_pub: Option<ros::TwistPublisher>,
    ) -> Teleoperate {
        let initial_velocities = Velocities {
            x: 0.,
            y: 0.,
            theta: 0.,
        };
        Teleoperate {
            viewport: viewport,
            cmd_vel_pub,
            last_sent: None,
            current_velocities: initial_velocities,
            increment: config.default_increment,
            increment_step: config.increment_step,
            publish_cmd_vel_when_idle: config.publish_cmd_vel_when_idle,
            mode: config.mode,
            max_vel: config.max_vel,
        }
    }
}

impl BaseMode for Teleoperate {}

impl Drop for Teleoperate {
    /// Stops the robot when termviz quits, also after an error or a panic.
    fn drop(&mut self) {
        stop_robot();
    }
}

impl Velocities {
    fn is_zero(&self) -> bool {
        self.x == 0.0 && self.y == 0.0 && self.theta == 0.0
    }
}

impl Teleoperate {
    /// Returns true if the last command that was sent is not a stop.
    fn is_robot_moving(&self) -> bool {
        self.last_sent.map_or(false, |t| {
            t.linear_x != 0.0 || t.linear_y != 0.0 || t.angular_z != 0.0
        })
    }

    fn publish_current_cmd_val(&mut self) {
        let twist = types::Twist {
            linear_x: self.current_velocities.x,
            linear_y: self.current_velocities.y,
            angular_z: self.current_velocities.theta,
        };
        if let Some(publisher) = &self.cmd_vel_pub {
            ros::send_twist(publisher, twist);
        }
        self.last_sent = Some(twist);
        *DRIVING.lock().unwrap_or_else(PoisonError::into_inner) = self
            .cmd_vel_pub
            .clone()
            .filter(|_| self.is_robot_moving());
    }
}

impl AppMode for Teleoperate {
    fn handle_input(&mut self, input: &String) {
        self.viewport.borrow_mut().handle_input(input);
        // Safe mode slows down by one increment per tick, so it needs a bigger push.
        let step = match self.mode {
            TeleopMode::Classic => self.increment,
            TeleopMode::Safe => 2.0 * self.increment,
        };
        let max_vel = self.max_vel;
        let change = |velocity: &mut f64, delta: f64| {
            *velocity = (*velocity + delta).clamp(-max_vel, max_vel);
        };
        match input.as_str() {
            input::UP => change(&mut self.current_velocities.x, step),
            input::DOWN => change(&mut self.current_velocities.x, -step),
            input::LEFT => change(&mut self.current_velocities.y, step),
            input::RIGHT => change(&mut self.current_velocities.y, -step),
            input::ROTATE_LEFT => change(&mut self.current_velocities.theta, step),
            input::ROTATE_RIGHT => change(&mut self.current_velocities.theta, -step),
            input::INCREMENT_STEP => self.increment += self.increment_step,
            input::DECREMENT_STEP => {
                self.increment = self
                    .increment_step
                    .max(self.increment - self.increment_step)
            }
            _ => self.reset(),
        }
    }

    fn run(&mut self) {
        // If the velocity is reset to 0 only publish it once
        // this prevents the robot from being blocked if the
        // app mode is not closed
        let idle = self.current_velocities.is_zero() && !self.is_robot_moving();
        if !idle || self.publish_cmd_vel_when_idle {
            self.publish_current_cmd_val();
        }
        // Slow down after publishing, so that a key press always reaches the robot.
        if self.mode == TeleopMode::Safe {
            self.current_velocities.x =
                move_towards_zero(self.current_velocities.x, self.increment);
            self.current_velocities.y =
                move_towards_zero(self.current_velocities.y, self.increment);
            self.current_velocities.theta =
                move_towards_zero(self.current_velocities.theta, self.increment);
        };
    }

    fn reset(&mut self) {
        self.current_velocities = Velocities {
            x: 0.,
            y: 0.,
            theta: 0.,
        };
        self.run(); // Send 0 velocities just in case
    }

    fn get_name(&self) -> String {
        "Teleoperate".to_string()
    }

    fn get_description(&self) -> Vec<String> {
        vec![
            "This mode allows to teleoperate the robot by publishing velocity commands on the given topic.".to_string(),
            "The viewport is centered on the robot.".to_string(),
            "Two modes are possible: Classic and Safe, check the config for more details".to_string(),
        ]
    }

    fn get_keymap(&self) -> Vec<[String; 2]> {
        let mut keymap = vec![
            [
                input::UP.to_string(),
                "Moves positively along the x axis.".to_string(),
            ],
            [
                input::DOWN.to_string(),
                "Moves negatively along the x axis.".to_string(),
            ],
            [
                input::RIGHT.to_string(),
                "Moves negatively along the y axis.".to_string(),
            ],
            [
                input::LEFT.to_string(),
                "Moves positively along the y axis.".to_string(),
            ],
            [
                input::ROTATE_LEFT.to_string(),
                "Rotates counter-clockwise.".to_string(),
            ],
            [
                input::ROTATE_RIGHT.to_string(),
                "Rotates clockwise.".to_string(),
            ],
            [
                input::INCREMENT_STEP.to_string(),
                "Increases the velocity step.".to_string(),
            ],
            [
                input::DECREMENT_STEP.to_string(),
                "Decreases the velocity step.".to_string(),
            ],
        ];
        keymap.extend(self.viewport.borrow().get_keymap());
        keymap.push([
            input::UNMAPPED.to_string(),
            "Reset the velocities.".to_string(),
        ]);
        keymap
    }
}

impl UseViewport for Teleoperate {
    fn draw_in_viewport(&self, ctx: &mut Context) {
        self.viewport.borrow().draw_in_viewport(ctx);
    }

    fn x_bounds(&self) -> [f64; 2] {
        self.viewport.borrow().x_bounds()
    }

    fn y_bounds(&self) -> [f64; 2] {
        self.viewport.borrow().y_bounds()
    }

    fn info(&self) -> String {
        format!(
            "Velocity step: {:.2}, Mode: {}, Velocities: x: {:.2}, y: {:.2}, theta: {:.2}{}",
            &self.increment,
            self.mode,
            self.current_velocities.x,
            self.current_velocities.y,
            self.current_velocities.theta,
            self.viewport.borrow().info(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app_modes::viewport::tests::{tf_at, viewport};

    fn teleop(mode: TeleopMode) -> Teleoperate {
        let viewport = Rc::new(RefCell::new(viewport(tf_at(0.0, 0.0))));
        let config = TeleopConfig {
            mode,
            ..TeleopConfig::default()
        };
        Teleoperate::with_publisher(viewport, config, None)
    }

    fn press(teleop: &mut Teleoperate, input: &str, times: usize) {
        for _ in 0..times {
            teleop.handle_input(&input.to_string());
        }
    }

    #[test]
    fn speed_is_limited_in_every_direction() {
        for mode in [TeleopMode::Classic, TeleopMode::Safe] {
            let mut teleop = teleop(mode);
            for (input, x, y, theta) in [
                (input::UP, 0.2, 0.0, 0.0),
                (input::DOWN, -0.2, 0.0, 0.0),
                (input::LEFT, 0.0, 0.2, 0.0),
                (input::RIGHT, 0.0, -0.2, 0.0),
                (input::ROTATE_LEFT, 0.0, 0.0, 0.2),
                (input::ROTATE_RIGHT, 0.0, 0.0, -0.2),
            ] {
                teleop.reset();
                press(&mut teleop, input, 10);
                let v = &teleop.current_velocities;
                assert_eq!((v.x, v.y, v.theta), (x, y, theta), "{input}");
            }
        }
    }

    #[test]
    fn classic_mode_reverses_by_one_increment() {
        let mut teleop = teleop(TeleopMode::Classic);
        press(&mut teleop, input::DOWN, 1);
        assert_eq!(teleop.current_velocities.x, -0.1);
    }

    #[test]
    fn safe_mode_publishes_a_key_press_with_a_big_increment_then_stops() {
        let mut teleop = teleop(TeleopMode::Safe);
        press(&mut teleop, input::INCREMENT_STEP, 3);
        press(&mut teleop, input::UP, 1);
        teleop.run();
        assert_eq!(teleop.last_sent.unwrap().linear_x, 0.2);
        teleop.run();
        assert_eq!(teleop.last_sent.unwrap().linear_x, 0.0);
    }
}
