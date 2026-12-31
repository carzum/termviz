#![cfg(feature = "ros2")]
mod support;

use serial_test::serial;
use std::ffi::OsStr;
use std::process::Command;
use std::time::Duration;

fn quit_stops_robot(ros_domain_id: &str, quit: impl FnOnce(&mut support::PtyRun)) {
    if !support::integration_ros_enabled() {
        eprintln!("skipping: set TERMVIZ_IT_ROS=1 to enable ROS integration tests");
        return;
    }
    let tmp = tempfile::tempdir().unwrap();
    let cfg_path = tmp.path().join("termviz.yml");
    std::fs::write(&cfg_path, support::classic_teleop_config_yaml()).unwrap();

    let _tf = support::spawn_ros2_static_tf(ros_domain_id, "map", "base_link", tmp.path()).unwrap();
    let mut echo = Command::new("ros2");
    echo.args(["topic", "echo", "/cmd_vel", "geometry_msgs/msg/Twist"])
        .args(["--field", "linear.x", "--csv"])
        .env("PYTHONUNBUFFERED", "1")
        .env("ROS_DOMAIN_ID", ros_domain_id);
    let (_echo, velocities) = support::spawn_echo(echo).unwrap();

    let env = [("ROS_DOMAIN_ID", ros_domain_id)];
    let args = [cfg_path.as_os_str(), OsStr::new("-t"), OsStr::new("10")];
    let mut run = support::spawn_termviz_pty(args, &env).unwrap();
    assert!(run.wait_for_output_contains("Initiating terminal", Duration::from_secs(15)));
    run.send("2");
    support::assert_quit_stops_robot(run, velocities, quit);
}

#[test]
#[serial]
fn ctrl_c_stops_robot() {
    quit_stops_robot("61", |run| run.send_ctrl_c());
}

#[test]
#[serial]
fn signals_stop_robot() {
    // The kernel sends SIGHUP when an SSH session ends.
    for (domain_id, signal) in [("62", "-HUP"), ("63", "-INT"), ("64", "-TERM")] {
        quit_stops_robot(domain_id, |run| run.send_signal(signal));
    }
}

#[test]
#[serial]
fn sigterm_stops_robot_while_the_terminal_is_frozen() {
    quit_stops_robot("65", |run| {
        run.freeze_terminal();
        run.send_signal("-TERM");
    });
}
