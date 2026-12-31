#![cfg(feature = "ros1")]
mod support;

use std::ffi::OsStr;
use std::process::Command;
use std::time::Duration;

fn quit_stops_robot(quit: impl FnOnce(&mut support::PtyRun)) {
    if !support::integration_ros_enabled() {
        eprintln!("skipping: set TERMVIZ_IT_ROS=1 to enable ROS integration tests");
        return;
    }
    let tmp = tempfile::tempdir().unwrap();
    let cfg_path = tmp.path().join("termviz.yml");
    std::fs::write(&cfg_path, support::classic_teleop_config_yaml()).unwrap();

    let port = support::pick_unused_port();
    let master = format!("http://127.0.0.1:{port}");
    let _roscore = support::spawn_roscore(port, tmp.path()).unwrap();
    let _tf = support::spawn_static_tf(port, &master, "map", "base_link", tmp.path()).unwrap();
    let mut echo = Command::new("rostopic");
    echo.args(["echo", "/cmd_vel/linear/x"])
        .env("PYTHONUNBUFFERED", "1")
        .env("ROS_MASTER_URI", &master)
        .env("ROS_IP", "127.0.0.1");

    let env = [("ROS_MASTER_URI", master.as_str()), ("ROS_IP", "127.0.0.1")];
    let args = [cfg_path.as_os_str(), OsStr::new("-t"), OsStr::new("10")];
    let mut run = support::spawn_termviz_pty(args, &env).unwrap();
    assert!(run.wait_for_output_contains("Initiating terminal", Duration::from_secs(15)));
    // `rostopic echo` needs a topic that exists, so it starts after termviz.
    let (_echo, velocities) = support::spawn_echo(echo).unwrap();
    run.send("2");
    support::assert_quit_stops_robot(run, velocities, quit);
}

#[test]
fn ctrl_c_stops_robot() {
    quit_stops_robot(|run| run.send_ctrl_c());
}

#[test]
fn signals_stop_robot() {
    for signal in ["-INT", "-HUP", "-TERM"] {
        quit_stops_robot(|run| run.send_signal(signal));
    }
}

#[test]
fn sigterm_stops_robot_while_the_terminal_is_frozen() {
    quit_stops_robot(|run| {
        run.freeze_terminal();
        run.send_signal("-TERM");
    });
}
