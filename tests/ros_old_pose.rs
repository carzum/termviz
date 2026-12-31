#![cfg(feature = "ros1")]
mod support;

use std::ffi::OsStr;
use std::process::{Command, Stdio};
use std::time::Duration;

#[test]
fn old_robot_pose_is_reported() {
    if !support::integration_ros_enabled() {
        eprintln!("skipping: set TERMVIZ_IT_ROS=1 to enable ROS integration tests");
        return;
    }
    let tmp = tempfile::tempdir().unwrap();
    let cfg_path = tmp.path().join("termviz.yml");
    std::fs::write(&cfg_path, support::minimal_config_yaml()).unwrap();

    let port = support::pick_unused_port();
    let master = format!("http://127.0.0.1:{port}");
    let _roscore = support::spawn_roscore(port, tmp.path()).unwrap();
    let mut publish = Command::new("rostopic");
    publish
        .args(["pub", "-r", "10", "/tf", "tf2_msgs/TFMessage"])
        .arg("{transforms: [{header: {frame_id: /map}, child_frame_id: base_link, transform: {rotation: {w: 1.0}}}]}")
        .stdout(Stdio::null())
        .env("ROS_MASTER_URI", &master)
        .env("ROS_IP", "127.0.0.1");
    let publisher = support::ProcessGuard::spawn(publish).unwrap();

    // A proxy must not be used for the ROS master.
    let env = [
        ("ROS_MASTER_URI", master.as_str()),
        ("ROS_IP", "127.0.0.1"),
        ("HTTP_PROXY", "http://127.0.0.1:9"),
        ("http_proxy", "http://127.0.0.1:9"),
    ];
    let args = [cfg_path.as_os_str(), OsStr::new("-t"), OsStr::new("10")];
    let run = support::spawn_termviz_pty(args, &env).unwrap();
    assert!(run.wait_for_output_contains("Initiating terminal", Duration::from_secs(15)));
    assert!(!run.wait_for_output_contains("OLD", Duration::from_secs(3)));
    drop(publisher);
    assert!(run.wait_for_output_contains("OLD", Duration::from_secs(10)));
}
