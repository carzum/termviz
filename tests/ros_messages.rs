//! Sends every supported message type through real ROS and checks what termviz draws and sends.
#![cfg(any(feature = "ros1", feature = "ros2"))]
mod support;

use std::ffi::OsStr;
use std::process::Command;
use std::time::{Duration, Instant};

const CONFIG: &str = r#"
fixed_frame: map
robot_frame: base_link
map_topics: [{topic: map, color: {r: 11, g: 12, b: 13}, threshold: 1}]
laser_topics: [{topic: scan, color: {r: 21, g: 22, b: 23}}]
pointcloud2_topics: [{topic: cloud, use_rgb: true}]
polygon_stamped_topics: [{topic: polygon, color: {r: 41, g: 42, b: 43}}]
pose_stamped_topics: [{topic: pose, style: arrow, color: {r: 51, g: 52, b: 53}, length: 1.0}]
pose_array_topics: [{topic: pose_array, style: arrow, color: {r: 61, g: 62, b: 63}, length: 1.0}]
path_topics: [{topic: path, style: line, color: {r: 71, g: 72, b: 73}}]
marker_topics: [{topic: marker}]
marker_array_topics: [{topic: marker_array}]
image_topics: [{topic: image}]
send_pose_topics:
  - {topic: goal, msg_type: Pose}
  - {topic: goal_stamped, msg_type: PoseStamped}
  - {topic: initialpose, msg_type: PoseWithCovarianceStamped}
target_framerate: 10
axis_length: 0.5
visible_area: [-10.0, 10.0, -10.0, 10.0]
zoom_factor: 0.1
key_mapping: {Up: w, Next: n, Confirm: Enter}
"#;

/// Name, color, and center in the `map` frame. The positions are set in publish_all_types.py.
const DRAWINGS: [(&str, (u8, u8, u8), (f64, f64)); 9] = [
    ("OccupancyGrid", (11, 12, 13), (-12.0, 6.0)),
    ("LaserScan", (21, 22, 23), (-4.0, 6.0)),
    ("PointCloud2", (31, 32, 33), (4.0, 6.0)),
    ("PolygonStamped", (41, 42, 43), (12.0, 6.0)),
    ("PoseStamped", (51, 52, 53), (-12.0, -6.0)),
    ("PoseArray", (61, 62, 63), (-4.0, -6.0)),
    ("Path", (71, 72, 73), (4.0, -6.0)),
    ("Marker", (0, 255, 0), (12.0, -6.0)),
    ("MarkerArray", (0, 0, 255), (-12.0, 0.0)),
];
const IMAGE_COLOR: (u8, u8, u8) = (101, 102, 103);

/// Returns the mean position in `map` of all cells with this color.
fn center_of(run: &support::PtyRun, (r, g, b): (u8, u8, u8)) -> Option<(f64, f64)> {
    let parser = run.screen.lock().unwrap();
    let (rows, columns) = parser.screen().size();
    // The view shows 20 m from top to bottom, below a header of one row.
    // Its width follows from the size of the terminal.
    let width = 20.0 * columns as f64 / rows as f64 / 2.0;
    let (mut x, mut y, mut count) = (0.0, 0.0, 0.0);
    for row in 1..rows {
        for column in 0..columns {
            let cell = parser.screen().cell(row, column).unwrap();
            if cell.fgcolor() == vt100::Color::Rgb(r, g, b) && cell.contents() != " " {
                x += ((column as f64 + 0.5) / columns as f64 - 0.5) * width;
                y += (0.5 - (row as f64 - 0.5) / (rows - 1) as f64) * 20.0;
                count += 1.0;
            }
        }
    }
    (count > 0.0).then(|| (x / count, y / count))
}

fn wait_until(mut done: impl FnMut() -> bool) -> bool {
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(15) {
        if done() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    false
}

#[test]
fn every_message_type_is_drawn_and_every_pose_type_is_sent() {
    if !support::integration_ros_enabled() {
        eprintln!("skipping: set TERMVIZ_IT_ROS=1 to enable ROS integration tests");
        return;
    }
    let tmp = tempfile::tempdir().unwrap();
    let cfg_path = tmp.path().join("termviz.yml");
    std::fs::write(&cfg_path, CONFIG).unwrap();

    #[cfg(feature = "ros1")]
    let port = support::pick_unused_port();
    #[cfg(feature = "ros1")]
    let _roscore = support::spawn_roscore(port, tmp.path()).unwrap();
    #[cfg(feature = "ros1")]
    let master = format!("http://127.0.0.1:{port}");
    #[cfg(feature = "ros1")]
    let env = [("ROS_MASTER_URI", master.as_str()), ("ROS_IP", "127.0.0.1")];
    #[cfg(feature = "ros2")]
    let env = [("ROS_DOMAIN_ID", "66")];

    let mut python = Command::new("python3");
    python
        .arg("tests/support/publish_all_types.py")
        .env("ROS_LOG_DIR", tmp.path())
        .envs(env);
    let (_publisher, received) = support::spawn_echo(python).unwrap();

    let args = [cfg_path.as_os_str(), OsStr::new("-t"), OsStr::new("10")];
    let mut run = support::spawn_termviz_pty(args, &env).unwrap();
    assert!(run.wait_for_output_contains("Initiating terminal", Duration::from_secs(15)));

    for (name, color, (x, y)) in DRAWINGS {
        let is_drawn = wait_until(|| {
            center_of(&run, color)
                .is_some_and(|(cx, cy)| (cx - x).abs() < 1.5 && (cy - y).abs() < 1.5)
        });
        assert!(
            is_drawn,
            "{name} must be drawn at ({x}, {y}), but is at {:?}\n{}",
            center_of(&run, color),
            run.screen.lock().unwrap().screen().contents()
        );
    }

    for name in ["Pose", "PoseStamped", "PoseWithCovarianceStamped"] {
        let line = format!("{name} x=0.1");
        let is_sent = wait_until(|| {
            run.send("w\r");
            std::thread::sleep(Duration::from_millis(300));
            received.lock().unwrap().lines().any(|l| l == line)
        });
        assert!(is_sent, "{name} was not sent: {}", received.lock().unwrap());
        run.send("n");
    }

    run.send("3");
    assert!(
        wait_until(|| center_of(&run, IMAGE_COLOR).is_some()),
        "Image was not drawn\n{}",
        run.screen.lock().unwrap().screen().contents()
    );
    run.send_ctrl_c();
    assert!(run.wait_with_timeout(Duration::from_secs(5)).is_some());
}
