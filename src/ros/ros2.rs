use crate::ros::tf::{TfClient, TfError};
use crate::ros::types::*;
use futures::StreamExt;
use nalgebra::geometry::{Isometry3, Quaternion as NaQuaternion, Translation3, UnitQuaternion};
use serde::de::DeserializeOwned;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::thread;
use std::time::{Duration as StdDuration, Instant};

pub struct Ros2Runtime {
    node: Arc<Mutex<r2r::Node>>,
    tf: Arc<TfBuffer>,
    spinner_running: Arc<AtomicBool>,
    spinner: Option<thread::JoinHandle<()>>,
}

impl Ros2Runtime {
    pub fn init(name: &str) -> Result<Self, Box<dyn std::error::Error>> {
        let ctx = r2r::Context::create()?;
        let node = r2r::Node::create(ctx, name, "")?;
        let node = Arc::new(Mutex::new(node));

        let tf = Arc::new(TfBuffer::new());
        tf.clone().start(node.clone())?;

        let spinner_running = Arc::new(AtomicBool::new(true));
        let spinner = Some(start_spinner(node.clone(), spinner_running.clone()));

        Ok(Self {
            node,
            tf,
            spinner_running,
            spinner,
        })
    }

    pub fn tf_client(&self) -> Arc<dyn TfClient> {
        self.tf.clone()
    }

    pub fn now() -> Time {
        // r2r provides ROS clock access via node time APIs; keep it simple for now.
        Time::zero()
    }

    pub fn topics(&self) -> Vec<(String, String)> {
        let node = self.node.lock().unwrap();
        match node.get_topic_names_and_types() {
            Ok(map) => map
                .into_iter()
                .flat_map(|(name, types)| {
                    // The rest of termviz uses the ROS 1 spelling, without `/msg/`.
                    types
                        .into_iter()
                        .map(move |t| (name.clone(), t.replace("/msg/", "/")))
                })
                .collect(),
            Err(_) => Vec::new(),
        }
    }

    pub fn param_get<T: DeserializeOwned>(&self, _name: &str) -> Option<T> {
        // ROS2 param support is node-scoped; termviz previously queried a global ROS1 param.
        None
    }

    pub fn subscribe_laserscan(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(LaserScan) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_laserscan(self.node.clone(), topic, callback)
    }

    pub fn subscribe_occupancy_grid(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(OccupancyGrid) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_occupancy_grid(self.node.clone(), topic, callback)
    }

    pub fn subscribe_pointcloud2(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(PointCloud2) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_pointcloud2(self.node.clone(), topic, callback)
    }

    pub fn subscribe_polygon_stamped(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(PolygonStamped) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_polygon_stamped(self.node.clone(), topic, callback)
    }

    pub fn subscribe_image(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(Image) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_image(self.node.clone(), topic, callback)
    }

    pub fn subscribe_marker(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(Marker) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_marker(self.node.clone(), topic, callback)
    }

    pub fn subscribe_marker_array(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(MarkerArray) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_marker_array(self.node.clone(), topic, callback)
    }

    pub fn subscribe_pose_stamped(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(PoseStamped) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_pose_stamped(self.node.clone(), topic, callback)
    }

    pub fn subscribe_pose_array(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(PoseArray) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_pose_array(self.node.clone(), topic, callback)
    }

    pub fn subscribe_path(
        &self,
        topic: &str,
        _queue: usize,
        callback: impl Fn(Path) + Send + 'static,
    ) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
        subscribe_path(self.node.clone(), topic, callback)
    }

    pub fn publish_twist(
        &self,
        topic: &str,
        _queue: usize,
    ) -> Result<TwistPublisher, Box<dyn std::error::Error>> {
        publish_twist(self.node.clone(), topic)
    }

    pub fn send_twist(pub_: &TwistPublisher, msg: Twist) {
        send_twist(pub_, msg)
    }

    pub fn publish_pose(
        &self,
        topic: &str,
        _queue: usize,
    ) -> Result<PosePublisher, Box<dyn std::error::Error>> {
        publish_pose(self.node.clone(), topic)
    }

    pub fn send_pose(pub_: &PosePublisher, pose: Pose) {
        send_pose(pub_, pose)
    }

    pub fn publish_pose_stamped(
        &self,
        topic: &str,
        _queue: usize,
    ) -> Result<PoseStampedPublisher, Box<dyn std::error::Error>> {
        publish_pose_stamped(self.node.clone(), topic)
    }

    pub fn send_pose_stamped(pub_: &PoseStampedPublisher, pose: Pose, frame_id: String) {
        send_pose_stamped(pub_, pose, frame_id)
    }

    pub fn publish_pose_with_cov_stamped(
        &self,
        topic: &str,
        _queue: usize,
    ) -> Result<PoseWithCovStampedPublisher, Box<dyn std::error::Error>> {
        publish_pose_with_cov_stamped(self.node.clone(), topic)
    }

    pub fn send_pose_with_cov_stamped(
        pub_: &PoseWithCovStampedPublisher,
        pose: Pose,
        frame_id: String,
    ) {
        send_pose_with_cov_stamped(pub_, pose, frame_id)
    }
}

impl Drop for Ros2Runtime {
    fn drop(&mut self) {
        self.spinner_running.store(false, Ordering::Relaxed);
        if let Some(spinner) = self.spinner.take() {
            let _ = spinner.join();
        }
    }
}

pub struct SubscriptionHandle {
    join: tokio::task::JoinHandle<()>,
}

impl Drop for SubscriptionHandle {
    /// Ends the task. r2r then closes the subscription when the next message arrives.
    fn drop(&mut self) {
        self.join.abort();
    }
}

fn time_from_ros2(t: r2r::builtin_interfaces::msg::Time) -> Time {
    Time {
        sec: t.sec as i64,
        nsec: t.nanosec,
    }
}

fn duration_from_ros2(d: r2r::builtin_interfaces::msg::Duration) -> Duration {
    Duration {
        sec: d.sec as i64,
        nsec: d.nanosec,
    }
}

fn header_from_ros2(h: r2r::std_msgs::msg::Header) -> Header {
    Header {
        frame_id: h.frame_id,
        stamp: time_from_ros2(h.stamp),
    }
}

fn pose_from_ros2(p: r2r::geometry_msgs::msg::Pose) -> Pose {
    Pose {
        position: Point {
            x: p.position.x,
            y: p.position.y,
            z: p.position.z,
        },
        orientation: Quaternion {
            x: p.orientation.x,
            y: p.orientation.y,
            z: p.orientation.z,
            w: p.orientation.w,
        },
    }
}

fn transform_from_ros2(t: r2r::geometry_msgs::msg::Transform) -> Transform {
    Transform {
        translation: Vector3 {
            x: t.translation.x,
            y: t.translation.y,
            z: t.translation.z,
        },
        rotation: Quaternion {
            x: t.rotation.x,
            y: t.rotation.y,
            z: t.rotation.z,
            w: t.rotation.w,
        },
    }
}

fn isometry_from_transform(tf: &Transform) -> Isometry3<f64> {
    let tra = Translation3::new(tf.translation.x, tf.translation.y, tf.translation.z);
    let rot = UnitQuaternion::new_normalize(NaQuaternion::new(
        tf.rotation.w,
        tf.rotation.x,
        tf.rotation.y,
        tf.rotation.z,
    ));
    Isometry3::from_parts(tra, rot)
}

fn default_qos() -> r2r::QosProfile {
    // Use the default (volatile) QoS for most dynamic topics. Transient-local
    // durability is applied explicitly where needed (e.g. maps, /tf_static).
    r2r::QosProfile::default()
}

/// Sensor drivers often publish as best effort. A best-effort subscription receives those
/// messages, and also the ones of reliable publishers.
fn sensor_qos() -> r2r::QosProfile {
    r2r::QosProfile::sensor_data()
}

fn start_spinner(node: Arc<Mutex<r2r::Node>>, running: Arc<AtomicBool>) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        while running.load(Ordering::Relaxed) {
            match node.lock() {
                Ok(mut node) => node.spin_once(StdDuration::from_millis(10)),
                Err(_) => break,
            }
            // Without this pause, the UI thread can wait for the lock for a second or more.
            thread::sleep(StdDuration::from_millis(1));
        }
    })
}

struct TfEdge {
    parent: String,
    child_to_parent: Isometry3<f64>,
    /// None for a static transform, which never gets old.
    received_at: Option<Instant>,
}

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

    pub fn start(
        self: Arc<Self>,
        node: Arc<Mutex<r2r::Node>>,
    ) -> Result<(), Box<dyn std::error::Error>> {
        let mut node = node.lock().unwrap();
        let mut tf_sub =
            node.subscribe::<r2r::tf2_msgs::msg::TFMessage>("/tf", r2r::QosProfile::default())?;
        let mut tf_static_sub = node.subscribe::<r2r::tf2_msgs::msg::TFMessage>(
            "/tf_static",
            r2r::QosProfile::transient_local(r2r::QosProfile::default()),
        )?;

        let buffer_tf = self.clone();
        tokio::spawn(async move {
            while let Some(msg) = tf_sub.next().await {
                buffer_tf.ingest_tf_message(msg, Some(Instant::now()));
            }
        });

        let buffer_tf_static = self.clone();
        tokio::spawn(async move {
            while let Some(msg) = tf_static_sub.next().await {
                buffer_tf_static.ingest_tf_message(msg, None);
            }
        });

        Ok(())
    }

    fn ingest_tf_message(&self, msg: r2r::tf2_msgs::msg::TFMessage, received_at: Option<Instant>) {
        let mut edges = self.edges.write().unwrap();
        for ts in msg.transforms {
            let edge = TfEdge {
                parent: ts.header.frame_id,
                child_to_parent: isometry_from_transform(&transform_from_ros2(ts.transform)),
                received_at,
            };
            edges.insert(ts.child_frame_id, edge);
        }
    }

    /// Returns the frame and all its ancestors, with the transforms from the frame to them.
    fn ancestors(edges: &HashMap<String, TfEdge>, frame: &str) -> Vec<TfLink> {
        let mut chain: Vec<TfLink> = vec![(frame.to_string(), Isometry3::identity(), None)];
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

pub fn subscribe_laserscan(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(LaserScan) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    let mut sub = node.subscribe::<r2r::sensor_msgs::msg::LaserScan>(topic, sensor_qos())?;
    let join = tokio::spawn(async move {
        while let Some(scan) = sub.next().await {
            callback(LaserScan {
                header: header_from_ros2(scan.header),
                angle_min: scan.angle_min,
                angle_increment: scan.angle_increment,
                ranges: scan.ranges,
                range_min: scan.range_min,
            });
        }
    });
    Ok(SubscriptionHandle { join })
}

pub fn subscribe_occupancy_grid(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(OccupancyGrid) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    // Map servers publish once and keep the map for late subscribers. Only a transient-local
    // subscription receives it, but that one ignores volatile publishers such as a played bag.
    let latched = node.subscribe::<r2r::nav_msgs::msg::OccupancyGrid>(
        topic,
        r2r::QosProfile::transient_local(default_qos()),
    )?;
    let volatile = node.subscribe::<r2r::nav_msgs::msg::OccupancyGrid>(topic, default_qos())?;
    let mut sub = futures::stream::select(latched, volatile);
    let join = tokio::spawn(async move {
        while let Some(map) = sub.next().await {
            callback(OccupancyGrid {
                header: header_from_ros2(map.header),
                info: MapMetaData {
                    resolution: map.info.resolution,
                    width: map.info.width,
                    height: map.info.height,
                    origin: pose_from_ros2(map.info.origin),
                },
                data: map.data,
            });
        }
    });
    Ok(SubscriptionHandle { join })
}

pub fn subscribe_pointcloud2(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(PointCloud2) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    let mut sub = node.subscribe::<r2r::sensor_msgs::msg::PointCloud2>(topic, sensor_qos())?;
    let join = tokio::spawn(async move {
        while let Some(cloud) = sub.next().await {
            callback(PointCloud2 {
                header: header_from_ros2(cloud.header),
                width: cloud.width,
                height: cloud.height,
                fields: cloud
                    .fields
                    .into_iter()
                    .map(|f| PointField {
                        name: f.name,
                        offset: f.offset,
                    })
                    .collect(),
                point_step: cloud.point_step,
                is_bigendian: cloud.is_bigendian,
                data: cloud.data,
            });
        }
    });
    Ok(SubscriptionHandle { join })
}

pub fn subscribe_polygon_stamped(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(PolygonStamped) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    let mut sub =
        node.subscribe::<r2r::geometry_msgs::msg::PolygonStamped>(topic, default_qos())?;
    let join = tokio::spawn(async move {
        while let Some(msg) = sub.next().await {
            callback(PolygonStamped {
                header: header_from_ros2(msg.header),
                polygon: Polygon {
                    points: msg
                        .polygon
                        .points
                        .into_iter()
                        .map(|p| Point {
                            x: p.x as f64,
                            y: p.y as f64,
                            z: p.z as f64,
                        })
                        .collect(),
                },
            });
        }
    });
    Ok(SubscriptionHandle { join })
}

pub fn subscribe_image(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(Image) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    let mut sub = node.subscribe::<r2r::sensor_msgs::msg::Image>(topic, sensor_qos())?;
    let join = tokio::spawn(async move {
        while let Some(img) = sub.next().await {
            callback(Image {
                header: header_from_ros2(img.header),
                width: img.width,
                height: img.height,
                encoding: img.encoding,
                is_bigendian: img.is_bigendian != 0,
                data: img.data,
            });
        }
    });
    Ok(SubscriptionHandle { join })
}

fn marker_from_ros2(m: r2r::visualization_msgs::msg::Marker) -> Marker {
    Marker {
        header: header_from_ros2(m.header),
        ns: m.ns,
        id: m.id,
        type_: m.type_,
        action: m.action,
        pose: pose_from_ros2(m.pose),
        scale: Vector3 {
            x: m.scale.x,
            y: m.scale.y,
            z: m.scale.z,
        },
        color: ColorRGBA {
            r: m.color.r,
            g: m.color.g,
            b: m.color.b,
            a: m.color.a,
        },
        points: m
            .points
            .into_iter()
            .map(|p| Point {
                x: p.x,
                y: p.y,
                z: p.z,
            })
            .collect(),
        colors: m
            .colors
            .into_iter()
            .map(|c| ColorRGBA {
                r: c.r,
                g: c.g,
                b: c.b,
                a: c.a,
            })
            .collect(),
        lifetime: duration_from_ros2(m.lifetime),
    }
}

pub fn subscribe_marker(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(Marker) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    let mut sub = node.subscribe::<r2r::visualization_msgs::msg::Marker>(topic, default_qos())?;
    let join = tokio::spawn(async move {
        while let Some(m) = sub.next().await {
            callback(marker_from_ros2(m));
        }
    });
    Ok(SubscriptionHandle { join })
}

pub fn subscribe_marker_array(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(MarkerArray) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    let mut sub =
        node.subscribe::<r2r::visualization_msgs::msg::MarkerArray>(topic, default_qos())?;
    let join = tokio::spawn(async move {
        while let Some(arr) = sub.next().await {
            callback(MarkerArray {
                markers: arr.markers.into_iter().map(marker_from_ros2).collect(),
            });
        }
    });
    Ok(SubscriptionHandle { join })
}

pub fn subscribe_pose_stamped(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(PoseStamped) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    let mut sub = node.subscribe::<r2r::geometry_msgs::msg::PoseStamped>(topic, default_qos())?;
    let join = tokio::spawn(async move {
        while let Some(ps) = sub.next().await {
            callback(PoseStamped {
                header: header_from_ros2(ps.header),
                pose: pose_from_ros2(ps.pose),
            });
        }
    });
    Ok(SubscriptionHandle { join })
}

pub fn subscribe_pose_array(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(PoseArray) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    let mut sub = node.subscribe::<r2r::geometry_msgs::msg::PoseArray>(topic, default_qos())?;
    let join = tokio::spawn(async move {
        while let Some(pa) = sub.next().await {
            callback(PoseArray {
                header: header_from_ros2(pa.header),
                poses: pa.poses.into_iter().map(pose_from_ros2).collect(),
            });
        }
    });
    Ok(SubscriptionHandle { join })
}

pub fn subscribe_path(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
    callback: impl Fn(Path) + Send + 'static,
) -> Result<SubscriptionHandle, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    let mut sub = node.subscribe::<r2r::nav_msgs::msg::Path>(topic, default_qos())?;
    let join = tokio::spawn(async move {
        while let Some(path) = sub.next().await {
            callback(Path {
                header: header_from_ros2(path.header),
                poses: path
                    .poses
                    .into_iter()
                    .map(|ps| PoseStamped {
                        header: header_from_ros2(ps.header),
                        pose: pose_from_ros2(ps.pose),
                    })
                    .collect(),
            });
        }
    });
    Ok(SubscriptionHandle { join })
}

pub struct TwistPublisher {
    inner: r2r::Publisher<r2r::geometry_msgs::msg::Twist>,
}

pub fn publish_twist(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
) -> Result<TwistPublisher, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    Ok(TwistPublisher {
        inner: node.create_publisher::<r2r::geometry_msgs::msg::Twist>(
            topic,
            r2r::QosProfile::default(),
        )?,
    })
}

pub fn send_twist(pub_: &TwistPublisher, msg: Twist) {
    let mut m = r2r::geometry_msgs::msg::Twist::default();
    m.linear.x = msg.linear_x;
    m.linear.y = msg.linear_y;
    m.angular.z = msg.angular_z;
    let _ = pub_.inner.publish(&m);
}

pub struct PosePublisher {
    inner: r2r::Publisher<r2r::geometry_msgs::msg::Pose>,
}

pub fn publish_pose(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
) -> Result<PosePublisher, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    Ok(PosePublisher {
        inner: node
            .create_publisher::<r2r::geometry_msgs::msg::Pose>(topic, r2r::QosProfile::default())?,
    })
}

pub fn send_pose(pub_: &PosePublisher, pose: Pose) {
    let mut m = r2r::geometry_msgs::msg::Pose::default();
    m.position.x = pose.position.x;
    m.position.y = pose.position.y;
    m.position.z = pose.position.z;
    m.orientation.x = pose.orientation.x;
    m.orientation.y = pose.orientation.y;
    m.orientation.z = pose.orientation.z;
    m.orientation.w = pose.orientation.w;
    let _ = pub_.inner.publish(&m);
}

pub struct PoseStampedPublisher {
    inner: r2r::Publisher<r2r::geometry_msgs::msg::PoseStamped>,
}

pub fn publish_pose_stamped(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
) -> Result<PoseStampedPublisher, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    Ok(PoseStampedPublisher {
        inner: node.create_publisher::<r2r::geometry_msgs::msg::PoseStamped>(
            topic,
            r2r::QosProfile::default(),
        )?,
    })
}

pub fn send_pose_stamped(pub_: &PoseStampedPublisher, pose: Pose, frame_id: String) {
    let mut m = r2r::geometry_msgs::msg::PoseStamped::default();
    m.header.frame_id = frame_id;
    m.pose = {
        let mut p = r2r::geometry_msgs::msg::Pose::default();
        p.position.x = pose.position.x;
        p.position.y = pose.position.y;
        p.position.z = pose.position.z;
        p.orientation.x = pose.orientation.x;
        p.orientation.y = pose.orientation.y;
        p.orientation.z = pose.orientation.z;
        p.orientation.w = pose.orientation.w;
        p
    };
    let _ = pub_.inner.publish(&m);
}

pub struct PoseWithCovStampedPublisher {
    inner: r2r::Publisher<r2r::geometry_msgs::msg::PoseWithCovarianceStamped>,
}

pub fn publish_pose_with_cov_stamped(
    node: Arc<Mutex<r2r::Node>>,
    topic: &str,
) -> Result<PoseWithCovStampedPublisher, Box<dyn std::error::Error>> {
    let mut node = node.lock().unwrap();
    Ok(PoseWithCovStampedPublisher {
        inner: node.create_publisher::<r2r::geometry_msgs::msg::PoseWithCovarianceStamped>(
            topic,
            r2r::QosProfile::default(),
        )?,
    })
}

pub fn send_pose_with_cov_stamped(
    pub_: &PoseWithCovStampedPublisher,
    pose: Pose,
    frame_id: String,
) {
    let mut m = r2r::geometry_msgs::msg::PoseWithCovarianceStamped::default();
    m.header.frame_id = frame_id;
    m.pose.pose = {
        let mut p = r2r::geometry_msgs::msg::Pose::default();
        p.position.x = pose.position.x;
        p.position.y = pose.position.y;
        p.position.z = pose.position.z;
        p.orientation.x = pose.orientation.x;
        p.orientation.y = pose.orientation.y;
        p.orientation.z = pose.orientation.z;
        p.orientation.w = pose.orientation.w;
        p
    };
    let _ = pub_.inner.publish(&m);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn add(tf: &TfBuffer, parent: &str, child: &str, x: f64, received_at: Option<Instant>) {
        let mut ts = r2r::geometry_msgs::msg::TransformStamped::default();
        ts.header.frame_id = parent.to_string();
        ts.child_frame_id = child.to_string();
        ts.transform.translation.x = x;
        ts.transform.rotation.w = 1.0;
        let transforms = vec![ts];
        tf.ingest_tf_message(r2r::tf2_msgs::msg::TFMessage { transforms }, received_at);
    }

    #[test]
    fn lookup_follows_the_tree_and_reports_the_oldest_transform() {
        let tf = TfBuffer::new();
        let old = Instant::now();
        let new = old + StdDuration::from_secs(1);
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

        add(&tf, "map", "base", 7.0, Some(new)); // new parent
        assert_eq!(x("map", "laser"), Some((7.5, Some(new))));
        assert_eq!(x("odom", "laser"), Some((-2.5, Some(old))));

        add(&tf, "laser", "map", 0.0, None); // loop
        assert_eq!(x("map", "unknown"), None);
    }

    fn wait_until(what: &str, mut done: impl FnMut() -> bool) {
        let start = Instant::now();
        while !done() {
            assert!(start.elapsed() < StdDuration::from_secs(10), "no {what}");
            thread::sleep(StdDuration::from_millis(20));
        }
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn receives_latched_and_best_effort_topics() {
        let runtime = Ros2Runtime::init("termviz_test").unwrap();
        let context = r2r::Context::create().unwrap();
        let mut other = r2r::Node::create(context, "termviz_test_publisher", "").unwrap();

        // The map is published once, before the subscription exists.
        let latched = r2r::QosProfile::transient_local(r2r::QosProfile::default());
        let map_pub = other
            .create_publisher::<r2r::nav_msgs::msg::OccupancyGrid>("/termviz_test/map", latched)
            .unwrap();
        map_pub.publish(&Default::default()).unwrap();
        let (map_sender, map) = std::sync::mpsc::channel();
        let _map_sub = runtime
            .subscribe_occupancy_grid("/termviz_test/map", 1, move |_| {
                let _ = map_sender.send(());
            })
            .unwrap();
        wait_until("latched map", || map.try_recv().is_ok());

        let scan_pub = other
            .create_publisher::<r2r::sensor_msgs::msg::LaserScan>(
                "/termviz_test/scan",
                r2r::QosProfile::sensor_data(),
            )
            .unwrap();
        let (scan_sender, scan) = std::sync::mpsc::channel();
        let scan_sub = runtime
            .subscribe_laserscan("/termviz_test/scan", 1, move |_| {
                let _ = scan_sender.send(());
            })
            .unwrap();
        wait_until("best-effort scan", || {
            scan_pub.publish(&Default::default()).unwrap();
            scan.try_recv().is_ok()
        });
        assert!(runtime.topics().contains(&(
            "/termviz_test/scan".to_string(),
            "sensor_msgs/LaserScan".to_string()
        )));

        drop(scan_sub);
        wait_until("closed subscription", || {
            scan_pub.publish(&Default::default()).unwrap();
            scan_pub.get_inter_process_subscription_count().unwrap() == 0
        });
    }
}
