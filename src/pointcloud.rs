use crate::config::PointCloud2ListenerConfig;
use crate::ros;
use crate::ros::tf::TfClient;
use crate::ros::types;
use byteorder::{ByteOrder, LittleEndian};
use colorgrad::Gradient;
use std::sync::{Arc, RwLock};

use nalgebra::geometry::Point3;
use ratatui::style::Color;

use crate::transformation::ros_transform_to_isometry;

pub struct PointCloud2Listener {
    pub points: Arc<RwLock<Vec<ColoredPoint>>>,
    _tf: Arc<dyn TfClient>,
    _static_frame: String,
    _subscriber: ros::SubscriptionHandle,
}

#[derive(Clone)]
pub struct ColoredPoint {
    pub point: Point3<f64>,
    pub color: Color,
}

impl ColoredPoint {
    pub fn new(point: Option<Point3<f64>>, color: Option<Color>) -> ColoredPoint {
        ColoredPoint {
            point: point.unwrap_or(Point3::new(0.0, 0.0, 0.0)),
            color: color.unwrap_or(Color::Red),
        }
    }
}

fn get_channel_offset(name: &str, fields: &Vec<types::PointField>) -> Option<usize> {
    fields
        .iter()
        .find(|field| field.name == name)
        .map(|field| field.offset as usize)
}

/// Returns the data of each complete point.
fn point_data(msg: &types::PointCloud2) -> impl Iterator<Item = &[u8]> {
    msg.data
        .chunks_exact((msg.point_step as usize).max(1))
        .take(msg.width as usize * msg.height as usize)
}

/// Returns None if a coordinate is missing.
fn read_xyz(msg: &types::PointCloud2) -> Option<Vec<Point3<f64>>> {
    let x_offset = get_channel_offset("x", &msg.fields)?;
    let y_offset = get_channel_offset("y", &msg.fields)?;
    let z_offset = get_channel_offset("z", &msg.fields)?;
    let read = |data: &[u8], offset: usize| {
        let bytes = data.get(offset..offset + 4)?;
        Some(LittleEndian::read_f32(bytes) as f64)
    };
    point_data(msg)
        .map(|data| {
            Some(Point3::new(
                read(data, x_offset)?,
                read(data, y_offset)?,
                read(data, z_offset)?,
            ))
        })
        .collect()
}

/// Leaves the default color if the cloud has no RGB channel.
fn colorize_from_rgb(mut points: Vec<ColoredPoint>, msg: &types::PointCloud2) -> Vec<ColoredPoint> {
    if let Some(offset) = get_channel_offset("rgb", &msg.fields) {
        for (point, data) in points.iter_mut().zip(point_data(msg)) {
            if let Some(bgr) = data.get(offset..offset + 3) {
                point.color = Color::Rgb(bgr[2], bgr[1], bgr[0]);
            }
        }
    }
    points
}

pub fn colorize_points(mut points: Vec<ColoredPoint>, min_z: f64, max_z: f64) -> Vec<ColoredPoint> {
    let grad = colorgrad::preset::turbo();
    for pt in points.iter_mut() {
        let c = grad
            .at((pt.point.z - min_z) as f32 / (max_z - min_z) as f32)
            .to_rgba8();
        pt.color = Color::Rgb(c[0], c[1], c[2]);
    }
    points
}

impl PointCloud2Listener {
    pub fn new(
        config: PointCloud2ListenerConfig,
        tf: Arc<dyn TfClient>,
        static_frame: String,
    ) -> PointCloud2Listener {
        let occ_points = Arc::new(RwLock::new(Vec::<ColoredPoint>::new()));
        let cb_occ_points = occ_points.clone();
        let str_ = static_frame.clone();
        let local_tf = tf.clone();
        let use_rgb = config.use_rgb.clone();
        let _sub =
            ros::subscribe_pointcloud2(&config.topic, 1, move |cloud: types::PointCloud2| {
                let mut points: Vec<ColoredPoint> = Vec::new();
                let res =
                    local_tf.lookup_transform(&str_, &cloud.header.frame_id, cloud.header.stamp);
                match &res {
                    Ok(res) => res,
                    Err(_e) => return,
                };

                let isometry = ros_transform_to_isometry(&res.unwrap().transform);
                let mut max_z = f64::MIN;
                let mut min_z = f64::MAX;
                let xyz = match read_xyz(&cloud) {
                    Some(xyz) => xyz,
                    None => return,
                };
                for pt in xyz {
                    let trans_pt = isometry.transform_point(&pt);
                    if trans_pt.z > max_z {
                        max_z = trans_pt.z;
                    }
                    if trans_pt.z < min_z {
                        min_z = trans_pt.z;
                    }
                    points.push(ColoredPoint::new(Some(trans_pt), None));
                }
                if use_rgb {
                    points = colorize_from_rgb(points, &cloud);
                } else {
                    points = colorize_points(points, min_z, max_z);
                }
                points = points
                    .into_iter()
                    .filter(|n| !n.point.z.is_nan())
                    .collect::<Vec<_>>();
                let mut cb_occ_points = cb_occ_points.write().unwrap();
                *cb_occ_points = points;
            })
            .unwrap();

        PointCloud2Listener {
            points: occ_points,
            _tf: tf,
            _static_frame: static_frame.to_string(),
            _subscriber: _sub,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cloud(names: &[&str], data: Vec<f32>) -> types::PointCloud2 {
        types::PointCloud2 {
            width: 2,
            height: 1,
            point_step: 4 * names.len() as u32,
            fields: names
                .iter()
                .enumerate()
                .map(|(i, name)| types::PointField {
                    name: name.to_string(),
                    offset: 4 * i as u32,
                })
                .collect(),
            data: data.iter().flat_map(|v| v.to_le_bytes()).collect(),
            ..Default::default()
        }
    }

    #[test]
    fn incomplete_clouds_do_not_panic() {
        let full = cloud(&["x", "y", "z"], vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(read_xyz(&full).unwrap()[1], Point3::new(4.0, 5.0, 6.0));
        let short = cloud(&["x", "y", "z"], vec![1.0, 2.0, 3.0, 4.0]);
        assert_eq!(read_xyz(&short).unwrap().len(), 1);
        assert!(read_xyz(&cloud(&["x", "y"], vec![0.0; 4])).is_none());
        assert_eq!(
            colorize_from_rgb(vec![ColoredPoint::new(None, None)], &full)[0].color,
            Color::Red
        );
    }
}
