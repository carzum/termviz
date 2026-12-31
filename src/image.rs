use crate::config::ImageListenerConfig;
use crate::ros;
use crate::ros::types;
use byteorder::{ByteOrder, LittleEndian};
use image::{imageops, DynamicImage, ImageBuffer, RgbaImage};
use std::sync::{Arc, RwLock};

// remap a value from range min_val - max_val to 0 - 255
fn remap_u8(val: f64, min_val: f64, max_val: f64) -> u8 {
    ((val - min_val) * (u8::MAX as f64 / (max_val - min_val))) as u8
}

fn read_img_msg(img_msg: types::Image) -> Result<RgbaImage, String> {
    let (width, height, mut data) = (img_msg.width, img_msg.height, img_msg.data);
    let encoding = img_msg.encoding.as_str();
    if matches!(encoding, "bgr8" | "bgra8") {
        let channels = if encoding == "bgr8" { 3 } else { 4 };
        for pixel in data.chunks_exact_mut(channels) {
            pixel.swap(0, 2);
        }
    }
    let gray = |data| ImageBuffer::from_raw(width, height, data).map(DynamicImage::ImageLuma8);
    let img = match encoding {
        "8UC1" | "mono8" => gray(data),
        "16UC1" | "mono16" => gray(read_u16(&data)),
        "32FC1" => gray(read_f32(&data)),
        "8UC3" | "rgb8" | "bgr8" => {
            ImageBuffer::from_raw(width, height, data).map(DynamicImage::ImageRgb8)
        }
        "8UC4" | "rgba8" | "bgra8" => {
            ImageBuffer::from_raw(width, height, data).map(DynamicImage::ImageRgba8)
        }
        _ => return Err(format!("Image encoding {encoding:?} is not supported")),
    };
    img.map(|img| img.to_rgba8())
        .ok_or_else(|| format!("The data is too short for a {width}x{height} {encoding} image"))
}

fn read_f32(vec: &Vec<u8>) -> Vec<u8> {
    let mut vals: Vec<f32> = Vec::with_capacity(vec.len() / 4);
    let mut max_val = f32::MIN;
    let mut min_val = f32::MAX;
    for elem in vec.chunks_exact(4) {
        let val = LittleEndian::read_f32(&elem);
        vals.push(val);
        if val > max_val {
            max_val = val;
        }
        if val < min_val {
            min_val = val;
        }
    }
    let mut bytes: Vec<u8> = Vec::with_capacity(vals.len());
    for val in vals {
        bytes.push(remap_u8(val as f64, min_val as f64, max_val as f64));
    }
    bytes
}

fn read_u16(vec: &Vec<u8>) -> Vec<u8> {
    let mut vals: Vec<u16> = Vec::with_capacity(vec.len() / 2);
    let mut max_val = u16::MIN;
    let mut min_val = u16::MAX;
    for elem in vec.chunks_exact(2) {
        let val = LittleEndian::read_u16(&elem);
        vals.push(val);
        if val > max_val {
            max_val = val;
        }
        if val < min_val {
            min_val = val;
        }
    }
    let mut bytes: Vec<u8> = Vec::with_capacity(vals.len());
    for val in vals {
        bytes.push(remap_u8(val as f64, min_val as f64, max_val as f64));
    }
    bytes
}

pub struct ImageListener {
    pub config: ImageListenerConfig,
    /// The last image, or the reason why it cannot be shown.
    pub img: Arc<RwLock<Result<RgbaImage, String>>>,
    _subscriber: Option<ros::SubscriptionHandle>,
    _rotation: Arc<RwLock<i64>>,
}

impl ImageListener {
    pub fn new(config: ImageListenerConfig) -> ImageListener {
        let img = Arc::new(RwLock::new(Ok(RgbaImage::new(0, 0))));
        let default_rotation = config.rotation.clone();
        ImageListener {
            config,
            img,
            _subscriber: None,
            _rotation: Arc::new(RwLock::new(default_rotation)),
        }
    }

    pub fn setup_sub(&mut self) {
        let cb_img = self.img.clone();
        let cb_rotation = self._rotation.clone();
        let sub = ros::subscribe_image(&self.config.topic, 1, move |img_msg: types::Image| {
            let rot = *cb_rotation.read().unwrap();
            let img = read_img_msg(img_msg).map(|img| match rot {
                90 => imageops::rotate90(&img),
                180 => imageops::rotate180(&img),
                270 => imageops::rotate270(&img),
                _ => img,
            });
            let mut cb_img = cb_img.write().unwrap();
            *cb_img = img;
        })
        .unwrap();
        self._subscriber = Some(sub)
    }

    pub fn is_active(&self) -> bool {
        self._subscriber.is_some()
    }

    pub fn activate(&mut self) {
        self.setup_sub();
    }

    pub fn deactivate(&mut self) {
        self._subscriber = None;
    }

    pub fn rotate(&mut self, angle: i64) {
        let mut rot = *self._rotation.read().unwrap();
        rot += angle;
        if rot < 0 {
            rot = 270;
        }
        if rot > 270 {
            rot = 0;
        }
        let mut rotation = self._rotation.write().unwrap();
        *rotation = rot;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(encoding: &str, data: Vec<u8>) -> types::Image {
        types::Image {
            width: 1,
            height: 1,
            encoding: encoding.to_string(),
            data,
            ..Default::default()
        }
    }

    #[test]
    fn color_channels_are_in_the_right_order() {
        for (encoding, data) in [
            ("rgb8", vec![1, 2, 3]),
            ("bgr8", vec![3, 2, 1]),
            ("rgba8", vec![1, 2, 3, 255]),
            ("bgra8", vec![3, 2, 1, 255]),
        ] {
            let img = read_img_msg(image(encoding, data)).unwrap();
            assert_eq!(img.get_pixel(0, 0).0, [1, 2, 3, 255], "{encoding}");
        }
    }

    #[test]
    fn bad_images_are_errors() {
        assert!(read_img_msg(image("bayer_rggb8", vec![0])).is_err());
        assert!(read_img_msg(image("rgb8", vec![0, 0])).is_err());
        assert!(read_img_msg(image("32FC1", vec![0, 0])).is_err());
    }
}
