//! Image view mode allows to visualize images from the given topics.

use self::image::ImageListener;
use crate::app_modes::{input, AppMode, BaseMode, Drawable};
use crate::config::ImageListenerConfig;
use crate::image;
use ::image::{imageops, RgbaImage};
use ratatui::buffer::Buffer;
use ratatui::layout::Rect;
use ratatui::layout::{Alignment, Constraint, Layout};
use ratatui::style::{Color, Modifier, Style};
use ratatui::text::{Line, Span};
use ratatui::widgets::{Block, Borders, Paragraph, Wrap};
use ratatui::Frame;

/// Draws the image centered in the area, and shrinks it if it is too big.
/// A terminal cell is about twice as high as wide, so it covers two rows of pixels.
fn draw_image(img: &RgbaImage, area: Rect, buf: &mut Buffer) {
    let (max_width, max_height) = (area.width as u32, 2 * area.height as u32);
    if img.width() == 0 || img.height() == 0 || area.is_empty() {
        return;
    }
    let resized;
    let img = if img.width() > max_width || img.height() > max_height {
        resized = imageops::resize(img, max_width, max_height, imageops::FilterType::Nearest);
        &resized
    } else {
        img
    };
    let left = area.x + (area.width - img.width() as u16) / 2;
    let top = area.y + (area.height - (img.height() / 2) as u16) / 2;
    for y in 0..img.height() / 2 {
        for x in 0..img.width() {
            let [r, g, b, _] = img.get_pixel(x, 2 * y).0;
            buf[(left + x as u16, top + y as u16)]
                .set_char('█')
                .set_fg(Color::Rgb(r, g, b));
        }
    }
}

pub struct ImageView {
    images: Vec<ImageListener>,
    active_sub: usize,
}

/// Represents the image view mode.
impl ImageView {
    pub fn new(image_topics: Vec<ImageListenerConfig>) -> ImageView {
        let mut images: Vec<image::ImageListener> = Vec::new();
        for image_config in image_topics {
            images.push(image::ImageListener::new(image_config));
        }
        ImageView {
            images: images,
            active_sub: 0,
        }
    }
}

impl AppMode for ImageView {
    fn run(&mut self) {
        if self.images.len() > 0 && !self.images[self.active_sub].is_active() {
            self.images[self.active_sub].activate();
        }
    }

    fn reset(&mut self) {
        for sub in self.images.iter_mut() {
            if sub.is_active() {
                sub.deactivate();
            }
        }
    }

    fn handle_input(&mut self, input: &String) {
        if self.images.len() > 0 {
            match input.as_str() {
                input::LEFT | input::PREVIOUS => {
                    self.images[self.active_sub].deactivate();
                    self.active_sub = if self.active_sub > 0 {
                        self.active_sub - 1
                    } else {
                        self.images.len() - 1
                    };
                }
                input::RIGHT | input::NEXT => {
                    self.images[self.active_sub].deactivate();
                    self.active_sub = (self.active_sub + 1) % self.images.len();
                }
                input::ROTATE_RIGHT => {
                    self.images[self.active_sub].rotate(90);
                }
                input::ROTATE_LEFT => {
                    self.images[self.active_sub].rotate(-90);
                }
                _ => (),
            }
        }
    }

    fn get_description(&self) -> Vec<String> {
        vec!["This mode allows to visualize images received on the given topics.".to_string()]
    }

    fn get_keymap(&self) -> Vec<[String; 2]> {
        vec![
            [
                input::LEFT.to_string(),
                "Switches to the previous image.".to_string(),
            ],
            [
                input::RIGHT.to_string(),
                "Switches to the next image.".to_string(),
            ],
            [
                input::ROTATE_LEFT.to_string(),
                "Rotates the image counter-clockwise.".to_string(),
            ],
            [
                input::ROTATE_RIGHT.to_string(),
                "Rotates the image clockwise.".to_string(),
            ],
        ]
    }

    fn get_name(&self) -> String {
        "Image".to_string()
    }
}

impl Drawable for ImageView {
    fn draw(&self, f: &mut Frame) {
        let chunks = Layout::default()
            .constraints([Constraint::Length(1), Constraint::Percentage(100)].as_ref())
            .split(f.area());
        if self.images.len() == 0 {
            let header = Paragraph::new(Line::from(Span::raw(
                self.get_name() + " view - No topic configured!",
            )))
            .block(Block::default().borders(Borders::NONE))
            .style(Style::default().fg(Color::White))
            .alignment(Alignment::Center)
            .wrap(Wrap { trim: false });
            f.render_widget(header, chunks[0]);
        } else {
            for image_sub in &self.images {
                if image_sub.is_active() {
                    let header = Paragraph::new(Line::from(vec![
                        Span::styled(
                            self.get_name() + " view",
                            Style::default().fg(Color::Red).add_modifier(Modifier::BOLD),
                        ),
                        Span::raw(" - Topic: /".to_string() + &image_sub.config.topic),
                    ]))
                    .block(Block::default().borders(Borders::NONE))
                    .style(Style::default().fg(Color::White))
                    .alignment(Alignment::Left)
                    .wrap(Wrap { trim: false });
                    f.render_widget(header, chunks[0]);
                    match &*image_sub.img.read().unwrap() {
                        Ok(img) => draw_image(img, chunks[1], f.buffer_mut()),
                        Err(e) => f.render_widget(
                            Paragraph::new(e.as_str()).style(Style::default().fg(Color::Red)),
                            chunks[1],
                        ),
                    }
                    break;
                }
            }
        }
    }
}

impl BaseMode for ImageView {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn images_of_any_size_stay_inside_the_area() {
        let area = Rect::new(2, 1, 10, 5);
        for (width, height) in [
            (0, 0),
            (1, 1),
            (4, 4),
            (10, 10),
            (11, 3),
            (3, 11),
            (640, 480),
        ] {
            let mut buf = Buffer::empty(Rect::new(0, 0, 14, 8));
            draw_image(&RgbaImage::new(width, height), area, &mut buf);
            for y in 0..8 {
                for x in 0..14 {
                    let inside = area.contains((x, y).into());
                    assert!(inside || buf[(x, y)].symbol() == " ", "{width}x{height}");
                }
            }
        }
    }
}
