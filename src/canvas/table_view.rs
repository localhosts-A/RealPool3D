//! iced canvas renderer for the billiards table.
//!
//! Rendering is deliberately passive: it draws current state and physics aim
//! guides supplied by higher layers, while hit testing reports only explicit
//! ball or pocket selections.

use iced::alignment::{Horizontal, Vertical};
use iced::mouse;
use iced::widget::canvas::{Cache, Event, Frame, Geometry, Path, Program, Stroke, Text, event};
use iced::{Color, Font, Pixels, Point, Rectangle, Renderer, Size, Theme};

use crate::interaction::{
    AimGuide, Rect, Vec2, ball_radius_pixels, layout_rect, pocket_centers, pocket_radius_pixels,
    project_ball_center, table_outline_points, visual_rail_segments,
};
use crate::model::{BallState, BallStatus, BallStyle};
use crate::theme::Palette;

const APP_FONT: Font = Font::with_name("微软雅黑");
const AIM_LINE_COLOR: Color = Color::from_rgba(0.94, 0.95, 0.98, 0.78);
const AIM_LINE1_COLOR: Color = Color::from_rgba(0.94, 0.95, 0.98, 0.42);
const AIM_LINE_WIDTH: f32 = 2.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClickTarget {
    Ball(u8),
    Pocket(usize),
}

/// Message adapter used by the generic canvas program to emit app events.
pub trait CanvasMessage: Clone {
    fn canvas_pressed(target: ClickTarget) -> Self;
}

#[derive(Debug, Default)]
pub struct CanvasState;

#[derive(Debug)]
pub struct TableCanvas<'a> {
    balls: &'a [BallState],
    palette: Palette,
    selected_pocket: Option<usize>,
    physics_aim_guide: Option<&'a AimGuide>,
    cache: Cache,
}

impl<'a> TableCanvas<'a> {
    /// Creates a canvas snapshot for the current table state.
    pub fn new(
        balls: &'a [BallState],
        palette: Palette,
        selected_pocket: Option<usize>,
        physics_aim_guide: Option<&'a AimGuide>,
    ) -> Self {
        Self {
            balls,
            palette,
            selected_pocket,
            physics_aim_guide,
            cache: Cache::new(),
        }
    }

    fn table_and_radius(&self, bounds: Rectangle) -> (Rect, f32) {
        let felt = layout_rect(Rect::new(0.0, 0.0, bounds.width, bounds.height), 38.0);
        let ball_radius = ball_radius_pixels(felt);
        (felt, ball_radius)
    }
}

impl<'a, Message> Program<Message> for TableCanvas<'a>
where
    Message: CanvasMessage,
{
    type State = CanvasState;

    fn update(
        &self,
        _state: &mut Self::State,
        event: Event,
        bounds: Rectangle,
        cursor: mouse::Cursor,
    ) -> (event::Status, Option<Message>) {
        let (table, radius) = self.table_and_radius(bounds);

        if let Event::Mouse(mouse::Event::ButtonPressed(mouse::Button::Left)) = event
            && let Some(position) = cursor.position_in(bounds)
        {
            if let Some(ball) =
                hit_test_projected_ball(self.balls, table, (position.x, position.y), radius)
            {
                return (
                    event::Status::Captured,
                    Some(Message::canvas_pressed(ClickTarget::Ball(ball))),
                );
            }
            let pocket_radius = pocket_radius_pixels(table);
            if let Some(pocket) =
                hit_test_projected_pocket(table, (position.x, position.y), pocket_radius)
            {
                return (
                    event::Status::Captured,
                    Some(Message::canvas_pressed(ClickTarget::Pocket(pocket))),
                );
            }
        }

        (event::Status::Ignored, None)
    }

    fn draw(
        &self,
        _state: &Self::State,
        renderer: &Renderer,
        _theme: &Theme,
        bounds: Rectangle,
        _cursor: mouse::Cursor,
    ) -> Vec<Geometry> {
        let geometry = self
            .cache
            .draw(renderer, bounds.size(), |frame: &mut Frame| {
                let outer = layout_rect(Rect::new(0.0, 0.0, bounds.width, bounds.height), 18.0);

                let outer_path = Path::rounded_rectangle(
                    Point::new(outer.x, outer.y),
                    Size::new(outer.width, outer.height),
                    26.0.into(),
                );
                frame.fill(&outer_path, self.palette.table_wood);

                let (felt, ball_radius) = self.table_and_radius(bounds);
                let outline_points = table_outline_points(felt);
                let felt_path = Path::new(|builder| {
                    builder.move_to(Point::new(outline_points[0].x, outline_points[0].y));
                    for point in outline_points.iter().skip(1) {
                        builder.line_to(Point::new(point.x, point.y));
                    }
                    builder.close();
                });
                frame.fill(&felt_path, self.palette.table_felt);
                frame.stroke(
                    &felt_path,
                    Stroke::default()
                        .with_width(3.0)
                        .with_color(Color::from_rgba(0.94, 0.98, 0.96, 0.18)),
                );

                let pocket_radius = pocket_radius_pixels(felt);
                for (index, pocket) in pocket_centers(felt).into_iter().enumerate() {
                    let pocket_rim =
                        Path::circle(Point::new(pocket.x, pocket.y), pocket_radius * 1.16);
                    frame.fill(&pocket_rim, Color::from_rgba(0.48, 0.30, 0.16, 0.82));
                    if self.selected_pocket == Some(index) {
                        let pocket_highlight =
                            Path::circle(Point::new(pocket.x, pocket.y), pocket_radius * 1.28);
                        frame.stroke(
                            &pocket_highlight,
                            Stroke::default()
                                .with_width(3.0)
                                .with_color(self.palette.selection),
                        );
                    }
                    let pocket_path = Path::circle(Point::new(pocket.x, pocket.y), pocket_radius);
                    frame.fill(&pocket_path, self.palette.pocket);
                }

                for (start, end) in visual_rail_segments(felt) {
                    let rail = Path::line(Point::new(start.x, start.y), Point::new(end.x, end.y));
                    frame.stroke(
                        &rail,
                        Stroke::default()
                            .with_width(2.4)
                            .with_color(Color::from_rgba(0.90, 0.96, 0.92, 0.42)),
                    );
                }

                if let Some(guide) = self.physics_aim_guide {
                    draw_projected_aim_polyline(frame, felt, &guide.main_path, AIM_LINE_COLOR);
                    if guide.aim_line1_visible
                        && let Some(object_path) = guide.object_path.as_ref()
                    {
                        draw_projected_aim_polyline(
                            frame,
                            felt,
                            object_path.as_slice(),
                            AIM_LINE1_COLOR,
                        );
                    }
                }

                for ball in self.balls {
                    if matches!(ball.status, BallStatus::Pocketed) {
                        continue;
                    }

                    let center = project_ball_center(
                        felt,
                        Vec2::new(ball.position.x as f32, ball.position.y as f32),
                    );
                    let ball_path = Path::circle(Point::new(center.x, center.y), ball_radius);

                    let fill = match ball.style {
                        BallStyle::Cue => Color::from_rgb8(244, 244, 240),
                        BallStyle::Eight => Color::from_rgb8(16, 17, 20),
                        BallStyle::Solid | BallStyle::Stripe => Color::from_rgb8(
                            ball.color_rgb[0],
                            ball.color_rgb[1],
                            ball.color_rgb[2],
                        ),
                    };

                    frame.fill(&ball_path, fill);
                    if matches!(ball.style, BallStyle::Stripe) {
                        let stripe = Path::rectangle(
                            Point::new(center.x - ball_radius, center.y - ball_radius * 0.36),
                            Size::new(ball_radius * 2.0, ball_radius * 0.72),
                        );
                        frame.fill(&stripe, Color::WHITE);
                    }

                    let number_spot_radius = match ball.style {
                        BallStyle::Cue => ball_radius * 0.22,
                        _ => ball_radius * 0.38,
                    };
                    if !matches!(ball.style, BallStyle::Cue) {
                        let number_spot =
                            Path::circle(Point::new(center.x, center.y), number_spot_radius);
                        frame.fill(&number_spot, Color::WHITE);
                    }

                    let stroke_color = match ball.status {
                        BallStatus::Selected => self.palette.selection,
                        BallStatus::Pocketed => Color::TRANSPARENT,
                        BallStatus::Idle => Color::from_rgba(0.0, 0.0, 0.0, 0.24),
                    };
                    let stroke_width = if matches!(ball.status, BallStatus::Selected) {
                        3.0
                    } else {
                        1.0
                    };

                    frame.stroke(
                        &ball_path,
                        Stroke::default()
                            .with_width(stroke_width)
                            .with_color(stroke_color),
                    );

                    frame.fill_text(Text {
                        content: ball.label.clone(),
                        position: Point::new(center.x, center.y),
                        color: if ball.number == 8 {
                            Color::WHITE
                        } else {
                            Color::from_rgb8(17, 17, 17)
                        },
                        size: Pixels((ball_radius * 0.9).max(11.0)),
                        font: APP_FONT,
                        horizontal_alignment: Horizontal::Center,
                        vertical_alignment: Vertical::Center,
                        ..Text::default()
                    });
                }
            });

        vec![geometry]
    }

    fn mouse_interaction(
        &self,
        _state: &Self::State,
        bounds: Rectangle,
        cursor: mouse::Cursor,
    ) -> mouse::Interaction {
        let (table, radius) = self.table_and_radius(bounds);
        let pocket_radius = pocket_radius_pixels(table);

        if let Some(position) = cursor.position_in(bounds) {
            if hit_test_projected_ball(self.balls, table, (position.x, position.y), radius)
                .is_some()
            {
                return mouse::Interaction::Pointer;
            }
            if hit_test_projected_pocket(table, (position.x, position.y), pocket_radius).is_some() {
                return mouse::Interaction::Pointer;
            }
        }

        mouse::Interaction::default()
    }
}

fn draw_projected_aim_polyline(frame: &mut Frame, table: Rect, path: &[Vec2], color: Color) {
    for segment in path.windows(2) {
        let start = project_ball_center(table, segment[0]);
        let end = project_ball_center(table, segment[1]);
        let line = Path::line(Point::new(start.x, start.y), Point::new(end.x, end.y));
        frame.stroke(
            &line,
            Stroke::default()
                .with_width(AIM_LINE_WIDTH)
                .with_color(color),
        );
    }
}

fn hit_test_projected_ball(
    balls: &[BallState],
    table: Rect,
    cursor: (f32, f32),
    radius: f32,
) -> Option<u8> {
    balls
        .iter()
        .filter(|ball| !matches!(ball.status, BallStatus::Pocketed))
        .find(|ball| {
            let center = project_ball_center(
                table,
                Vec2::new(ball.position.x as f32, ball.position.y as f32),
            );
            let dx = center.x - cursor.0;
            let dy = center.y - cursor.1;
            dx * dx + dy * dy <= radius * radius
        })
        .map(|ball| ball.number)
}

fn hit_test_projected_pocket(table: Rect, cursor: (f32, f32), radius: f32) -> Option<usize> {
    pocket_centers(table)
        .into_iter()
        .enumerate()
        .find(|(_, pocket)| {
            let dx = pocket.x - cursor.0;
            let dy = pocket.y - cursor.1;
            dx * dx + dy * dy <= radius * radius
        })
        .map(|(index, _)| index)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_vec2_close(actual: Vec2, expected: Vec2) {
        assert!((actual.x - expected.x).abs() < 0.000_1);
        assert!((actual.y - expected.y).abs() < 0.000_1);
    }

    #[test]
    fn projected_prediction_path_uses_the_supplied_felt_projection() {
        let felt = Rect::new(27.0, 41.0, 216.7937, 400.0);
        let path = [Vec2::new(0.25, 0.75), Vec2::new(0.80, 0.20)];
        let actual = projected_aim_segments_for_test(felt, &path);

        assert_vec2_close(
            actual[0].0,
            project_ball_center(felt, Vec2::new(0.25, 0.75)),
        );
        assert_vec2_close(
            actual[0].1,
            project_ball_center(felt, Vec2::new(0.80, 0.20)),
        );
    }

    fn projected_aim_segments_for_test(table: Rect, path: &[Vec2]) -> Vec<(Vec2, Vec2)> {
        path.windows(2)
            .map(|segment| {
                (
                    project_ball_center(table, segment[0]),
                    project_ball_center(table, segment[1]),
                )
            })
            .collect()
    }
}
