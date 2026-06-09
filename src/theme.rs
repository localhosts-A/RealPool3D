use iced::Color;

#[derive(Debug, Clone, Copy)]
pub struct Palette {
    pub app_bg: Color,
    pub table_wood: Color,
    pub table_felt: Color,
    pub pocket: Color,
    pub selection: Color,
}

impl Default for Palette {
    fn default() -> Self {
        Self {
            app_bg: Color::from_rgb8(14, 20, 27),
            table_wood: Color::from_rgb8(93, 58, 31),
            table_felt: Color::from_rgb8(25, 128, 79),
            pocket: Color::from_rgb8(11, 11, 12),
            selection: Color::from_rgb8(255, 221, 64),
        }
    }
}
