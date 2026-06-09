use rust_billiards_gui::{app, logging};

fn main() -> iced::Result {
    logging::init();
    app::run()
}
