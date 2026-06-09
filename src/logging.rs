use std::sync::Once;

static LOGGING_INIT: Once = Once::new();

pub fn init() {
    LOGGING_INIT.call_once(|| {
        let env = env_logger::Env::default().default_filter_or("info");
        let _ = env_logger::Builder::from_env(env).try_init();
    });
}
