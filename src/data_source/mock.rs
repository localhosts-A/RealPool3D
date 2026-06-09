use crate::model::{
    BallGroup, BallState, BallStatus, BallStyle, MatchPlayerState, NormalizedPosition, PlayerInfo,
    derive_match_player_state,
};

pub fn default_rack() -> Vec<BallState> {
    let mut balls = Vec::with_capacity(16);
    balls.push(BallState {
        number: 0,
        label: "0".to_string(),
        position: NormalizedPosition::new(0.18, 0.50),
        status: BallStatus::Idle,
        style: BallStyle::Cue,
        color_rgb: [244, 244, 240],
    });

    let rack_numbers = [1_u8, 2, 3, 4, 8, 6, 7, 9, 10, 11, 12, 13, 14, 15, 5];
    let rack_positions = [
        (0.68, 0.40),
        (0.665, 0.46),
        (0.695, 0.46),
        (0.65, 0.52),
        (0.68, 0.52),
        (0.71, 0.52),
        (0.635, 0.58),
        (0.665, 0.58),
        (0.695, 0.58),
        (0.725, 0.58),
        (0.62, 0.64),
        (0.65, 0.64),
        (0.68, 0.64),
        (0.71, 0.64),
        (0.74, 0.64),
    ];

    for (number, (x, y)) in rack_numbers.into_iter().zip(rack_positions) {
        let (style, color) = match number {
            8 => (BallStyle::Eight, [16, 17, 20]),
            1 => (BallStyle::Solid, [255, 222, 46]),
            2 => (BallStyle::Solid, [33, 103, 241]),
            3 => (BallStyle::Solid, [210, 56, 51]),
            4 => (BallStyle::Solid, [111, 57, 183]),
            5 => (BallStyle::Solid, [243, 125, 30]),
            6 => (BallStyle::Solid, [47, 141, 87]),
            7 => (BallStyle::Solid, [122, 33, 30]),
            9 => (BallStyle::Stripe, [255, 222, 46]),
            10 => (BallStyle::Stripe, [33, 103, 241]),
            11 => (BallStyle::Stripe, [210, 56, 51]),
            12 => (BallStyle::Stripe, [111, 57, 183]),
            13 => (BallStyle::Stripe, [243, 125, 30]),
            14 => (BallStyle::Stripe, [47, 141, 87]),
            _ => (BallStyle::Stripe, [122, 33, 30]),
        };

        balls.push(BallState {
            number,
            label: number.to_string(),
            position: NormalizedPosition::new(x, y),
            status: BallStatus::Idle,
            style,
            color_rgb: color,
        });
    }

    balls
}

#[derive(Debug, Clone)]
pub struct MockDataSource {
    balls: Vec<BallState>,
    player_state: MatchPlayerState,
    phase: f32,
}

impl MockDataSource {
    pub fn new() -> Self {
        let balls = default_rack();
        Self {
            player_state: mock_player_state(&balls),
            balls,
            phase: 0.0,
        }
    }
}

impl Default for MockDataSource {
    fn default() -> Self {
        Self::new()
    }
}

impl super::DataSource for MockDataSource {
    fn balls(&self) -> &[BallState] {
        &self.balls
    }

    fn tick(&mut self, dt_seconds: f32) -> Option<Vec<BallState>> {
        self.phase += dt_seconds;

        if let Some(cue_ball) = self.balls.iter_mut().find(|ball| ball.number == 0) {
            cue_ball.position.x = 0.18 + (self.phase.sin() as f64) * 0.01;
        }

        self.player_state = mock_player_state(&self.balls);
        Some(self.balls.clone())
    }

    fn reset(&mut self) {
        self.balls = default_rack();
        self.player_state = mock_player_state(&self.balls);
        self.phase = 0.0;
    }

    fn player_state(&self) -> Option<&MatchPlayerState> {
        Some(&self.player_state)
    }
}

fn mock_player_state(balls: &[BallState]) -> MatchPlayerState {
    derive_match_player_state(
        vec![
            PlayerInfo::new(0, -29, "Local Player", true),
            PlayerInfo::new(1, -28, "Opponent", false),
        ],
        Some(0),
        Some(0),
        Some(BallGroup::Solids),
        balls,
        None,
    )
}
