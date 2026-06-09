#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BallStatus {
    Idle,
    Selected,
    Pocketed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BallStyle {
    Cue,
    Solid,
    Eight,
    Stripe,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BallGroup {
    Solids,
    Stripes,
}

impl BallGroup {
    pub const fn opposite(self) -> Self {
        match self {
            Self::Solids => Self::Stripes,
            Self::Stripes => Self::Solids,
        }
    }

    pub const fn from_rule_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Solids),
            1 => Some(Self::Stripes),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NormalizedPosition {
    pub x: f64,
    pub y: f64,
}

impl NormalizedPosition {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CueState {
    pub world_origin_x: f32,
    pub world_origin_z: f32,
    pub world_direction_x: f32,
    pub world_direction_z: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BallState {
    pub number: u8,
    pub label: String,
    pub position: NormalizedPosition,
    pub status: BallStatus,
    pub style: BallStyle,
    pub color_rgb: [u8; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct PlayerInfo {
    pub slot: u8,
    pub id: i32,
    pub name: String,
    pub is_local: bool,
    pub group: Option<BallGroup>,
    pub pocketed_group_balls: Vec<u8>,
}

impl PlayerInfo {
    pub fn new(slot: u8, id: i32, name: impl Into<String>, is_local: bool) -> Self {
        Self {
            slot,
            id,
            name: name.into(),
            is_local,
            group: None,
            pocketed_group_balls: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct MatchPlayerState {
    pub players: Vec<PlayerInfo>,
    pub current_slot: Option<u8>,
    pub group_owner_slot: Option<u8>,
    pub current_slot_group: Option<BallGroup>,
    pub opponent_cue_yaw_degrees: Option<f32>,
}

pub fn derive_match_player_state(
    mut players: Vec<PlayerInfo>,
    current_slot: Option<u8>,
    group_owner_slot: Option<u8>,
    current_slot_group: Option<BallGroup>,
    balls: &[BallState],
    opponent_cue_yaw_degrees: Option<f32>,
) -> MatchPlayerState {
    let current_player_id = current_slot.and_then(|slot| {
        players
            .iter()
            .find(|player| player.slot == slot)
            .map(|player| player.id)
    });
    let group_owner_player_id = group_owner_slot.and_then(|slot| {
        players
            .iter()
            .find(|player| player.slot == slot)
            .map(|player| player.id)
    });
    normalize_display_slots(&mut players);
    let display_current_slot = current_player_id
        .and_then(|id| {
            players
                .iter()
                .find(|player| player.id == id)
                .map(|player| player.slot)
        })
        .or_else(|| current_slot.filter(|slot| players.iter().any(|player| player.slot == *slot)));
    let display_group_owner_slot = group_owner_player_id
        .and_then(|id| {
            players
                .iter()
                .find(|player| player.id == id)
                .map(|player| player.slot)
        })
        .or_else(|| {
            group_owner_slot.filter(|slot| players.iter().any(|player| player.slot == *slot))
        });

    if let Some(group) = fixed_slot_zero_group(display_group_owner_slot, current_slot_group) {
        for player in &mut players {
            player.group = if player.slot == 0 {
                Some(group)
            } else {
                Some(group.opposite())
            };
        }
    }

    for player in &mut players {
        player.pocketed_group_balls = pocketed_balls_for_group(balls, player.group);
    }

    MatchPlayerState {
        players,
        current_slot: display_current_slot,
        group_owner_slot: display_group_owner_slot,
        current_slot_group,
        opponent_cue_yaw_degrees,
    }
}

fn normalize_display_slots(players: &mut [PlayerInfo]) {
    if players.len() != 2 {
        return;
    }

    let Some(local_index) = players.iter().position(|player| player.is_local) else {
        return;
    };
    players.swap(0, local_index);
    for (slot, player) in players.iter_mut().enumerate() {
        player.slot = slot as u8;
    }
}

fn fixed_slot_zero_group(
    current_slot: Option<u8>,
    current_slot_group: Option<BallGroup>,
) -> Option<BallGroup> {
    let group = current_slot_group?;
    current_slot.map(|slot| if slot == 1 { group.opposite() } else { group })
}

fn pocketed_balls_for_group(balls: &[BallState], group: Option<BallGroup>) -> Vec<u8> {
    let Some(group) = group else {
        return Vec::new();
    };

    balls
        .iter()
        .filter(|ball| ball.status == BallStatus::Pocketed)
        .filter(|ball| match group {
            BallGroup::Solids => ball.style == BallStyle::Solid,
            BallGroup::Stripes => ball.style == BallStyle::Stripe,
        })
        .map(|ball| ball.number)
        .collect()
}
