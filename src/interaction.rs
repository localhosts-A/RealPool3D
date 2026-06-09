//! Table-space interaction geometry and physics-backed pot analysis.
//!
//! UI code uses this module for normalized table projection, hit testing, and
//! selecting shots. Pot decisions are delegated to the recovered RE/MySim
//! physics simulator; geometry helpers never fabricate a successful pot.

use std::fmt::{Display, Formatter};

use crate::physics::{
    BALL_RADIUS_UNITS as PHYSICS_BALL_RADIUS_UNITS, BallInput, MY_SIM_POCKET_RADIUS_Q19,
    MY_SIM_RAIL_POCKET_GAP_Q19, MY_SIM_SIDE_POCKET_OUTSET_Q19, Q19_SCALE, ShotPath,
    ShotSearchConfig, ShotSearchError, TABLE_HALF_LENGTH_UNITS as PHYSICS_TABLE_HALF_LENGTH_UNITS,
    TABLE_HALF_WIDTH_UNITS as PHYSICS_TABLE_HALF_WIDTH_UNITS, find_pot_shot,
};

pub use crate::physics::Vec2;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub width: f32,
    pub height: f32,
}

impl Rect {
    pub const fn new(x: f32, y: f32, width: f32, height: f32) -> Self {
        Self {
            x,
            y,
            width,
            height,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct AimGuide {
    pub main_path: ShotPath,
    pub object_ball_number: Option<u8>,
    pub object_path: Option<ShotPath>,
    pub aim_line1_visible: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PotRoute {
    PhysicsSearch,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PotAngleAnalysis {
    pub target_ball_number: u8,
    pub pocket_index: usize,
    pub route: PotRoute,
    pub target_angle_deg: f32,
    pub current_angle_deg: Option<f32>,
    pub delta_angle_deg: Option<f32>,
    pub cue_contact_point: Vec2,
    pub cue_strike_direction_world: Vec2,
    pub impact_efficiency: f32,
    pub cue_to_contact_distance_units: f32,
    pub target_to_pocket_distance_units: f32,
    pub recommended_stroke_scale: f32,
    pub shot_delta_world: Vec2,
    pub pocket_path_clear: bool,
    pub cue_path_clear: bool,
    pub physics_verified: bool,
    pub physics_pocket_index: Option<usize>,
    pub physics_angle_deg: Option<f32>,
    pub physics_direction_world: Option<Vec2>,
    pub physics_stroke_scale: Option<f32>,
    pub physics_aim_guide: Option<AimGuide>,
    pub blocking_ball_to_pocket: Option<u8>,
    pub blocking_ball_to_contact: Option<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum PotAnalysisError {
    MissingTargetBall(u8),
    InvalidPocket(usize),
    PhysicsSearch(ShotSearchError),
}

impl Display for PotAnalysisError {
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingTargetBall(number) => {
                write!(formatter, "pot analysis target ball {number} is missing")
            }
            Self::InvalidPocket(index) => {
                write!(formatter, "pot analysis pocket {index} is invalid")
            }
            Self::PhysicsSearch(error) => write!(formatter, "{error}"),
        }
    }
}

impl std::error::Error for PotAnalysisError {}

impl From<ShotSearchError> for PotAnalysisError {
    fn from(error: ShotSearchError) -> Self {
        match error {
            ShotSearchError::MissingTargetBall(number) => Self::MissingTargetBall(number),
            ShotSearchError::InvalidPocket(index) => Self::InvalidPocket(index),
            error => Self::PhysicsSearch(error),
        }
    }
}

// Reverse-engineered live values from Poolians/RealPool3D.
// The felt is longer on the Z axis, so the 2D projection must be portrait.
pub const BALL_RADIUS_UNITS: f32 = PHYSICS_BALL_RADIUS_UNITS;
const TABLE_HALF_LENGTH_UNITS: f32 = PHYSICS_TABLE_HALF_LENGTH_UNITS;
const TABLE_HALF_WIDTH_UNITS: f32 = PHYSICS_TABLE_HALF_WIDTH_UNITS;
const RAIL_POCKET_GAP_UNITS: f32 = MY_SIM_RAIL_POCKET_GAP_Q19 as f32 / Q19_SCALE as f32;
const SIDE_POCKET_OUTSET_UNITS: f32 = MY_SIM_SIDE_POCKET_OUTSET_Q19 as f32 / Q19_SCALE as f32;
const TABLE_WIDTH_TO_HEIGHT_RATIO: f32 = TABLE_HALF_WIDTH_UNITS / TABLE_HALF_LENGTH_UNITS;
const TABLE_LENGTH_UNITS: f32 = TABLE_HALF_LENGTH_UNITS * 2.0;
const TABLE_WIDTH_UNITS: f32 = TABLE_HALF_WIDTH_UNITS * 2.0;
const BALL_COLLISION_DIAMETER_UNITS: f32 = BALL_RADIUS_UNITS * 2.0;
const POCKET_RADIUS_UNITS: f32 = MY_SIM_POCKET_RADIUS_Q19 as f32 / Q19_SCALE as f32;
const COLLISION_INSET_X: f32 = RAIL_POCKET_GAP_UNITS / TABLE_WIDTH_UNITS;
const COLLISION_INSET_Y: f32 = RAIL_POCKET_GAP_UNITS / TABLE_LENGTH_UNITS;
const SIDE_POCKET_HALF_SPAN_Y: f32 = RAIL_POCKET_GAP_UNITS / TABLE_LENGTH_UNITS;
const SIDE_POCKET_OUTSET_X: f32 = SIDE_POCKET_OUTSET_UNITS / TABLE_WIDTH_UNITS;
const PHYSICS_STROKE_SCALE_SWEEP: &[f32] = &[4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0];
const MAX_STACK_PHYSICS_BALLS: usize = 16;
const EMPTY_PHYSICS_BALL_INPUT: BallInput = BallInput::stationary(0, Vec2::new(0.0, 0.0));

pub fn layout_rect(bounds: Rect, padding: f32) -> Rect {
    let usable_width = (bounds.width - padding * 2.0).max(0.0);
    let usable_height = (bounds.height - padding * 2.0).max(0.0);
    let ratio = TABLE_WIDTH_TO_HEIGHT_RATIO;

    let (width, height) = if usable_height <= 0.0 || usable_width / usable_height > ratio {
        (usable_height * ratio, usable_height)
    } else {
        (usable_width, usable_width / ratio)
    };

    Rect::new(
        bounds.x + (bounds.width - width) * 0.5,
        bounds.y + (bounds.height - height) * 0.5,
        width,
        height,
    )
}

pub fn pocket_centers(table: Rect) -> [Vec2; 6] {
    let normalized = [
        Vec2::new(0.0, 0.0),
        Vec2::new(-SIDE_POCKET_OUTSET_X, 0.5),
        Vec2::new(0.0, 1.0),
        Vec2::new(1.0, 0.0),
        Vec2::new(1.0 + SIDE_POCKET_OUTSET_X, 0.5),
        Vec2::new(1.0, 1.0),
    ];

    normalized.map(|point| project_ball_center(table, point))
}

pub fn table_outline_points(table: Rect) -> [Vec2; 12] {
    let normalized = [
        Vec2::new(COLLISION_INSET_X, 0.0),
        Vec2::new(1.0 - COLLISION_INSET_X, 0.0),
        Vec2::new(1.0, COLLISION_INSET_Y),
        Vec2::new(1.0, 0.5 - SIDE_POCKET_HALF_SPAN_Y),
        Vec2::new(1.0, 0.5 + SIDE_POCKET_HALF_SPAN_Y),
        Vec2::new(1.0, 1.0 - COLLISION_INSET_Y),
        Vec2::new(1.0 - COLLISION_INSET_X, 1.0),
        Vec2::new(COLLISION_INSET_X, 1.0),
        Vec2::new(0.0, 1.0 - COLLISION_INSET_Y),
        Vec2::new(0.0, 0.5 + SIDE_POCKET_HALF_SPAN_Y),
        Vec2::new(0.0, 0.5 - SIDE_POCKET_HALF_SPAN_Y),
        Vec2::new(0.0, COLLISION_INSET_Y),
    ];

    normalized.map(|point| project_ball_center(table, point))
}

#[allow(dead_code)]
pub fn rail_segments(table: Rect) -> [(Vec2, Vec2); 6] {
    let normalized = normalized_rail_segments();

    normalized.map(|(start, end)| {
        (
            project_ball_center(table, start),
            project_ball_center(table, end),
        )
    })
}

pub fn visual_rail_segments(table: Rect) -> [(Vec2, Vec2); 6] {
    let normalized = normalized_visual_rail_segments();

    normalized.map(|(start, end)| {
        (
            project_ball_center(table, start),
            project_ball_center(table, end),
        )
    })
}

pub fn normalized_rail_segments() -> [(Vec2, Vec2); 6] {
    [
        (
            Vec2::new(COLLISION_INSET_X, 0.0),
            Vec2::new(1.0 - COLLISION_INSET_X, 0.0),
        ),
        (
            Vec2::new(1.0, COLLISION_INSET_Y),
            Vec2::new(1.0, 0.5 - SIDE_POCKET_HALF_SPAN_Y),
        ),
        (
            Vec2::new(1.0, 0.5 + SIDE_POCKET_HALF_SPAN_Y),
            Vec2::new(1.0, 1.0 - COLLISION_INSET_Y),
        ),
        (
            Vec2::new(1.0 - COLLISION_INSET_X, 1.0),
            Vec2::new(COLLISION_INSET_X, 1.0),
        ),
        (
            Vec2::new(0.0, 1.0 - COLLISION_INSET_Y),
            Vec2::new(0.0, 0.5 + SIDE_POCKET_HALF_SPAN_Y),
        ),
        (
            Vec2::new(0.0, 0.5 - SIDE_POCKET_HALF_SPAN_Y),
            Vec2::new(0.0, COLLISION_INSET_Y),
        ),
    ]
}

fn normalized_visual_rail_segments() -> [(Vec2, Vec2); 6] {
    normalized_rail_segments()
}

pub fn project_ball_center(table: Rect, normalized: Vec2) -> Vec2 {
    Vec2::new(
        table.x + table.width * normalized.x,
        table.y + table.height * normalized.y,
    )
}

pub fn ball_radius_pixels(table: Rect) -> f32 {
    table.height * (BALL_RADIUS_UNITS / TABLE_LENGTH_UNITS)
}

pub fn pocket_radius_pixels(table: Rect) -> f32 {
    table.height * (POCKET_RADIUS_UNITS / TABLE_LENGTH_UNITS)
}

#[allow(dead_code)]
pub fn clamp_normalized_ball_center(raw: (f64, f64), radius: f64) -> (f64, f64) {
    (
        raw.0.clamp(radius, 1.0 - radius),
        raw.1.clamp(radius, 1.0 - radius),
    )
}

pub fn format_normalized_coord(value: f64) -> String {
    format!("{value:.2}")
}

/// Analyzes a selected target ball and pocket using the physics simulator.
///
/// `Ok(None)` means the input is valid but no verified pot was found. `Err`
/// reports invalid inputs or lower-level physics search errors.
pub fn analyze_pot_angle(
    cue_ball: Vec2,
    current_direction_world: Option<Vec2>,
    target_ball_number: u8,
    pocket_index: usize,
    balls: &[(u8, Vec2)],
) -> Result<Option<PotAngleAnalysis>, PotAnalysisError> {
    analyze_pot_angle_internal(
        cue_ball,
        current_direction_world,
        target_ball_number,
        pocket_index,
        balls,
    )
}

fn analyze_pot_angle_internal(
    cue_ball: Vec2,
    current_direction_world: Option<Vec2>,
    target_ball_number: u8,
    pocket_index: usize,
    balls: &[(u8, Vec2)],
) -> Result<Option<PotAngleAnalysis>, PotAnalysisError> {
    if normalized_pocket_center(pocket_index).is_none() {
        return Err(PotAnalysisError::InvalidPocket(pocket_index));
    }

    let target_ball = balls
        .iter()
        .find(|(number, _)| *number == target_ball_number)
        .map(|(_, center)| *center)
        .ok_or(PotAnalysisError::MissingTargetBall(target_ball_number))?;

    analyze_global_physics_search(
        cue_ball,
        current_direction_world,
        target_ball_number,
        pocket_index,
        target_ball,
        balls,
    )
}

pub fn shortest_angle_delta_deg(target: f32, current: f32) -> f32 {
    let mut delta = target - current;
    while delta <= -180.0 {
        delta += 360.0;
    }
    while delta > 180.0 {
        delta -= 360.0;
    }
    delta
}

fn analyze_global_physics_search(
    cue_ball: Vec2,
    current_direction_world: Option<Vec2>,
    target_ball_number: u8,
    pocket_index: usize,
    target_ball: Vec2,
    visible_balls: &[(u8, Vec2)],
) -> Result<Option<PotAngleAnalysis>, PotAnalysisError> {
    let Some(physics_result) = search_global_physics_pot(
        cue_ball,
        target_ball,
        target_ball_number,
        pocket_index,
        visible_balls,
    )?
    else {
        return Ok(None);
    };
    let crate::physics::ShotSearchResult {
        actual_pocket_index,
        angle_deg,
        direction,
        stroke_scale,
        mut cue_path,
        mut target_path,
        ..
    } = physics_result;

    let direction_world = physics_direction_to_interaction_world(direction);
    if is_zero_vec(direction_world) {
        return Ok(None);
    }

    let cue_world = normalized_to_world(cue_ball);
    let target_world = normalized_to_world(target_ball);
    let cue_contact_world = Vec2::new(
        cue_world.x + direction_world.x * BALL_COLLISION_DIAMETER_UNITS,
        cue_world.y + direction_world.y * BALL_COLLISION_DIAMETER_UNITS,
    );
    let cue_contact_point = world_to_normalized(cue_contact_world);
    let cue_to_contact_distance_units = BALL_COLLISION_DIAMETER_UNITS;
    let target_to_pocket_distance_units = normalized_pocket_center(pocket_index)
        .map_or(0.0, |pocket| {
            world_distance(target_world, normalized_to_world(pocket))
        });
    let current_angle_deg = current_direction_world
        .map(normalize_vec)
        .filter(|direction| !is_zero_vec(*direction))
        .map(angle_from_world_direction);
    let target_angle_deg = angle_deg;
    let delta_angle_deg = current_angle_deg
        .map(|current_angle| shortest_angle_delta_deg(target_angle_deg, current_angle));

    normalize_physics_path_in_place(&mut cue_path);
    normalize_physics_path_in_place(&mut target_path);
    let object_path = (!target_path.is_empty()).then_some(target_path);
    let physics_aim_guide = Some(AimGuide {
        main_path: cue_path,
        object_ball_number: Some(target_ball_number),
        object_path,
        aim_line1_visible: true,
    });

    Ok(Some(PotAngleAnalysis {
        target_ball_number,
        pocket_index,
        route: PotRoute::PhysicsSearch,
        target_angle_deg,
        current_angle_deg,
        delta_angle_deg,
        cue_contact_point,
        cue_strike_direction_world: direction_world,
        impact_efficiency: 1.0,
        cue_to_contact_distance_units,
        target_to_pocket_distance_units,
        recommended_stroke_scale: stroke_scale,
        shot_delta_world: Vec2::new(
            direction_world.x * cue_to_contact_distance_units,
            direction_world.y * cue_to_contact_distance_units,
        ),
        pocket_path_clear: true,
        cue_path_clear: true,
        physics_verified: true,
        physics_pocket_index: actual_pocket_index,
        physics_angle_deg: Some(angle_deg),
        physics_direction_world: Some(direction_world),
        physics_stroke_scale: Some(stroke_scale),
        physics_aim_guide,
        blocking_ball_to_pocket: None,
        blocking_ball_to_contact: None,
    }))
}

fn search_global_physics_pot(
    cue_ball: Vec2,
    target_ball: Vec2,
    target_ball_number: u8,
    pocket_index: usize,
    visible_balls: &[(u8, Vec2)],
) -> Result<Option<crate::physics::ShotSearchResult>, PotAnalysisError> {
    let Some(angle_center_deg) = physics_search_seed_angle(cue_ball, target_ball, pocket_index)
    else {
        return Ok(None);
    };

    with_physics_ball_inputs(
        cue_ball,
        target_ball,
        target_ball_number,
        visible_balls,
        |balls| {
            find_pot_shot(
                balls,
                target_ball_number,
                pocket_index,
                ShotSearchConfig {
                    angle_center_deg,
                    angle_span_deg: 4.0,
                    angle_step_deg: 0.5,
                    stroke_scales: PHYSICS_STROKE_SCALE_SWEEP,
                    max_steps: 7_200,
                },
            )
            .map_err(PotAnalysisError::from)
        },
    )
}

fn with_physics_ball_inputs<R>(
    cue_ball: Vec2,
    target_ball: Vec2,
    target_ball_number: u8,
    visible_balls: &[(u8, Vec2)],
    use_balls: impl FnOnce(&[BallInput]) -> R,
) -> R {
    let required_len = physics_ball_input_len(target_ball_number, visible_balls);
    if required_len <= MAX_STACK_PHYSICS_BALLS {
        let mut balls = [EMPTY_PHYSICS_BALL_INPUT; MAX_STACK_PHYSICS_BALLS];
        let len = write_physics_ball_inputs(
            &mut balls,
            cue_ball,
            target_ball,
            target_ball_number,
            visible_balls,
        );
        debug_assert_eq!(len, required_len);
        return use_balls(&balls[..len]);
    }

    let mut balls = Vec::with_capacity(required_len);
    balls.push(BallInput::stationary(
        0,
        interaction_to_physics_world(cue_ball),
    ));
    balls.push(BallInput::stationary(
        target_ball_number,
        interaction_to_physics_world(target_ball),
    ));
    for (number, center) in visible_balls
        .iter()
        .filter(|(number, _)| *number != 0 && *number != target_ball_number)
    {
        balls.push(BallInput::stationary(
            *number,
            interaction_to_physics_world(*center),
        ));
    }
    use_balls(&balls)
}

fn physics_ball_input_len(target_ball_number: u8, visible_balls: &[(u8, Vec2)]) -> usize {
    2 + visible_balls
        .iter()
        .filter(|(number, _)| *number != 0 && *number != target_ball_number)
        .count()
}

fn write_physics_ball_inputs(
    balls: &mut [BallInput],
    cue_ball: Vec2,
    target_ball: Vec2,
    target_ball_number: u8,
    visible_balls: &[(u8, Vec2)],
) -> usize {
    let mut len = 0;
    balls[len] = BallInput::stationary(0, interaction_to_physics_world(cue_ball));
    len += 1;
    balls[len] = BallInput::stationary(
        target_ball_number,
        interaction_to_physics_world(target_ball),
    );
    len += 1;

    for (number, center) in visible_balls
        .iter()
        .filter(|(number, _)| *number != 0 && *number != target_ball_number)
    {
        balls[len] = BallInput::stationary(*number, interaction_to_physics_world(*center));
        len += 1;
    }

    len
}

fn physics_search_seed_angle(
    cue_ball: Vec2,
    target_ball: Vec2,
    pocket_index: usize,
) -> Option<f32> {
    let pocket = normalized_pocket_center(pocket_index)?;
    let cue_world = normalized_to_world(cue_ball);
    let target_world = normalized_to_world(target_ball);
    let pocket_world = normalized_to_world(pocket);
    let pocket_direction = normalize_vec(Vec2::new(
        target_world.x - pocket_world.x,
        target_world.y - pocket_world.y,
    ));
    if is_zero_vec(pocket_direction) {
        return None;
    }

    let cue_contact_world = Vec2::new(
        target_world.x + pocket_direction.x * BALL_COLLISION_DIAMETER_UNITS,
        target_world.y + pocket_direction.y * BALL_COLLISION_DIAMETER_UNITS,
    );
    let direction_world = normalize_vec(Vec2::new(
        cue_contact_world.x - cue_world.x,
        cue_contact_world.y - cue_world.y,
    ));
    (!is_zero_vec(direction_world)).then(|| angle_from_world_direction(direction_world))
}

fn interaction_to_physics_world(point: Vec2) -> Vec2 {
    let world = normalized_to_world(point);
    Vec2::new(world.x, world.y)
}

fn normalize_physics_path_in_place(path: &mut [Vec2]) {
    for point in path {
        *point = physics_position_to_normalized(*point);
    }
}

fn physics_position_to_normalized(point: Vec2) -> Vec2 {
    world_to_normalized(Vec2::new(point.x, point.y))
}

fn physics_direction_to_interaction_world(direction: Vec2) -> Vec2 {
    normalize_vec(Vec2::new(direction.x, direction.y))
}

fn world_distance(a: Vec2, b: Vec2) -> f32 {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    (dx * dx + dy * dy).sqrt()
}

pub fn hit_test_ball(projected: &[(u8, f32, f32)], cursor: (f32, f32), radius: f32) -> Option<u8> {
    projected
        .iter()
        .find(|(_, x, y)| {
            let dx = *x - cursor.0;
            let dy = *y - cursor.1;
            dx * dx + dy * dy <= radius * radius
        })
        .map(|(id, _, _)| *id)
}

fn normalize_vec(vector: Vec2) -> Vec2 {
    let length = (vector.x * vector.x + vector.y * vector.y).sqrt();
    if length <= 0.000_1 {
        return Vec2::new(0.0, 0.0);
    }

    Vec2::new(vector.x / length, vector.y / length)
}

fn angle_from_world_direction(direction: Vec2) -> f32 {
    direction.x.atan2(direction.y) * 180.0 / std::f32::consts::PI
}

fn normalized_pocket_center(index: usize) -> Option<Vec2> {
    const NORMALIZED_POCKETS: [Vec2; 6] = [
        Vec2::new(0.0, 0.0),
        Vec2::new(-SIDE_POCKET_OUTSET_X, 0.5),
        Vec2::new(0.0, 1.0),
        Vec2::new(1.0, 0.0),
        Vec2::new(1.0 + SIDE_POCKET_OUTSET_X, 0.5),
        Vec2::new(1.0, 1.0),
    ];

    NORMALIZED_POCKETS.get(index).copied()
}

fn is_zero_vec(vector: Vec2) -> bool {
    vector.x.abs() < 0.000_1 && vector.y.abs() < 0.000_1
}

fn normalized_to_world(point: Vec2) -> Vec2 {
    Vec2::new(
        (point.x - 0.5) * TABLE_WIDTH_UNITS,
        (0.5 - point.y) * TABLE_LENGTH_UNITS,
    )
}

fn world_to_normalized(point: Vec2) -> Vec2 {
    Vec2::new(
        point.x / TABLE_WIDTH_UNITS + 0.5,
        0.5 - point.y / TABLE_LENGTH_UNITS,
    )
}
