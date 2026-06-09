//! Recovered Poolians/MySim billiards physics and shot search.
//!
//! Constants, fixed-point helpers, collision handling, and shot search in this
//! module are derived from the RE analysis. Higher layers treat this simulator
//! as the sole authority for pot validation.

use std::cell::RefCell;
use std::fmt::{Display, Formatter};

use rayon::prelude::*;
use smallvec::SmallVec;

pub const Q19_SCALE: i32 = 524_288;
pub const MY_SIM_BALL_RADIUS_Q19: i32 = 14_982;
pub const MY_SIM_SLIDING_FRICTION_Q19: i32 = 67_109;
pub const MY_SIM_ROLLING_FRICTION_Q19: i32 = 6_775;
pub const MY_SIM_MASS_Q19: i32 = 89_129;
pub const MY_SIM_INERTIA_Q19: i32 = 29;
pub const MY_SIM_HALF_WIDTH_Q19: i32 = 297_796;
pub const MY_SIM_HALF_LENGTH_Q19: i32 = 549_454;
pub const MY_SIM_MAX_LINEAR_SPEED_Q19: i32 = 4_923_064;
pub const MY_SIM_RAIL_NORMAL_RESTITUTION_Q19: i32 = 377_487;
pub const MY_SIM_RAIL_POCKET_GAP_Q19: i32 = 40_894;
pub const MY_SIM_JAW_OUTSET_Q19: i32 = 15_729;
pub const MY_SIM_SIDE_POCKET_OUTSET_Q19: i32 = 19_923;
pub const MY_SIM_POCKET_RADIUS_Q19: i32 = 26_214;
pub const MY_SIM_STEP_DT_Q19: i32 = 546;
pub const MY_SIM_SLEEP_SPEED_Q19: i32 = 524;
pub const MY_SIM_ENDPOINT_CAP_EPSILON_Q19: i32 = 52;
pub const MY_SIM_DIAGONAL_NORMAL_Q19: i32 = 370_727;
pub const MY_SIM_ANGULAR_DAMPING_LIMIT_Q19: i32 = 7_864_320;
pub const MY_SIM_MAX_ANGULAR_Y_Q19: i32 = 31_457_280;
pub const MY_SIM_SMALL_ANGULAR_DAMPING_Q19: i32 = 314_573;
pub const BALL_RADIUS_UNITS: f32 = MY_SIM_BALL_RADIUS_Q19 as f32 / Q19_SCALE as f32;
pub const TABLE_HALF_LENGTH_UNITS: f32 = MY_SIM_HALF_LENGTH_Q19 as f32 / Q19_SCALE as f32;
pub const TABLE_HALF_WIDTH_UNITS: f32 = MY_SIM_HALF_WIDTH_Q19 as f32 / Q19_SCALE as f32;

const BALL_DIAMETER_UNITS: f32 = BALL_RADIUS_UNITS * 2.0;
const BALL_DIAMETER_UNITS_SQUARED: f32 = BALL_DIAMETER_UNITS * BALL_DIAMETER_UNITS;
const BALL_COLLISION_EPSILON_UNITS: f32 = 0.000_1;
const BALL_COLLISION_EPSILON_UNITS_SQUARED: f32 =
    BALL_COLLISION_EPSILON_UNITS * BALL_COLLISION_EPSILON_UNITS;
const STEP_SECONDS: f32 = MY_SIM_STEP_DT_Q19 as f32 / Q19_SCALE as f32;
const LINEAR_DECELERATION_PER_STEP: f32 =
    9.8 * (MY_SIM_ROLLING_FRICTION_Q19 as f32 / Q19_SCALE as f32) * STEP_SECONDS;
const REST_SPEED_UNITS: f32 = MY_SIM_SLEEP_SPEED_Q19 as f32 / Q19_SCALE as f32;
const REST_SPEED_UNITS_SQUARED: f32 = REST_SPEED_UNITS * REST_SPEED_UNITS;
const MAX_LINEAR_SPEED_UNITS: f32 = MY_SIM_MAX_LINEAR_SPEED_Q19 as f32 / Q19_SCALE as f32;
const MAX_LINEAR_SPEED_UNITS_SQUARED: f32 = MAX_LINEAR_SPEED_UNITS * MAX_LINEAR_SPEED_UNITS;
const ROLLING_STOP_SPEED_UNITS: f32 = 0.000_1;
const ROLLING_STOP_SPEED_UNITS_SQUARED: f32 = ROLLING_STOP_SPEED_UNITS * ROLLING_STOP_SPEED_UNITS;
const RAIL_RESTITUTION: f32 = MY_SIM_RAIL_NORMAL_RESTITUTION_Q19 as f32 / Q19_SCALE as f32;
const BALL_RESTITUTION: f32 = 1.0;
const POCKET_RADIUS_UNITS: f32 = MY_SIM_POCKET_RADIUS_Q19 as f32 / Q19_SCALE as f32;
const RAIL_SPIN_COEFFICIENT: f32 = 1.36;
const RAIL_NORMAL_AXIS_THRESHOLD: f32 = 0.1;
pub const CE_FULL_STROKE_LAUNCH_CAP: f32 = 4.98;
const UI_MAX_STROKE_SCALE: f32 = 18.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fixed(pub i32);

impl Fixed {
    pub fn from_units(value: f32) -> Self {
        let bias = if value < 0.0 { -0.5 } else { 0.5 };
        Self((value * Q19_SCALE as f32 + bias) as i32)
    }

    pub fn to_units(self) -> f32 {
        self.0 as f32 / Q19_SCALE as f32
    }

    pub fn mul_q19(self, rhs: Self) -> Self {
        Self(((self.0 as i64 * rhs.0 as i64) >> 19) as i32)
    }

    pub fn div_q19(self, rhs: Self) -> Self {
        Self((((self.0 as i64) << 19) / rhs.0 as i64) as i32)
    }

    pub fn sqrt_q19(self) -> Self {
        let mut value = self.0;
        if value < 0 {
            return Self(-1);
        }
        if value == 0 || value == Q19_SCALE {
            return self;
        }

        let mut shift = 0;
        if value < Q19_SCALE {
            let highest_bit = 31 - value.leading_zeros() as i32;
            let bit_count = highest_bit + 1;
            shift = 20 - bit_count;
            if shift & 1 != 0 {
                shift += 1;
            }
            if shift > 0 {
                value <<= shift;
            }
        }

        let mut iteration_count = 0;
        let mut probe = value;
        while probe > 0 {
            iteration_count += 1;
            probe >>= 2;
        }

        let mut result = (value >> 1) + 1;
        for _ in 0..iteration_count {
            result = ((((value as i64) << 19) / result as i64) as i32 + result) >> 1;
        }

        if shift > 0 {
            result >>= shift >> 1;
        }

        Self(result)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedVec3 {
    pub x: Fixed,
    pub y: Fixed,
    pub z: Fixed,
}

impl FixedVec3 {
    pub const fn new(x: Fixed, y: Fixed, z: Fixed) -> Self {
        Self { x, y, z }
    }

    pub fn dot_q19(self, rhs: Self) -> Fixed {
        Fixed(
            (i64::from(self.x.mul_q19(rhs.x).0)
                + i64::from(self.y.mul_q19(rhs.y).0)
                + i64::from(self.z.mul_q19(rhs.z).0)) as i32,
        )
    }

    pub fn scale_q19(self, scale: Fixed) -> Self {
        Self::new(
            self.x.mul_q19(scale),
            self.y.mul_q19(scale),
            self.z.mul_q19(scale),
        )
    }

    pub fn cross_q19(self, rhs: Self) -> Self {
        Self::new(
            Fixed(self.y.mul_q19(rhs.z).0 - self.z.mul_q19(rhs.y).0),
            Fixed(self.z.mul_q19(rhs.x).0 - self.x.mul_q19(rhs.z).0),
            Fixed(self.x.mul_q19(rhs.y).0 - self.y.mul_q19(rhs.x).0),
        )
    }

    pub fn length_q19(self) -> Fixed {
        self.dot_q19(self).sqrt_q19()
    }

    pub fn normalize_q19(self) -> Option<Self> {
        let length = self.length_q19();
        if length.0 <= 0 {
            return None;
        }

        Some(Self::new(
            self.x.div_q19(length),
            self.y.div_q19(length),
            self.z.div_q19(length),
        ))
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vec2 {
    pub x: f32,
    pub y: f32,
}

pub fn launch_scale_from_stroke_scale(stroke_scale: f32) -> f32 {
    launch_scale_from_stroke_scale_with_launch_cap(stroke_scale, CE_FULL_STROKE_LAUNCH_CAP)
}

pub fn launch_scale_from_stroke_scale_with_power_radius(
    stroke_scale: f32,
    power_radius: f32,
) -> f32 {
    launch_scale_from_stroke_scale_with_launch_cap(
        stroke_scale,
        launch_cap_from_runtime_cue_power_radius(power_radius),
    )
}

pub fn launch_scale_from_stroke_scale_with_launch_cap(stroke_scale: f32, launch_cap: f32) -> f32 {
    if !stroke_scale.is_finite() {
        return 0.0;
    }

    let max_launch = if launch_cap.is_finite() && launch_cap > 0.0 {
        launch_cap
    } else {
        CE_FULL_STROKE_LAUNCH_CAP
    };
    let synthetic_pull_delta =
        stroke_scale.clamp(0.0, UI_MAX_STROKE_SCALE) / UI_MAX_STROKE_SCALE * (max_launch / 8.0);
    game_immediate_launch_scale_from_pull_state(synthetic_pull_delta, 0.0, max_launch)
}

pub fn launch_cap_from_runtime_cue_power_radius(power_radius: f32) -> f32 {
    if !power_radius.is_finite() || power_radius <= 1.0 {
        return CE_FULL_STROKE_LAUNCH_CAP;
    }

    (power_radius * 0.05).max(0.0)
}

pub fn launch_cap_from_mysim_speed_q19(speed_q19: i32) -> f32 {
    ((speed_q19 as f32 / Q19_SCALE as f32) - 0.01).max(0.0)
}

pub fn game_immediate_launch_scale_from_pull_state(
    current_pull: f32,
    release_min: f32,
    max_launch: f32,
) -> f32 {
    if !current_pull.is_finite() || !release_min.is_finite() || !max_launch.is_finite() {
        return 0.0;
    }

    ((current_pull - release_min).max(0.0) * 8.0).min(max_launch.max(0.0))
}

impl Vec2 {
    pub const fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Vec3 {
    x: f32,
    y: f32,
    z: f32,
}

impl Vec3 {
    const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Quaternion {
    x: f32,
    y: f32,
    z: f32,
    w: f32,
}

impl Quaternion {
    const fn identity() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct FixedBallState {
    position: FixedVec3,
    orientation: [Fixed; 4],
    linear_velocity: FixedVec3,
    angular_velocity: FixedVec3,
    linear_force_accum: FixedVec3,
    angular_force_accum: FixedVec3,
    rolling: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BallStatus {
    OnTable,
    Pocketed,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BallInput {
    pub number: u8,
    pub position: Vec2,
    pub velocity: Vec2,
}

impl BallInput {
    pub const fn stationary(number: u8, position: Vec2) -> Self {
        Self {
            number,
            position,
            velocity: Vec2::new(0.0, 0.0),
        }
    }

    pub const fn moving(number: u8, position: Vec2, velocity: Vec2) -> Self {
        Self {
            number,
            position,
            velocity,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimBall {
    pub number: u8,
    pub position: Vec2,
    pub velocity: Vec2,
    pub status: BallStatus,
    pub pocket_index: Option<usize>,
    orientation: Quaternion,
    angular_velocity: Vec3,
    linear_force_accum: Vec3,
    angular_force_accum: Vec3,
    rolling: bool,
}

impl SimBall {
    pub fn speed_units(&self) -> f32 {
        length(self.velocity)
    }

    fn speed_units_squared(&self) -> f32 {
        self.velocity.x * self.velocity.x + self.velocity.y * self.velocity.y
    }

    pub fn angular_speed_units(&self) -> f32 {
        (self.angular_velocity.x * self.angular_velocity.x
            + self.angular_velocity.y * self.angular_velocity.y
            + self.angular_velocity.z * self.angular_velocity.z)
            .sqrt()
    }

    pub fn yaw_spin_units(&self) -> f32 {
        self.angular_velocity.y
    }

    pub fn is_sliding(&self) -> bool {
        !self.rolling
    }

    #[doc(hidden)]
    pub fn orientation_for_test(&self) -> TestQuaternion {
        TestQuaternion {
            x: self.orientation.x,
            y: self.orientation.y,
            z: self.orientation.z,
            w: self.orientation.w,
        }
    }
}

#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TestQuaternion {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TableGeometry {
    pub half_width: f32,
    pub half_length: f32,
    pub ball_radius: f32,
    pub pocket_radius: f32,
    pub rail_pocket_gap: f32,
    pub jaw_outset: f32,
    pub side_pocket_outset: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CollisionSegment {
    pub start: Vec2,
    pub end: Vec2,
    pub normal: Vec2,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct BoundaryObject {
    segments: [CollisionSegment; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct BoundaryCandidateIds {
    ids: [usize; 6],
    len: usize,
}

impl BoundaryCandidateIds {
    const fn new() -> Self {
        Self {
            ids: [0; 6],
            len: 0,
        }
    }

    fn push(&mut self, id: usize) {
        self.ids[self.len] = id;
        self.len += 1;
    }

    fn as_slice(&self) -> &[usize] {
        &self.ids[..self.len]
    }

    fn iter(self) -> impl Iterator<Item = usize> {
        self.ids.into_iter().take(self.len)
    }
}

impl TableGeometry {
    pub const fn standard() -> Self {
        Self {
            half_width: TABLE_HALF_WIDTH_UNITS,
            half_length: TABLE_HALF_LENGTH_UNITS,
            ball_radius: BALL_RADIUS_UNITS,
            pocket_radius: POCKET_RADIUS_UNITS,
            rail_pocket_gap: MY_SIM_RAIL_POCKET_GAP_Q19 as f32 / Q19_SCALE as f32,
            jaw_outset: MY_SIM_JAW_OUTSET_Q19 as f32 / Q19_SCALE as f32,
            side_pocket_outset: MY_SIM_SIDE_POCKET_OUTSET_Q19 as f32 / Q19_SCALE as f32,
        }
    }

    pub fn pocket_center(&self, pocket_index: usize) -> Option<Vec2> {
        self.pocket_centers().get(pocket_index).copied()
    }

    fn pocket_centers(&self) -> [Vec2; 6] {
        [
            Vec2::new(-self.half_width, self.half_length),
            Vec2::new(-self.half_width - self.side_pocket_outset, 0.0),
            Vec2::new(-self.half_width, -self.half_length),
            Vec2::new(self.half_width, self.half_length),
            Vec2::new(self.half_width + self.side_pocket_outset, 0.0),
            Vec2::new(self.half_width, -self.half_length),
        ]
    }

    pub fn jaw_collision_segments(&self) -> [CollisionSegment; 12] {
        let objects = self.boundary_objects();

        [
            objects[0].segments[1],
            objects[0].segments[2],
            objects[1].segments[1],
            objects[1].segments[2],
            objects[2].segments[1],
            objects[3].segments[1],
            objects[2].segments[2],
            objects[3].segments[2],
            objects[4].segments[1],
            objects[5].segments[1],
            objects[4].segments[2],
            objects[5].segments[2],
        ]
    }

    pub fn boundary_candidate_ids(&self, position: Vec2, radius: f32) -> Vec<usize> {
        self.boundary_candidate_id_buffer(position, radius)
            .as_slice()
            .to_vec()
    }

    fn boundary_candidate_id_buffer(&self, position: Vec2, radius: f32) -> BoundaryCandidateIds {
        let mut ids = BoundaryCandidateIds::new();

        if position.y + radius >= self.half_length {
            ids.push(0);
        }
        if position.y - radius <= -self.half_length {
            ids.push(1);
        }
        if position.x - radius <= -self.half_width && position.y > 0.0 {
            ids.push(2);
        }
        if position.x + radius >= self.half_width && position.y > 0.0 {
            ids.push(3);
        }
        if position.x - radius <= -self.half_width && position.y < 0.0 {
            ids.push(4);
        }
        if position.x + radius >= self.half_width && position.y < 0.0 {
            ids.push(5);
        }

        ids
    }

    fn boundary_objects(&self) -> [BoundaryObject; 6] {
        let w = self.half_width;
        let l = self.half_length;
        let gap = self.rail_pocket_gap;
        let jaw = self.jaw_outset;
        let diagonal = MY_SIM_DIAGONAL_NORMAL_Q19 as f32 / Q19_SCALE as f32;

        [
            BoundaryObject::new([
                CollisionSegment::new(
                    Vec2::new(-w + gap, l),
                    Vec2::new(w - gap, l),
                    Vec2::new(0.0, -1.0),
                ),
                CollisionSegment::new(
                    Vec2::new(-w + gap, l),
                    Vec2::new(-w + gap - jaw, l + jaw),
                    Vec2::new(diagonal, -diagonal),
                ),
                CollisionSegment::new(
                    Vec2::new(w - gap, l),
                    Vec2::new(w - gap + jaw, l + jaw),
                    Vec2::new(-diagonal, -diagonal),
                ),
            ]),
            BoundaryObject::new([
                CollisionSegment::new(
                    Vec2::new(-w + gap, -l),
                    Vec2::new(w - gap, -l),
                    Vec2::new(0.0, 1.0),
                ),
                CollisionSegment::new(
                    Vec2::new(-w + gap, -l),
                    Vec2::new(-w + gap - jaw, -l - jaw),
                    Vec2::new(diagonal, diagonal),
                ),
                CollisionSegment::new(
                    Vec2::new(w - gap, -l),
                    Vec2::new(w - gap + jaw, -l - jaw),
                    Vec2::new(-diagonal, diagonal),
                ),
            ]),
            BoundaryObject::new([
                CollisionSegment::new(
                    Vec2::new(-w, l - gap),
                    Vec2::new(-w, gap),
                    Vec2::new(1.0, 0.0),
                ),
                CollisionSegment::new(
                    Vec2::new(-w, l - gap),
                    Vec2::new(-w - jaw, l - gap + jaw),
                    Vec2::new(diagonal, -diagonal),
                ),
                CollisionSegment::new(
                    Vec2::new(-w, gap),
                    Vec2::new(-w - jaw, gap - jaw),
                    Vec2::new(diagonal, -diagonal),
                ),
            ]),
            BoundaryObject::new([
                CollisionSegment::new(
                    Vec2::new(w, l - gap),
                    Vec2::new(w, gap),
                    Vec2::new(-1.0, 0.0),
                ),
                CollisionSegment::new(
                    Vec2::new(w, l - gap),
                    Vec2::new(w + jaw, l - gap + jaw),
                    Vec2::new(-diagonal, -diagonal),
                ),
                CollisionSegment::new(
                    Vec2::new(w, gap),
                    Vec2::new(w + jaw, gap - jaw),
                    Vec2::new(-diagonal, -diagonal),
                ),
            ]),
            BoundaryObject::new([
                CollisionSegment::new(
                    Vec2::new(-w, -gap),
                    Vec2::new(-w, -l + gap),
                    Vec2::new(1.0, 0.0),
                ),
                CollisionSegment::new(
                    Vec2::new(-w, -gap),
                    Vec2::new(-w - jaw, -gap + jaw),
                    Vec2::new(diagonal, diagonal),
                ),
                CollisionSegment::new(
                    Vec2::new(-w, -l + gap),
                    Vec2::new(-w - jaw, -l + gap - jaw),
                    Vec2::new(diagonal, diagonal),
                ),
            ]),
            BoundaryObject::new([
                CollisionSegment::new(
                    Vec2::new(w, -gap),
                    Vec2::new(w, -l + gap),
                    Vec2::new(-1.0, 0.0),
                ),
                CollisionSegment::new(
                    Vec2::new(w, -gap),
                    Vec2::new(w + jaw, -gap + jaw),
                    Vec2::new(-diagonal, diagonal),
                ),
                CollisionSegment::new(
                    Vec2::new(w, -l + gap),
                    Vec2::new(w + jaw, -l + gap - jaw),
                    Vec2::new(-diagonal, diagonal),
                ),
            ]),
        ]
    }

    fn boundary_contact_for_object(
        &self,
        object: &BoundaryObject,
        position: Vec2,
        radius: f32,
    ) -> Option<(Vec2, f32)> {
        let normal = combined_collision_segment_contact_normal(position, &object.segments, radius)?;
        let distance = closest_collision_segment_distance(position, &object.segments)?;

        Some((normal, distance))
    }
}

impl CollisionSegment {
    pub const fn new(start: Vec2, end: Vec2, normal: Vec2) -> Self {
        Self { start, end, normal }
    }
}

impl BoundaryObject {
    const fn new(segments: [CollisionSegment; 3]) -> Self {
        Self { segments }
    }
}

#[derive(Debug, Clone)]
pub struct PhysicsSimulator {
    table: TableGeometry,
    boundary_objects: [BoundaryObject; 6],
    pocket_centers: [Vec2; 6],
    pocket_radius_squared: f32,
    pocket_capture_min_abs_x: f32,
    balls: Vec<SimBall>,
    update_orientation: bool,
}

thread_local! {
    static SHOT_SEARCH_SIMULATOR: RefCell<Option<PhysicsSimulator>> = const { RefCell::new(None) };
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimulationStopReport {
    pub steps: usize,
    pub target_potted: bool,
    pub rested: bool,
}

impl PhysicsSimulator {
    pub fn new(table: TableGeometry) -> Self {
        Self {
            table,
            boundary_objects: table.boundary_objects(),
            pocket_centers: table.pocket_centers(),
            pocket_radius_squared: table.pocket_radius * table.pocket_radius,
            pocket_capture_min_abs_x: table.half_width - table.pocket_radius,
            balls: Vec::new(),
            update_orientation: true,
        }
    }

    fn for_shot_search(table: TableGeometry) -> Self {
        Self {
            table,
            boundary_objects: table.boundary_objects(),
            pocket_centers: table.pocket_centers(),
            pocket_radius_squared: table.pocket_radius * table.pocket_radius,
            pocket_capture_min_abs_x: table.half_width - table.pocket_radius,
            balls: Vec::new(),
            update_orientation: false,
        }
    }

    pub fn set_balls(&mut self, balls: Vec<BallInput>) {
        self.balls = balls
            .into_iter()
            .map(|ball| SimBall {
                number: ball.number,
                position: ball.position,
                velocity: ball.velocity,
                status: BallStatus::OnTable,
                pocket_index: None,
                orientation: Quaternion::identity(),
                angular_velocity: rolling_angular_velocity(ball.velocity, self.table.ball_radius),
                linear_force_accum: Vec3::new(0.0, 0.0, 0.0),
                angular_force_accum: Vec3::new(0.0, 0.0, 0.0),
                rolling: true,
            })
            .collect();
    }

    pub fn set_balls_for_shot(
        &mut self,
        balls: &[BallInput],
        cue_ball_number: u8,
        cue_velocity: Vec2,
    ) {
        let cue_ball_index = balls
            .iter()
            .position(|ball| ball.number == cue_ball_number)
            .unwrap_or(usize::MAX);
        self.set_balls_for_shot_by_index(balls, cue_ball_index, cue_velocity);
    }

    fn set_balls_for_shot_by_index(
        &mut self,
        balls: &[BallInput],
        cue_ball_index: usize,
        cue_velocity: Vec2,
    ) {
        self.balls.clear();
        self.balls.reserve(balls.len());
        self.balls
            .extend(balls.iter().enumerate().map(|(index, ball)| {
                let velocity = if index == cue_ball_index {
                    cue_velocity
                } else {
                    ball.velocity
                };

                SimBall {
                    number: ball.number,
                    position: ball.position,
                    velocity,
                    status: BallStatus::OnTable,
                    pocket_index: None,
                    orientation: Quaternion::identity(),
                    angular_velocity: rolling_angular_velocity(velocity, self.table.ball_radius),
                    linear_force_accum: Vec3::new(0.0, 0.0, 0.0),
                    angular_force_accum: Vec3::new(0.0, 0.0, 0.0),
                    rolling: true,
                }
            }));
    }

    pub fn ball(&self, number: u8) -> Option<&SimBall> {
        self.balls.iter().find(|ball| ball.number == number)
    }

    #[doc(hidden)]
    pub fn set_ball_yaw_spin_for_test(&mut self, number: u8, yaw_spin: f32) {
        if let Some(ball) = self.balls.iter_mut().find(|ball| ball.number == number) {
            ball.angular_velocity.y = yaw_spin;
            ball.rolling = false;
        }
    }

    #[doc(hidden)]
    pub fn set_ball_angular_velocity_for_test(
        &mut self,
        number: u8,
        angular_x: f32,
        angular_y: f32,
        angular_z: f32,
        rolling: bool,
    ) {
        if let Some(ball) = self.balls.iter_mut().find(|ball| ball.number == number) {
            ball.angular_velocity = Vec3::new(angular_x, angular_y, angular_z);
            ball.rolling = rolling;
        }
    }

    pub fn run_steps(&mut self, steps: usize) {
        for _ in 0..steps {
            self.step();
        }
    }

    pub fn run_until_rest(&mut self, max_steps: usize) {
        for _ in 0..max_steps {
            if self.step() {
                break;
            }
        }
    }

    pub fn run_until_target_potted_or_rest(
        &mut self,
        target_ball_number: u8,
        pocket_index: usize,
        max_steps: usize,
    ) -> SimulationStopReport {
        for step in 0..max_steps {
            let rested = self.step();
            let target_potted = self.ball(target_ball_number).is_some_and(|ball| {
                ball.status == BallStatus::Pocketed && ball.pocket_index == Some(pocket_index)
            });
            if target_potted {
                return SimulationStopReport {
                    steps: step + 1,
                    target_potted: true,
                    rested: false,
                };
            }

            if rested {
                return SimulationStopReport {
                    steps: step + 1,
                    target_potted: false,
                    rested: true,
                };
            }
        }

        SimulationStopReport {
            steps: max_steps,
            target_potted: self.ball(target_ball_number).is_some_and(|ball| {
                ball.status == BallStatus::Pocketed && ball.pocket_index == Some(pocket_index)
            }),
            rested: false,
        }
    }

    pub fn step(&mut self) -> bool {
        for ball in &mut self.balls {
            if ball.status == BallStatus::Pocketed {
                continue;
            }

            clamp_linear_velocity_to_mysim_limit(ball);
            integrate_mysim_body(ball, STEP_SECONDS, self.update_orientation);
            apply_table_surface_friction(ball, self.table.ball_radius, self.update_orientation);

            if ball.speed_units_squared() <= REST_SPEED_UNITS_SQUARED {
                ball.velocity = Vec2::new(0.0, 0.0);
                ball.angular_velocity = Vec3::new(0.0, ball.angular_velocity.y, 0.0);
            }
        }

        self.resolve_ball_collisions();
        self.resolve_rail_collisions();
        self.resolve_pockets_and_rest()
    }

    fn resolve_rail_collisions(&mut self) {
        let pocket_centers = &self.pocket_centers;
        let pocket_radius_squared = self.pocket_radius_squared;
        let pocket_capture_min_abs_x = self.pocket_capture_min_abs_x;

        for ball in &mut self.balls {
            if ball.status == BallStatus::Pocketed
                || pocket_at(
                    pocket_centers,
                    pocket_radius_squared,
                    pocket_capture_min_abs_x,
                    ball.position,
                )
                .is_some()
            {
                continue;
            }

            for boundary_id in self
                .table
                .boundary_candidate_id_buffer(ball.position, self.table.ball_radius)
                .iter()
            {
                if let Some((normal, distance_to_contact)) = self.table.boundary_contact_for_object(
                    &self.boundary_objects[boundary_id],
                    ball.position,
                    self.table.ball_radius,
                ) {
                    if distance_to_contact > 0.000_1 {
                        let overlap = self.table.ball_radius - distance_to_contact;
                        ball.position.x += normal.x * overlap;
                        ball.position.y += normal.y * overlap;
                    }
                    resolve_rail_collision_response(ball, normal, self.table.ball_radius);
                }
            }
        }
    }

    fn resolve_ball_collisions(&mut self) {
        let pocket_centers = &self.pocket_centers;
        let pocket_radius_squared = self.pocket_radius_squared;
        let pocket_capture_min_abs_x = self.pocket_capture_min_abs_x;

        for i in 0..self.balls.len() {
            let (left, right) = self.balls.split_at_mut(i + 1);
            let a = &mut left[i];
            if a.status == BallStatus::Pocketed {
                continue;
            }

            for b in right {
                if b.status == BallStatus::Pocketed {
                    continue;
                }

                let delta = Vec2::new(b.position.x - a.position.x, b.position.y - a.position.y);
                let Some(distance_between) = ball_collision_distance(delta) else {
                    continue;
                };

                if pocket_at(
                    pocket_centers,
                    pocket_radius_squared,
                    pocket_capture_min_abs_x,
                    a.position,
                )
                .is_some()
                    || pocket_at(
                        pocket_centers,
                        pocket_radius_squared,
                        pocket_capture_min_abs_x,
                        b.position,
                    )
                    .is_some()
                {
                    continue;
                }

                let normal = Vec2::new(delta.x / distance_between, delta.y / distance_between);
                let overlap = BALL_DIAMETER_UNITS - distance_between;
                a.position.x -= normal.x * overlap * 0.5;
                a.position.y -= normal.y * overlap * 0.5;
                b.position.x += normal.x * overlap * 0.5;
                b.position.y += normal.y * overlap * 0.5;

                let relative_velocity =
                    Vec2::new(b.velocity.x - a.velocity.x, b.velocity.y - a.velocity.y);
                let velocity_along_normal =
                    relative_velocity.x * normal.x + relative_velocity.y * normal.y;
                if velocity_along_normal > 0.0 {
                    continue;
                }

                let impulse = -(1.0 + BALL_RESTITUTION) * velocity_along_normal * 0.5;
                a.velocity.x -= impulse * normal.x;
                a.velocity.y -= impulse * normal.y;
                b.velocity.x += impulse * normal.x;
                b.velocity.y += impulse * normal.y;
                a.rolling = false;
                b.rolling = false;
            }
        }
    }

    fn resolve_pockets_and_rest(&mut self) -> bool {
        let mut all_on_table_resting = true;
        let pocket_centers = &self.pocket_centers;
        let pocket_radius_squared = self.pocket_radius_squared;
        let pocket_capture_min_abs_x = self.pocket_capture_min_abs_x;

        for ball in &mut self.balls {
            if ball.status == BallStatus::Pocketed {
                continue;
            }

            if let Some(pocket_index) = pocket_at(
                pocket_centers,
                pocket_radius_squared,
                pocket_capture_min_abs_x,
                ball.position,
            ) {
                pot_ball(ball, pocket_index);
                continue;
            }

            if ball.speed_units_squared() > REST_SPEED_UNITS_SQUARED {
                all_on_table_resting = false;
            }
        }

        all_on_table_resting
    }

    #[cfg(test)]
    fn pocket_at(&self, position: Vec2) -> Option<usize> {
        pocket_at(
            &self.pocket_centers,
            self.pocket_radius_squared,
            self.pocket_capture_min_abs_x,
            position,
        )
    }
}

fn pocket_at(
    pocket_centers: &[Vec2; 6],
    pocket_radius_squared: f32,
    pocket_capture_min_abs_x: f32,
    position: Vec2,
) -> Option<usize> {
    if position.x.abs() < pocket_capture_min_abs_x {
        return None;
    }

    pocket_centers
        .iter()
        .position(|pocket| distance_squared(position, *pocket) <= pocket_radius_squared)
}

fn pot_ball(ball: &mut SimBall, pocket_index: usize) {
    ball.status = BallStatus::Pocketed;
    ball.pocket_index = Some(pocket_index);
    ball.velocity = Vec2::new(0.0, 0.0);
    ball.angular_velocity = Vec3::new(0.0, 0.0, 0.0);
    ball.linear_force_accum = Vec3::new(0.0, 0.0, 0.0);
    ball.angular_force_accum = Vec3::new(0.0, 0.0, 0.0);
}

fn ball_collision_distance(delta: Vec2) -> Option<f32> {
    let distance_sq = delta.x * delta.x + delta.y * delta.y;
    if distance_sq <= BALL_COLLISION_EPSILON_UNITS_SQUARED
        || distance_sq >= BALL_DIAMETER_UNITS_SQUARED
    {
        None
    } else {
        Some(distance_sq.sqrt())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ShotSearchConfig<'a> {
    pub angle_center_deg: f32,
    pub angle_span_deg: f32,
    pub angle_step_deg: f32,
    pub stroke_scales: &'a [f32],
    pub max_steps: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ShotSearchResult {
    pub target_ball_number: u8,
    pub pocket_index: usize,
    pub actual_pocket_index: Option<usize>,
    pub angle_deg: f32,
    pub direction: Vec2,
    pub stroke_scale: f32,
    pub potted_target: bool,
    pub cue_path: ShotPath,
    pub target_path: ShotPath,
}

pub const SHOT_PATH_INLINE_CAPACITY: usize = 128;
pub type ShotPath = SmallVec<[Vec2; SHOT_PATH_INLINE_CAPACITY]>;

#[derive(Debug, Clone, PartialEq)]
pub enum ShotSearchError {
    MissingCueBall,
    MissingTargetBall(u8),
    InvalidTargetBall(u8),
    InvalidPocket(usize),
    InvalidAngleCenter(f32),
    InvalidAngleSpan(f32),
    InvalidAngleStep(f32),
    EmptyStrokeScales,
    InvalidStrokeScale(f32),
    InvalidMaxSteps(usize),
}

impl Display for ShotSearchError {
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingCueBall => write!(formatter, "shot search requires cue ball 0"),
            Self::MissingTargetBall(number) => {
                write!(formatter, "shot search target ball {number} is missing")
            }
            Self::InvalidTargetBall(number) => {
                write!(formatter, "shot search target ball {number} is invalid")
            }
            Self::InvalidPocket(index) => {
                write!(formatter, "shot search pocket {index} is invalid")
            }
            Self::InvalidAngleCenter(value) => {
                write!(formatter, "shot search angle center {value} is invalid")
            }
            Self::InvalidAngleSpan(value) => {
                write!(formatter, "shot search angle span {value} is invalid")
            }
            Self::InvalidAngleStep(value) => {
                write!(formatter, "shot search angle step {value} is invalid")
            }
            Self::EmptyStrokeScales => write!(formatter, "shot search stroke scale list is empty"),
            Self::InvalidStrokeScale(value) => {
                write!(formatter, "shot search stroke scale {value} is invalid")
            }
            Self::InvalidMaxSteps(value) => {
                write!(formatter, "shot search max steps {value} is invalid")
            }
        }
    }
}

impl std::error::Error for ShotSearchError {}

#[derive(Debug, Clone, Copy, PartialEq)]
struct ShotSearchCandidate {
    index: usize,
    angle: f32,
    stroke_scale: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct ShotCandidateSimulation {
    target_position: Vec2,
    actual_pocket_index: Option<usize>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct ScoredShotCandidate {
    candidate: ShotSearchCandidate,
    simulation: ShotCandidateSimulation,
    score: f32,
}

struct CandidateTraceRequest<'a> {
    balls: &'a [BallInput],
    cue_ball_index: usize,
    target_ball_index: usize,
    pocket_index: usize,
    table: TableGeometry,
    angle: f32,
    stroke_scale: f32,
    max_steps: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ShotScoreMode {
    Coarse,
    Refined,
}

/// Finds a physics-verified shot that pots `target_ball_number` in `pocket_index`.
///
/// Invalid inputs are returned as `ShotSearchError`. `Ok(None)` means the
/// search completed without finding a verified pot candidate.
pub fn find_pot_shot(
    balls: &[BallInput],
    target_ball_number: u8,
    pocket_index: usize,
    config: ShotSearchConfig<'_>,
) -> Result<Option<ShotSearchResult>, ShotSearchError> {
    let table = TableGeometry::standard();
    if table.pocket_center(pocket_index).is_none() {
        return Err(ShotSearchError::InvalidPocket(pocket_index));
    }
    if target_ball_number == 0 {
        return Err(ShotSearchError::InvalidTargetBall(target_ball_number));
    }
    let cue_ball_index = balls
        .iter()
        .position(|ball| ball.number == 0)
        .ok_or(ShotSearchError::MissingCueBall)?;
    let cue_ball = &balls[cue_ball_index];
    let target_ball_index = balls
        .iter()
        .position(|ball| ball.number == target_ball_number)
        .ok_or(ShotSearchError::MissingTargetBall(target_ball_number))?;
    if !config.angle_center_deg.is_finite() {
        return Err(ShotSearchError::InvalidAngleCenter(config.angle_center_deg));
    }
    if !config.angle_span_deg.is_finite() || config.angle_span_deg < 0.0 {
        return Err(ShotSearchError::InvalidAngleSpan(config.angle_span_deg));
    }
    if !config.angle_step_deg.is_finite() || config.angle_step_deg <= 0.0 {
        return Err(ShotSearchError::InvalidAngleStep(config.angle_step_deg));
    }
    if config.stroke_scales.is_empty() {
        return Err(ShotSearchError::EmptyStrokeScales);
    }
    if let Some(invalid_stroke_scale) = config
        .stroke_scales
        .iter()
        .copied()
        .find(|stroke_scale| !stroke_scale.is_finite() || *stroke_scale <= 0.0)
    {
        return Err(ShotSearchError::InvalidStrokeScale(invalid_stroke_scale));
    }
    if config.max_steps == 0 {
        return Err(ShotSearchError::InvalidMaxSteps(config.max_steps));
    }

    let angle_start = config.angle_center_deg - config.angle_span_deg;
    let angle_end = config.angle_center_deg + config.angle_span_deg;
    let Some(coarse) = search_pot_shot_range(
        balls,
        cue_ball,
        cue_ball_index,
        target_ball_index,
        pocket_index,
        table,
        angle_start,
        angle_end,
        config.angle_step_deg,
        config.stroke_scales,
        config.max_steps,
        config.angle_center_deg,
        ShotScoreMode::Coarse,
    ) else {
        return Ok(None);
    };

    let refinement_step = (config.angle_step_deg / 10.0).clamp(0.02, 0.05);
    if config.angle_step_deg <= 0.5 || refinement_step >= config.angle_step_deg - 0.000_1 {
        return Ok(Some(build_shot_search_result_from_candidate(
            balls,
            cue_ball_index,
            target_ball_index,
            target_ball_number,
            pocket_index,
            table,
            coarse,
            config.max_steps,
        )));
    }

    let refinement_span = config.angle_step_deg * 0.5;
    let refinement_start = (coarse.candidate.angle - refinement_span).max(angle_start);
    let refinement_end = (coarse.candidate.angle + refinement_span).min(angle_end);
    let refinement_strokes = [coarse.candidate.stroke_scale];
    let refined = search_pot_shot_range(
        balls,
        cue_ball,
        cue_ball_index,
        target_ball_index,
        pocket_index,
        table,
        refinement_start,
        refinement_end,
        refinement_step,
        &refinement_strokes,
        config.max_steps,
        config.angle_center_deg,
        ShotScoreMode::Refined,
    );

    Ok(Some(build_shot_search_result_from_candidate(
        balls,
        cue_ball_index,
        target_ball_index,
        target_ball_number,
        pocket_index,
        table,
        refined.unwrap_or(coarse),
        config.max_steps,
    )))
}

fn push_trace_point(path: &mut ShotPath, point: Vec2) {
    if path
        .last()
        .is_none_or(|last| distance_squared(*last, point) > (BALL_RADIUS_UNITS * 0.25).powi(2))
    {
        path.push(point);
    }
}

const TRACE_PATH_INITIAL_CAPACITY: usize = 4;

fn trace_path_with_initial_point(balls: &[BallInput], ball_index: usize) -> ShotPath {
    let Some(ball) = balls.get(ball_index) else {
        return ShotPath::new();
    };

    let mut path = ShotPath::with_capacity(TRACE_PATH_INITIAL_CAPACITY);
    path.push(ball.position);
    path
}

#[cfg(test)]
fn on_table_balls_at_rest(balls: &[SimBall]) -> bool {
    balls
        .iter()
        .filter(|ball| ball.status == BallStatus::OnTable)
        .all(|ball| ball.speed_units_squared() <= REST_SPEED_UNITS_SQUARED)
}

fn simulate_candidate_without_paths(
    simulator: &mut PhysicsSimulator,
    target_ball_index: usize,
    pocket_index: usize,
    max_steps: usize,
) -> Option<ShotCandidateSimulation> {
    let mut target_potted = false;

    for _ in 0..max_steps {
        let rested = simulator.step();

        if let Some(target) = simulator.balls.get(target_ball_index)
            && target.status == BallStatus::Pocketed
        {
            target_potted = target.pocket_index == Some(pocket_index);
            break;
        }

        if rested {
            break;
        }
    }

    if !target_potted {
        return None;
    }

    let target = simulator.balls.get(target_ball_index)?;
    if target.status != BallStatus::Pocketed || target.pocket_index != Some(pocket_index) {
        return None;
    }

    Some(ShotCandidateSimulation {
        target_position: target.position,
        actual_pocket_index: target.pocket_index,
    })
}

fn trace_verified_candidate_paths(request: CandidateTraceRequest<'_>) -> (ShotPath, ShotPath) {
    with_thread_local_shot_simulator(request.table, |simulator| {
        simulator.set_balls_for_shot_by_index(
            request.balls,
            request.cue_ball_index,
            direction_from_angle(
                request.angle,
                launch_scale_from_stroke_scale(request.stroke_scale),
            ),
        );

        let mut cue_path = trace_path_with_initial_point(request.balls, request.cue_ball_index);
        let mut target_path =
            trace_path_with_initial_point(request.balls, request.target_ball_index);

        for _ in 0..request.max_steps {
            let rested = simulator.step();

            if let Some(cue) = simulator.balls.get(request.cue_ball_index) {
                push_trace_point(&mut cue_path, cue.position);
            }
            if let Some(target) = simulator.balls.get(request.target_ball_index) {
                push_trace_point(&mut target_path, target.position);
            }

            let target_potted =
                simulator
                    .balls
                    .get(request.target_ball_index)
                    .is_some_and(|ball| {
                        ball.status == BallStatus::Pocketed
                            && ball.pocket_index == Some(request.pocket_index)
                    });
            if target_potted {
                break;
            }

            if rested {
                break;
            }
        }

        (cue_path, target_path)
    })
}

#[allow(clippy::too_many_arguments)]
fn build_shot_search_result_from_candidate(
    balls: &[BallInput],
    cue_ball_index: usize,
    target_ball_index: usize,
    target_ball_number: u8,
    pocket_index: usize,
    table: TableGeometry,
    selected: ScoredShotCandidate,
    max_steps: usize,
) -> ShotSearchResult {
    let (cue_path, target_path) = trace_verified_candidate_paths(CandidateTraceRequest {
        balls,
        cue_ball_index,
        target_ball_index,
        pocket_index,
        table,
        angle: selected.candidate.angle,
        stroke_scale: selected.candidate.stroke_scale,
        max_steps,
    });

    ShotSearchResult {
        target_ball_number,
        pocket_index,
        actual_pocket_index: selected.simulation.actual_pocket_index,
        angle_deg: selected.candidate.angle,
        direction: direction_from_angle(selected.candidate.angle, 1.0),
        stroke_scale: selected.candidate.stroke_scale,
        potted_target: true,
        cue_path,
        target_path,
    }
}

fn with_thread_local_shot_simulator<R>(
    table: TableGeometry,
    evaluate: impl FnOnce(&mut PhysicsSimulator) -> R,
) -> R {
    SHOT_SEARCH_SIMULATOR.with(|cached| {
        let mut cached = cached.borrow_mut();
        let simulator = cached.get_or_insert_with(|| PhysicsSimulator::for_shot_search(table));
        if simulator.table != table {
            *simulator = PhysicsSimulator::for_shot_search(table);
        }

        evaluate(simulator)
    })
}

#[allow(clippy::too_many_arguments)]
fn search_pot_shot_range(
    balls: &[BallInput],
    cue_ball: &BallInput,
    cue_ball_index: usize,
    target_ball_index: usize,
    pocket_index: usize,
    table: TableGeometry,
    angle_start: f32,
    angle_end: f32,
    angle_step_deg: f32,
    stroke_scales: &[f32],
    max_steps: usize,
    angle_center_deg: f32,
    score_mode: ShotScoreMode,
) -> Option<ScoredShotCandidate> {
    let pocket_center = table.pocket_center(pocket_index)?;
    let angle_count = shot_search_angle_count(angle_start, angle_end, angle_step_deg);
    let stroke_count = stroke_scales.len();
    let candidate_count = angle_count * stroke_count;
    let best_candidate = (0..candidate_count)
        .into_par_iter()
        .map(|candidate_index| {
            with_thread_local_shot_simulator(table, |simulator| {
                evaluate_shot_candidate(
                    simulator,
                    shot_search_candidate_at(
                        candidate_index,
                        angle_start,
                        angle_step_deg,
                        stroke_scales,
                    ),
                    balls,
                    cue_ball,
                    cue_ball_index,
                    target_ball_index,
                    pocket_index,
                    pocket_center,
                    max_steps,
                    angle_center_deg,
                    score_mode,
                )
            })
        })
        .filter_map(|candidate| candidate)
        .reduce_with(better_scored_candidate)?;

    Some(best_candidate)
}

#[allow(clippy::too_many_arguments)]
fn evaluate_shot_candidate(
    simulator: &mut PhysicsSimulator,
    candidate: ShotSearchCandidate,
    balls: &[BallInput],
    cue_ball: &BallInput,
    cue_ball_index: usize,
    target_ball_index: usize,
    pocket_index: usize,
    pocket_center: Vec2,
    max_steps: usize,
    angle_center_deg: f32,
    score_mode: ShotScoreMode,
) -> Option<ScoredShotCandidate> {
    let cue_velocity = direction_from_angle(
        candidate.angle,
        launch_scale_from_stroke_scale(candidate.stroke_scale),
    );
    simulator.set_balls_for_shot_by_index(balls, cue_ball_index, cue_velocity);

    let simulation =
        simulate_candidate_without_paths(simulator, target_ball_index, pocket_index, max_steps)?;
    let score = score_shot_candidate(
        candidate,
        cue_ball,
        pocket_center,
        simulation,
        angle_center_deg,
        score_mode,
    );

    Some(ScoredShotCandidate {
        candidate,
        simulation,
        score,
    })
}

const SHOT_SEARCH_ANGLE_EPSILON: f32 = 0.000_1;

fn shot_search_angle_step(angle_step_deg: f32) -> f32 {
    angle_step_deg.max(0.05)
}

fn shot_search_angle_count(angle_start: f32, angle_end: f32, angle_step_deg: f32) -> usize {
    let step = shot_search_angle_step(angle_step_deg);
    let mut count = 0;
    let mut angle = angle_start;

    while angle <= angle_end + SHOT_SEARCH_ANGLE_EPSILON {
        count += 1;
        angle += step;
    }

    count
}

fn shot_search_angle_at(angle_start: f32, angle_step_deg: f32, angle_index: usize) -> f32 {
    angle_start + shot_search_angle_step(angle_step_deg) * angle_index as f32
}

fn shot_search_candidate_at(
    index: usize,
    angle_start: f32,
    angle_step_deg: f32,
    stroke_scales: &[f32],
) -> ShotSearchCandidate {
    let stroke_count = stroke_scales.len();
    let angle_index = index / stroke_count;
    let stroke_index = index % stroke_count;

    ShotSearchCandidate {
        index,
        angle: shot_search_angle_at(angle_start, angle_step_deg, angle_index),
        stroke_scale: stroke_scales[stroke_index],
    }
}

fn score_shot_candidate(
    candidate: ShotSearchCandidate,
    cue_ball: &BallInput,
    pocket_center: Vec2,
    simulation: ShotCandidateSimulation,
    angle_center_deg: f32,
    score_mode: ShotScoreMode,
) -> f32 {
    match score_mode {
        ShotScoreMode::Coarse => {
            (candidate.angle - angle_center_deg).abs()
                + (candidate.stroke_scale - 10.0).abs() * 0.05
                + distance(cue_ball.position, simulation.target_position) * 0.001
        }
        ShotScoreMode::Refined => {
            let pocket_center_error = distance(simulation.target_position, pocket_center);
            pocket_center_error * 10.0
                + (candidate.angle - angle_center_deg).abs() * 0.000_1
                + (candidate.stroke_scale - 10.0).abs() * 0.001
                + distance(cue_ball.position, simulation.target_position) * 0.000_1
        }
    }
}

fn better_scored_candidate(
    left: ScoredShotCandidate,
    right: ScoredShotCandidate,
) -> ScoredShotCandidate {
    match left.score.total_cmp(&right.score) {
        std::cmp::Ordering::Less => left,
        std::cmp::Ordering::Greater => right,
        std::cmp::Ordering::Equal => {
            if left.candidate.index <= right.candidate.index {
                left
            } else {
                right
            }
        }
    }
}

pub fn endpoint_cap_weight(radius: f32, perpendicular_distance: f32) -> Option<f32> {
    endpoint_cap_weight_q19(
        Fixed::from_units(radius),
        Fixed::from_units(perpendicular_distance),
    )
    .map(Fixed::to_units)
}

pub fn endpoint_cap_weight_q19(radius: Fixed, perpendicular_distance: Fixed) -> Option<Fixed> {
    if perpendicular_distance.0 > radius.0 {
        return None;
    }

    let radius_sq = radius.mul_q19(radius);
    let distance_sq = perpendicular_distance.mul_q19(perpendicular_distance);
    let chord_sq = Fixed(radius_sq.0 - distance_sq.0);
    let chord = chord_sq.sqrt_q19();

    Some(Fixed(chord.0 + MY_SIM_ENDPOINT_CAP_EPSILON_Q19))
}

pub fn combined_segment_contact_normal(
    position: Vec2,
    segments: &[(Vec2, Vec2)],
    radius: f32,
) -> Option<Vec2> {
    let collision_segments: Vec<_> = segments
        .iter()
        .map(|&(start, end)| CollisionSegment {
            start,
            end,
            normal: segment_inward_normal(start, end),
        })
        .collect();

    combined_collision_segment_contact_normal(position, &collision_segments, radius)
}

pub fn combined_collision_segment_contact_normal(
    position: Vec2,
    segments: &[CollisionSegment],
    radius: f32,
) -> Option<Vec2> {
    let mut weighted = Vec2::new(0.0, 0.0);
    let mut total_weight = 0.0;

    for segment in segments {
        if let Some(contact) = segment_contact(position, *segment, radius) {
            if contact.full_segment {
                return Some(contact.normal);
            }

            weighted.x += contact.normal.x * contact.weight;
            weighted.y += contact.normal.y * contact.weight;
            total_weight += contact.weight;
        }
    }

    if total_weight <= 0.0 {
        None
    } else {
        Some(Vec2::new(
            weighted.x / total_weight,
            weighted.y / total_weight,
        ))
    }
}

fn direction_from_angle(angle_deg: f32, speed: f32) -> Vec2 {
    let radians = angle_deg.to_radians();
    Vec2::new(radians.sin() * speed, radians.cos() * speed)
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct SegmentContact {
    normal: Vec2,
    weight: f32,
    full_segment: bool,
}

fn segment_contact(
    position: Vec2,
    segment: CollisionSegment,
    radius: f32,
) -> Option<SegmentContact> {
    let direction = Vec2::new(
        segment.end.x - segment.start.x,
        segment.end.y - segment.start.y,
    );
    let segment_len_sq = direction.x * direction.x + direction.y * direction.y;
    if segment_len_sq <= 0.000_000_1 {
        return None;
    }

    let to_ball = Vec2::new(position.x - segment.start.x, position.y - segment.start.y);
    let t = (dot(to_ball, direction) / segment_len_sq).clamp(0.0, 1.0);
    let segment_normal = segment.normal;
    let signed_distance = dot(to_ball, segment_normal);
    let distance_to_line = signed_distance.abs();

    let radius_squared = radius * radius;
    if distance_squared(position, segment.start) < radius_squared
        || distance_squared(position, segment.end) < radius_squared
    {
        let weight = endpoint_cap_weight(radius, distance_to_line)?;
        return Some(SegmentContact {
            normal: segment_normal,
            weight,
            full_segment: false,
        });
    }

    if t > 0.0 && t < 1.0 && distance_to_line < radius {
        return Some(SegmentContact {
            normal: segment_normal,
            weight: 1.0,
            full_segment: true,
        });
    }

    None
}

fn closest_collision_segment_distance(
    position: Vec2,
    segments: &[CollisionSegment],
) -> Option<f32> {
    segments
        .iter()
        .filter_map(|segment| {
            point_to_segment_distance_squared(position, segment.start, segment.end)
        })
        .reduce(f32::min)
        .map(f32::sqrt)
}

fn fixed_vec3_from_vec2_xz(vector: Vec2) -> FixedVec3 {
    FixedVec3::new(
        Fixed::from_units(vector.x),
        Fixed(0),
        Fixed::from_units(vector.y),
    )
}

fn fixed_vec3_from_vec3(vector: Vec3) -> FixedVec3 {
    FixedVec3::new(
        Fixed::from_units(vector.x),
        Fixed::from_units(vector.y),
        Fixed::from_units(vector.z),
    )
}

fn fixed_quaternion(quaternion: Quaternion) -> [Fixed; 4] {
    [
        Fixed::from_units(quaternion.x),
        Fixed::from_units(quaternion.y),
        Fixed::from_units(quaternion.z),
        Fixed::from_units(quaternion.w),
    ]
}

fn quaternion_from_fixed(quaternion: [Fixed; 4]) -> Quaternion {
    Quaternion {
        x: quaternion[0].to_units(),
        y: quaternion[1].to_units(),
        z: quaternion[2].to_units(),
        w: quaternion[3].to_units(),
    }
}

fn fixed_ball_state(ball: &SimBall) -> FixedBallState {
    FixedBallState {
        position: FixedVec3::new(
            Fixed::from_units(ball.position.x),
            Fixed(0),
            Fixed::from_units(ball.position.y),
        ),
        orientation: fixed_quaternion(ball.orientation),
        linear_velocity: fixed_vec3_from_vec2_xz(ball.velocity),
        angular_velocity: fixed_vec3_from_vec3(ball.angular_velocity),
        linear_force_accum: fixed_vec3_from_vec3(ball.linear_force_accum),
        angular_force_accum: fixed_vec3_from_vec3(ball.angular_force_accum),
        rolling: ball.rolling,
    }
}

fn apply_fixed_ball_state(ball: &mut SimBall, state: FixedBallState) {
    ball.position = Vec2::new(state.position.x.to_units(), state.position.z.to_units());
    ball.orientation = quaternion_from_fixed(state.orientation);
    ball.velocity = Vec2::new(
        state.linear_velocity.x.to_units(),
        state.linear_velocity.z.to_units(),
    );
    ball.angular_velocity = Vec3::new(
        state.angular_velocity.x.to_units(),
        state.angular_velocity.y.to_units(),
        state.angular_velocity.z.to_units(),
    );
    ball.linear_force_accum = Vec3::new(
        state.linear_force_accum.x.to_units(),
        state.linear_force_accum.y.to_units(),
        state.linear_force_accum.z.to_units(),
    );
    ball.angular_force_accum = Vec3::new(
        state.angular_force_accum.x.to_units(),
        state.angular_force_accum.y.to_units(),
        state.angular_force_accum.z.to_units(),
    );
    ball.rolling = state.rolling;
}

fn integrate_mysim_body(ball: &mut SimBall, dt: f32, update_orientation: bool) {
    let mut state = fixed_ball_state(ball);
    integrate_mysim_fixed_body(&mut state, Fixed::from_units(dt), update_orientation);
    apply_fixed_ball_state(ball, state);
}

fn integrate_mysim_fixed_body(state: &mut FixedBallState, dt: Fixed, update_orientation: bool) {
    if !state.rolling {
        let mass = Fixed(MY_SIM_MASS_Q19);
        let inertia = Fixed(MY_SIM_INERTIA_Q19);
        let linear_delta = FixedVec3::new(
            state.linear_force_accum.x.div_q19(mass).mul_q19(dt),
            state.linear_force_accum.y.div_q19(mass).mul_q19(dt),
            state.linear_force_accum.z.div_q19(mass).mul_q19(dt),
        );
        let angular_delta = FixedVec3::new(
            state.angular_force_accum.x.div_q19(inertia).mul_q19(dt),
            state.angular_force_accum.y.div_q19(inertia).mul_q19(dt),
            state.angular_force_accum.z.div_q19(inertia).mul_q19(dt),
        );

        state.linear_velocity.x = Fixed(state.linear_velocity.x.0 + linear_delta.x.0);
        state.linear_velocity.y = Fixed(state.linear_velocity.y.0 + linear_delta.y.0);
        state.linear_velocity.z = Fixed(state.linear_velocity.z.0 + linear_delta.z.0);
        state.angular_velocity.x = Fixed(state.angular_velocity.x.0 + angular_delta.x.0);
        state.angular_velocity.y = Fixed(state.angular_velocity.y.0 + angular_delta.y.0);
        state.angular_velocity.z = Fixed(state.angular_velocity.z.0 + angular_delta.z.0);
    }

    state.angular_velocity.y = clamp_fixed(
        state.angular_velocity.y,
        Fixed(-MY_SIM_MAX_ANGULAR_Y_Q19),
        Fixed(MY_SIM_MAX_ANGULAR_Y_Q19),
    );
    state.position.x = Fixed(state.position.x.0 + state.linear_velocity.x.mul_q19(dt).0);
    state.position.y = Fixed(state.position.y.0 + state.linear_velocity.y.mul_q19(dt).0);
    state.position.z = Fixed(state.position.z.0 + state.linear_velocity.z.mul_q19(dt).0);
    if update_orientation {
        integrate_orientation_q19(state, dt);
    }
    damp_yaw_spin_q19(&mut state.angular_velocity.y, dt);
    state.linear_force_accum = FixedVec3::new(Fixed(0), Fixed(0), Fixed(0));
    state.angular_force_accum = FixedVec3::new(Fixed(0), Fixed(0), Fixed(0));
}

fn integrate_orientation_q19(state: &mut FixedBallState, dt: Fixed) {
    let angular_length = scaled_vec_length_q19(state.angular_velocity, Fixed::from_units(10.0));
    if angular_length.0 <= MY_SIM_ENDPOINT_CAP_EPSILON_Q19 {
        return;
    }

    let half_angle = angular_length.mul_q19(dt);
    let axis = match state.angular_velocity.normalize_q19() {
        Some(axis) => axis,
        None => return,
    };

    let delta = delta_quaternion_q19(axis, half_angle);
    state.orientation = quaternion_mul_q19(delta, state.orientation);
}

fn scaled_vec_length_q19(vector: FixedVec3, scale: Fixed) -> Fixed {
    let scaled = FixedVec3::new(
        vector.x.div_q19(scale),
        vector.y.div_q19(scale),
        vector.z.div_q19(scale),
    );
    scaled.length_q19().mul_q19(scale)
}

fn delta_quaternion_q19(axis: FixedVec3, angle_q19: Fixed) -> [Fixed; 4] {
    let half_angle_units = angle_q19.to_units() * 0.5;
    let sin_half = Fixed::from_units(half_angle_units.sin());
    let cos_half = Fixed::from_units(half_angle_units.cos());
    [
        axis.x.mul_q19(sin_half),
        axis.y.mul_q19(sin_half),
        axis.z.mul_q19(sin_half),
        cos_half,
    ]
}

fn quaternion_mul_q19(lhs: [Fixed; 4], rhs: [Fixed; 4]) -> [Fixed; 4] {
    fn sum_i64(terms: [i32; 4]) -> Fixed {
        Fixed(terms.into_iter().map(i64::from).sum::<i64>() as i32)
    }

    [
        sum_i64([
            lhs[0].mul_q19(rhs[3]).0,
            rhs[0].mul_q19(lhs[3]).0,
            lhs[2].mul_q19(rhs[1]).0,
            -lhs[1].mul_q19(rhs[2]).0,
        ]),
        sum_i64([
            rhs[0].mul_q19(lhs[2]).0,
            lhs[1].mul_q19(rhs[3]).0,
            lhs[3].mul_q19(rhs[1]).0,
            -lhs[0].mul_q19(rhs[2]).0,
        ]),
        sum_i64([
            lhs[0].mul_q19(rhs[1]).0,
            lhs[2].mul_q19(rhs[3]).0,
            lhs[3].mul_q19(rhs[2]).0,
            -rhs[0].mul_q19(lhs[1]).0,
        ]),
        sum_i64([
            lhs[3].mul_q19(rhs[3]).0,
            -lhs[2].mul_q19(rhs[2]).0,
            -lhs[1].mul_q19(rhs[1]).0,
            -lhs[0].mul_q19(rhs[0]).0,
        ]),
    ]
}

fn damp_yaw_spin_q19(yaw: &mut Fixed, dt: Fixed) {
    let damping_step = Fixed(MY_SIM_ANGULAR_DAMPING_LIMIT_Q19).mul_q19(dt);
    let abs_yaw = yaw.0.abs();

    if abs_yaw < damping_step.0 {
        *yaw = yaw.mul_q19(Fixed(MY_SIM_SMALL_ANGULAR_DAMPING_Q19));
    } else if yaw.0 > 0 {
        *yaw = Fixed(yaw.0 - damping_step.0);
    } else {
        *yaw = Fixed(yaw.0 + damping_step.0);
    }
}

fn clamp_fixed(value: Fixed, min: Fixed, max: Fixed) -> Fixed {
    Fixed(value.0.clamp(min.0, max.0))
}

#[cfg(test)]
fn point_to_segment_distance(position: Vec2, start: Vec2, end: Vec2) -> Option<f32> {
    point_to_segment_distance_squared(position, start, end).map(f32::sqrt)
}

fn point_to_segment_distance_squared(position: Vec2, start: Vec2, end: Vec2) -> Option<f32> {
    let segment = Vec2::new(end.x - start.x, end.y - start.y);
    let segment_len_sq = segment.x * segment.x + segment.y * segment.y;
    if segment_len_sq <= 0.000_000_1 {
        return None;
    }

    let to_ball = Vec2::new(position.x - start.x, position.y - start.y);
    let t = (dot(to_ball, segment) / segment_len_sq).clamp(0.0, 1.0);
    let closest = Vec2::new(start.x + segment.x * t, start.y + segment.y * t);
    Some(distance_squared(position, closest))
}

fn apply_table_surface_friction(ball: &mut SimBall, radius: f32, update_orientation: bool) {
    if !ball.rolling {
        apply_sliding_spin_friction(ball, radius, update_orientation);
        if ball.rolling {
            apply_rolling_surface_friction(ball, radius);
        }
        return;
    }

    apply_rolling_surface_friction(ball, radius);
}

fn apply_rolling_surface_friction(ball: &mut SimBall, radius: f32) {
    if ball.speed_units_squared() <= ROLLING_STOP_SPEED_UNITS_SQUARED {
        ball.velocity = Vec2::new(0.0, 0.0);
        ball.angular_velocity = Vec3::new(0.0, ball.angular_velocity.y, 0.0);
        return;
    }

    let speed = ball.speed_units();
    let new_speed = (speed - LINEAR_DECELERATION_PER_STEP).max(0.0);
    let scale = new_speed / speed;
    ball.velocity.x *= scale;
    ball.velocity.y *= scale;
    update_rolling_angular_velocity_preserving_yaw(ball, radius);
}

fn clamp_linear_velocity_to_mysim_limit(ball: &mut SimBall) {
    if ball.speed_units_squared() <= MAX_LINEAR_SPEED_UNITS_SQUARED {
        return;
    }

    let speed = ball.speed_units();
    let scale = MAX_LINEAR_SPEED_UNITS / speed;
    ball.velocity.x *= scale;
    ball.velocity.y *= scale;
}

fn apply_sliding_spin_friction(ball: &mut SimBall, radius: f32, update_orientation: bool) {
    let slip = contact_surface_velocity(ball, radius);
    let slip_speed = length(slip);
    if slip_speed <= 0.000_001 {
        ball.rolling = true;
        return;
    }

    let threshold = rolling_transition_slip_speed(radius);
    if slip_speed <= threshold {
        accumulate_contact_friction_force(ball, fixed_vec3_from_vec2_xz(slip));
        let partial_dt = Fixed::from_units(slip_speed * STEP_SECONDS / threshold);
        let mut state = fixed_ball_state(ball);
        integrate_mysim_fixed_body(&mut state, partial_dt, update_orientation);
        apply_fixed_ball_state(ball, state);
        ball.rolling = true;
    } else {
        let slip_direction = FixedVec3::new(
            Fixed::from_units(slip.x).div_q19(Fixed::from_units(slip_speed)),
            Fixed(0),
            Fixed::from_units(slip.y).div_q19(Fixed::from_units(slip_speed)),
        );
        accumulate_contact_friction_force(ball, slip_direction);
    }
}

fn rolling_transition_slip_speed(radius: f32) -> f32 {
    let friction_force_q19 = sliding_friction_force_q19();
    let mut threshold_q19 = friction_force_q19.mul_q19(Fixed(MY_SIM_BALL_RADIUS_Q19));
    threshold_q19 = threshold_q19.div_q19(Fixed(MY_SIM_INERTIA_Q19));
    threshold_q19 = threshold_q19.mul_q19(Fixed(MY_SIM_STEP_DT_Q19));
    threshold_q19 = threshold_q19.mul_q19(Fixed::from_units(1.03));
    threshold_q19 = threshold_q19.mul_q19(Fixed::from_units(radius));

    threshold_q19.to_units()
}

fn sliding_friction_force_q19() -> Fixed {
    Fixed::from_units(9.8)
        .mul_q19(Fixed(MY_SIM_SLIDING_FRICTION_Q19))
        .mul_q19(Fixed(MY_SIM_MASS_Q19))
}

fn accumulate_contact_friction_force(ball: &mut SimBall, slip_q19: FixedVec3) {
    let force_magnitude = Fixed(-sliding_friction_force_q19().0);
    let force_q19 = slip_q19.scale_q19(force_magnitude);
    let contact_q19 = FixedVec3::new(Fixed(0), Fixed(-MY_SIM_BALL_RADIUS_Q19), Fixed(0));
    let torque_q19 = contact_q19.cross_q19(force_q19);

    let force = Vec3::new(
        force_q19.x.to_units(),
        force_q19.y.to_units(),
        force_q19.z.to_units(),
    );
    let torque = Vec3::new(
        torque_q19.x.to_units(),
        torque_q19.y.to_units(),
        torque_q19.z.to_units(),
    );

    ball.linear_force_accum.x += force.x;
    ball.linear_force_accum.y += force.y;
    ball.linear_force_accum.z += force.z;
    ball.angular_force_accum.x += torque.x;
    ball.angular_force_accum.y += torque.y;
    ball.angular_force_accum.z += torque.z;
}

fn contact_surface_velocity(ball: &SimBall, radius: f32) -> Vec2 {
    Vec2::new(
        ball.velocity.x + ball.angular_velocity.z * radius,
        ball.velocity.y - ball.angular_velocity.x * radius,
    )
}

fn rolling_angular_velocity(velocity: Vec2, radius: f32) -> Vec3 {
    if radius <= 0.0 {
        return Vec3::new(0.0, 0.0, 0.0);
    }

    Vec3::new(velocity.y / radius, 0.0, -velocity.x / radius)
}

fn update_rolling_angular_velocity_preserving_yaw(ball: &mut SimBall, radius: f32) {
    let yaw = ball.angular_velocity.y;
    let rolling = rolling_angular_velocity(ball.velocity, radius);
    ball.angular_velocity = Vec3::new(rolling.x, yaw, rolling.z);
}

fn resolve_rail_collision_response(ball: &mut SimBall, normal: Vec2, radius: f32) {
    resolve_rail_collision_response_with_restitution(ball, normal, RAIL_RESTITUTION, radius);
}

fn resolve_rail_collision_response_with_restitution(
    ball: &mut SimBall,
    normal: Vec2,
    restitution: f32,
    radius: f32,
) {
    let velocity_along_normal = dot(ball.velocity, normal);
    if velocity_along_normal >= 0.0 {
        return;
    }

    let tangent = Vec2::new(
        ball.velocity.x - normal.x * velocity_along_normal,
        ball.velocity.y - normal.y * velocity_along_normal,
    );
    ball.velocity = Vec2::new(
        tangent.x - normal.x * velocity_along_normal * restitution,
        tangent.y - normal.y * velocity_along_normal * restitution,
    );
    apply_rail_spin_response(ball, normal, tangent, velocity_along_normal.abs(), radius);
}

fn apply_rail_spin_response(
    ball: &mut SimBall,
    normal: Vec2,
    tangent: Vec2,
    normal_speed: f32,
    radius: f32,
) {
    if normal_speed <= 0.000_1 {
        return;
    }

    ball.rolling = false;

    let mass = MY_SIM_MASS_Q19 as f32 / Q19_SCALE as f32;
    let inertia = MY_SIM_INERTIA_Q19 as f32 / Q19_SCALE as f32;
    let spin_step = normal_speed
        * (1.0 + RAIL_RESTITUTION)
        * mass
        * RAIL_SPIN_COEFFICIENT
        * (MY_SIM_SLIDING_FRICTION_Q19 as f32 / Q19_SCALE as f32)
        * radius
        / inertia;

    if normal.x.abs() > RAIL_NORMAL_AXIS_THRESHOLD {
        ball.angular_velocity.x = move_toward_zero(ball.angular_velocity.x, spin_step);
        ball.angular_velocity.z = 0.0;
    } else {
        ball.angular_velocity.z = move_toward_zero(ball.angular_velocity.z, spin_step);
        ball.angular_velocity.x = 0.0;
    }

    let target_y = cross_y(normal, tangent) / radius;
    ball.angular_velocity.y = move_toward(ball.angular_velocity.y, target_y, spin_step);
}

fn move_toward_zero(value: f32, step: f32) -> f32 {
    if value > 0.0 {
        (value - step).max(0.0)
    } else {
        (value + step).min(0.0)
    }
}

fn move_toward(value: f32, target: f32, step: f32) -> f32 {
    if value > target {
        (value - step).max(target)
    } else {
        (value + step).min(target)
    }
}

fn length(vector: Vec2) -> f32 {
    (vector.x * vector.x + vector.y * vector.y).sqrt()
}

fn distance(a: Vec2, b: Vec2) -> f32 {
    length(Vec2::new(b.x - a.x, b.y - a.y))
}

fn distance_squared(a: Vec2, b: Vec2) -> f32 {
    let x = b.x - a.x;
    let y = b.y - a.y;
    x * x + y * y
}

fn dot(a: Vec2, b: Vec2) -> f32 {
    a.x * b.x + a.y * b.y
}

fn cross_y(a: Vec2, b: Vec2) -> f32 {
    a.y * b.x - a.x * b.y
}

fn segment_inward_normal(start: Vec2, end: Vec2) -> Vec2 {
    let segment = Vec2::new(end.x - start.x, end.y - start.y);
    let len = length(segment);
    if len <= 0.000_001 {
        return Vec2::new(0.0, 0.0);
    }

    let normal = Vec2::new(-segment.y / len, segment.x / len);
    let midpoint = Vec2::new((start.x + end.x) * 0.5, (start.y + end.y) * 0.5);
    let to_center = Vec2::new(-midpoint.x, -midpoint.y);
    if dot(normal, to_center) >= 0.0 {
        normal
    } else {
        Vec2::new(-normal.x, -normal.y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boundary_candidate_id_buffer_preserves_public_candidate_order() {
        let table = TableGeometry::standard();
        let position = Vec2::new(
            -table.half_width + table.ball_radius * 0.5,
            table.half_length - table.ball_radius * 0.5,
        );

        let buffered = table.boundary_candidate_id_buffer(position, table.ball_radius);

        assert_eq!(
            buffered.as_slice(),
            table.boundary_candidate_ids(position, table.ball_radius)
        );
    }

    #[test]
    fn simulator_cached_pocket_lookup_matches_table_geometry() {
        let table = TableGeometry::standard();
        let simulator = PhysicsSimulator::new(table);

        for pocket_index in 0..6 {
            let center = table.pocket_center(pocket_index).expect("pocket center");
            assert_eq!(simulator.pocket_at(center), Some(pocket_index));

            let inward_boundary = Vec2::new(center.x - table.pocket_radius, center.y);
            let outside = Vec2::new(center.x - table.pocket_radius - 0.000_02, center.y);

            assert_eq!(simulator.pocket_at(inward_boundary), Some(pocket_index));
            assert_eq!(simulator.pocket_at(outside), None);
        }
    }

    #[test]
    fn squared_rest_check_matches_speed_check_away_from_threshold() {
        let resting = SimBall {
            number: 1,
            position: Vec2::new(0.0, 0.0),
            velocity: Vec2::new(REST_SPEED_UNITS * 0.25, 0.0),
            status: BallStatus::OnTable,
            pocket_index: None,
            orientation: Quaternion::identity(),
            angular_velocity: Vec3::new(0.0, 0.0, 0.0),
            linear_force_accum: Vec3::new(0.0, 0.0, 0.0),
            angular_force_accum: Vec3::new(0.0, 0.0, 0.0),
            rolling: true,
        };
        let moving = SimBall {
            velocity: Vec2::new(REST_SPEED_UNITS * 2.0, 0.0),
            ..resting
        };

        assert!(resting.speed_units_squared() <= REST_SPEED_UNITS_SQUARED);
        assert!(on_table_balls_at_rest(&[resting]));
        assert!(moving.speed_units_squared() > REST_SPEED_UNITS_SQUARED);
        assert!(!on_table_balls_at_rest(&[moving]));
    }

    #[test]
    fn step_rest_return_matches_old_post_step_rest_scan_after_pocket_resolution() {
        let table = TableGeometry::standard();
        let pocket = table.pocket_center(4).expect("right side pocket");
        let entering_pocket = Vec2::new(pocket.x - table.pocket_radius - 0.000_05, pocket.y);
        let mut simulator = PhysicsSimulator::new(table);
        simulator.set_balls(vec![
            BallInput::moving(5, Vec2::new(-0.20, 0.40), Vec2::new(0.0, 1.0)),
            BallInput::moving(3, entering_pocket, Vec2::new(0.20, 0.0)),
        ]);

        let step_rest = simulator.step();
        let old_rest = on_table_balls_at_rest(&simulator.balls);

        assert_eq!(step_rest, old_rest);
        assert!(!step_rest);
        assert_eq!(
            simulator.ball(3).expect("target").status,
            BallStatus::Pocketed
        );
    }

    #[test]
    fn squared_distance_matches_distance_squared_for_threshold_checks() {
        let a = Vec2::new(-0.25, 0.10);
        let b = Vec2::new(0.35, -0.20);

        assert!((distance_squared(a, b) - distance(a, b).powi(2)).abs() < 0.000_001);
    }

    #[test]
    fn failed_candidate_stops_as_soon_as_target_reaches_wrong_pocket() {
        let mut simulator = PhysicsSimulator::new(TableGeometry::standard());
        simulator.set_balls(vec![
            BallInput::moving(3, Vec2::new(0.28, 0.0), Vec2::new(1.0, 0.0)),
            BallInput::moving(5, Vec2::new(-0.20, 0.40), Vec2::new(0.0, 1.0)),
        ]);

        let simulation = simulate_candidate_without_paths(&mut simulator, 0, 1, 7_200);
        let target = simulator.balls.first().expect("target ball");
        let other = simulator.balls.get(1).expect("other ball");

        assert_eq!(simulation, None);
        assert_eq!(target.status, BallStatus::Pocketed);
        assert_eq!(target.pocket_index, Some(4));
        assert!(
            other.speed_units() > 0.1,
            "wrong-pocket candidate should stop before waiting for unrelated balls to rest"
        );
    }

    #[test]
    fn squared_ball_collision_gate_matches_length_gate_away_from_threshold() {
        let collision_delta = Vec2::new(BALL_DIAMETER_UNITS * 0.5, 0.0);
        let far_delta = Vec2::new(BALL_DIAMETER_UNITS * 2.0, 0.0);
        let degenerate_delta = Vec2::new(0.000_01, 0.0);

        let collision_distance = ball_collision_distance(collision_delta)
            .expect("overlapping balls should enter collision response");

        assert!((collision_distance - length(collision_delta)).abs() < 0.000_001);
        assert!(ball_collision_distance(far_delta).is_none());
        assert!(ball_collision_distance(degenerate_delta).is_none());
    }

    #[test]
    fn ball_collision_axis_gate_matches_squared_distance_threshold_on_boundaries() {
        let diameter = BALL_DIAMETER_UNITS;

        assert!(ball_collision_distance(Vec2::new(diameter, 0.0)).is_none());
        assert!(ball_collision_distance(Vec2::new(0.0, diameter)).is_none());
        assert!(ball_collision_distance(Vec2::new(diameter - 0.000_01, 0.0)).is_some());
        assert!(ball_collision_distance(Vec2::new(0.0, diameter - 0.000_01)).is_some());
        assert!(ball_collision_distance(Vec2::new(diameter * 0.90, diameter * 0.90)).is_none());
    }

    #[test]
    fn squared_segment_distance_matches_distance_for_contact_thresholds() {
        let position = Vec2::new(0.35, 0.25);
        let start = Vec2::new(-0.40, 0.10);
        let end = Vec2::new(0.70, 0.60);

        let distance_sq = point_to_segment_distance_squared(position, start, end)
            .expect("non-degenerate segment");
        let distance =
            point_to_segment_distance(position, start, end).expect("non-degenerate segment");

        assert!((distance_sq - distance.powi(2)).abs() < 0.000_001);
    }

    #[test]
    fn indexed_shot_candidates_preserve_angle_sweep_order() {
        let stroke_scales = [4.0, 8.0, 12.0];
        let candidate_count = shot_search_angle_count(89.0, 90.0, 0.5) * stroke_scales.len();

        let candidates = (0..candidate_count)
            .map(|index| shot_search_candidate_at(index, 89.0, 0.5, &stroke_scales))
            .collect::<Vec<_>>();

        assert_eq!(
            candidates,
            vec![
                ShotSearchCandidate {
                    index: 0,
                    angle: 89.0,
                    stroke_scale: 4.0,
                },
                ShotSearchCandidate {
                    index: 1,
                    angle: 89.0,
                    stroke_scale: 8.0,
                },
                ShotSearchCandidate {
                    index: 2,
                    angle: 89.0,
                    stroke_scale: 12.0,
                },
                ShotSearchCandidate {
                    index: 3,
                    angle: 89.5,
                    stroke_scale: 4.0,
                },
                ShotSearchCandidate {
                    index: 4,
                    angle: 89.5,
                    stroke_scale: 8.0,
                },
                ShotSearchCandidate {
                    index: 5,
                    angle: 89.5,
                    stroke_scale: 12.0,
                },
                ShotSearchCandidate {
                    index: 6,
                    angle: 90.0,
                    stroke_scale: 4.0,
                },
                ShotSearchCandidate {
                    index: 7,
                    angle: 90.0,
                    stroke_scale: 8.0,
                },
                ShotSearchCandidate {
                    index: 8,
                    angle: 90.0,
                    stroke_scale: 12.0,
                },
            ]
        );
    }

    #[test]
    fn indexed_shot_candidate_angles_stay_within_previous_sweep_precision() {
        let angle_start = -17.3;
        let angle_end = -13.1;
        let angle_step = 0.3;
        let stroke_scales = [6.0, 10.0];
        let candidate_count =
            shot_search_angle_count(angle_start, angle_end, angle_step) * stroke_scales.len();
        let mut expected_angle = angle_start;

        for angle_index in 0..shot_search_angle_count(angle_start, angle_end, angle_step) {
            let candidate = shot_search_candidate_at(
                angle_index * stroke_scales.len(),
                angle_start,
                angle_step,
                &stroke_scales,
            );

            assert!(
                (candidate.angle - expected_angle).abs() < 0.000_01,
                "indexed candidate angle drifted from previous repeated-add sweep"
            );
            expected_angle += shot_search_angle_step(angle_step);
        }

        assert_eq!(candidate_count, 30);
    }
}
