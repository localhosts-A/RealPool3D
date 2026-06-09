//! Desktop application state, update loop, and UI wiring.
//!
//! This module connects the live game-memory data source, RE/MySim physics
//! shot analysis, and iced widgets. It keeps expensive physics work behind
//! background tasks and converts recoverable runtime failures into UI status
//! messages plus structured log warnings.

use iced::time;
use iced::widget::{button, canvas, column, container, row, scrollable, text};
use iced::{Color, Element, Font, Length, Result, Size, Subscription, Task, Theme, application};
use std::time::{Duration, Instant};

use crate::canvas::{CanvasMessage, ClickTarget, TableCanvas};
use crate::data_source::{
    DataSource, DataSourceKind, GameMemoryDataSource, GameMemoryWriteSession, MockDataSource,
    game_memory::ShotPlan,
};
use crate::interaction::{
    PotAnalysisError, PotAngleAnalysis, PotRoute, Vec2, analyze_pot_angle, format_normalized_coord,
};
use crate::model::{BallGroup, BallState, BallStatus, CueState, MatchPlayerState};
use crate::theme::Palette;

const APP_FONT: Font = Font::with_name("微软雅黑");
const POSITION_KEY_SCALE: f64 = 100_000.0;
const STABLE_POT_ANALYSIS_TICKS: u8 = 6;

/// Starts the iced desktop application after process-wide setup is complete.
pub fn run() -> Result {
    application("Pool Table Viewer", update, view)
        .theme(|_| Theme::TokyoNight)
        .window_size(Size::new(1280.0, 720.0))
        .subscription(subscription)
        .default_font(APP_FONT)
        .run_with(|| (AppState::new(), Task::none()))
}

#[derive(Debug)]
struct AppState {
    paused: bool,
    source_kind: DataSourceKind,
    balls: Vec<BallState>,
    cue_state: Option<CueState>,
    source: RuntimeDataSource,
    source_note: String,
    selected_ball: Option<u8>,
    selected_pocket: Option<usize>,
    pot_analysis_cache: PotAnalysisCache,
    auto_shoot_pending: bool,
    palette: Palette,
    last_tick: Instant,
}

impl AppState {
    fn new() -> Self {
        let (source, source_kind, source_note) = RuntimeDataSource::load_game_memory_or_mock();
        let mut balls = source.balls().to_vec();
        mark_selected(&mut balls, Some(0));

        Self {
            paused: false,
            source_kind,
            balls,
            cue_state: source.cue_state(),
            source,
            source_note,
            selected_ball: Some(0),
            selected_pocket: None,
            pot_analysis_cache: PotAnalysisCache::default(),
            auto_shoot_pending: false,
            palette: Palette::default(),
            last_tick: Instant::now(),
        }
    }

    fn sync_balls_from_source(&mut self) {
        let previous_key = self.pot_analysis_key();
        self.balls = self.source.balls().to_vec();
        self.cue_state = self.source.cue_state();
        mark_selected(&mut self.balls, self.selected_ball);
        let current_key = self.pot_analysis_key();
        if previous_key.is_none() || previous_key != current_key {
            self.pot_analysis_cache.invalidate();
        }
    }

    fn pot_analysis_key(&self) -> Option<PotAnalysisKey> {
        build_pot_analysis_key(&self.balls, self.selected_ball, self.selected_pocket)
    }

    fn pot_analysis_request(&self) -> Option<PotAnalysisRequest> {
        build_pot_analysis_request(
            &self.balls,
            self.cue_state,
            self.selected_ball,
            self.selected_pocket,
        )
    }

    fn current_ball_snapshot_key(&self) -> Option<Vec<(u8, i32, i32)>> {
        current_ball_snapshot_key(&self.balls)
    }

    fn cached_pot_analysis(&self) -> Option<&PotAngleAnalysis> {
        let key = self.pot_analysis_key()?;
        self.pot_analysis_cache.current_analysis(Some(&key))
    }

    fn can_execute_pot_analysis(&self) -> bool {
        self.pot_analysis_key()
            .is_some_and(|key| self.pot_analysis_cache.has_stable_exact_analysis(&key))
    }

    #[cfg(test)]
    fn live_pot_analysis(&self) -> Option<LivePotAngleAnalysis<'_>> {
        let key = self.pot_analysis_key()?;
        let analysis = self.pot_analysis_cache.display_analysis(Some(&key))?;
        Some(apply_live_cue_angle(analysis, self.cue_state))
    }
}

#[derive(Debug, Clone)]
pub enum Message {
    Tick(Instant),
    ResetPressed,
    PausePressed,
    RestoreRackPressed,
    ReconnectGamePressed,
    AlignToPotAnglePressed,
    AutoShootPressed,
    SelectBall(u8),
    CanvasPressed(ClickTarget),
    PotAnalysisReady(Box<PotAnalysisResult>),
    AutoShootReady(AutoShootResult),
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct PotAnalysisKey {
    target_ball_number: u8,
    pocket_index: usize,
    balls: Vec<(u8, i32, i32)>,
}

#[derive(Debug, Clone, PartialEq)]
struct PotAnalysisRequest {
    key: PotAnalysisKey,
    cue_ball: Vec2,
    current_direction_world: Option<Vec2>,
    target_ball_number: u8,
    pocket_index: usize,
    visible_balls: Vec<(u8, Vec2)>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PotAnalysisResult {
    key: PotAnalysisKey,
    analysis: Option<PotAngleAnalysis>,
    error: Option<PotAnalysisError>,
    physics_complete: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AutoShootResult {
    target_angle_deg: f32,
    result: std::result::Result<(), String>,
}

#[derive(Debug, Clone, PartialEq)]
struct LivePotAngleAnalysis<'a> {
    analysis: &'a PotAngleAnalysis,
    current_angle_deg: Option<f32>,
    delta_angle_deg: Option<f32>,
}

#[derive(Debug, Default)]
struct PotAnalysisCache {
    key: Option<PotAnalysisKey>,
    in_flight_keys: Vec<PotAnalysisKey>,
    completed_physics_key: Option<PotAnalysisKey>,
    observed_balls: Option<Vec<(u8, i32, i32)>>,
    stable_ticks: u8,
    analysis: Option<PotAngleAnalysis>,
}

impl PotAnalysisCache {
    fn invalidate(&mut self) {
        self.key = None;
        self.in_flight_keys.clear();
        self.completed_physics_key = None;
        self.observed_balls = None;
        self.stable_ticks = 0;
        self.analysis = None;
    }

    fn current_analysis(&self, current_key: Option<&PotAnalysisKey>) -> Option<&PotAngleAnalysis> {
        if self.key.as_ref() == current_key {
            self.analysis.as_ref()
        } else {
            None
        }
    }

    fn display_analysis(&self, current_key: Option<&PotAnalysisKey>) -> Option<&PotAngleAnalysis> {
        let cached_key = self.key.as_ref()?;
        let current_key = current_key?;
        if cached_key == current_key || same_pot_selection(cached_key, current_key) {
            self.analysis.as_ref()
        } else {
            None
        }
    }

    fn has_exact_analysis(&self, key: &PotAnalysisKey) -> bool {
        self.key.as_ref() == Some(key) && self.analysis.is_some()
    }

    fn has_stable_exact_analysis(&self, key: &PotAnalysisKey) -> bool {
        self.has_exact_analysis(key)
            && self.observed_balls.as_ref() == Some(&key.balls)
            && self.stable_ticks >= STABLE_POT_ANALYSIS_TICKS
    }

    fn has_in_flight(&self, key: &PotAnalysisKey) -> bool {
        self.in_flight_keys.iter().any(|in_flight| in_flight == key)
    }

    fn start_pending(&mut self, key: PotAnalysisKey) {
        if !self.has_in_flight(&key) {
            self.in_flight_keys.push(key);
        }
    }

    fn has_any_in_flight(&self) -> bool {
        !self.in_flight_keys.is_empty()
    }

    fn observe_stable_key(&mut self, key: &PotAnalysisKey) -> bool {
        if self.observed_balls.as_ref() == Some(&key.balls) {
            self.stable_ticks = self.stable_ticks.saturating_add(1);
        } else {
            if let Some(observed_balls) = self.observed_balls.as_mut() {
                observed_balls.clone_from(&key.balls);
            } else {
                self.observed_balls = Some(key.balls.clone());
            }
            self.stable_ticks = 1;
        }

        self.stable_ticks >= STABLE_POT_ANALYSIS_TICKS
    }

    fn has_completed_physics(&self, key: &PotAnalysisKey) -> bool {
        self.completed_physics_key.as_ref() == Some(key)
    }

    fn accept_result(
        &mut self,
        current_key: Option<&PotAnalysisKey>,
        result: PotAnalysisResult,
    ) -> bool {
        self.in_flight_keys
            .retain(|in_flight| in_flight != &result.key);

        if Some(&result.key) != current_key {
            return false;
        }

        self.key = Some(result.key);
        self.analysis = result.analysis;
        if result.physics_complete {
            self.completed_physics_key = self.key.clone();
        }
        true
    }

    fn clear_if_obsolete(&mut self, current_key: Option<&PotAnalysisKey>) {
        let keep_display_analysis = self
            .key
            .as_ref()
            .zip(current_key)
            .is_some_and(|(cached, current)| same_pot_selection(cached, current));

        if self.key.as_ref() != current_key && !keep_display_analysis {
            self.key = None;
            self.analysis = None;
        }

        if self.completed_physics_key.as_ref() != current_key {
            self.completed_physics_key = None;
        }

        self.in_flight_keys
            .retain(|in_flight| Some(in_flight) == current_key);
    }
}

fn same_pot_selection(left: &PotAnalysisKey, right: &PotAnalysisKey) -> bool {
    left.target_ball_number == right.target_ball_number && left.pocket_index == right.pocket_index
}

#[derive(Debug)]
enum RuntimeDataSource {
    GameMemory(GameMemoryDataSource),
    Mock(MockDataSource),
}

impl RuntimeDataSource {
    fn load_game_memory_or_mock() -> (Self, DataSourceKind, String) {
        match GameMemoryDataSource::attach_default() {
            Ok(game_memory) => {
                let source_note = format!("游戏: {}", game_memory.source_label());
                (
                    Self::GameMemory(game_memory),
                    DataSourceKind::GameMemory,
                    source_note,
                )
            }
            Err(error) => {
                log::warn!(
                    "failed to attach game memory; falling back to mock data source: {error}"
                );
                (
                    Self::Mock(MockDataSource::new()),
                    DataSourceKind::Mock,
                    format!("游戏内存读取失败，已回退模拟: {error}"),
                )
            }
        }
    }

    fn reconnect_game_memory_or_keep_mock(&mut self) -> (DataSourceKind, String) {
        match self {
            Self::GameMemory(game_memory) => match game_memory.reconnect() {
                Ok(()) => (
                    DataSourceKind::GameMemory,
                    format!("游戏: {}", game_memory.source_label()),
                ),
                Err(error) => {
                    log::warn!("failed to reconnect game memory data source: {error}");
                    (
                        DataSourceKind::GameMemory,
                        format!("游戏内存重连失败: {error}"),
                    )
                }
            },
            Self::Mock(_) => {
                let (source, kind, note) = Self::load_game_memory_or_mock();
                *self = source;
                (kind, note)
            }
        }
    }

    fn align_to_angle(&mut self, target_angle_deg: f32) -> std::result::Result<(), String> {
        match self {
            Self::GameMemory(game_memory) => game_memory
                .align_to_angle(target_angle_deg)
                .map_err(|error| error.to_string()),
            Self::Mock(_) => Err("模拟数据源不支持写回游戏角度".to_string()),
        }
    }
}

impl DataSource for RuntimeDataSource {
    fn balls(&self) -> &[BallState] {
        match self {
            Self::GameMemory(source) => source.balls(),
            Self::Mock(source) => source.balls(),
        }
    }

    fn tick(&mut self, dt_seconds: f32) -> Option<Vec<BallState>> {
        match self {
            Self::GameMemory(source) => source.tick(dt_seconds),
            Self::Mock(source) => source.tick(dt_seconds),
        }
    }

    fn reset(&mut self) {
        match self {
            Self::GameMemory(source) => source.reset(),
            Self::Mock(source) => source.reset(),
        }
    }

    fn cue_state(&self) -> Option<CueState> {
        match self {
            Self::GameMemory(source) => source.cue_state(),
            Self::Mock(source) => source.cue_state(),
        }
    }

    fn player_state(&self) -> Option<&crate::model::MatchPlayerState> {
        match self {
            Self::GameMemory(source) => source.player_state(),
            Self::Mock(source) => source.player_state(),
        }
    }
}

fn mark_selected(balls: &mut [BallState], selected: Option<u8>) {
    for ball in balls {
        if matches!(ball.status, BallStatus::Pocketed) {
            continue;
        }

        ball.status = if Some(ball.number) == selected {
            BallStatus::Selected
        } else {
            BallStatus::Idle
        };
    }
}

fn source_label(kind: DataSourceKind) -> &'static str {
    match kind {
        DataSourceKind::GameMemory => "数据源: 游戏内存",
        DataSourceKind::Mock => "数据源: 模拟",
    }
}

fn build_pot_analysis_request(
    balls: &[BallState],
    cue_state: Option<CueState>,
    selected_ball: Option<u8>,
    selected_pocket: Option<usize>,
) -> Option<PotAnalysisRequest> {
    let target_ball_number = selected_ball?;
    let pocket_index = selected_pocket?;
    let cue_ball = balls
        .iter()
        .find(|ball| ball.number == 0 && !matches!(ball.status, BallStatus::Pocketed))?;

    let mut visible_balls = balls
        .iter()
        .filter(|ball| !matches!(ball.status, BallStatus::Pocketed))
        .map(|ball| {
            (
                ball.number,
                Vec2::new(ball.position.x as f32, ball.position.y as f32),
            )
        })
        .collect::<Vec<_>>();
    visible_balls.sort_by_key(|(number, _)| *number);

    let key = build_pot_analysis_key(balls, selected_ball, selected_pocket)?;

    Some(PotAnalysisRequest {
        key,
        cue_ball: Vec2::new(cue_ball.position.x as f32, cue_ball.position.y as f32),
        current_direction_world: cue_state
            .map(|cue| Vec2::new(cue.world_direction_x, cue.world_direction_z)),
        target_ball_number,
        pocket_index,
        visible_balls,
    })
}

fn build_pot_analysis_key(
    balls: &[BallState],
    selected_ball: Option<u8>,
    selected_pocket: Option<usize>,
) -> Option<PotAnalysisKey> {
    let target_ball_number = selected_ball?;
    let pocket_index = selected_pocket?;
    if target_ball_number == 0 {
        return None;
    }

    balls
        .iter()
        .find(|ball| ball.number == 0 && !matches!(ball.status, BallStatus::Pocketed))?;
    let target_ball = balls
        .iter()
        .find(|ball| ball.number == target_ball_number)?;
    if matches!(target_ball.status, BallStatus::Pocketed) {
        return None;
    }

    let mut ball_keys = balls
        .iter()
        .filter(|ball| !matches!(ball.status, BallStatus::Pocketed))
        .map(ball_position_key)
        .collect::<Vec<_>>();
    ball_keys.sort_by_key(|(number, _, _)| *number);

    Some(PotAnalysisKey {
        target_ball_number,
        pocket_index,
        balls: ball_keys,
    })
}

fn current_ball_snapshot_key(balls: &[BallState]) -> Option<Vec<(u8, i32, i32)>> {
    let mut ball_keys = balls
        .iter()
        .filter(|ball| !matches!(ball.status, BallStatus::Pocketed))
        .map(ball_position_key)
        .collect::<Vec<_>>();
    if ball_keys.is_empty() {
        return None;
    }
    ball_keys.sort_by_key(|(number, _, _)| *number);
    Some(ball_keys)
}

fn ball_position_key(ball: &BallState) -> (u8, i32, i32) {
    let x = ball.position.x as f32;
    let y = ball.position.y as f32;
    (
        ball.number,
        (f64::from(x) * POSITION_KEY_SCALE).round() as i32,
        (f64::from(y) * POSITION_KEY_SCALE).round() as i32,
    )
}

fn run_pot_analysis(request: PotAnalysisRequest) -> PotAnalysisResult {
    let (analysis, error) = match analyze_pot_angle(
        request.cue_ball,
        request.current_direction_world,
        request.target_ball_number,
        request.pocket_index,
        &request.visible_balls,
    ) {
        Ok(analysis) => (analysis, None),
        Err(error) => (None, Some(error)),
    };

    PotAnalysisResult {
        key: request.key,
        analysis,
        error,
        physics_complete: true,
    }
}

fn run_auto_shoot(target_angle_deg: f32, shot_plan: ShotPlan) -> AutoShootResult {
    let result = (|| {
        let game_memory =
            GameMemoryWriteSession::attach_default().map_err(|error| error.to_string())?;
        game_memory
            .align_to_angle(target_angle_deg)
            .map_err(|error| error.to_string())?;
        game_memory
            .auto_shoot(Some(shot_plan))
            .map_err(|error| error.to_string())
    })();

    AutoShootResult {
        target_angle_deg,
        result,
    }
}

fn shot_plan_from_analysis(analysis: &PotAngleAnalysis) -> ShotPlan {
    ShotPlan {
        direction_x: analysis.cue_strike_direction_world.x,
        direction_z: analysis.cue_strike_direction_world.y,
        delta_x: analysis.shot_delta_world.x,
        delta_z: analysis.shot_delta_world.y,
        stroke_scale: analysis
            .physics_stroke_scale
            .unwrap_or(analysis.recommended_stroke_scale),
    }
}

fn live_current_angle_deg(cue_state: Option<CueState>) -> Option<f32> {
    let cue = cue_state?;
    let direction = Vec2::new(cue.world_direction_x, cue.world_direction_z);
    let length = (direction.x * direction.x + direction.y * direction.y).sqrt();
    if length <= 0.000_1 {
        return None;
    }

    Some((direction.x / length).atan2(direction.y / length) * 180.0 / std::f32::consts::PI)
}

fn apply_live_cue_angle(
    analysis: &PotAngleAnalysis,
    cue_state: Option<CueState>,
) -> LivePotAngleAnalysis<'_> {
    let current_angle_deg = live_current_angle_deg(cue_state);
    let delta_angle_deg = current_angle_deg.map(|current| {
        crate::interaction::shortest_angle_delta_deg(analysis.target_angle_deg, current)
    });

    LivePotAngleAnalysis {
        analysis,
        current_angle_deg,
        delta_angle_deg,
    }
}

fn schedule_pot_analysis_if_needed(state: &mut AppState) -> Task<Message> {
    let Some(key) = state.pot_analysis_key() else {
        if let Some(balls) = state.current_ball_snapshot_key() {
            let stability_probe = PotAnalysisKey {
                target_ball_number: 0,
                pocket_index: 0,
                balls,
            };
            state
                .pot_analysis_cache
                .observe_stable_key(&stability_probe);
            state.pot_analysis_cache.clear_if_obsolete(None);
        } else {
            state.pot_analysis_cache.invalidate();
        }
        return Task::none();
    };

    state.pot_analysis_cache.clear_if_obsolete(Some(&key));

    let stable = state.pot_analysis_cache.observe_stable_key(&key);

    if !stable {
        return Task::none();
    }

    if state.pot_analysis_cache.has_completed_physics(&key)
        || state.pot_analysis_cache.has_in_flight(&key)
        || state.pot_analysis_cache.has_any_in_flight()
    {
        return Task::none();
    }

    let Some(request) = state.pot_analysis_request() else {
        state.pot_analysis_cache.clear_if_obsolete(None);
        return Task::none();
    };
    debug_assert_eq!(request.key, key);
    state.pot_analysis_cache.start_pending(key);
    Task::perform(async move { run_pot_analysis(request) }, |result| {
        Message::PotAnalysisReady(Box::new(result))
    })
}

impl CanvasMessage for Message {
    fn canvas_pressed(target: ClickTarget) -> Self {
        Self::CanvasPressed(target)
    }
}

fn subscription(_state: &AppState) -> Subscription<Message> {
    time::every(Duration::from_millis(16)).map(Message::Tick)
}

fn update(state: &mut AppState, message: Message) -> Task<Message> {
    match message {
        Message::Tick(now) => {
            let dt = now.duration_since(state.last_tick).as_secs_f32();
            state.last_tick = now;

            if !state.paused
                && let Some(updated) = state.source.tick(dt)
            {
                state.balls = updated;
                state.cue_state = state.source.cue_state();
                mark_selected(&mut state.balls, state.selected_ball);
            }

            return schedule_pot_analysis_if_needed(state);
        }
        Message::ResetPressed | Message::RestoreRackPressed => {
            state.source.reset();
            state.selected_ball = Some(0);
            state.selected_pocket = None;
            state.sync_balls_from_source();
        }
        Message::PausePressed => {
            state.paused = !state.paused;
        }
        Message::ReconnectGamePressed => {
            let (kind, note) = state.source.reconnect_game_memory_or_keep_mock();
            state.source_kind = kind;
            state.source_note = note;
            state.selected_ball = Some(0);
            state.selected_pocket = None;
            state.sync_balls_from_source();
        }
        Message::AlignToPotAnglePressed => {
            if state.can_execute_pot_analysis()
                && let Some(target_angle_deg) = state
                    .cached_pot_analysis()
                    .map(|analysis| analysis.target_angle_deg)
            {
                match state.source.align_to_angle(target_angle_deg) {
                    Ok(()) => {
                        state.source_note = format!("已对准进球角度 {:.2}°", target_angle_deg);
                        state.sync_balls_from_source();
                    }
                    Err(error) => {
                        log::warn!("failed to align cue to pot angle: {error}");
                        state.source_note = format!("对准失败: {error}");
                    }
                }
            }
        }
        Message::AutoShootPressed => {
            if !state.auto_shoot_pending
                && state.can_execute_pot_analysis()
                && let Some((target_angle_deg, shot_plan)) = state
                    .cached_pot_analysis()
                    .map(|analysis| (analysis.target_angle_deg, shot_plan_from_analysis(analysis)))
            {
                state.auto_shoot_pending = true;
                state.source_note = format!("自动出杆中，目标角度 {:.2}°", target_angle_deg);
                return Task::perform(
                    async move { run_auto_shoot(target_angle_deg, shot_plan) },
                    Message::AutoShootReady,
                );
            }
        }
        Message::AutoShootReady(result) => {
            state.auto_shoot_pending = false;
            match result.result {
                Ok(()) => {
                    state.source_note =
                        format!("已自动出杆，目标角度 {:.2}°", result.target_angle_deg);
                    if let Some(updated) = state.source.tick(0.0) {
                        state.balls = updated;
                    }
                    state.cue_state = state.source.cue_state();
                    mark_selected(&mut state.balls, state.selected_ball);
                    state.pot_analysis_cache.invalidate();
                    return schedule_pot_analysis_if_needed(state);
                }
                Err(error) => {
                    log::warn!("auto shoot failed: {error}");
                    state.source_note = format!("自动出杆失败: {error}");
                }
            }
        }
        Message::SelectBall(number) => {
            state.selected_ball = Some(number);
            mark_selected(&mut state.balls, state.selected_ball);
            let current_key = state.pot_analysis_key();
            state
                .pot_analysis_cache
                .clear_if_obsolete(current_key.as_ref());
            return schedule_pot_analysis_if_needed(state);
        }
        Message::CanvasPressed(ClickTarget::Ball(number)) => {
            state.selected_ball = Some(number);
            mark_selected(&mut state.balls, state.selected_ball);
            let current_key = state.pot_analysis_key();
            state
                .pot_analysis_cache
                .clear_if_obsolete(current_key.as_ref());
            return schedule_pot_analysis_if_needed(state);
        }
        Message::CanvasPressed(ClickTarget::Pocket(index)) => {
            state.selected_pocket = Some(index);
            let current_key = state.pot_analysis_key();
            state
                .pot_analysis_cache
                .clear_if_obsolete(current_key.as_ref());
            return schedule_pot_analysis_if_needed(state);
        }
        Message::PotAnalysisReady(result) => {
            let result = *result;
            let current_key = state.pot_analysis_key();
            let error = result.error.clone();
            let accepted = state
                .pot_analysis_cache
                .accept_result(current_key.as_ref(), result);
            if accepted && let Some(error) = error {
                log::warn!("pot angle analysis failed: {error}");
                state.source_note = format!("杩涚悆瑙掑害鍒嗘瀽澶辫触: {error}");
            }
        }
    }

    Task::none()
}

fn view(state: &AppState) -> Element<'_, Message> {
    let pot_analysis_key = state.pot_analysis_key();
    let live_analysis = pot_analysis_key.as_ref().and_then(|key| {
        let analysis = state.pot_analysis_cache.display_analysis(Some(key))?;
        Some(apply_live_cue_angle(analysis, state.cue_state))
    });
    let analysis = live_analysis.as_ref().map(|live| live.analysis);
    let can_execute_pot_analysis = pot_analysis_key
        .as_ref()
        .is_some_and(|key| state.pot_analysis_cache.has_stable_exact_analysis(key));

    let header = row![
        text("台球桌视图").font(APP_FONT).size(28),
        text(source_label(state.source_kind))
            .font(APP_FONT)
            .size(16),
        text(if state.paused {
            "已暂停"
        } else {
            "运行中"
        })
        .font(APP_FONT)
        .size(16),
        text(&state.source_note).font(APP_FONT).size(14),
    ]
    .spacing(24);

    let nav = column![
        button(text("开球").font(APP_FONT)),
        button(text("重置").font(APP_FONT)).on_press(Message::ResetPressed),
        button(
            text(if state.paused {
                "继续动画"
            } else {
                "暂停动画"
            })
            .font(APP_FONT)
        )
        .on_press(Message::PausePressed),
        button(text("恢复球位").font(APP_FONT)).on_press(Message::RestoreRackPressed),
        button(text("重连游戏数据").font(APP_FONT)).on_press(Message::ReconnectGamePressed),
    ]
    .spacing(12)
    .width(180);

    let physics_aim_guide = analysis.and_then(|analysis| analysis.physics_aim_guide.as_ref());
    let table = canvas(TableCanvas::new(
        &state.balls,
        state.palette,
        state.selected_pocket,
        physics_aim_guide,
    ))
    .width(Length::Fill)
    .height(Length::Fill);

    let mut monitor = column![text("球状态监视").font(APP_FONT).size(20)].spacing(8);
    monitor = monitor.push(text(format!(
        "目标球: {}",
        state
            .selected_ball
            .map(|number| number.to_string())
            .unwrap_or_else(|| "未选择".to_string())
    )));
    monitor = monitor.push(text(format!(
        "袋口: {}",
        state.selected_pocket.map(pocket_label).unwrap_or("未选择")
    )));

    if let Some(analysis) = analysis {
        monitor = monitor.push(text(format!("路线: {}", route_label(analysis.route))));
        monitor = monitor.push(text(if analysis.physics_verified {
            format!(
                "物理验证: 已确认进袋 {}",
                analysis
                    .physics_pocket_index
                    .map(pocket_label)
                    .unwrap_or("未知")
            )
        } else {
            "物理验证: 几何兜底".to_string()
        }));
        monitor = monitor.push(text(format!("目标角度: {:.2}°", analysis.target_angle_deg)));
        monitor = monitor.push(text(
            match live_analysis
                .as_ref()
                .and_then(|live| live.current_angle_deg)
            {
                Some(current) => format!("当前角度: {:.2}°", current),
                None => "当前角度: N/A".to_string(),
            },
        ));
        monitor = monitor.push(text(
            match live_analysis.as_ref().and_then(|live| live.delta_angle_deg) {
                Some(delta) => format!("角度差: {delta:+.2}°"),
                None => "角度差: N/A".to_string(),
            },
        ));
        monitor = monitor.push(text(format!(
            "击点: ({}, {})",
            format_normalized_coord(f64::from(analysis.cue_contact_point.x)),
            format_normalized_coord(f64::from(analysis.cue_contact_point.y))
        )));
        monitor = monitor.push(text(if analysis.pocket_path_clear {
            "目标球到袋口: 畅通".to_string()
        } else {
            format!(
                "目标球到袋口: 被 {} 阻挡",
                analysis
                    .blocking_ball_to_pocket
                    .map(|number| number.to_string())
                    .unwrap_or_else(|| "?".to_string())
            )
        }));
        monitor = monitor.push(text(if analysis.cue_path_clear {
            "母球到击点: 畅通".to_string()
        } else {
            format!(
                "母球到击点: 被 {} 阻挡",
                analysis
                    .blocking_ball_to_contact
                    .map(|number| number.to_string())
                    .unwrap_or_else(|| "?".to_string())
            )
        }));
    } else {
        monitor = monitor.push(text("进球分析: 请选择目标球和袋口"));
    }

    let mut align_button = button(text("对准进球角度").font(APP_FONT));
    if analysis.is_some()
        && can_execute_pot_analysis
        && matches!(state.source_kind, DataSourceKind::GameMemory)
    {
        align_button = align_button.on_press(Message::AlignToPotAnglePressed);
    }
    monitor = monitor.push(align_button);

    let mut auto_shoot_button = button(text("自动出杆").font(APP_FONT));
    let has_physics_verified_analysis = analysis.is_some_and(|analysis| analysis.physics_verified);
    if can_trigger_auto_shoot(
        analysis.is_some(),
        can_execute_pot_analysis,
        has_physics_verified_analysis,
        state.source_kind,
        state.auto_shoot_pending,
    ) {
        auto_shoot_button = auto_shoot_button.on_press(Message::AutoShootPressed);
    }
    monitor = monitor.push(auto_shoot_button);

    if let Some(player_state) = state.source.player_state() {
        monitor = push_player_state_panel(monitor, player_state);
    }

    for ball in &state.balls {
        let row_text = row![
            text(format!("{:>2}", ball.number)).font(APP_FONT).width(40),
            text(format_normalized_coord(ball.position.x))
                .font(APP_FONT)
                .width(80),
            text(format_normalized_coord(ball.position.y))
                .font(APP_FONT)
                .width(80),
            text(match ball.status {
                BallStatus::Idle => "空闲",
                BallStatus::Selected => "选中",
                BallStatus::Pocketed => "已落袋",
            })
            .font(APP_FONT),
        ]
        .spacing(8);

        monitor = monitor.push(button(row_text).on_press(Message::SelectBall(ball.number)));
    }

    let content = row![
        container(nav).width(180),
        container(table).width(Length::Fill).height(Length::Fill),
        container(scrollable(monitor)).width(320),
    ]
    .spacing(16)
    .height(Length::Fill);

    container(column![header, content].spacing(16).padding(16))
        .style(move |_| iced::widget::container::Style {
            background: Some(state.palette.app_bg.into()),
            text_color: Some(Color::WHITE),
            ..Default::default()
        })
        .width(Length::Fill)
        .height(Length::Fill)
        .into()
}

fn push_player_state_panel<'a>(
    mut monitor: iced::widget::Column<'a, Message>,
    player_state: &MatchPlayerState,
) -> iced::widget::Column<'a, Message> {
    monitor = monitor.push(text("Players").font(APP_FONT).size(20));
    monitor = monitor.push(text(format!(
        "Current slot: {} / Group slot: {} / Group: {}",
        player_state
            .current_slot
            .map(|slot| slot.to_string())
            .unwrap_or_else(|| "N/A".to_string()),
        player_state
            .group_owner_slot
            .map(|slot| slot.to_string())
            .unwrap_or_else(|| "N/A".to_string()),
        group_label(player_state.current_slot_group)
    )));
    monitor = monitor.push(text(match player_state.opponent_cue_yaw_degrees {
        Some(angle) => format!("Opponent cue: {angle:.2} deg"),
        None => "Opponent cue: N/A".to_string(),
    }));

    for player in &player_state.players {
        let local_suffix = if player.is_local { " (local)" } else { "" };
        monitor = monitor.push(text(format!(
            "P{} {}{} [{}]",
            player.slot,
            player.name,
            local_suffix,
            group_label(player.group)
        )));
        monitor = monitor.push(text(format!(
            "Pocketed: {}",
            format_ball_numbers(&player.pocketed_group_balls)
        )));
    }

    monitor
}

fn group_label(group: Option<BallGroup>) -> &'static str {
    match group {
        Some(BallGroup::Solids) => "Solids",
        Some(BallGroup::Stripes) => "Stripes",
        None => "Open",
    }
}

fn format_ball_numbers(numbers: &[u8]) -> String {
    if numbers.is_empty() {
        return "-".to_string();
    }

    numbers
        .iter()
        .map(u8::to_string)
        .collect::<Vec<_>>()
        .join(", ")
}

fn pocket_label(index: usize) -> &'static str {
    match index {
        0 => "左上",
        1 => "左中",
        2 => "左下",
        3 => "右上",
        4 => "右中",
        5 => "右下",
        _ => "未知",
    }
}

fn route_label(route: PotRoute) -> &'static str {
    match route {
        PotRoute::PhysicsSearch => "物理搜索",
    }
}

fn can_trigger_auto_shoot(
    has_analysis: bool,
    has_current_analysis: bool,
    has_physics_verified_analysis: bool,
    source_kind: DataSourceKind,
    auto_shoot_pending: bool,
) -> bool {
    has_analysis
        && has_current_analysis
        && has_physics_verified_analysis
        && matches!(source_kind, DataSourceKind::GameMemory)
        && !auto_shoot_pending
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{BallStyle, NormalizedPosition};

    fn ball(number: u8, x: f64, y: f64, status: BallStatus) -> BallState {
        BallState {
            number,
            label: number.to_string(),
            position: NormalizedPosition::new(x, y),
            status,
            style: BallStyle::Solid,
            color_rgb: [255, 255, 255],
        }
    }

    fn cue(direction_x: f32, direction_z: f32) -> CueState {
        CueState {
            world_origin_x: 0.0,
            world_origin_z: 0.0,
            world_direction_x: direction_x,
            world_direction_z: direction_z,
        }
    }

    fn analysis(target_ball_number: u8, pocket_index: usize, angle: f32) -> PotAngleAnalysis {
        PotAngleAnalysis {
            target_ball_number,
            pocket_index,
            route: PotRoute::PhysicsSearch,
            target_angle_deg: angle,
            current_angle_deg: None,
            delta_angle_deg: None,
            cue_contact_point: Vec2::new(0.0, 0.0),
            cue_strike_direction_world: Vec2::new(0.0, 1.0),
            impact_efficiency: 1.0,
            cue_to_contact_distance_units: 0.1,
            target_to_pocket_distance_units: 0.2,
            recommended_stroke_scale: 8.0,
            shot_delta_world: Vec2::new(0.0, 0.1),
            pocket_path_clear: true,
            cue_path_clear: true,
            physics_verified: true,
            physics_pocket_index: Some(pocket_index),
            physics_angle_deg: Some(angle),
            physics_direction_world: Some(Vec2::new(1.0, 0.0)),
            physics_stroke_scale: Some(10.0),
            physics_aim_guide: None,
            blocking_ball_to_pocket: None,
            blocking_ball_to_contact: None,
        }
    }

    fn seed_stable_analysis_cache(
        cache: &mut PotAnalysisCache,
        key: PotAnalysisKey,
        analysis: PotAngleAnalysis,
    ) {
        cache.start_pending(key.clone());
        assert!(cache.accept_result(
            Some(&key),
            PotAnalysisResult {
                key: key.clone(),
                analysis: Some(analysis),
                error: None,
                physics_complete: true,
            },
        ));

        for _ in 0..STABLE_POT_ANALYSIS_TICKS {
            cache.observe_stable_key(&key);
        }
    }

    #[test]
    fn pot_analysis_request_key_ignores_cue_direction_to_avoid_recomputing_expensive_search() {
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];

        let left = build_pot_analysis_request(&balls, Some(cue(0.0, 1.0)), Some(3), Some(4))
            .expect("left request");
        let right = build_pot_analysis_request(&balls, Some(cue(1.0, 0.0)), Some(3), Some(4))
            .expect("right request");

        assert_eq!(left.key, right.key);
        assert_ne!(left.current_direction_world, right.current_direction_world);
    }

    #[test]
    fn pot_analysis_key_matches_full_request_key_without_cue_direction() {
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
            ball(4, 0.7, 0.5, BallStatus::Idle),
        ];

        let key = build_pot_analysis_key(&balls, Some(3), Some(4)).expect("key");
        let request = build_pot_analysis_request(&balls, Some(cue(1.0, 0.0)), Some(3), Some(4))
            .expect("request");

        assert_eq!(key, request.key);
        assert_eq!(request.current_direction_world, Some(Vec2::new(1.0, 0.0)));
    }

    #[test]
    fn pot_analysis_key_keeps_full_request_f32_quantization_boundary() {
        let balls = vec![
            ball(0, 0.050_004_999_999_999_95, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];

        let key = build_pot_analysis_key(&balls, Some(3), Some(4)).expect("key");
        let request = build_pot_analysis_request(&balls, None, Some(3), Some(4)).expect("request");

        assert_eq!(key, request.key);
        assert_eq!(key.balls[0], (0, 5001, 50000));
    }

    #[test]
    fn sync_balls_from_source_preserves_completed_analysis_when_request_key_is_unchanged() {
        let source = RuntimeDataSource::Mock(MockDataSource::new());
        let mut balls = source.balls().to_vec();
        mark_selected(&mut balls, Some(3));
        let mut state = AppState {
            paused: false,
            source_kind: DataSourceKind::Mock,
            balls,
            cue_state: source.cue_state(),
            source,
            source_note: String::new(),
            selected_ball: Some(3),
            selected_pocket: Some(4),
            pot_analysis_cache: PotAnalysisCache::default(),
            auto_shoot_pending: false,
            palette: Palette::default(),
            last_tick: Instant::now(),
        };
        let key = state.pot_analysis_request().expect("request").key;
        seed_stable_analysis_cache(
            &mut state.pot_analysis_cache,
            key.clone(),
            analysis(3, 4, 90.0),
        );

        state.sync_balls_from_source();

        assert!(state.pot_analysis_cache.has_stable_exact_analysis(&key));
        assert!(state.can_execute_pot_analysis());
        assert!(state.cached_pot_analysis().is_some());
    }

    #[test]
    fn sync_balls_from_source_invalidates_completed_analysis_when_ball_snapshot_changes() {
        let source = RuntimeDataSource::Mock(MockDataSource::new());
        let mut balls = source.balls().to_vec();
        mark_selected(&mut balls, Some(3));
        let mut state = AppState {
            paused: false,
            source_kind: DataSourceKind::Mock,
            balls,
            cue_state: source.cue_state(),
            source,
            source_note: String::new(),
            selected_ball: Some(3),
            selected_pocket: Some(4),
            pot_analysis_cache: PotAnalysisCache::default(),
            auto_shoot_pending: false,
            palette: Palette::default(),
            last_tick: Instant::now(),
        };
        let key = state.pot_analysis_request().expect("request").key;
        seed_stable_analysis_cache(
            &mut state.pot_analysis_cache,
            key.clone(),
            analysis(3, 4, 90.0),
        );
        let _ = state.source.tick(1.0);

        state.sync_balls_from_source();

        assert!(!state.pot_analysis_cache.has_stable_exact_analysis(&key));
        assert!(!state.can_execute_pot_analysis());
        assert!(state.cached_pot_analysis().is_none());
    }

    #[test]
    fn pot_analysis_cache_accepts_completed_result_as_stable_exact_analysis() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("request")
            .key;

        seed_stable_analysis_cache(&mut cache, key.clone(), analysis(3, 4, 90.0));

        assert!(cache.has_stable_exact_analysis(&key));
        assert!(cache.has_completed_physics(&key));
        assert!(cache.current_analysis(Some(&key)).is_some());
    }

    #[test]
    fn pot_analysis_cache_rejects_stale_result_for_changed_selection() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Idle),
            ball(4, 0.7, 0.5, BallStatus::Selected),
        ];
        let old_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("old")
            .key;
        let new_key = build_pot_analysis_request(&balls, None, Some(4), Some(4))
            .expect("new")
            .key;

        cache.start_pending(old_key.clone());
        let accepted = cache.accept_result(
            Some(&new_key),
            PotAnalysisResult {
                key: old_key.clone(),
                analysis: Some(analysis(3, 4, 90.0)),
                error: None,
                physics_complete: true,
            },
        );

        assert!(!accepted);
        assert!(cache.current_analysis(Some(&new_key)).is_none());
        assert!(!cache.has_in_flight(&old_key));
    }

    #[test]
    fn pot_analysis_cache_rejects_stale_result_for_changed_pocket() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let old_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("old")
            .key;
        let new_key = build_pot_analysis_request(&balls, None, Some(3), Some(5))
            .expect("new")
            .key;

        cache.start_pending(old_key.clone());
        let accepted = cache.accept_result(
            Some(&new_key),
            PotAnalysisResult {
                key: old_key.clone(),
                analysis: Some(analysis(3, 4, 90.0)),
                error: None,
                physics_complete: true,
            },
        );

        assert!(!accepted);
        assert!(cache.current_analysis(Some(&new_key)).is_none());
        assert!(!cache.has_in_flight(&old_key));
    }

    #[test]
    fn pot_analysis_cache_stale_result_does_not_clear_new_in_flight_search() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Idle),
            ball(4, 0.7, 0.5, BallStatus::Selected),
        ];
        let old_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("old")
            .key;
        let new_key = build_pot_analysis_request(&balls, None, Some(4), Some(4))
            .expect("new")
            .key;

        cache.start_pending(new_key.clone());
        let accepted = cache.accept_result(
            Some(&new_key),
            PotAnalysisResult {
                key: old_key,
                analysis: Some(analysis(3, 4, 90.0)),
                error: None,
                physics_complete: true,
            },
        );

        assert!(!accepted);
        assert!(cache.has_in_flight(&new_key));
    }

    #[test]
    fn pot_analysis_cache_clears_obsolete_in_flight_search_when_coordinates_change() {
        let mut cache = PotAnalysisCache::default();
        let mut balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let old_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("old")
            .key;
        balls[0].position.x = 0.205;
        let new_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("new")
            .key;

        cache.start_pending(old_key.clone());
        cache.clear_if_obsolete(Some(&new_key));

        assert!(!cache.has_in_flight(&old_key));
        assert!(!cache.has_any_in_flight());
    }

    #[test]
    fn pot_analysis_cache_blocks_new_physics_search_while_any_search_is_running() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Idle),
            ball(4, 0.7, 0.5, BallStatus::Selected),
        ];
        let old_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("old")
            .key;
        let new_key = build_pot_analysis_request(&balls, None, Some(4), Some(4))
            .expect("new")
            .key;

        cache.start_pending(old_key);

        assert!(cache.has_any_in_flight());
        assert!(!cache.has_in_flight(&new_key));
    }

    #[test]
    fn pot_analysis_cache_keeps_in_flight_and_cached_results_for_unchanged_key() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("request")
            .key;

        cache.start_pending(key.clone());
        cache.clear_if_obsolete(Some(&key));
        assert!(cache.has_in_flight(&key));

        let accepted = cache.accept_result(
            Some(&key),
            PotAnalysisResult {
                key: key.clone(),
                analysis: Some(analysis(3, 4, 90.0)),
                error: None,
                physics_complete: true,
            },
        );
        cache.clear_if_obsolete(Some(&key));

        assert!(accepted);
        assert!(cache.current_analysis(Some(&key)).is_some());
        assert!(!cache.has_in_flight(&key));
    }

    #[test]
    fn pot_analysis_cache_drops_old_in_flight_key_after_selection_changes() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Idle),
            ball(4, 0.7, 0.5, BallStatus::Selected),
        ];
        let old_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("old")
            .key;
        let new_key = build_pot_analysis_request(&balls, None, Some(4), Some(4))
            .expect("new")
            .key;

        cache.start_pending(old_key.clone());
        cache.clear_if_obsolete(Some(&new_key));

        assert!(!cache.has_in_flight(&old_key));
    }

    #[test]
    fn pot_analysis_cache_defers_full_physics_until_positions_are_stable() {
        let mut cache = PotAnalysisCache::default();
        let mut balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let first_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("first")
            .key;
        balls[0].position.x = 0.201;
        let moving_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("moving")
            .key;

        assert!(!cache.observe_stable_key(&first_key));
        assert!(!cache.observe_stable_key(&moving_key));
        for _ in 1..(STABLE_POT_ANALYSIS_TICKS - 1) {
            assert!(!cache.observe_stable_key(&moving_key));
        }
        assert!(cache.observe_stable_key(&moving_key));
    }

    #[test]
    fn pot_analysis_cache_becomes_stable_on_configured_tick_boundary() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("request")
            .key;
        cache.start_pending(key.clone());
        assert!(cache.accept_result(
            Some(&key),
            PotAnalysisResult {
                key: key.clone(),
                analysis: Some(analysis(3, 4, 90.0)),
                error: None,
                physics_complete: true,
            },
        ));

        for _ in 1..STABLE_POT_ANALYSIS_TICKS {
            assert!(!cache.observe_stable_key(&key));
            assert!(!cache.has_stable_exact_analysis(&key));
        }

        assert!(cache.observe_stable_key(&key));
        assert!(cache.has_stable_exact_analysis(&key));
    }

    #[test]
    fn schedule_pot_analysis_starts_on_configured_stable_tick_boundary() {
        let source = RuntimeDataSource::Mock(MockDataSource::new());
        let mut balls = source.balls().to_vec();
        mark_selected(&mut balls, Some(3));
        let mut state = AppState {
            paused: false,
            source_kind: DataSourceKind::Mock,
            balls,
            cue_state: source.cue_state(),
            source,
            source_note: String::new(),
            selected_ball: Some(3),
            selected_pocket: Some(4),
            pot_analysis_cache: PotAnalysisCache::default(),
            auto_shoot_pending: false,
            palette: Palette::default(),
            last_tick: Instant::now(),
        };
        let request = state.pot_analysis_request().expect("request");

        for _ in 1..STABLE_POT_ANALYSIS_TICKS {
            let _ = schedule_pot_analysis_if_needed(&mut state);
            assert!(!state.pot_analysis_cache.has_in_flight(&request.key));
        }

        let _ = schedule_pot_analysis_if_needed(&mut state);

        assert!(state.pot_analysis_cache.has_in_flight(&request.key));
    }

    #[test]
    fn pot_analysis_cache_physics_result_marks_completion() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("request")
            .key;

        let accepted = cache.accept_result(
            Some(&key),
            PotAnalysisResult {
                key: key.clone(),
                analysis: Some(analysis(3, 4, 90.0)),
                error: None,
                physics_complete: true,
            },
        );

        assert!(accepted);
        assert!(cache.current_analysis(Some(&key)).is_some());
        assert!(cache.has_completed_physics(&key));
    }

    #[test]
    fn pot_analysis_cache_displays_same_selection_result_while_positions_are_unstable() {
        let mut cache = PotAnalysisCache::default();
        let mut balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let stable_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("stable")
            .key;
        seed_stable_analysis_cache(&mut cache, stable_key, analysis(3, 4, 90.0));

        balls[0].position.x = 0.205;
        let moving_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("moving")
            .key;

        assert!(cache.display_analysis(Some(&moving_key)).is_some());
        assert!(!cache.has_exact_analysis(&moving_key));
    }

    #[test]
    fn pot_analysis_cache_does_not_display_previous_analysis_after_target_or_pocket_changes() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
            ball(4, 0.7, 0.5, BallStatus::Idle),
        ];
        let old_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("old")
            .key;
        let new_target_key = build_pot_analysis_request(&balls, None, Some(4), Some(4))
            .expect("new target")
            .key;
        let new_pocket_key = build_pot_analysis_request(&balls, None, Some(3), Some(5))
            .expect("new pocket")
            .key;

        seed_stable_analysis_cache(&mut cache, old_key, analysis(3, 4, 90.0));

        assert!(cache.display_analysis(Some(&new_target_key)).is_none());
        assert!(cache.display_analysis(Some(&new_pocket_key)).is_none());
    }

    #[test]
    fn moving_same_selection_waits_for_stability_before_physics_search() {
        let mut cache = PotAnalysisCache::default();
        let mut balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];

        balls[0].position.x = 0.205;
        let moving_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("moving")
            .key;

        assert!(!cache.observe_stable_key(&moving_key));
        for _ in 1..(STABLE_POT_ANALYSIS_TICKS - 1) {
            assert!(!cache.observe_stable_key(&moving_key));
        }
        assert!(cache.observe_stable_key(&moving_key));
    }

    #[test]
    fn moving_same_selection_without_display_also_waits_for_stability_gate() {
        let mut cache = PotAnalysisCache::default();
        let mut balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];

        balls[0].position.x = 0.205;
        let moving_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("moving")
            .key;

        assert!(!cache.observe_stable_key(&moving_key));
        for _ in 1..(STABLE_POT_ANALYSIS_TICKS - 1) {
            assert!(!cache.observe_stable_key(&moving_key));
        }
        assert!(cache.observe_stable_key(&moving_key));
    }

    #[test]
    fn new_target_selection_reuses_stability_without_reusing_exact_analysis() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
            ball(4, 0.7, 0.5, BallStatus::Idle),
        ];
        let old_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("old")
            .key;
        let new_key = build_pot_analysis_request(&balls, None, Some(4), Some(4))
            .expect("new")
            .key;
        seed_stable_analysis_cache(&mut cache, old_key, analysis(3, 4, 90.0));
        cache.clear_if_obsolete(Some(&new_key));

        assert!(!cache.has_exact_analysis(&new_key));
        assert!(!cache.has_completed_physics(&new_key));
        assert!(cache.observe_stable_key(&new_key));
    }

    #[test]
    fn new_pocket_selection_reuses_stability_without_reusing_exact_analysis() {
        let mut cache = PotAnalysisCache::default();
        let balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let old_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("old")
            .key;
        let new_key = build_pot_analysis_request(&balls, None, Some(3), Some(5))
            .expect("new")
            .key;
        seed_stable_analysis_cache(&mut cache, old_key, analysis(3, 4, 90.0));
        cache.clear_if_obsolete(Some(&new_key));

        assert!(!cache.has_exact_analysis(&new_key));
        assert!(!cache.has_completed_physics(&new_key));
        assert!(
            cache.observe_stable_key(&new_key),
            "pocket changes should reuse an already-stable ball snapshot and start exact-key physics immediately"
        );
    }

    #[test]
    fn table_stability_is_tracked_before_a_pocket_is_selected() {
        let source = RuntimeDataSource::Mock(MockDataSource::new());
        let mut balls = source.balls().to_vec();
        mark_selected(&mut balls, Some(3));
        let mut state = AppState {
            paused: false,
            source_kind: DataSourceKind::Mock,
            balls,
            cue_state: source.cue_state(),
            source,
            source_note: String::new(),
            selected_ball: Some(3),
            selected_pocket: None,
            pot_analysis_cache: PotAnalysisCache::default(),
            auto_shoot_pending: false,
            palette: Palette::default(),
            last_tick: Instant::now(),
        };

        for _ in 0..STABLE_POT_ANALYSIS_TICKS {
            let _ = schedule_pot_analysis_if_needed(&mut state);
        }
        let _ = update(&mut state, Message::CanvasPressed(ClickTarget::Pocket(4)));
        let request = state.pot_analysis_request().expect("request after pocket");

        assert!(
            state.pot_analysis_cache.has_in_flight(&request.key),
            "an already-stable table should start exact-key physics as soon as the pocket is selected"
        );
    }

    #[test]
    fn pocket_selection_handler_reuses_stability_without_displaying_old_analysis() {
        let source = RuntimeDataSource::Mock(MockDataSource::new());
        let mut balls = source.balls().to_vec();
        mark_selected(&mut balls, Some(3));
        let mut state = AppState {
            paused: false,
            source_kind: DataSourceKind::Mock,
            balls,
            cue_state: source.cue_state(),
            source,
            source_note: String::new(),
            selected_ball: Some(3),
            selected_pocket: Some(4),
            pot_analysis_cache: PotAnalysisCache::default(),
            auto_shoot_pending: false,
            palette: Palette::default(),
            last_tick: Instant::now(),
        };
        let old_key = state.pot_analysis_request().expect("old request").key;
        seed_stable_analysis_cache(&mut state.pot_analysis_cache, old_key, analysis(3, 4, 90.0));

        let _ = update(&mut state, Message::CanvasPressed(ClickTarget::Pocket(5)));
        let new_key = state.pot_analysis_request().expect("new request").key;

        assert!(state.pot_analysis_cache.has_in_flight(&new_key));
        assert!(state.cached_pot_analysis().is_none());
        assert!(state.live_pot_analysis().is_none());
        assert!(!state.can_execute_pot_analysis());
    }

    #[test]
    fn target_selection_handler_reuses_stability_without_displaying_old_analysis() {
        let source = RuntimeDataSource::Mock(MockDataSource::new());
        let mut balls = source.balls().to_vec();
        mark_selected(&mut balls, Some(3));
        let mut state = AppState {
            paused: false,
            source_kind: DataSourceKind::Mock,
            balls,
            cue_state: source.cue_state(),
            source,
            source_note: String::new(),
            selected_ball: Some(3),
            selected_pocket: Some(4),
            pot_analysis_cache: PotAnalysisCache::default(),
            auto_shoot_pending: false,
            palette: Palette::default(),
            last_tick: Instant::now(),
        };
        let old_key = state.pot_analysis_request().expect("old request").key;
        seed_stable_analysis_cache(&mut state.pot_analysis_cache, old_key, analysis(3, 4, 90.0));

        let _ = update(&mut state, Message::SelectBall(4));
        let new_key = state.pot_analysis_request().expect("new request").key;

        assert!(state.pot_analysis_cache.has_in_flight(&new_key));
        assert!(state.cached_pot_analysis().is_none());
        assert!(state.live_pot_analysis().is_none());
        assert!(!state.can_execute_pot_analysis());
    }

    #[test]
    fn select_ball_handler_reuses_preobserved_ball_stability() {
        let source = RuntimeDataSource::Mock(MockDataSource::new());
        let mut balls = source.balls().to_vec();
        mark_selected(&mut balls, Some(0));
        let mut state = AppState {
            paused: false,
            source_kind: DataSourceKind::Mock,
            balls,
            cue_state: source.cue_state(),
            source,
            source_note: String::new(),
            selected_ball: Some(0),
            selected_pocket: Some(4),
            pot_analysis_cache: PotAnalysisCache::default(),
            auto_shoot_pending: false,
            palette: Palette::default(),
            last_tick: Instant::now(),
        };

        for _ in 0..STABLE_POT_ANALYSIS_TICKS {
            let _ = schedule_pot_analysis_if_needed(&mut state);
        }
        let _ = update(&mut state, Message::SelectBall(3));
        let request = state.pot_analysis_request().expect("request after target");

        assert!(
            state.pot_analysis_cache.has_in_flight(&request.key),
            "an already-stable table should start exact-key physics as soon as a target ball is selected"
        );
    }

    #[test]
    fn schedule_without_complete_request_clears_selection_cache_but_keeps_ball_stability() {
        let source = RuntimeDataSource::Mock(MockDataSource::new());
        let mut balls = source.balls().to_vec();
        mark_selected(&mut balls, Some(3));
        let mut state = AppState {
            paused: false,
            source_kind: DataSourceKind::Mock,
            balls,
            cue_state: source.cue_state(),
            source,
            source_note: String::new(),
            selected_ball: Some(3),
            selected_pocket: Some(4),
            pot_analysis_cache: PotAnalysisCache::default(),
            auto_shoot_pending: false,
            palette: Palette::default(),
            last_tick: Instant::now(),
        };
        let old_key = state.pot_analysis_request().expect("old request").key;
        seed_stable_analysis_cache(
            &mut state.pot_analysis_cache,
            old_key.clone(),
            analysis(3, 4, 90.0),
        );
        state.pot_analysis_cache.start_pending(old_key.clone());
        state.selected_pocket = None;

        let _ = schedule_pot_analysis_if_needed(&mut state);

        assert!(
            state
                .pot_analysis_cache
                .current_analysis(Some(&old_key))
                .is_none()
        );
        assert!(!state.pot_analysis_cache.has_in_flight(&old_key));

        for _ in 0..STABLE_POT_ANALYSIS_TICKS {
            let _ = schedule_pot_analysis_if_needed(&mut state);
        }
        let _ = update(&mut state, Message::CanvasPressed(ClickTarget::Pocket(4)));
        let request = state.pot_analysis_request().expect("request after pocket");

        assert!(
            state.pot_analysis_cache.has_in_flight(&request.key),
            "clearing selection-specific cache should not discard the preobserved stable ball snapshot"
        );
    }

    #[test]
    fn auto_shoot_button_requires_current_position_analysis() {
        let mut cache = PotAnalysisCache::default();
        let mut balls = vec![
            ball(0, 0.2, 0.5, BallStatus::Idle),
            ball(3, 0.6, 0.5, BallStatus::Selected),
        ];
        let key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("request")
            .key;
        seed_stable_analysis_cache(&mut cache, key.clone(), analysis(3, 4, 90.0));

        assert!(cache.has_stable_exact_analysis(&key));
        balls[0].position.x = 0.205;
        let moved_key = build_pot_analysis_request(&balls, None, Some(3), Some(4))
            .expect("moved request")
            .key;
        assert!(!cache.has_stable_exact_analysis(&moved_key));

        assert!(can_trigger_auto_shoot(
            true,
            true,
            true,
            DataSourceKind::GameMemory,
            false
        ));
        assert!(!can_trigger_auto_shoot(
            true,
            false,
            true,
            DataSourceKind::GameMemory,
            false
        ));
    }

    #[test]
    fn auto_shoot_button_requires_physics_verified_analysis() {
        assert!(can_trigger_auto_shoot(
            true,
            true,
            true,
            DataSourceKind::GameMemory,
            false
        ));
        assert!(!can_trigger_auto_shoot(
            true,
            true,
            false,
            DataSourceKind::GameMemory,
            false
        ));
    }

    #[test]
    fn live_pot_angle_uses_current_cue_direction_without_recomputing_cached_analysis() {
        let cached = analysis(3, 4, 90.0);
        let live = apply_live_cue_angle(&cached, Some(cue(0.0, 1.0)));
        let rotated = apply_live_cue_angle(&cached, Some(cue(1.0, 0.0)));

        assert_eq!(live.current_angle_deg, Some(0.0));
        assert_eq!(live.delta_angle_deg, Some(90.0));
        assert_eq!(rotated.current_angle_deg, Some(90.0));
        assert_eq!(rotated.delta_angle_deg, Some(0.0));
    }

    #[test]
    fn shot_plan_from_analysis_prefers_physics_stroke_scale() {
        let analysis = analysis(3, 4, 90.0);
        let shot_plan = shot_plan_from_analysis(&analysis);

        assert_eq!(shot_plan.direction_x, analysis.cue_strike_direction_world.x);
        assert_eq!(shot_plan.direction_z, analysis.cue_strike_direction_world.y);
        assert_eq!(shot_plan.delta_x, analysis.shot_delta_world.x);
        assert_eq!(shot_plan.delta_z, analysis.shot_delta_world.y);
        assert_eq!(shot_plan.stroke_scale, 10.0);
    }

    #[test]
    fn shot_plan_from_analysis_falls_back_to_recommended_stroke_scale() {
        let mut analysis = analysis(3, 4, 90.0);
        analysis.physics_stroke_scale = None;

        let shot_plan = shot_plan_from_analysis(&analysis);

        assert_eq!(shot_plan.stroke_scale, analysis.recommended_stroke_scale);
    }

    #[test]
    fn auto_shoot_button_is_disabled_while_background_shot_is_pending() {
        assert!(can_trigger_auto_shoot(
            true,
            true,
            true,
            DataSourceKind::GameMemory,
            false
        ));
        assert!(!can_trigger_auto_shoot(
            true,
            true,
            true,
            DataSourceKind::GameMemory,
            true
        ));
        assert!(!can_trigger_auto_shoot(
            true,
            true,
            true,
            DataSourceKind::Mock,
            false
        ));
        assert!(!can_trigger_auto_shoot(
            false,
            false,
            true,
            DataSourceKind::GameMemory,
            false
        ));
    }
}
