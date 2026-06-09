//! Live Poolians process-memory integration based on RE offsets.
//!
//! This module owns attach/reconnect, table snapshot reads, cue alignment, and
//! auto-shoot write-back. Public helpers expose recovered address math and
//! input encodings so tests can lock the reverse-engineered contract.

#![cfg_attr(test, allow(dead_code))]

#[cfg(not(coverage))]
use std::error::Error;
#[cfg(not(coverage))]
use std::ffi::OsString;
#[cfg(not(coverage))]
use std::fmt::{Display, Formatter};
#[cfg(not(coverage))]
use std::mem::{MaybeUninit, size_of};
#[cfg(not(coverage))]
use std::os::windows::ffi::OsStringExt;

#[cfg(not(coverage))]
use crate::model::{
    BallGroup, BallState, BallStyle, CueState, MatchPlayerState, PlayerInfo,
    derive_match_player_state,
};
use crate::model::{BallStatus, NormalizedPosition};
#[cfg(not(coverage))]
use crate::physics::launch_cap_from_mysim_speed_q19;
use crate::physics::{
    BallInput, PhysicsSimulator, TableGeometry, Vec2,
    launch_scale_from_stroke_scale_with_launch_cap,
};

#[cfg(all(windows, not(coverage)))]
use windows_sys::Win32::Foundation::{
    CloseHandle, ERROR_NO_MORE_FILES, GetLastError, HANDLE, INVALID_HANDLE_VALUE, WAIT_OBJECT_0,
};
#[cfg(all(windows, not(coverage)))]
use windows_sys::Win32::System::Diagnostics::Debug::{ReadProcessMemory, WriteProcessMemory};
#[cfg(all(windows, not(coverage)))]
use windows_sys::Win32::System::Diagnostics::ToolHelp::{
    CreateToolhelp32Snapshot, MODULEENTRY32W, Module32FirstW, Module32NextW, PROCESSENTRY32W,
    Process32FirstW, Process32NextW, TH32CS_SNAPMODULE, TH32CS_SNAPMODULE32, TH32CS_SNAPPROCESS,
};
#[cfg(all(windows, not(coverage)))]
use windows_sys::Win32::System::Memory::{
    MEM_COMMIT, MEM_RELEASE, MEM_RESERVE, PAGE_EXECUTE_READWRITE, VirtualAllocEx, VirtualFreeEx,
};
#[cfg(not(coverage))]
use windows_sys::Win32::System::Threading::{
    CreateRemoteThread, OpenProcess, PROCESS_QUERY_INFORMATION, PROCESS_VM_OPERATION,
    PROCESS_VM_READ, PROCESS_VM_WRITE, WaitForSingleObject,
};

#[cfg(not(coverage))]
const TARGET_PROCESS: &str = "Poolians.exe";
#[cfg(not(coverage))]
const TARGET_MODULE: &str = "game.dll";
#[doc(hidden)]
pub const DIRECT_SHOT_FUNCTION_RVA: u32 = 0x0001_19A0;
pub const AUTO_SHOT_UPDATE_CUE_FUNCTION_RVA: u32 = 0x0001_21F0;
pub const AUTO_SHOT_MAIN_THREAD_HOOK_SITE_RVA: u32 = 0x0004_04BD;
pub const AUTO_SHOT_MAIN_THREAD_ORIGINAL_STEP_RVA: u32 = 0x0003_FF90;
const TABLE_LEFT_X: f64 = -0.233_600_0;
const TABLE_RIGHT_X: f64 = 0.233_600_0;
const TABLE_HEAD_Z: f64 = 0.838_000_0;
const TABLE_FOOT_Z: f64 = -1.168_400_0;
const TABLE_HALF_WIDTH_UNITS: f64 = 0.568_000_8;
const TABLE_HALF_LENGTH_UNITS: f64 = 1.048_000_3;
const BALL_RADIUS_UNITS: f64 = 0.028_575_9;
const SIDE_POCKET_CENTER_Z_UNITS: f64 = 0.0;
const POCKET_CORNER_X_INSET_UNITS: f64 = BALL_RADIUS_UNITS * 0.625;
const AUTO_SHOT_FOREGROUND_ARM_DELAY: std::time::Duration = std::time::Duration::from_millis(50);
const AUTO_SHOT_WAIT_ATTEMPTS: usize = 300;
const AUTO_SHOT_WAIT_SLEEP_MS: u64 = 10;
pub const FOREGROUND_AUTO_SHOOT_ARM_OFFSET: u32 = 0x500;

#[cfg_attr(not(test), allow(dead_code))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AutoShootExecution {
    RemoteUpdateCue,
    ForegroundPendingShotInput,
    #[allow(dead_code)]
    MainThreadUpdateCueHook,
    RejectUnsafeMode,
}

#[cfg_attr(not(test), allow(dead_code))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AutoShootStrategy {
    pub execution: AutoShootExecution,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PendingShotInput {
    pub valid: u8,
    pub launch_x: f32,
    pub launch_y: f32,
    pub launch_z: f32,
    pub delta_x: f32,
    pub delta_y: f32,
    pub delta_z: f32,
    pub spin_x: f32,
    pub spin_y: f32,
    pub spin_z: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShotPlan {
    pub direction_x: f32,
    pub direction_z: f32,
    pub delta_x: f32,
    pub delta_z: f32,
    pub stroke_scale: f32,
}

#[doc(hidden)]
#[derive(Debug, Clone, PartialEq)]
pub struct TrajectoryBallSample {
    pub number: u8,
    pub position: NormalizedPosition,
    pub status: BallStatus,
}

#[doc(hidden)]
#[derive(Debug, Clone, PartialEq)]
pub struct TrajectoryFrameSample {
    pub elapsed_ms: u32,
    pub balls: Vec<TrajectoryBallSample>,
}

#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrajectoryComparisonSummary {
    pub compared_frames: usize,
    pub compared_points: usize,
    pub average_position_error: f64,
    pub max_position_error: f64,
    pub status_mismatches: usize,
    pub worst_ball_number: Option<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ForegroundPendingShotWrite {
    ActorBytes { offset: u32, bytes: [u8; 36] },
    ActorU8 { offset: u32, value: u8 },
    AppU8 { offset: u32, value: u8 },
    Sleep(std::time::Duration),
}

#[cfg(not(coverage))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ForegroundPendingShotWriteOutcome {
    DrainedAfterDelay,
    NeedsDrainWait,
}

#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DirectShotCallArgs {
    pub state_code: u32,
    pub target_ball_slot: i32,
}

#[derive(Debug, Clone, Copy)]
struct TableBounds {
    left_x: f64,
    right_x: f64,
    head_z: f64,
    foot_z: f64,
    side_pocket_z: f64,
}

const DYNAMIC_TABLE_BOUNDS: TableBounds = TableBounds {
    left_x: TABLE_LEFT_X,
    right_x: TABLE_RIGHT_X,
    head_z: TABLE_HEAD_Z,
    foot_z: TABLE_FOOT_Z,
    side_pocket_z: SIDE_POCKET_CENTER_Z_UNITS,
};

const COMPACT_TABLE_BOUNDS: TableBounds = TableBounds {
    left_x: -TABLE_HALF_WIDTH_UNITS,
    right_x: TABLE_HALF_WIDTH_UNITS,
    head_z: TABLE_HALF_LENGTH_UNITS,
    foot_z: -TABLE_HALF_LENGTH_UNITS,
    side_pocket_z: SIDE_POCKET_CENTER_Z_UNITS,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GameMemoryLayout {
    pub global_app_pointer_rva: u32,
    pub local_player_offset: u32,
    pub player_table_offset: u32,
    pub match_state_offset: u32,
    pub play_actor_offset: u32,
    pub ball_manager_offset: u32,
    pub ball_array_offset: u32,
    pub xor_mask_offset: u32,
    pub dynamic_ball_radius_offset: u32,
    pub dynamic_ball_position_offset: u32,
    pub compact_ball_radius_offset: u32,
    pub compact_ball_position_offset: u32,
    pub compact_ball_status_offset: u32,
    pub cue_origin_x_offset: u32,
    pub cue_origin_z_offset: u32,
    pub cue_camera_offset_x_offset: u32,
    pub cue_camera_offset_z_offset: u32,
    pub cue_helper_yaw_offset: u32,
    pub mysim_offset: u32,
    pub match_current_player_id_offset: u32,
    pub match_current_slot_offset: u32,
    pub match_slot_player_base_offset: u32,
    pub match_slot_player_stride: u32,
    pub gamebar_group_owner_slot_offset: u32,
    pub rule_current_slot_group_offset: u32,
}

impl Default for GameMemoryLayout {
    fn default() -> Self {
        Self {
            global_app_pointer_rva: 0x156B2C,
            local_player_offset: 0x290,
            player_table_offset: 0x298,
            match_state_offset: 0x30C,
            play_actor_offset: 0x4FC,
            ball_manager_offset: 0x370,
            ball_array_offset: 0x235C,
            xor_mask_offset: 0x236C,
            dynamic_ball_radius_offset: 0x44,
            dynamic_ball_position_offset: 0x60,
            compact_ball_radius_offset: 0x20,
            compact_ball_position_offset: 0x3C,
            compact_ball_status_offset: 0x5C,
            cue_origin_x_offset: 0x148,
            cue_origin_z_offset: 0x150,
            cue_camera_offset_x_offset: 0x160,
            cue_camera_offset_z_offset: 0x168,
            cue_helper_yaw_offset: 0x6C,
            mysim_offset: 0x2490,
            match_current_player_id_offset: 0x04,
            match_current_slot_offset: 0x08,
            match_slot_player_base_offset: 0x24,
            match_slot_player_stride: 0x10,
            gamebar_group_owner_slot_offset: 0x2EE0,
            rule_current_slot_group_offset: 0x36C,
        }
    }
}

#[derive(Debug)]
#[cfg(not(coverage))]
pub struct GameMemoryDataSource {
    process: ProcessMemory,
    layout: GameMemoryLayout,
    balls: Vec<BallState>,
    cue_state: Option<CueState>,
    player_state: Option<MatchPlayerState>,
    module_base: u32,
}

#[cfg(not(coverage))]
struct GameSnapshot {
    balls: Vec<BallState>,
    cue_state: Option<CueState>,
    player_state: Option<MatchPlayerState>,
}

#[cfg(coverage)]
#[derive(Debug)]
pub struct GameMemoryDataSource;

#[cfg(not(coverage))]
#[derive(Debug)]
pub struct GameMemoryWriteSession {
    process: ProcessMemory,
    layout: GameMemoryLayout,
    module_base: u32,
}

#[cfg(coverage)]
#[derive(Debug)]
pub struct GameMemoryWriteSession;

#[cfg(not(coverage))]
struct GameMemoryConnection {
    process: ProcessMemory,
    layout: GameMemoryLayout,
    module_base: u32,
}

#[cfg(not(coverage))]
struct GameMemoryWriteAccess<'a> {
    process: &'a ProcessMemory,
    layout: GameMemoryLayout,
    module_base: u32,
}

#[cfg(not(coverage))]
impl GameMemoryWriteSession {
    pub fn attach_default() -> Result<Self, GameMemoryError> {
        let connection = attach_game_memory_default()?;
        Ok(Self {
            process: connection.process,
            layout: connection.layout,
            module_base: connection.module_base,
        })
    }

    pub fn source_label(&self) -> String {
        format!(
            "{TARGET_PROCESS} / {TARGET_MODULE}@0x{:08X}",
            self.module_base
        )
    }

    pub fn align_to_angle(&self, target_angle_deg: f32) -> Result<(), GameMemoryError> {
        self.write_access().align_to_angle(target_angle_deg)
    }

    pub fn auto_shoot(&self, shot_plan: Option<ShotPlan>) -> Result<(), GameMemoryError> {
        self.write_access().auto_shoot(shot_plan)
    }

    fn write_access(&self) -> GameMemoryWriteAccess<'_> {
        GameMemoryWriteAccess {
            process: &self.process,
            layout: self.layout,
            module_base: self.module_base,
        }
    }
}

#[cfg(not(coverage))]
fn attach_game_memory_default() -> Result<GameMemoryConnection, GameMemoryError> {
    let process_id = find_process_id(TARGET_PROCESS)?;
    let process = ProcessMemory::open(process_id)?;
    let module_base = find_module_base(process_id, TARGET_MODULE)?;
    let layout = GameMemoryLayout::default();

    Ok(GameMemoryConnection {
        process,
        layout,
        module_base,
    })
}

#[cfg(not(coverage))]
impl GameMemoryDataSource {
    pub fn attach_default() -> Result<Self, GameMemoryError> {
        let connection = attach_game_memory_default()?;
        let snapshot = read_game_state(
            &connection.process,
            connection.module_base,
            connection.layout,
        )?;

        Ok(Self {
            process: connection.process,
            layout: connection.layout,
            balls: snapshot.balls,
            cue_state: snapshot.cue_state,
            player_state: snapshot.player_state,
            module_base: connection.module_base,
        })
    }

    pub fn source_label(&self) -> String {
        format!(
            "{TARGET_PROCESS} / {TARGET_MODULE}@0x{:08X}",
            self.module_base
        )
    }

    pub fn reconnect(&mut self) -> Result<(), GameMemoryError> {
        let updated = Self::attach_default()?;
        self.process = updated.process;
        self.layout = updated.layout;
        self.balls = updated.balls;
        self.cue_state = updated.cue_state;
        self.player_state = updated.player_state;
        self.module_base = updated.module_base;
        Ok(())
    }

    pub fn align_to_angle(&mut self, target_angle_deg: f32) -> Result<(), GameMemoryError> {
        let app_pointer_address = self.module_base + self.layout.global_app_pointer_rva;
        let app = self.process.read_u32(app_pointer_address)?;
        if !looks_like_user_pointer(app) {
            return Err(GameMemoryError::InvalidPointer {
                label: "g_pBilliardApp",
                address: app_pointer_address,
                value: app,
            });
        }

        let play_actor = self.process.read_u32(app + self.layout.play_actor_offset)?;
        if !looks_like_user_pointer(play_actor) {
            return Err(GameMemoryError::InvalidPointer {
                label: "m_pPlayActor",
                address: app + self.layout.play_actor_offset,
                value: play_actor,
            });
        }

        let look_at_x = self
            .process
            .read_f32(play_actor + self.layout.cue_origin_x_offset)?;
        let look_at_z = self
            .process
            .read_f32(play_actor + self.layout.cue_origin_z_offset)?;
        let stored_camera_x = self
            .process
            .read_f32(play_actor + self.layout.cue_camera_offset_x_offset)?;
        let stored_camera_z = self
            .process
            .read_f32(play_actor + self.layout.cue_camera_offset_z_offset)?;
        let (aligned_camera_x, aligned_camera_z) = compute_aligned_camera_field_values(
            look_at_x,
            look_at_z,
            stored_camera_x,
            stored_camera_z,
            target_angle_deg,
        );

        self.process.write_f32(
            play_actor + self.layout.cue_camera_offset_x_offset,
            aligned_camera_x,
        )?;
        self.process.write_f32(
            play_actor + self.layout.cue_camera_offset_z_offset,
            aligned_camera_z,
        )?;

        let _ = self.refresh();
        Ok(())
    }

    pub fn auto_shoot(&mut self, shot_plan: Option<ShotPlan>) -> Result<(), GameMemoryError> {
        let app_pointer_address = self.module_base + self.layout.global_app_pointer_rva;
        let app = self.process.read_u32(app_pointer_address)?;
        if !looks_like_user_pointer(app) {
            return Err(GameMemoryError::InvalidPointer {
                label: "g_pBilliardApp",
                address: app_pointer_address,
                value: app,
            });
        }

        let play_actor = self.process.read_u32(app + self.layout.play_actor_offset)?;
        if !looks_like_user_pointer(play_actor) {
            return Err(GameMemoryError::InvalidPointer {
                label: "m_pPlayActor",
                address: app + self.layout.play_actor_offset,
                value: play_actor,
            });
        }

        let ball_manager = self
            .process
            .read_u32(app + self.layout.ball_manager_offset)?;
        if !looks_like_user_pointer(ball_manager) {
            return Err(GameMemoryError::InvalidPointer {
                label: "m_pBallManager",
                address: app + 0x370,
                value: ball_manager,
            });
        }

        let runtime_mode = self.process.read_u8(ball_manager + 0x33F)?;
        let strategy = compute_auto_shoot_strategy(runtime_mode);
        match strategy.execution {
            AutoShootExecution::RemoteUpdateCue => {
                let call_address = self.module_base + AUTO_SHOT_UPDATE_CUE_FUNCTION_RVA;
                let stub = build_x86_usercall_stub(call_address, play_actor, 0);
                let remote_entry = self.process.allocate_remote(stub.len())?;
                self.process.write_bytes(remote_entry, &stub)?;
                let thread = self.process.create_remote_thread(remote_entry)?;
                self.process.wait_for_thread(thread, 2_000)?;
                self.process.close_remote_handle(thread)?;
                self.process.free_remote(remote_entry)?;
            }
            AutoShootExecution::MainThreadUpdateCueHook => {
                self.auto_shoot_via_main_thread_hook(play_actor, ball_manager)?;
            }
            AutoShootExecution::ForegroundPendingShotInput => {
                self.auto_shoot_via_pending_shot_input(app, play_actor, ball_manager, shot_plan)?;
            }
            AutoShootExecution::RejectUnsafeMode => {
                return Err(GameMemoryError::UnsafeAutoShootState { runtime_mode });
            }
        }

        let _ = self.refresh();
        Ok(())
    }

    fn auto_shoot_via_pending_shot_input(
        &self,
        app: u32,
        play_actor: u32,
        ball_manager: u32,
        shot_plan: Option<ShotPlan>,
    ) -> Result<(), GameMemoryError> {
        let input = if let Some(plan) = shot_plan {
            let launch_cap = self.read_launch_cap(app, ball_manager)?;
            build_pending_shot_input_from_plan_with_launch_cap(plan, launch_cap)
        } else {
            let look_at_x = self
                .process
                .read_f32(play_actor + self.layout.cue_origin_x_offset)?;
            let look_at_z = self
                .process
                .read_f32(play_actor + self.layout.cue_origin_z_offset)?;
            let camera_x = self
                .process
                .read_f32(play_actor + self.layout.cue_camera_offset_x_offset)?;
            let camera_z = self
                .process
                .read_f32(play_actor + self.layout.cue_camera_offset_z_offset)?;
            build_pending_shot_input(look_at_x, look_at_z, camera_x, camera_z)
        };

        match self.execute_foreground_pending_shot_write_plan(app, play_actor, input)? {
            ForegroundPendingShotWriteOutcome::DrainedAfterDelay => Ok(()),
            ForegroundPendingShotWriteOutcome::NeedsDrainWait => {
                self.wait_for_pending_shot_drain(play_actor)
            }
        }
    }

    fn read_launch_cap(&self, app: u32, ball_manager: u32) -> Result<f32, GameMemoryError> {
        let mode_flag = self.process.read_u8(ball_manager + 0x362).unwrap_or(0);
        let speed_offset = if mode_flag != 0 { 0x48 } else { 0x4C };
        let speed_q19 =
            self.process
                .read_u32(app + self.layout.mysim_offset + speed_offset)? as i32;

        Ok(launch_cap_from_mysim_speed_q19(speed_q19))
    }

    fn execute_foreground_pending_shot_write_plan(
        &self,
        app: u32,
        play_actor: u32,
        input: PendingShotInput,
    ) -> Result<ForegroundPendingShotWriteOutcome, GameMemoryError> {
        for write in build_foreground_pending_shot_write_plan(input) {
            match write {
                ForegroundPendingShotWrite::ActorBytes { offset, bytes } => {
                    self.process.write_bytes(play_actor + offset, &bytes)?;
                }
                ForegroundPendingShotWrite::ActorU8 { offset, value } => {
                    self.process.write_u8(play_actor + offset, value)?;
                }
                ForegroundPendingShotWrite::AppU8 { offset, value } => {
                    self.process.write_u8(app + offset, value)?;
                }
                ForegroundPendingShotWrite::Sleep(duration) => {
                    std::thread::sleep(duration);
                    if self.process.read_u8(play_actor + 0x0A8)? == 0 {
                        return Ok(ForegroundPendingShotWriteOutcome::DrainedAfterDelay);
                    }
                }
            }
        }

        Ok(ForegroundPendingShotWriteOutcome::NeedsDrainWait)
    }

    fn wait_for_pending_shot_drain(&self, play_actor: u32) -> Result<(), GameMemoryError> {
        for _ in 0..AUTO_SHOT_WAIT_ATTEMPTS {
            let pending_valid = self.process.read_u8(play_actor + 0x0A8)?;
            let shot_state = self.process.read_u32(play_actor + 0x108)?;
            if pending_valid == 0 || shot_state == 1 || shot_state == 3 {
                return Ok(());
            }

            std::thread::sleep(std::time::Duration::from_millis(AUTO_SHOT_WAIT_SLEEP_MS));
        }

        Err(GameMemoryError::PendingShotInputDidNotDrain)
    }

    fn auto_shoot_via_main_thread_hook(
        &self,
        play_actor: u32,
        ball_manager: u32,
    ) -> Result<(), GameMemoryError> {
        let trigger_address = self.process.allocate_remote(4 + 512)?;
        self.process.write_u32(trigger_address, 1)?;

        let hook_address = trigger_address + 4;
        let hook_site = self.module_base + AUTO_SHOT_MAIN_THREAD_HOOK_SITE_RVA;
        let return_address = hook_site + 5;
        let original_step_address = self.module_base + AUTO_SHOT_MAIN_THREAD_ORIGINAL_STEP_RVA;
        let app_pointer_address = self.module_base + self.layout.global_app_pointer_rva;
        let original_bytes = self.process.read_vec(hook_site, 5)?;

        let hook_code = build_x86_main_thread_autoshot_hook(
            hook_address,
            trigger_address,
            self.module_base + AUTO_SHOT_UPDATE_CUE_FUNCTION_RVA,
            original_step_address,
            return_address,
            app_pointer_address,
        );
        self.process.write_bytes(hook_address, &hook_code)?;

        let patch = build_x86_relative_jump_patch(hook_site, hook_address);
        self.process.write_bytes(hook_site, &patch)?;

        let wait_result =
            self.wait_for_main_thread_autoshot(play_actor, ball_manager, trigger_address);
        let restore_result = self.process.write_bytes(hook_site, &original_bytes);
        let free_result = self.process.free_remote(trigger_address);

        wait_result?;
        restore_result?;
        free_result?;
        Ok(())
    }

    fn wait_for_main_thread_autoshot(
        &self,
        play_actor: u32,
        ball_manager: u32,
        trigger_address: u32,
    ) -> Result<(), GameMemoryError> {
        for _ in 0..AUTO_SHOT_WAIT_ATTEMPTS {
            let trigger = self.process.read_u32(trigger_address)?;
            let shot_state = self.process.read_u32(play_actor + 0x108)?;
            let state_33d = self.process.read_u8(ball_manager + 0x33D)?;
            let state_35d = self.process.read_u8(ball_manager + 0x35D)?;

            if trigger == 0 && shot_state == 1 && state_33d == 10 && state_35d == 9 {
                return Ok(());
            }

            std::thread::sleep(std::time::Duration::from_millis(AUTO_SHOT_WAIT_SLEEP_MS));
        }

        Err(GameMemoryError::MainThreadAutoShootDidNotTrigger)
    }

    fn refresh(&mut self) -> Result<Vec<BallState>, GameMemoryError> {
        let snapshot = read_game_state(&self.process, self.module_base, self.layout)?;
        self.balls = snapshot.balls.clone();
        self.cue_state = snapshot.cue_state;
        self.player_state = snapshot.player_state;
        Ok(snapshot.balls)
    }
}

#[cfg(not(coverage))]
impl GameMemoryWriteAccess<'_> {
    fn align_to_angle(&self, target_angle_deg: f32) -> Result<(), GameMemoryError> {
        let app_pointer_address = self.module_base + self.layout.global_app_pointer_rva;
        let app = self.process.read_u32(app_pointer_address)?;
        if !looks_like_user_pointer(app) {
            return Err(GameMemoryError::InvalidPointer {
                label: "g_pBilliardApp",
                address: app_pointer_address,
                value: app,
            });
        }

        let play_actor = self.process.read_u32(app + self.layout.play_actor_offset)?;
        if !looks_like_user_pointer(play_actor) {
            return Err(GameMemoryError::InvalidPointer {
                label: "m_pPlayActor",
                address: app + self.layout.play_actor_offset,
                value: play_actor,
            });
        }

        let look_at_x = self
            .process
            .read_f32(play_actor + self.layout.cue_origin_x_offset)?;
        let look_at_z = self
            .process
            .read_f32(play_actor + self.layout.cue_origin_z_offset)?;
        let stored_camera_x = self
            .process
            .read_f32(play_actor + self.layout.cue_camera_offset_x_offset)?;
        let stored_camera_z = self
            .process
            .read_f32(play_actor + self.layout.cue_camera_offset_z_offset)?;
        let (aligned_camera_x, aligned_camera_z) = compute_aligned_camera_field_values(
            look_at_x,
            look_at_z,
            stored_camera_x,
            stored_camera_z,
            target_angle_deg,
        );

        self.process.write_f32(
            play_actor + self.layout.cue_camera_offset_x_offset,
            aligned_camera_x,
        )?;
        self.process.write_f32(
            play_actor + self.layout.cue_camera_offset_z_offset,
            aligned_camera_z,
        )?;

        Ok(())
    }

    fn auto_shoot(&self, shot_plan: Option<ShotPlan>) -> Result<(), GameMemoryError> {
        let app_pointer_address = self.module_base + self.layout.global_app_pointer_rva;
        let app = self.process.read_u32(app_pointer_address)?;
        if !looks_like_user_pointer(app) {
            return Err(GameMemoryError::InvalidPointer {
                label: "g_pBilliardApp",
                address: app_pointer_address,
                value: app,
            });
        }

        let play_actor = self.process.read_u32(app + self.layout.play_actor_offset)?;
        if !looks_like_user_pointer(play_actor) {
            return Err(GameMemoryError::InvalidPointer {
                label: "m_pPlayActor",
                address: app + self.layout.play_actor_offset,
                value: play_actor,
            });
        }

        let ball_manager = self
            .process
            .read_u32(app + self.layout.ball_manager_offset)?;
        if !looks_like_user_pointer(ball_manager) {
            return Err(GameMemoryError::InvalidPointer {
                label: "m_pBallManager",
                address: app + 0x370,
                value: ball_manager,
            });
        }

        let runtime_mode = self.process.read_u8(ball_manager + 0x33F)?;
        let strategy = compute_auto_shoot_strategy(runtime_mode);
        match strategy.execution {
            AutoShootExecution::RemoteUpdateCue => {
                let call_address = self.module_base + AUTO_SHOT_UPDATE_CUE_FUNCTION_RVA;
                let stub = build_x86_usercall_stub(call_address, play_actor, 0);
                let remote_entry = self.process.allocate_remote(stub.len())?;
                self.process.write_bytes(remote_entry, &stub)?;
                let thread = self.process.create_remote_thread(remote_entry)?;
                self.process.wait_for_thread(thread, 2_000)?;
                self.process.close_remote_handle(thread)?;
                self.process.free_remote(remote_entry)?;
            }
            AutoShootExecution::MainThreadUpdateCueHook => {
                self.auto_shoot_via_main_thread_hook(play_actor, ball_manager)?;
            }
            AutoShootExecution::ForegroundPendingShotInput => {
                self.auto_shoot_via_pending_shot_input(app, play_actor, ball_manager, shot_plan)?;
            }
            AutoShootExecution::RejectUnsafeMode => {
                return Err(GameMemoryError::UnsafeAutoShootState { runtime_mode });
            }
        }

        Ok(())
    }

    fn auto_shoot_via_pending_shot_input(
        &self,
        app: u32,
        play_actor: u32,
        ball_manager: u32,
        shot_plan: Option<ShotPlan>,
    ) -> Result<(), GameMemoryError> {
        let input = if let Some(plan) = shot_plan {
            let launch_cap = self.read_launch_cap(app, ball_manager)?;
            build_pending_shot_input_from_plan_with_launch_cap(plan, launch_cap)
        } else {
            let look_at_x = self
                .process
                .read_f32(play_actor + self.layout.cue_origin_x_offset)?;
            let look_at_z = self
                .process
                .read_f32(play_actor + self.layout.cue_origin_z_offset)?;
            let camera_x = self
                .process
                .read_f32(play_actor + self.layout.cue_camera_offset_x_offset)?;
            let camera_z = self
                .process
                .read_f32(play_actor + self.layout.cue_camera_offset_z_offset)?;
            build_pending_shot_input(look_at_x, look_at_z, camera_x, camera_z)
        };

        match self.execute_foreground_pending_shot_write_plan(app, play_actor, input)? {
            ForegroundPendingShotWriteOutcome::DrainedAfterDelay => Ok(()),
            ForegroundPendingShotWriteOutcome::NeedsDrainWait => {
                self.wait_for_pending_shot_drain(play_actor)
            }
        }
    }

    fn read_launch_cap(&self, app: u32, ball_manager: u32) -> Result<f32, GameMemoryError> {
        let mode_flag = self.process.read_u8(ball_manager + 0x362).unwrap_or(0);
        let speed_offset = if mode_flag != 0 { 0x48 } else { 0x4C };
        let speed_q19 =
            self.process
                .read_u32(app + self.layout.mysim_offset + speed_offset)? as i32;

        Ok(launch_cap_from_mysim_speed_q19(speed_q19))
    }

    fn execute_foreground_pending_shot_write_plan(
        &self,
        app: u32,
        play_actor: u32,
        input: PendingShotInput,
    ) -> Result<ForegroundPendingShotWriteOutcome, GameMemoryError> {
        for write in build_foreground_pending_shot_write_plan(input) {
            match write {
                ForegroundPendingShotWrite::ActorBytes { offset, bytes } => {
                    self.process.write_bytes(play_actor + offset, &bytes)?;
                }
                ForegroundPendingShotWrite::ActorU8 { offset, value } => {
                    self.process.write_u8(play_actor + offset, value)?;
                }
                ForegroundPendingShotWrite::AppU8 { offset, value } => {
                    self.process.write_u8(app + offset, value)?;
                }
                ForegroundPendingShotWrite::Sleep(duration) => {
                    std::thread::sleep(duration);
                    if self.process.read_u8(play_actor + 0x0A8)? == 0 {
                        return Ok(ForegroundPendingShotWriteOutcome::DrainedAfterDelay);
                    }
                }
            }
        }

        Ok(ForegroundPendingShotWriteOutcome::NeedsDrainWait)
    }

    fn wait_for_pending_shot_drain(&self, play_actor: u32) -> Result<(), GameMemoryError> {
        for _ in 0..AUTO_SHOT_WAIT_ATTEMPTS {
            let pending_valid = self.process.read_u8(play_actor + 0x0A8)?;
            let shot_state = self.process.read_u32(play_actor + 0x108)?;
            if pending_valid == 0 || shot_state == 1 || shot_state == 3 {
                return Ok(());
            }

            std::thread::sleep(std::time::Duration::from_millis(AUTO_SHOT_WAIT_SLEEP_MS));
        }

        Err(GameMemoryError::PendingShotInputDidNotDrain)
    }

    fn auto_shoot_via_main_thread_hook(
        &self,
        play_actor: u32,
        ball_manager: u32,
    ) -> Result<(), GameMemoryError> {
        let trigger_address = self.process.allocate_remote(4 + 512)?;
        self.process.write_u32(trigger_address, 1)?;

        let hook_address = trigger_address + 4;
        let hook_site = self.module_base + AUTO_SHOT_MAIN_THREAD_HOOK_SITE_RVA;
        let return_address = hook_site + 5;
        let original_step_address = self.module_base + AUTO_SHOT_MAIN_THREAD_ORIGINAL_STEP_RVA;
        let app_pointer_address = self.module_base + self.layout.global_app_pointer_rva;
        let original_bytes = self.process.read_vec(hook_site, 5)?;

        let hook_code = build_x86_main_thread_autoshot_hook(
            hook_address,
            trigger_address,
            self.module_base + AUTO_SHOT_UPDATE_CUE_FUNCTION_RVA,
            original_step_address,
            return_address,
            app_pointer_address,
        );
        self.process.write_bytes(hook_address, &hook_code)?;

        let patch = build_x86_relative_jump_patch(hook_site, hook_address);
        self.process.write_bytes(hook_site, &patch)?;

        let wait_result =
            self.wait_for_main_thread_autoshot(play_actor, ball_manager, trigger_address);
        let restore_result = self.process.write_bytes(hook_site, &original_bytes);
        let free_result = self.process.free_remote(trigger_address);

        wait_result?;
        restore_result?;
        free_result?;
        Ok(())
    }

    fn wait_for_main_thread_autoshot(
        &self,
        play_actor: u32,
        ball_manager: u32,
        trigger_address: u32,
    ) -> Result<(), GameMemoryError> {
        for _ in 0..AUTO_SHOT_WAIT_ATTEMPTS {
            let trigger = self.process.read_u32(trigger_address)?;
            let shot_state = self.process.read_u32(play_actor + 0x108)?;
            let state_33d = self.process.read_u8(ball_manager + 0x33D)?;
            let state_35d = self.process.read_u8(ball_manager + 0x35D)?;

            if trigger == 0 && shot_state == 1 && state_33d == 10 && state_35d == 9 {
                return Ok(());
            }

            std::thread::sleep(std::time::Duration::from_millis(AUTO_SHOT_WAIT_SLEEP_MS));
        }

        Err(GameMemoryError::MainThreadAutoShootDidNotTrigger)
    }
}

#[cfg(not(coverage))]
impl super::DataSource for GameMemoryDataSource {
    fn balls(&self) -> &[BallState] {
        &self.balls
    }

    fn tick(&mut self, _dt_seconds: f32) -> Option<Vec<BallState>> {
        self.refresh().ok()
    }

    fn reset(&mut self) {
        let _ = self.refresh();
    }

    fn cue_state(&self) -> Option<CueState> {
        self.cue_state
    }

    fn player_state(&self) -> Option<&MatchPlayerState> {
        self.player_state.as_ref()
    }

    fn auto_shoot(&mut self, shot_plan: Option<ShotPlan>) -> Result<(), String> {
        Self::auto_shoot(self, shot_plan).map_err(|error| error.to_string())
    }
}

pub fn decrypt_ball_pointer(ball_id: u32, xor_mask: u32, encoded_entry: u32) -> u32 {
    ball_id ^ xor_mask ^ encoded_entry
}

pub fn compute_aligned_camera_offsets(
    look_at_x: f32,
    look_at_z: f32,
    camera_x: f32,
    camera_z: f32,
    target_angle_deg: f32,
) -> (f32, f32) {
    let current_direction_x = look_at_x - camera_x;
    let current_direction_z = look_at_z - camera_z;
    let radius = (current_direction_x * current_direction_x
        + current_direction_z * current_direction_z)
        .sqrt();
    if radius <= 0.000_1 {
        return (camera_x, camera_z);
    }

    let radians = target_angle_deg.to_radians();
    let direction_x = radians.sin();
    let direction_z = radians.cos();

    (
        look_at_x - direction_x * radius,
        look_at_z - direction_z * radius,
    )
}

pub fn compute_aligned_camera_field_values(
    look_at_x: f32,
    look_at_z: f32,
    stored_camera_x: f32,
    stored_camera_z: f32,
    target_angle_deg: f32,
) -> (f32, f32) {
    compute_aligned_camera_offsets(
        look_at_x,
        look_at_z,
        stored_camera_x,
        stored_camera_z,
        target_angle_deg,
    )
}

pub fn build_pending_shot_input(
    look_at_x: f32,
    look_at_z: f32,
    camera_x: f32,
    camera_z: f32,
) -> PendingShotInput {
    let direction_x = look_at_x - camera_x;
    let direction_z = look_at_z - camera_z;
    let length = (direction_x * direction_x + direction_z * direction_z).sqrt();
    let (unit_x, unit_z) = if length > 0.000_1 {
        (direction_x / length, direction_z / length)
    } else {
        (0.0, -1.0)
    };
    let radius = BALL_RADIUS_UNITS as f32;

    PendingShotInput {
        valid: 1,
        launch_x: unit_x,
        launch_y: 0.0,
        launch_z: unit_z,
        delta_x: -unit_x * radius,
        delta_y: 0.0,
        delta_z: -unit_z * radius,
        spin_x: 0.0,
        spin_y: 0.0,
        spin_z: 0.0,
    }
}

#[doc(hidden)]
pub fn build_pending_shot_input_from_plan(plan: ShotPlan) -> PendingShotInput {
    const DEFAULT_GAME_POWER_RADIUS_UNITS: f32 = 99.6;

    build_pending_shot_input_from_plan_with_power_radius(plan, DEFAULT_GAME_POWER_RADIUS_UNITS)
}

#[doc(hidden)]
pub fn build_pending_shot_input_from_plan_with_power_radius(
    plan: ShotPlan,
    power_radius: f32,
) -> PendingShotInput {
    build_pending_shot_input_from_plan_with_launch_cap(
        plan,
        crate::physics::launch_cap_from_runtime_cue_power_radius(power_radius),
    )
}

pub fn build_pending_shot_input_from_plan_with_launch_cap(
    plan: ShotPlan,
    launch_cap: f32,
) -> PendingShotInput {
    let length = (plan.direction_x * plan.direction_x + plan.direction_z * plan.direction_z).sqrt();
    let (unit_x, unit_z) = if length > 0.000_1 {
        (plan.direction_x / length, plan.direction_z / length)
    } else {
        (0.0, -1.0)
    };
    let launch_scale =
        launch_scale_from_stroke_scale_with_launch_cap(plan.stroke_scale, launch_cap);
    let radius = BALL_RADIUS_UNITS as f32;

    PendingShotInput {
        valid: 1,
        launch_x: unit_x * launch_scale,
        launch_y: 0.0,
        launch_z: unit_z * launch_scale,
        delta_x: -unit_x * radius,
        delta_y: 0.0,
        delta_z: -unit_z * radius,
        spin_x: 0.0,
        spin_y: 0.0,
        spin_z: 0.0,
    }
}

pub fn build_foreground_pending_shot_write_plan(
    input: PendingShotInput,
) -> [ForegroundPendingShotWrite; 4] {
    let mut shot_block = [0_u8; 36];
    for (index, value) in [
        input.launch_x,
        input.launch_y,
        input.launch_z,
        input.delta_x,
        input.delta_y,
        input.delta_z,
        input.spin_x,
        input.spin_y,
        input.spin_z,
    ]
    .into_iter()
    .enumerate()
    {
        shot_block[index * 4..index * 4 + 4].copy_from_slice(&value.to_le_bytes());
    }

    [
        ForegroundPendingShotWrite::ActorBytes {
            offset: 0x0AC,
            bytes: shot_block,
        },
        ForegroundPendingShotWrite::ActorU8 {
            offset: 0x0A8,
            value: input.valid,
        },
        ForegroundPendingShotWrite::Sleep(AUTO_SHOT_FOREGROUND_ARM_DELAY),
        ForegroundPendingShotWrite::AppU8 {
            offset: FOREGROUND_AUTO_SHOOT_ARM_OFFSET,
            value: 1,
        },
    ]
}

#[doc(hidden)]
pub fn compare_normalized_trajectory_samples(
    actual: &[TrajectoryFrameSample],
    predicted: &[TrajectoryFrameSample],
) -> TrajectoryComparisonSummary {
    let compared_frames = actual.len().min(predicted.len());
    let mut compared_points = 0usize;
    let mut total_error = 0.0_f64;
    let mut max_error = 0.0_f64;
    let mut status_mismatches = 0usize;
    let mut worst_ball_number = None;

    for frame_index in 0..compared_frames {
        let actual_frame = &actual[frame_index];
        let predicted_frame = &predicted[frame_index];

        for actual_ball in &actual_frame.balls {
            let Some(predicted_ball) = predicted_frame
                .balls
                .iter()
                .find(|predicted_ball| predicted_ball.number == actual_ball.number)
            else {
                continue;
            };

            if actual_ball.status != predicted_ball.status {
                status_mismatches += 1;
            }
            if matches!(actual_ball.status, BallStatus::Pocketed)
                || matches!(predicted_ball.status, BallStatus::Pocketed)
            {
                continue;
            }

            let actual_position = actual_ball.position;
            let predicted_position = predicted_ball.position;
            let dx = actual_position.x - predicted_position.x;
            let dy = actual_position.y - predicted_position.y;
            let error = (dx * dx + dy * dy).sqrt();

            compared_points += 1;
            total_error += error;
            if error > max_error {
                max_error = error;
                worst_ball_number = Some(actual_ball.number);
            }
        }
    }

    let average_position_error = if compared_points == 0 {
        0.0
    } else {
        total_error / compared_points as f64
    };

    TrajectoryComparisonSummary {
        compared_frames,
        compared_points,
        average_position_error,
        max_position_error: max_error,
        status_mismatches,
        worst_ball_number,
    }
}

#[doc(hidden)]
pub fn build_physics_prediction_from_trajectory_samples(
    actual: &[TrajectoryFrameSample],
) -> Vec<TrajectoryFrameSample> {
    let Some(first_frame) = actual.first() else {
        return Vec::new();
    };

    let initial_balls = first_frame
        .balls
        .iter()
        .map(|ball| {
            let velocity = estimate_ball_velocity_from_samples(actual, ball.number);
            BallInput::moving(
                ball.number,
                normalized_to_physics_world(ball.position),
                velocity,
            )
        })
        .collect::<Vec<_>>();

    let mut simulator = PhysicsSimulator::new(TableGeometry::standard());
    simulator.set_balls(initial_balls);

    let mut predicted = Vec::with_capacity(actual.len());
    predicted.push(simulator_snapshot(0, &simulator));

    for window in actual.windows(2) {
        let delta_ms = window[1].elapsed_ms.saturating_sub(window[0].elapsed_ms);
        let step_count = ((delta_ms as f32 / 1000.0)
            / (crate::physics::MY_SIM_STEP_DT_Q19 as f32 / crate::physics::Q19_SCALE as f32))
            .round()
            .max(1.0) as usize;
        simulator.run_steps(step_count);
        predicted.push(simulator_snapshot(window[1].elapsed_ms, &simulator));
    }

    predicted
}

fn estimate_ball_velocity_from_samples(actual: &[TrajectoryFrameSample], ball_number: u8) -> Vec2 {
    let Some([first, second]) = actual.get(0..2) else {
        return Vec2::new(0.0, 0.0);
    };
    let Some(first_ball) = first.balls.iter().find(|ball| ball.number == ball_number) else {
        return Vec2::new(0.0, 0.0);
    };
    let Some(second_ball) = second.balls.iter().find(|ball| ball.number == ball_number) else {
        return Vec2::new(0.0, 0.0);
    };

    let dt_ms = second.elapsed_ms.saturating_sub(first.elapsed_ms).max(1) as f32;
    let dt = dt_ms / 1000.0;
    let first_world = normalized_to_physics_world(first_ball.position);
    let second_world = normalized_to_physics_world(second_ball.position);

    Vec2::new(
        (second_world.x - first_world.x) / dt,
        (second_world.y - first_world.y) / dt,
    )
}

fn simulator_snapshot(elapsed_ms: u32, simulator: &PhysicsSimulator) -> TrajectoryFrameSample {
    let mut balls = Vec::new();

    for number in 0..16_u8 {
        let Some(ball) = simulator.ball(number) else {
            continue;
        };
        balls.push(TrajectoryBallSample {
            number,
            position: physics_world_to_normalized(ball.position),
            status: if matches!(ball.status, crate::physics::BallStatus::Pocketed) {
                BallStatus::Pocketed
            } else {
                BallStatus::Idle
            },
        });
    }

    TrajectoryFrameSample { elapsed_ms, balls }
}

fn normalized_to_physics_world(position: NormalizedPosition) -> Vec2 {
    Vec2::new(
        (-TABLE_HALF_WIDTH_UNITS + position.x * (TABLE_HALF_WIDTH_UNITS * 2.0)) as f32,
        (TABLE_HALF_LENGTH_UNITS - position.y * (TABLE_HALF_LENGTH_UNITS * 2.0)) as f32,
    )
}

fn physics_world_to_normalized(position: Vec2) -> NormalizedPosition {
    NormalizedPosition::new(
        normalize_axis(
            position.x as f64,
            -TABLE_HALF_WIDTH_UNITS,
            TABLE_HALF_WIDTH_UNITS,
        ),
        normalize_axis(
            position.y as f64,
            TABLE_HALF_LENGTH_UNITS,
            -TABLE_HALF_LENGTH_UNITS,
        ),
    )
}

#[doc(hidden)]
pub fn resolve_direct_shot_call_args(
    runtime_mode: u8,
    has_override: bool,
    override_slot: i32,
) -> Option<DirectShotCallArgs> {
    if has_override && override_slot >= 0 {
        return Some(DirectShotCallArgs {
            state_code: 1,
            target_ball_slot: override_slot,
        });
    }

    match runtime_mode {
        0 | 1 => Some(DirectShotCallArgs {
            state_code: runtime_mode as u32,
            target_ball_slot: 0,
        }),
        _ => None,
    }
}

#[doc(hidden)]
pub fn build_x86_thiscall_stub(
    function_address: u32,
    this_ptr: u32,
    stack_args: &[u32],
) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(stack_args.len() * 5 + 13);

    for argument in stack_args.iter().rev() {
        bytes.push(0x68);
        bytes.extend_from_slice(&argument.to_le_bytes());
    }

    bytes.push(0xB9);
    bytes.extend_from_slice(&this_ptr.to_le_bytes());
    bytes.push(0xB8);
    bytes.extend_from_slice(&function_address.to_le_bytes());
    bytes.extend_from_slice(&[0xFF, 0xD0, 0xC2, 0x04, 0x00]);

    bytes
}

pub fn build_x86_usercall_stub(function_address: u32, this_ptr: u32, ebx_arg: u32) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(20);

    bytes.push(0xBB);
    bytes.extend_from_slice(&ebx_arg.to_le_bytes());
    bytes.push(0xB9);
    bytes.extend_from_slice(&this_ptr.to_le_bytes());
    bytes.push(0xB8);
    bytes.extend_from_slice(&function_address.to_le_bytes());
    bytes.extend_from_slice(&[0xFF, 0xD0, 0xC2, 0x04, 0x00]);

    bytes
}

pub fn build_x86_relative_jump_patch(source_address: u32, target_address: u32) -> Vec<u8> {
    let relative = (target_address as i64) - (source_address as i64 + 5);
    let relative = i32::try_from(relative).expect("jump target out of 32-bit range");

    let mut bytes = Vec::with_capacity(5);
    bytes.push(0xE9);
    bytes.extend_from_slice(&relative.to_le_bytes());
    bytes
}

pub fn build_x86_main_thread_autoshot_hook(
    hook_address: u32,
    trigger_address: u32,
    update_cue_address: u32,
    original_step_address: u32,
    return_address: u32,
    app_pointer_address: u32,
) -> Vec<u8> {
    let mut bytes = Vec::new();

    bytes.push(0x60); // pushad
    bytes.extend_from_slice(&[0x83, 0x3D]); // cmp dword ptr [imm32], imm8
    bytes.extend_from_slice(&trigger_address.to_le_bytes());
    bytes.extend_from_slice(&[0x01]);
    let cmp_trigger_offset = bytes.len();
    bytes.extend_from_slice(&[0x75, 0x00]); // jne skip
    bytes.extend_from_slice(&[0xC7, 0x05]);
    bytes.extend_from_slice(&trigger_address.to_le_bytes());
    bytes.extend_from_slice(&2_u32.to_le_bytes());
    bytes.extend_from_slice(&[0xA1]); // mov eax, [imm32]
    bytes.extend_from_slice(&app_pointer_address.to_le_bytes());
    bytes.extend_from_slice(&[0x85, 0xC0]); // test eax,eax
    let zero_app_offset = bytes.len();
    bytes.extend_from_slice(&[0x74, 0x00]); // jz fail
    bytes.extend_from_slice(&[0x8B, 0x88]);
    bytes.extend_from_slice(&0x4FC_u32.to_le_bytes()); // mov ecx,[eax+4FC]
    bytes.extend_from_slice(&[0x8B, 0x90]);
    bytes.extend_from_slice(&0x370_u32.to_le_bytes()); // mov edx,[eax+370]
    bytes.extend_from_slice(&[0x85, 0xC9]); // test ecx,ecx
    let zero_ecx_offset = bytes.len();
    bytes.extend_from_slice(&[0x74, 0x00]); // jz fail
    bytes.extend_from_slice(&[0x85, 0xD2]); // test edx,edx
    let zero_edx_offset = bytes.len();
    bytes.extend_from_slice(&[0x74, 0x00]); // jz fail
    bytes.extend_from_slice(&[0xC6, 0x82]);
    bytes.extend_from_slice(&0x33D_u32.to_le_bytes());
    bytes.push(0x0A); // mov byte ptr [edx+33D], 0A
    bytes.extend_from_slice(&[0xC6, 0x81]);
    bytes.extend_from_slice(&0x280_u32.to_le_bytes());
    bytes.push(0x01); // mov byte ptr [ecx+280], 1
    bytes.extend_from_slice(&[0x31, 0xDB]); // xor ebx,ebx
    bytes.extend_from_slice(&[0xB8]);
    bytes.extend_from_slice(&update_cue_address.to_le_bytes()); // mov eax, updateCue
    bytes.extend_from_slice(&[0xFF, 0xD0]); // call eax
    bytes.extend_from_slice(&[0xC7, 0x05]);
    bytes.extend_from_slice(&trigger_address.to_le_bytes());
    bytes.extend_from_slice(&0_u32.to_le_bytes());
    let jump_after_success_offset = bytes.len();
    bytes.extend_from_slice(&[0xEB, 0x00]); // jmp skip
    let fail_label_offset = bytes.len();
    bytes.extend_from_slice(&[0xC7, 0x05]); // fail:
    bytes.extend_from_slice(&trigger_address.to_le_bytes());
    bytes.extend_from_slice(&u32::MAX.to_le_bytes());
    let skip_label_offset = bytes.len();
    bytes.push(0x61); // popad
    bytes.extend_from_slice(&[0x8B, 0xCE]); // mov ecx,esi
    bytes.extend_from_slice(&[0xB8]);
    bytes.extend_from_slice(&original_step_address.to_le_bytes()); // mov eax, original step
    bytes.extend_from_slice(&[0xFF, 0xD0]); // call eax

    bytes[cmp_trigger_offset + 1] = short_jump_delta(cmp_trigger_offset + 2, skip_label_offset);
    bytes[zero_app_offset + 1] = short_jump_delta(zero_app_offset + 2, fail_label_offset);
    bytes[zero_ecx_offset + 1] = short_jump_delta(zero_ecx_offset + 2, fail_label_offset);
    bytes[zero_edx_offset + 1] = short_jump_delta(zero_edx_offset + 2, fail_label_offset);
    bytes[jump_after_success_offset + 1] =
        short_jump_delta(jump_after_success_offset + 2, skip_label_offset);

    bytes.extend_from_slice(&build_x86_relative_jump_patch(
        hook_address + bytes.len() as u32,
        return_address,
    ));

    bytes
}

fn short_jump_delta(from_next_instruction: usize, target_offset: usize) -> u8 {
    let delta = target_offset as isize - from_next_instruction as isize;
    i8::try_from(delta)
        .expect("short jump target out of 8-bit range")
        .to_le_bytes()[0]
}

pub fn compute_auto_shoot_strategy(runtime_mode: u8) -> AutoShootStrategy {
    AutoShootStrategy {
        execution: match runtime_mode {
            0 | 1 => AutoShootExecution::RemoteUpdateCue,
            3 => AutoShootExecution::ForegroundPendingShotInput,
            _ => AutoShootExecution::RejectUnsafeMode,
        },
    }
}

fn has_player_name_fallback(player_id: i32) -> bool {
    (-20..=-13).contains(&player_id) || (-29..=-23).contains(&player_id)
}

pub fn fallback_player_name(player_id: i32) -> Option<String> {
    if (-20..=-13).contains(&player_id) {
        return Some(if player_id == -14 {
            "Coins Robot".to_string()
        } else {
            "Computer".to_string()
        });
    }

    if (-29..=-23).contains(&player_id) {
        return Some(format!("Local Player {}", player_id + 29));
    }

    None
}

pub const fn match_slot_player_id_offset(layout: &GameMemoryLayout, slot: u8) -> u32 {
    layout.match_slot_player_base_offset + layout.match_slot_player_stride * slot as u32
}

pub fn radians_to_degrees(radians: f32) -> f32 {
    radians * 180.0 / std::f32::consts::PI
}

#[cfg(not(coverage))]
fn read_game_state(
    process: &ProcessMemory,
    module_base: u32,
    layout: GameMemoryLayout,
) -> Result<GameSnapshot, GameMemoryError> {
    let app_pointer_address = module_base + layout.global_app_pointer_rva;
    let app = process.read_u32(app_pointer_address)?;
    if !looks_like_user_pointer(app) {
        return Err(GameMemoryError::InvalidPointer {
            label: "g_pBilliardApp",
            address: app_pointer_address,
            value: app,
        });
    }

    let xor_mask = process.read_u32(app + layout.xor_mask_offset)?;
    let ball_table = process.read_u32(app + layout.ball_array_offset)?;
    if !looks_like_user_pointer(ball_table) {
        return Err(GameMemoryError::InvalidPointer {
            label: "m_pBallArray",
            address: app + layout.ball_array_offset,
            value: ball_table,
        });
    }

    let cue_state = read_cue_state(process, app, layout).ok();
    let mut balls = Vec::with_capacity(16);

    for ball_id in 0..16_u32 {
        let encoded_entry = process.read_u32(ball_table + ball_id * 4)?;
        let slot_address = decrypt_ball_pointer(ball_id, xor_mask, encoded_entry);
        if !looks_like_user_pointer(slot_address) {
            return Err(GameMemoryError::InvalidPointer {
                label: "CBall slot",
                address: ball_table + ball_id * 4,
                value: slot_address,
            });
        }

        let sample = read_ball_sample(process, slot_address, ball_id, layout)?;

        balls.push(ball_from_game_memory(
            ball_id as u8,
            f64::from(sample.world_x),
            sample.world_y,
            f64::from(sample.world_z),
            sample.status_flags,
            sample.layout_kind,
        ));
    }

    let player_state = read_player_state(process, app, layout, &balls).ok();

    Ok(GameSnapshot {
        balls,
        cue_state,
        player_state,
    })
}

#[cfg(not(coverage))]
fn read_player_state(
    process: &ProcessMemory,
    app: u32,
    layout: GameMemoryLayout,
    balls: &[BallState],
) -> Result<MatchPlayerState, GameMemoryError> {
    let match_state = process.read_u32(app + layout.match_state_offset)?;
    if !looks_like_user_pointer(match_state) {
        return Err(GameMemoryError::InvalidPointer {
            label: "match state",
            address: app + layout.match_state_offset,
            value: match_state,
        });
    }

    let player_count = process.read_u8(match_state + 0x10)?.min(2);
    if player_count == 0 {
        return Err(GameMemoryError::InvalidPointer {
            label: "match player count",
            address: match_state + 0x10,
            value: player_count as u32,
        });
    }

    let local_player_id = read_local_player_id(process, app, layout).ok();
    let mut player_ids = [0_i32; 2];
    for slot in 0..player_count {
        player_ids[slot as usize] =
            process.read_u32(match_state + match_slot_player_id_offset(&layout, slot))? as i32;
    }
    let active_player_ids = &player_ids[..player_count as usize];
    let needs_player_table_names = active_player_ids
        .iter()
        .any(|player_id| !has_player_name_fallback(*player_id));
    let player_name_records = if needs_player_table_names {
        let player_table = process
            .read_u32(app + layout.player_table_offset)
            .ok()
            .filter(|value| looks_like_user_pointer(*value));
        read_player_name_records(process, player_table, active_player_ids).unwrap_or_default()
    } else {
        Vec::new()
    };
    let mut players = Vec::with_capacity(player_count as usize);

    for slot in 0..player_count {
        let player_id = player_ids[slot as usize];
        let name = resolve_player_name_from_records(&player_name_records, player_id);
        players.push(PlayerInfo::new(
            slot,
            player_id,
            name,
            local_player_id == Some(player_id),
        ));
    }

    let current_slot = process
        .read_u32(match_state + layout.match_current_slot_offset)
        .ok()
        .and_then(|slot| (slot < u32::from(player_count)).then_some(slot as u8));
    let group_owner_slot = process
        .read_u32(app + layout.gamebar_group_owner_slot_offset)
        .ok()
        .and_then(|slot| (slot < u32::from(player_count)).then_some(slot as u8));
    let current_slot_group = read_current_slot_group(process, app, layout).ok().flatten();
    let opponent_cue_yaw_degrees =
        read_opponent_cue_yaw_degrees(process, app, match_state, local_player_id, layout)
            .ok()
            .flatten();

    Ok(derive_match_player_state(
        players,
        current_slot,
        // CRule+0x36C is the group owned by app+0x2EE0's gamebar slot.
        // Falling back to current_slot makes pocketed groups follow turn changes.
        group_owner_slot,
        current_slot_group,
        balls,
        opponent_cue_yaw_degrees,
    ))
}

#[cfg(not(coverage))]
fn read_local_player_id(
    process: &ProcessMemory,
    app: u32,
    layout: GameMemoryLayout,
) -> Result<i32, GameMemoryError> {
    let local_player = process.read_u32(app + layout.local_player_offset)?;
    if !looks_like_user_pointer(local_player) {
        return Err(GameMemoryError::InvalidPointer {
            label: "local player",
            address: app + layout.local_player_offset,
            value: local_player,
        });
    }

    Ok(process.read_u32(local_player + 0x10)? as i32)
}

#[cfg(not(coverage))]
fn read_current_slot_group(
    process: &ProcessMemory,
    app: u32,
    layout: GameMemoryLayout,
) -> Result<Option<BallGroup>, GameMemoryError> {
    let ball_manager = process.read_u32(app + layout.ball_manager_offset)?;
    if !looks_like_user_pointer(ball_manager) {
        return Err(GameMemoryError::InvalidPointer {
            label: "m_pBallManager",
            address: app + layout.ball_manager_offset,
            value: ball_manager,
        });
    }

    let rule_value = process.read_u32(ball_manager + layout.rule_current_slot_group_offset)? as i32;
    Ok(BallGroup::from_rule_value(rule_value))
}

#[cfg(not(coverage))]
fn read_opponent_cue_yaw_degrees(
    process: &ProcessMemory,
    app: u32,
    match_state: u32,
    local_player_id: Option<i32>,
    layout: GameMemoryLayout,
) -> Result<Option<f32>, GameMemoryError> {
    let Some(local_player_id) = local_player_id else {
        return Ok(None);
    };

    let current_player_id =
        process.read_u32(match_state + layout.match_current_player_id_offset)? as i32;
    if current_player_id == local_player_id {
        return Ok(None);
    }

    let play_actor = process.read_u32(app + layout.play_actor_offset)?;
    if !looks_like_user_pointer(play_actor) {
        return Err(GameMemoryError::InvalidPointer {
            label: "m_pPlayActor",
            address: app + layout.play_actor_offset,
            value: play_actor,
        });
    }

    let yaw_radians = process.read_f32(play_actor + layout.cue_helper_yaw_offset)?;
    if yaw_radians.is_finite() {
        Ok(Some(radians_to_degrees(yaw_radians)))
    } else {
        Ok(None)
    }
}

#[cfg(not(coverage))]
#[derive(Debug, Clone)]
struct PlayerNameRecord {
    player_id: i32,
    name: String,
}

#[cfg(not(coverage))]
fn read_player_name_records(
    process: &ProcessMemory,
    player_table: Option<u32>,
    requested_player_ids: &[i32],
) -> Result<Vec<PlayerNameRecord>, GameMemoryError> {
    let Some(player_table) = player_table else {
        return Ok(Vec::new());
    };

    let player_count = process.read_u32(player_table)?.min(16);
    let requested_name_count = requested_player_ids
        .iter()
        .filter(|player_id| !has_player_name_fallback(**player_id))
        .count();
    if requested_name_count == 0 {
        return Ok(Vec::new());
    }

    let mut records = Vec::with_capacity(requested_name_count);
    for index in 0..player_count {
        let record = player_table + 0x04 + index * 0x6C;
        let record_id = process.read_u32(record + 0x10)? as i32;
        if !requested_player_ids.contains(&record_id) || has_player_name_fallback(record_id) {
            continue;
        }

        let name = read_lossy_c_string(process, record, 16)?;
        records.push(PlayerNameRecord {
            player_id: record_id,
            name,
        });
        if records.len() == requested_name_count {
            break;
        }
    }

    Ok(records)
}

#[cfg(not(coverage))]
fn resolve_player_name_from_records(records: &[PlayerNameRecord], player_id: i32) -> String {
    if let Some(name) = fallback_player_name(player_id) {
        return name;
    }

    records
        .iter()
        .find(|record| record.player_id == player_id)
        .and_then(|record| (!record.name.is_empty()).then(|| record.name.clone()))
        .unwrap_or_else(|| "Unknown".to_string())
}

#[cfg(not(coverage))]
fn read_lossy_c_string(
    process: &ProcessMemory,
    address: u32,
    max_len: usize,
) -> Result<String, GameMemoryError> {
    let bytes = process.read_vec(address, max_len)?;
    let end = bytes
        .iter()
        .position(|byte| *byte == 0)
        .unwrap_or(bytes.len());
    Ok(String::from_utf8_lossy(&bytes[..end]).trim().to_string())
}

#[derive(Debug, Clone, Copy)]
#[cfg(not(coverage))]
struct BallSample {
    world_x: f32,
    world_y: f32,
    world_z: f32,
    status_flags: Option<u32>,
    layout_kind: BallLayoutKind,
}

#[derive(Debug, Clone, Copy)]
#[cfg(not(coverage))]
enum BallLayoutKind {
    Dynamic,
    Compact,
}

#[cfg(not(coverage))]
fn read_ball_sample(
    process: &ProcessMemory,
    slot_address: u32,
    ball_id: u32,
    layout: GameMemoryLayout,
) -> Result<BallSample, GameMemoryError> {
    if let Ok(sample) = try_read_ball_layout(
        process,
        slot_address,
        ball_id,
        layout.dynamic_ball_radius_offset,
        layout.dynamic_ball_position_offset,
        None,
        BallLayoutKind::Dynamic,
    ) {
        return Ok(sample);
    }

    let ball_address = process.read_u32(slot_address)?;
    if !looks_like_user_pointer(ball_address) {
        return Err(GameMemoryError::InvalidPointer {
            label: "CBall object",
            address: slot_address,
            value: ball_address,
        });
    }

    try_read_ball_layout(
        process,
        ball_address,
        ball_id,
        layout.compact_ball_radius_offset,
        layout.compact_ball_position_offset,
        Some(layout.compact_ball_status_offset),
        BallLayoutKind::Compact,
    )
}

#[cfg(not(coverage))]
fn try_read_ball_layout(
    process: &ProcessMemory,
    ball_address: u32,
    ball_id: u32,
    radius_offset: u32,
    position_offset: u32,
    status_flags_offset: Option<u32>,
    layout_kind: BallLayoutKind,
) -> Result<BallSample, GameMemoryError> {
    let radius = process.read_f32(ball_address + radius_offset)?;
    if !(0.5..=1.5).contains(&radius) {
        return Err(GameMemoryError::InvalidBallRadius {
            ball_id,
            ball_address,
            radius,
        });
    }

    let world_x = process.read_f32(ball_address + position_offset)?;
    let world_y = process.read_f32(ball_address + position_offset + 4)?;
    let world_z = process.read_f32(ball_address + position_offset + 8)?;
    if !world_x.is_finite() || !world_y.is_finite() || !world_z.is_finite() {
        return Err(GameMemoryError::InvalidBallPosition {
            ball_id,
            ball_address,
            world: [world_x, world_y, world_z],
        });
    }

    let status_flags = status_flags_offset
        .map(|offset| process.read_u32(ball_address + offset))
        .transpose()?;

    Ok(BallSample {
        world_x,
        world_y,
        world_z,
        status_flags,
        layout_kind,
    })
}

#[cfg(not(coverage))]
fn ball_from_game_memory(
    ball_id: u8,
    world_x: f64,
    world_y: f32,
    world_z: f64,
    status_flags: Option<u32>,
    layout_kind: BallLayoutKind,
) -> BallState {
    let (style, color_rgb) = ball_style_and_color(ball_id);
    let raw_position = match layout_kind {
        BallLayoutKind::Dynamic => normalize_world_xz(world_x, world_z),
        BallLayoutKind::Compact => normalize_compact_xz(world_x, world_z),
    };
    let status = if matches!(layout_kind, BallLayoutKind::Compact) {
        compact_ball_status_from_flags(
            ball_id,
            status_flags.unwrap_or_default(),
            world_x,
            world_y,
            world_z,
        )
    } else {
        dynamic_ball_status_from_world(ball_id, world_x, world_y, world_z)
    };
    let position = match (status, layout_kind) {
        (BallStatus::Pocketed, _) => raw_position,
        (_, BallLayoutKind::Dynamic) => clamp_dynamic_visible_ball_center(raw_position),
        (_, BallLayoutKind::Compact) => clamp_compact_visible_ball_center(raw_position),
    };

    BallState {
        number: ball_id,
        label: ball_id.to_string(),
        position,
        status,
        style,
        color_rgb,
    }
}

pub fn normalize_world_xz(world_x: f64, world_z: f64) -> NormalizedPosition {
    let x = normalize_axis(world_x, TABLE_LEFT_X, TABLE_RIGHT_X);
    let y = normalize_axis(world_z, TABLE_HEAD_Z, TABLE_FOOT_Z);

    NormalizedPosition::new(x, y)
}

pub fn normalize_compact_xz(world_x: f64, world_z: f64) -> NormalizedPosition {
    let x = normalize_axis(world_x, -TABLE_HALF_WIDTH_UNITS, TABLE_HALF_WIDTH_UNITS);
    let y = normalize_axis(world_z, TABLE_HALF_LENGTH_UNITS, -TABLE_HALF_LENGTH_UNITS);

    NormalizedPosition::new(x, y)
}

pub fn ball_status_from_world_y(world_y: f32) -> BallStatus {
    if world_y < -0.1 {
        BallStatus::Pocketed
    } else {
        BallStatus::Idle
    }
}

pub fn dynamic_ball_status_from_world(
    _ball_id: u8,
    world_x: f64,
    world_y: f32,
    world_z: f64,
) -> BallStatus {
    if matches!(ball_status_from_world_y(world_y), BallStatus::Pocketed) {
        return BallStatus::Pocketed;
    }

    if world_y < 0.0
        && ball_is_inside_pocket_capture_area_world(world_x, world_z, DYNAMIC_TABLE_BOUNDS)
    {
        return BallStatus::Pocketed;
    }

    BallStatus::Idle
}

pub fn compact_ball_status_from_flags(
    ball_id: u8,
    flags: u32,
    world_x: f64,
    world_y: f32,
    world_z: f64,
) -> BallStatus {
    if flags & 0x1 == 0 {
        return BallStatus::Pocketed;
    }

    if world_y < -0.1 {
        return BallStatus::Pocketed;
    }

    if ball_id != 0
        && world_y < 0.0
        && ball_is_inside_pocket_capture_area_world(world_x, world_z, COMPACT_TABLE_BOUNDS)
    {
        return BallStatus::Pocketed;
    }

    BallStatus::Idle
}

pub fn clamp_dynamic_visible_ball_center(position: NormalizedPosition) -> NormalizedPosition {
    clamp_visible_ball_center(position, DYNAMIC_TABLE_BOUNDS)
}

pub fn clamp_compact_visible_ball_center(position: NormalizedPosition) -> NormalizedPosition {
    clamp_visible_ball_center(position, COMPACT_TABLE_BOUNDS)
}

fn normalize_axis(value: f64, start: f64, end: f64) -> f64 {
    if (end - start).abs() < f64::EPSILON {
        return 0.0;
    }

    ((value - start) / (end - start)).clamp(0.0, 1.0)
}

#[cfg(not(coverage))]
fn ball_style_and_color(number: u8) -> (BallStyle, [u8; 3]) {
    match number {
        0 => (BallStyle::Cue, [244, 244, 240]),
        1 => (BallStyle::Solid, [255, 222, 46]),
        2 => (BallStyle::Solid, [33, 103, 241]),
        3 => (BallStyle::Solid, [210, 56, 51]),
        4 => (BallStyle::Solid, [111, 57, 183]),
        5 => (BallStyle::Solid, [243, 125, 30]),
        6 => (BallStyle::Solid, [47, 141, 87]),
        7 => (BallStyle::Solid, [122, 33, 30]),
        8 => (BallStyle::Eight, [16, 17, 20]),
        9 => (BallStyle::Stripe, [255, 222, 46]),
        10 => (BallStyle::Stripe, [33, 103, 241]),
        11 => (BallStyle::Stripe, [210, 56, 51]),
        12 => (BallStyle::Stripe, [111, 57, 183]),
        13 => (BallStyle::Stripe, [243, 125, 30]),
        14 => (BallStyle::Stripe, [47, 141, 87]),
        _ => (BallStyle::Stripe, [122, 33, 30]),
    }
}

#[cfg(not(coverage))]
fn read_cue_state(
    process: &ProcessMemory,
    app: u32,
    layout: GameMemoryLayout,
) -> Result<CueState, GameMemoryError> {
    let play_actor = process.read_u32(app + layout.play_actor_offset)?;
    if !looks_like_user_pointer(play_actor) {
        return Err(GameMemoryError::InvalidPointer {
            label: "m_pPlayActor",
            address: app + layout.play_actor_offset,
            value: play_actor,
        });
    }

    let origin_x = process.read_f32(play_actor + layout.cue_origin_x_offset)?;
    let origin_z = process.read_f32(play_actor + layout.cue_origin_z_offset)?;
    let camera_offset_x = process.read_f32(play_actor + layout.cue_camera_offset_x_offset)?;
    let camera_offset_z = process.read_f32(play_actor + layout.cue_camera_offset_z_offset)?;
    let direction_x = origin_x - camera_offset_x;
    let direction_z = origin_z - camera_offset_z;

    Ok(CueState {
        world_origin_x: origin_x,
        world_origin_z: origin_z,
        world_direction_x: direction_x,
        world_direction_z: direction_z,
    })
}

fn clamp_visible_ball_center(
    position: NormalizedPosition,
    bounds: TableBounds,
) -> NormalizedPosition {
    let x_radius = BALL_RADIUS_UNITS / bounds.width();
    let y_radius = BALL_RADIUS_UNITS / bounds.length();

    NormalizedPosition::new(
        position.x.clamp(x_radius, 1.0 - x_radius),
        position.y.clamp(y_radius, 1.0 - y_radius),
    )
}

fn ball_is_inside_pocket_capture_area_world(
    world_x: f64,
    world_z: f64,
    bounds: TableBounds,
) -> bool {
    let side_capture = BALL_RADIUS_UNITS * 1.45;
    let corner_capture = BALL_RADIUS_UNITS * 1.35;
    let left_corner_x = bounds.left_x + POCKET_CORNER_X_INSET_UNITS;
    let right_corner_x = bounds.right_x - POCKET_CORNER_X_INSET_UNITS;

    let pockets = [
        (left_corner_x, bounds.head_z),
        (right_corner_x, bounds.head_z),
        (left_corner_x, bounds.foot_z),
        (right_corner_x, bounds.foot_z),
    ];

    if pockets.iter().any(|(px, pz)| {
        let dx = world_x - *px;
        let dz = world_z - *pz;
        dx * dx + dz * dz <= corner_capture * corner_capture
    }) {
        return true;
    }

    let side_pockets = [
        (bounds.left_x, bounds.side_pocket_z),
        (bounds.right_x, bounds.side_pocket_z),
    ];
    side_pockets.iter().any(|(px, pz)| {
        let dx = world_x - *px;
        let dz = world_z - *pz;
        dx * dx + dz * dz <= side_capture * side_capture
    })
}

impl TableBounds {
    fn width(self) -> f64 {
        self.right_x - self.left_x
    }

    fn length(self) -> f64 {
        self.head_z - self.foot_z
    }
}

#[cfg(not(coverage))]
fn looks_like_user_pointer(value: u32) -> bool {
    (0x0010_0000..=0x7FFF_FFFF).contains(&value)
}

#[derive(Debug)]
#[cfg(not(coverage))]
pub enum GameMemoryError {
    ProcessNotFound(String),
    ModuleNotFound(String),
    Win32 {
        operation: &'static str,
        code: u32,
    },
    ShortRead {
        address: u32,
        expected: usize,
        actual: usize,
    },
    ShortWrite {
        address: u32,
        expected: usize,
        actual: usize,
    },
    InvalidPointer {
        label: &'static str,
        address: u32,
        value: u32,
    },
    InvalidBallRadius {
        ball_id: u32,
        ball_address: u32,
        radius: f32,
    },
    InvalidBallPosition {
        ball_id: u32,
        ball_address: u32,
        world: [f32; 3],
    },
    UnsafeAutoShootState {
        runtime_mode: u8,
    },
    MainThreadAutoShootDidNotTrigger,
    PendingShotInputDidNotDrain,
}

#[cfg(not(coverage))]
impl Display for GameMemoryError {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::ProcessNotFound(name) => write!(f, "????? {name}"),
            Self::ModuleNotFound(name) => write!(f, "????? {name}"),
            Self::Win32 { operation, code } => write!(f, "{operation} ???Win32={code}"),
            Self::ShortRead {
                address,
                expected,
                actual,
            } => write!(f, "?? 0x{address:08X} ?????? {expected} ????? {actual} ??"),
            Self::ShortWrite {
                address,
                expected,
                actual,
            } => write!(
                f,
                "Write incomplete at 0x{address:08X}: expected {expected} bytes, got {actual}"
            ),
            Self::InvalidPointer {
                label,
                address,
                value,
            } => write!(f, "{label} ??????? 0x{address:08X}?? 0x{value:08X}"),
            Self::InvalidBallRadius {
                ball_id,
                ball_address,
                radius,
            } => write!(
                f,
                "? {ball_id} ???????CBall=0x{ball_address:08X}?radius={radius:.4}"
            ),
            Self::InvalidBallPosition {
                ball_id,
                ball_address,
                world,
            } => write!(
                f,
                "? {ball_id} ?????CBall=0x{ball_address:08X}?world=({:.4},{:.4},{:.4})",
                world[0], world[1], world[2]
            ),
            Self::UnsafeAutoShootState { runtime_mode } => write!(
                f,
                "auto-shoot is temporarily disabled for mode={runtime_mode}; current live hook point still crashes inside updateDynamicsWorld"
            ),
            Self::MainThreadAutoShootDidNotTrigger => write!(
                f,
                "main-thread auto-shoot hook did not reach the expected shot state"
            ),
            Self::PendingShotInputDidNotDrain => write!(
                f,
                "foreground pending shot input was not consumed by PlayActor_UpdateCue"
            ),
        }
    }
}

#[cfg(not(coverage))]
impl Error for GameMemoryError {}

#[derive(Debug)]
#[cfg(not(coverage))]
struct ProcessMemory {
    handle: HANDLE,
}

#[cfg(not(coverage))]
impl ProcessMemory {
    fn open(process_id: u32) -> Result<Self, GameMemoryError> {
        let handle = unsafe {
            OpenProcess(
                PROCESS_QUERY_INFORMATION
                    | PROCESS_VM_READ
                    | PROCESS_VM_WRITE
                    | PROCESS_VM_OPERATION,
                0,
                process_id,
            )
        };
        if handle.is_null() {
            return Err(last_error("OpenProcess"));
        }

        Ok(Self { handle })
    }

    fn read_u32(&self, address: u32) -> Result<u32, GameMemoryError> {
        let bytes = self.read_exact::<4>(address)?;
        Ok(u32::from_le_bytes(bytes))
    }

    fn read_f32(&self, address: u32) -> Result<f32, GameMemoryError> {
        let bytes = self.read_exact::<4>(address)?;
        Ok(f32::from_le_bytes(bytes))
    }

    fn read_u8(&self, address: u32) -> Result<u8, GameMemoryError> {
        let bytes = self.read_exact::<1>(address)?;
        Ok(bytes[0])
    }

    fn read_exact<const N: usize>(&self, address: u32) -> Result<[u8; N], GameMemoryError> {
        let mut buffer = [0_u8; N];
        let mut read = 0_usize;
        let ok = unsafe {
            ReadProcessMemory(
                self.handle,
                address as usize as *const _,
                buffer.as_mut_ptr().cast(),
                N,
                &mut read,
            )
        };

        if ok == 0 {
            return Err(last_error("ReadProcessMemory"));
        }

        if read != N {
            return Err(GameMemoryError::ShortRead {
                address,
                expected: N,
                actual: read,
            });
        }

        Ok(buffer)
    }

    fn read_vec(&self, address: u32, size: usize) -> Result<Vec<u8>, GameMemoryError> {
        let mut buffer = vec![0_u8; size];
        let mut read = 0_usize;
        let ok = unsafe {
            ReadProcessMemory(
                self.handle,
                address as usize as *const _,
                buffer.as_mut_ptr().cast(),
                size,
                &mut read,
            )
        };

        if ok == 0 {
            return Err(last_error("ReadProcessMemory"));
        }

        if read != size {
            return Err(GameMemoryError::ShortRead {
                address,
                expected: size,
                actual: read,
            });
        }

        Ok(buffer)
    }

    fn write_f32(&self, address: u32, value: f32) -> Result<(), GameMemoryError> {
        let bytes = value.to_le_bytes();
        self.write_exact(address, &bytes)
    }

    fn write_u32(&self, address: u32, value: u32) -> Result<(), GameMemoryError> {
        self.write_exact(address, &value.to_le_bytes())
    }

    #[allow(dead_code)]
    fn write_u8(&self, address: u32, value: u8) -> Result<(), GameMemoryError> {
        self.write_exact(address, &[value])
    }

    fn write_bytes(&self, address: u32, bytes: &[u8]) -> Result<(), GameMemoryError> {
        self.write_exact(address, bytes)
    }

    fn write_exact(&self, address: u32, bytes: &[u8]) -> Result<(), GameMemoryError> {
        let mut written = 0_usize;
        let ok = unsafe {
            WriteProcessMemory(
                self.handle,
                address as usize as *mut _,
                bytes.as_ptr().cast(),
                bytes.len(),
                &mut written,
            )
        };

        if ok == 0 {
            return Err(last_error("WriteProcessMemory"));
        }

        if written != bytes.len() {
            return Err(GameMemoryError::ShortWrite {
                address,
                expected: bytes.len(),
                actual: written,
            });
        }

        Ok(())
    }

    fn allocate_remote(&self, size: usize) -> Result<u32, GameMemoryError> {
        let address = unsafe {
            VirtualAllocEx(
                self.handle,
                std::ptr::null_mut(),
                size,
                MEM_COMMIT | MEM_RESERVE,
                PAGE_EXECUTE_READWRITE,
            )
        };
        if address.is_null() {
            return Err(last_error("VirtualAllocEx"));
        }

        Ok(address as usize as u32)
    }

    fn free_remote(&self, address: u32) -> Result<(), GameMemoryError> {
        let ok = unsafe { VirtualFreeEx(self.handle, address as usize as *mut _, 0, MEM_RELEASE) };
        if ok == 0 {
            return Err(last_error("VirtualFreeEx"));
        }

        Ok(())
    }

    fn create_remote_thread(&self, start_address: u32) -> Result<HANDLE, GameMemoryError> {
        let thread = unsafe {
            CreateRemoteThread(
                self.handle,
                std::ptr::null(),
                0,
                Some(std::mem::transmute::<
                    usize,
                    unsafe extern "system" fn(*mut core::ffi::c_void) -> u32,
                >(start_address as usize)),
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut(),
            )
        };
        if thread.is_null() {
            return Err(last_error("CreateRemoteThread"));
        }

        Ok(thread)
    }

    fn wait_for_thread(&self, thread: HANDLE, timeout_ms: u32) -> Result<(), GameMemoryError> {
        let wait_result = unsafe { WaitForSingleObject(thread, timeout_ms) };
        if wait_result != WAIT_OBJECT_0 {
            return Err(GameMemoryError::Win32 {
                operation: "WaitForSingleObject",
                code: wait_result,
            });
        }

        Ok(())
    }

    fn close_remote_handle(&self, handle: HANDLE) -> Result<(), GameMemoryError> {
        let ok = unsafe { CloseHandle(handle) };
        if ok == 0 {
            return Err(last_error("CloseHandle"));
        }

        Ok(())
    }
}

#[cfg(not(coverage))]
impl Drop for ProcessMemory {
    fn drop(&mut self) {
        unsafe {
            CloseHandle(self.handle);
        }
    }
}

#[cfg(all(windows, not(coverage)))]
fn find_process_id(process_name: &str) -> Result<u32, GameMemoryError> {
    let snapshot = unsafe { CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0) };
    if snapshot == INVALID_HANDLE_VALUE {
        return Err(last_error("CreateToolhelp32Snapshot(process)"));
    }

    let snapshot = SnapshotHandle(snapshot);
    let mut entry = zeroed_process_entry();
    let mut found = unsafe { Process32FirstW(snapshot.0, &mut entry) } != 0;

    while found {
        let name = wide_array_to_string(&entry.szExeFile);
        if name.eq_ignore_ascii_case(process_name) {
            return Ok(entry.th32ProcessID);
        }

        found = unsafe { Process32NextW(snapshot.0, &mut entry) } != 0;
    }

    Err(GameMemoryError::ProcessNotFound(process_name.to_string()))
}

#[cfg(all(windows, not(coverage)))]
fn find_module_base(process_id: u32, module_name: &str) -> Result<u32, GameMemoryError> {
    let snapshot =
        unsafe { CreateToolhelp32Snapshot(TH32CS_SNAPMODULE | TH32CS_SNAPMODULE32, process_id) };
    if snapshot == INVALID_HANDLE_VALUE {
        return Err(last_error("CreateToolhelp32Snapshot(module)"));
    }

    let snapshot = SnapshotHandle(snapshot);
    let mut entry = zeroed_module_entry();
    let mut found = unsafe { Module32FirstW(snapshot.0, &mut entry) } != 0;

    while found {
        let name = wide_array_to_string(&entry.szModule);
        if name.eq_ignore_ascii_case(module_name) {
            return Ok(entry.modBaseAddr as usize as u32);
        }

        found = unsafe { Module32NextW(snapshot.0, &mut entry) } != 0;
    }

    let last_error = unsafe { GetLastError() };
    if last_error != ERROR_NO_MORE_FILES {
        return Err(GameMemoryError::Win32 {
            operation: "Module32NextW",
            code: last_error,
        });
    }

    Err(GameMemoryError::ModuleNotFound(module_name.to_string()))
}

#[cfg(all(windows, not(coverage)))]
struct SnapshotHandle(HANDLE);

#[cfg(all(windows, not(coverage)))]
impl Drop for SnapshotHandle {
    fn drop(&mut self) {
        unsafe {
            CloseHandle(self.0);
        }
    }
}

#[cfg(all(windows, not(coverage)))]
fn zeroed_process_entry() -> PROCESSENTRY32W {
    let mut entry = unsafe { MaybeUninit::<PROCESSENTRY32W>::zeroed().assume_init() };
    entry.dwSize = size_of::<PROCESSENTRY32W>() as u32;
    entry
}

#[cfg(all(windows, not(coverage)))]
fn zeroed_module_entry() -> MODULEENTRY32W {
    let mut entry = unsafe { MaybeUninit::<MODULEENTRY32W>::zeroed().assume_init() };
    entry.dwSize = size_of::<MODULEENTRY32W>() as u32;
    entry
}

#[cfg(all(windows, not(coverage)))]
fn wide_array_to_string(value: &[u16]) -> String {
    let len = value
        .iter()
        .position(|character| *character == 0)
        .unwrap_or(value.len());
    OsString::from_wide(&value[..len])
        .to_string_lossy()
        .to_string()
}

#[cfg(all(windows, not(coverage)))]
fn last_error(operation: &'static str) -> GameMemoryError {
    GameMemoryError::Win32 {
        operation,
        code: unsafe { GetLastError() },
    }
}
