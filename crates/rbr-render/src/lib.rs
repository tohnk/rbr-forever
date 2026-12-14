//! Native `wgpu` renderer (Metal / Vulkan / DX12) for Richard Burns Rally 1.02 + NGP + RSF
//! stages (`.lbs`/`.lb2` + `_textures.rbz`) and cars (`.sgc` + `.dds`).

pub mod asset_cache;
pub mod btb_loader;
pub mod camera;
pub mod car_loader;
pub mod driver_ik;
pub mod effects;
pub mod env_cubemap;
pub mod fence_cloth;
pub mod gauger_hud;
pub mod hud;
pub mod hud_countdown;
pub mod hud_directorscut;
pub mod hud_font;
pub mod hud_generic;
pub mod hud_icons;
pub mod live_world;
pub mod particle_atlas;
pub mod post_process;
pub mod rbrhud;
pub mod renderer;
pub mod retail_menu;
pub mod scene;
pub mod stage_loader;
pub mod stencil_shadow;
mod sun_flares;
pub mod triples;
pub mod vr;
pub mod windscreen;

use std::fmt;
use std::path::Path;

pub use asset_cache::{AssetCache, DEFAULT_MAX_CACHE_BYTES, LoadCacheStats, global_asset_cache};
pub use btb_loader::{load_btb_stage, load_btb_stage_with_cache, load_btb_stage_with_progress};
pub use camera::{Camera, CameraPreset, FrustumPlanes, NEAR_PLANE};
pub use car_loader::{
    CarLoadOptions, TyreKind, load_car_into_scene, load_car_into_scene_with_cache,
    load_car_into_scene_with_progress,
};
pub use effects::{
    DlsStageEmitterSpec, EffectSurfaceKind, SkidmarkTable, WheelEffectInput,
    eval_ps_signal_handler_rate,
};
pub use env_cubemap::{
    ENV_CUBE_FACE_DIRS, ENV_CUBE_MAX_MIP, ENV_CUBE_MIP_COUNT, ENV_CUBE_SIZE,
    compute_env_face_view_proj,
};
pub use fence_cloth::{
    FenceCarCollider, FenceClothChainDef, FenceClothPostDef, FenceClothSim, FenceClothStepReport,
};
pub use gauger_hud::{
    GaugerLayoutMetrics, GaugerOverlayState, GaugerTelemetryInput, GaugerTripIntegrator,
    compute_gauger_layout, compute_shift_lights_lit, convert_gauger_units, gauger_argb_to_linear,
    synthesize_gauger_test_input,
};
pub use hud::{
    AttractModeOverlay, CameraEditorOverlay, DEFAULT_NGP_SHIFT_DELTA_RPM, HUD_SCALE_MAX,
    HUD_SCALE_MIN, HUD_SCALE_STEP, HudBannerDisplay, HudBannerKind, HudCustomization, HudDashMode,
    HudLampState, HudNoteDirection, HudNoteSeverity, HudPacenoteDisplay,
    HudPreset, HudState, HudWarnings, LoadingOverlayState, MenuCarItem, MenuDetailLine,
    MenuFocusPane, MenuHit, MenuMap3DPreview, MenuOverlayState, MenuPanelRow, MenuPanelView,
    MenuStageItem, MenuTab,
    MenuTone, PaceNoteEditorHit, PaceNoteEditorLabels, PaceNoteEditorModifier,
    PaceNoteEditorOverlay, PaceNoteEditorRow, PauseMenuOverlay, PostStageResultsOverlay,
    REPLAY_SPEED_LABELS, REPLAY_SPEED_STEPS, ReplayCameraPill, ReplayKeyframeMarker,
    ReplayMusicBannerOverlay, ReplayResetMarker, ReplayTheaterHit, ReplayTheaterLabels,
    ReplayTheaterOverlay, SetupCheckRow, SetupCheckStatus, SetupHit, SetupOverlayState,
    ShiftLedColor, StageMinimapPreview, UiLocaleLabels, format_digidash_trip_distances,
    format_off_track_cfh_prompt, format_stage_remaining_label, menu_hit_test,
    ngp_shift_indicator_colors, pacenote_editor_hit_test, pause_menu_hit_test,
    replay_theater_hit_test, replay_theater_scrub_fraction, sanitize_hud_scale, setup_hit_test,
    stage_minimap_rect,
};
pub use hud_countdown::{
    COUNTDOWN_ATLAS_HEIGHT, COUNTDOWN_ATLAS_WIDTH, CountdownLayout, HudCountdownAtlas,
    RbrCountdownConfig, compute_countdown_layout, sanitize_countdown_scale,
};
pub use hud_directorscut::{
    DcHudDebugData, DcHudHelpPanel, DcHudMenuPanel, DcHudMenuRow, DcHudModeBadge,
    DcHudTutorialPanel, DirectorsCutHudAtlas, DirectorsCutOverlay,
};
pub use post_process::{
    RETAIL_TRAIL_CRASH_IMPULSE_NS, RETAIL_TRAIL_DURATION_S, RetailImageFilter,
    compute_crash_trail_fade, compute_warp_speed_rad_width,
};
pub use rbrhud::{
    RbrHudGaugeSceneTarget, RbrHudOverlayPack, RbrHudPhase, RbrHudTelemetrySnapshot,
};
pub use retail_menu::{
    OSK_COLS, OSK_KEY_COUNT, OSK_KEY_SPECS, OSK_ROWS, RETAIL_BACKDROP_PRESETS,
    RETAIL_CURSOR_SLIDE_S, RETAIL_KEY_REPEAT_DEBOUNCE_S, RETAIL_PANEL_WIPE_S, RetailFrontendView,
    RetailMenuHit, RetailMenuItem, RetailMenuItemKind, RetailMenuViewport, RetailModalDialog,
    RetailOnScreenKeyboard, RetailOskKeySpec, RetailPageLayoutKind, RetailPauseOptionsPanel,
    RetailRightPanel, VIRTUAL_H, VIRTUAL_W, osk_key_rect_virtual, osk_navigate,
    retail_menu_hit_test, retail_pause_hit_test, retail_pause_slider_fraction,
};
pub use hud_font::{FONT_ATLAS_SIZE, HudFontAtlas, SdfGlyph, hud_font_atlas};
pub use hud_generic::{GenericHudAtlas, GenericPackedSprite, RetailBitmapFontMetrics};
pub use hud_icons::{
    HudIconAtlas, HudPacenoteIcon, HudPacenoteLink, HudPacenoteModifiers, ICON_ATLAS_SIZE,
};
pub use live_world::{
    CharacterSpawnOptions, Pacenote3dStyle, PacenoteBillboardInput, PacenoteBillboardManager,
    eval_character_bone_world_pos, load_animated_character_into_scene,
    load_interior_crew_into_scene, load_interior_crew_into_scene_with_cache,
    lookup_pacenote_3d_style, spawn_backdrop_scene_actors_with_cache, spawn_stage_start_marshals,
    spawn_stage_start_marshals_with_cache, spawn_stage_start_marshals_with_options,
};
pub use particle_atlas::ShippedSpriteAtlases;
pub use renderer::{
    CarShadowRingBuffer, DriverAnimInput, RenderQualityConfig, Renderer, RendererConfig,
    RescueHeliPose, adapter_supports_msaa_4x, condition_car_shadow_factor,
    eval_retail_cook_torrance_specular, preferred_depth_stencil_format, sanitize_msaa_samples,
};
pub use scene::{
    AnimatedCharacterInstance, ArticulatedWheelLink, Atmosphere, BRAKEDISC_SLOT_BASE,
    BtbShaderMode, CAMERA_FOLLOW_SLOT, CAR_SHADER_CLASS_GENERIC, CAR_SHADER_CLASS_GLASS,
    CAR_SHADER_CLASS_INT_GLASS, CAR_SHADER_CLASS_MASK, CAR_SHADER_CLASS_PAINT,
    CAR_SHADER_CLASS_PAINT_INT, CAR_SHADER_CLASS_PLASTIC, CAR_SHADER_CLASS_RIM_LIGHT,
    CAR_SHADER_CLASS_SHIFT, CAR_SHADER_CLASS_TEXTURE, CAR_WEAR_FLAG_GLOSS,
    CAR_WEAR_FLAG_HEMI_AMBIENT, CarCrewAnchors, CarLampRole, CarLightDamageState, CarShadowFace,
    CarShadowVolumeMesh, CarViewScope, CharacterBehaviorKind, CockpitPartKind,
    CockpitPartVisibility, CockpitVisibilityOverrides, CrewRole, DetachedPanelPose, DrawSurface,
    DynamicPropRenderItem, FrameRenderStats, GRUNK_SLOT_BASE, GpuInstance, GpuVertex,
    InstancedDrawGroup, LodClass, MAX_MODEL_SLOTS, RenderLayer, RetailScatteringConstants,
    Rgba8MipLevel, SUSP_LINK_SLOT_BASE, SceneData, StageStartPose, StartClockDisplayState,
    StaticInstance, VehicleLightState, WindscreenShaderParams, build_rgba8_mip_chain,
    compute_linkage_aim_basis, eval_articulated_link_local_matrix,
};
pub use stage_loader::{
    StageLoadOptions, StageWear, arp_pose_to_backdrop_body_matrix, load_stage,
    load_stage_with_cache, load_stage_with_progress, sample_backdrop_col_floor_z,
};
pub use stencil_shadow::{
    MIN_VISIBLE_CAR_SHADOW_ALPHA, PRISM_INDEX_TEMPLATE, PRISM_INDICES_PER_LIT_FACE,
    PRISM_VERTS_PER_LIT_FACE, RETAIL_SHADOW_EXTRUSION_LENGTH_M, build_stencil_shadow_prisms,
};
pub use triples::{
    TriplesFramePlan, TriplesRenderState, TriplesScreenSlot, TriplesTuningOverlay,
    TriplesViewSlice, build_triples_frame_plan, compute_triples_screen_view_proj,
};
pub use vr::{
    DEFAULT_VR_FOV_DEG, DEFAULT_VR_IPD_M, DesktopMirrorCrop, HorizonLockFilter,
    SimulatedHeadTrackerVrBackend, VR_FAR_PLANE_M, VR_NEAR_PLANE_M, VrEyePose, VrEyeViewSlice,
    VrFovTangents, VrFramePlan, VrFrameTiming, VrOutputMode, VrQuadGeometry, VrRenderState,
    VrRuntimeBackend, VrStereoFrame, apply_world_scale_and_3dof, build_vr_frame_plan,
    car_euler_rpy_from_render_body_matrix,
};
pub use windscreen::{WindscreenOverlayInput, eval_camera_lens_dirt_rate};

/// Decodes a loading splash image (`.dds`, `.jpg`, `.png`) to tightly packed RGBA8 pixels
/// (`(width, height, rgba)`, bounded to `<= 8192×8192`, `A6-O1-5`).
#[must_use]
pub fn decode_splash_image_bytes(bytes: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    if bytes.is_empty() {
        return None;
    }
    if bytes.len() >= 4
        && &bytes[..4] == b"DDS "
        && let Ok(dds) = rbr_formats::dds::DdsImage::parse(bytes)
        && dds.width > 0
        && dds.height > 0
        && dds.width <= 8192
        && dds.height <= 8192
        && let Ok(rgba) = dds.decode_rgba8(0)
    {
        return Some((dds.width, dds.height, rgba));
    }
    let reader = image::ImageReader::new(std::io::Cursor::new(bytes))
        .with_guessed_format()
        .ok()?;
    let (w, h) = reader.into_dimensions().ok()?;
    if w == 0 || h == 0 || w > 8192 || h > 8192 {
        return None;
    }
    let img = image::ImageReader::new(std::io::Cursor::new(bytes))
        .with_guessed_format()
        .ok()?
        .decode()
        .ok()?;
    let rgba = img.to_rgba8();
    let (dw, dh) = rgba.dimensions();
    if dw == 0 || dh == 0 || dw > 8192 || dh > 8192 {
        return None;
    }
    Some((dw, dh, rgba.into_raw()))
}

/// Unified error type for `rbr-render`.
#[derive(Debug)]
pub enum RenderError {
    Format(rbr_formats::FormatError),
    Io(std::io::Error),
    Gpu(String),
    Png(String),
    Cancelled,
}

impl fmt::Display for RenderError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Format(e) => write!(f, "asset format error: {e}"),
            Self::Io(e) => write!(f, "I/O error: {e}"),
            Self::Gpu(msg) => write!(f, "GPU error: {msg}"),
            Self::Png(msg) => write!(f, "PNG encode error: {msg}"),
            Self::Cancelled => write!(f, "load cancelled"),
        }
    }
}

impl std::error::Error for RenderError {}

impl From<rbr_formats::FormatError> for RenderError {
    fn from(e: rbr_formats::FormatError) -> Self {
        Self::Format(e)
    }
}

impl From<std::io::Error> for RenderError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

pub type Result<T> = std::result::Result<T, RenderError>;

/// Writes tightly-packed `RGBA8` pixel data (`width * height * 4` bytes) to a PNG file.
pub fn save_png(path: impl AsRef<Path>, width: u32, height: u32, rgba: &[u8]) -> Result<()> {
    let path = path.as_ref();
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)?;
    }
    image::save_buffer_with_format(
        path,
        rgba,
        width,
        height,
        image::ColorType::Rgba8,
        image::ImageFormat::Png,
    )
    .map_err(|e| RenderError::Png(e.to_string()))?;
    Ok(())
}

#[cfg(test)]
mod splash_decode_tests {
    use super::decode_splash_image_bytes;

    #[test]
    fn outer_r1_a5_decode_splash_image_bytes_validates_headers_pre_alloc() {
        // 1. Empty & corrupt inputs return None cleanly.
        assert!(decode_splash_image_bytes(&[]).is_none());
        assert!(decode_splash_image_bytes(b"not an image").is_none());

        // 2. Valid 2x2 PNG decodes exact RGBA8 pixels.
        let mut png_bytes = Vec::new();
        {
            let img = image::RgbaImage::from_pixel(2, 2, image::Rgba([10, 20, 30, 255]));
            img.write_to(&mut std::io::Cursor::new(&mut png_bytes), image::ImageFormat::Png)
                .unwrap();
        }
        let (w, h, rgba) = decode_splash_image_bytes(&png_bytes).expect("valid 2x2 PNG");
        assert_eq!((w, h), (2, 2));
        assert_eq!(rgba.len(), 16);
        assert_eq!(&rgba[..4], &[10, 20, 30, 255]);

        // 3. Valid 2x2 JPEG decodes cleanly.
        let mut jpg_bytes = Vec::new();
        {
            let img = image::RgbImage::from_pixel(2, 2, image::Rgb([180, 90, 40]));
            img.write_to(&mut std::io::Cursor::new(&mut jpg_bytes), image::ImageFormat::Jpeg)
                .unwrap();
        }
        let (jw, jh, jrgba) = decode_splash_image_bytes(&jpg_bytes).expect("valid 2x2 JPEG");
        assert_eq!((jw, jh), (2, 2));
        assert_eq!(jrgba.len(), 16);

        // 4. Oversized PNG header (`16384 x 16384` IHDR + empty IDAT with genuine IEEE CRC32s)
        //    succeeds in `ImageReader::into_dimensions()` and is rejected pre-allocation on `w > 8192`.
        let ieee_crc32 = |data: &[u8]| -> u32 {
            let mut crc = 0xFFFF_FFFFu32;
            for &byte in data {
                crc ^= u32::from(byte);
                for _ in 0..8 {
                    crc = if (crc & 1) != 0 {
                        (crc >> 1) ^ 0xEDB8_8320
                    } else {
                        crc >> 1
                    };
                }
            }
            !crc
        };
        let mut big_png = Vec::new();
        big_png.extend_from_slice(b"\x89PNG\r\n\x1a\n");
        big_png.extend_from_slice(&13u32.to_be_bytes());
        let mut ihdr = Vec::with_capacity(17);
        ihdr.extend_from_slice(b"IHDR");
        ihdr.extend_from_slice(&16384u32.to_be_bytes());
        ihdr.extend_from_slice(&16384u32.to_be_bytes());
        ihdr.extend_from_slice(&[8, 6, 0, 0, 0]);
        big_png.extend_from_slice(&ihdr);
        big_png.extend_from_slice(&ieee_crc32(&ihdr).to_be_bytes());
        // Empty IDAT chunk so `png::Decoder::read_info()` reaches `IDAT` and returns `Ok((16384, 16384))`.
        big_png.extend_from_slice(&0u32.to_be_bytes());
        big_png.extend_from_slice(b"IDAT");
        big_png.extend_from_slice(&ieee_crc32(b"IDAT").to_be_bytes());
        assert_eq!(
            image::ImageReader::new(std::io::Cursor::new(&big_png))
                .with_guessed_format()
                .unwrap()
                .into_dimensions()
                .unwrap(),
            (16384, 16384),
            "big_png header must parse cleanly via into_dimensions() so decode_splash_image_bytes rejects on w > 8192"
        );
        assert!(
            decode_splash_image_bytes(&big_png).is_none(),
            "A5-R1-5: >8192px PNG header must be rejected pre-allocation"
        );
    }
}
