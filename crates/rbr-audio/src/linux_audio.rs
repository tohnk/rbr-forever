//! Zero-`-devel` Linux audio output backend (`PipeWire-Pulse / PulseAudio` Unix socket + runtime
//! `dlopen("libasound.so.2")` ALSA PCM fallback).
//!
//! Avoids build-time `alsa-sys`, `pipewire-sys`, `libspa-sys`, `clang-sys`, `bindgen`, and
//! `pkg-config` completely so `cargo build --release -p rbr-viewer` works out of the box on
//! minimal / immutable Linux desktops (such as Fedora Kinoite) with zero system `-devel` packages.

use crate::mixer::MixerState;

/// Default Linux stereo playback sample rate (Hz), matching PipeWire's native 48 kHz quantum.
#[cfg_attr(not(any(target_os = "linux", test)), allow(dead_code))]
pub(crate) const LINUX_DEFAULT_SAMPLE_RATE: u32 = 48_000;

/// Chooses the playback sample rate from an optional PulseAudio / PipeWire-Pulse server default.
///
/// Prefers the server's native rate when it is in `32_000..=96_000` Hz (especially `48_000` or
/// `44_100` Hz so PipeWire avoids resampling), falling back to `48_000` Hz otherwise.
#[cfg_attr(not(any(target_os = "linux", test)), allow(dead_code))]
#[must_use]
pub(crate) fn choose_linux_sample_rate(server_rate: Option<u32>) -> u32 {
    match server_rate {
        Some(r) if (32_000..=96_000).contains(&r) => r,
        _ => LINUX_DEFAULT_SAMPLE_RATE,
    }
}

/// Computes `(target_length_bytes, minimum_request_length_bytes)` for a low-latency (~20 ms target,
/// ~5 ms quantum) interleaved PCM playback buffer aligned strictly to whole frames.
#[cfg_attr(not(any(target_os = "linux", test)), allow(dead_code))]
#[must_use]
pub(crate) fn pulse_buffer_bytes(sample_rate: u32, channels: u8, bytes_per_sample: usize) -> (u32, u32) {
    let ch = usize::from(channels.max(1));
    let frame_bytes = ch.saturating_mul(bytes_per_sample.max(1));
    let sr = sample_rate.clamp(8_000, 192_000);
    let target_frames = ((sr / 50) as usize).clamp(256, 4096);
    let minreq_frames = (target_frames / 4).max(64);
    (
        (target_frames * frame_bytes).min(u32::MAX as usize) as u32,
        (minreq_frames * frame_bytes).min(u32::MAX as usize) as u32,
    )
}

/// Zero-allocation, zero-`unsafe` RT callback helper writing interleaved `Float32Le` stereo/multi-ch
/// PCM directly into a raw byte slice (`pulseaudio` socket callback).
pub fn mix_into_f32_le_bytes_zero_alloc(mixer: &mut MixerState, data: &mut [u8], channels: usize) {
    if data.is_empty() {
        return;
    }
    if channels == 0 {
        data.fill(0);
        return;
    }
    let frame_bytes = channels.saturating_mul(4);
    if frame_bytes == 0 || data.len() < frame_bytes {
        data.fill(0);
        return;
    }

    const STACK_SAMPLES: usize = 512;
    let full_bytes = (data.len() / frame_bytes) * frame_bytes;
    if channels > STACK_SAMPLES {
        let mut stereo = [0.0f32; 2];
        for frame in data[..full_bytes].chunks_exact_mut(frame_bytes) {
            mixer.mix_interleaved(&mut stereo, 2);
            let l = if stereo[0].is_finite() { stereo[0] } else { 0.0 };
            let r = if stereo[1].is_finite() { stereo[1] } else { 0.0 };
            frame[0..4].copy_from_slice(&l.to_le_bytes());
            if channels >= 2 {
                frame[4..8].copy_from_slice(&r.to_le_bytes());
                frame[8..].fill(0);
            }
        }
        data[full_bytes..].fill(0);
        return;
    }

    let frames_per_chunk = STACK_SAMPLES / channels;
    let chunk_samples = frames_per_chunk * channels;
    let chunk_bytes = chunk_samples * 4;
    let mut stack_buf = [0.0f32; STACK_SAMPLES];

    let mut byte_offset = 0usize;
    while byte_offset < full_bytes {
        let remaining_bytes = full_bytes - byte_offset;
        let bytes_this = remaining_bytes.min(chunk_bytes);
        let samples_this = bytes_this / 4;
        let slice = &mut stack_buf[..samples_this];
        mixer.mix_interleaved(slice, channels);
        let dst = &mut data[byte_offset..byte_offset + bytes_this];
        for (dst_slot, &src) in dst.as_chunks_mut::<4>().0.iter_mut().zip(slice.iter()) {
            let finite = if src.is_finite() { src } else { 0.0 };
            *dst_slot = finite.to_le_bytes();
        }
        byte_offset += bytes_this;
    }
    if full_bytes < data.len() {
        data[full_bytes..].fill(0);
    }
}

#[cfg(target_os = "linux")]
mod platform {
    use std::ffi::{CStr, CString, c_char, c_int, c_long, c_uint, c_ulong, c_void};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, mpsc};
    use std::thread::{self, JoinHandle};
    use std::time::Duration;

    use pulseaudio::protocol::stream::{BufferAttr, StreamFlags};
    use pulseaudio::protocol::{
        ChannelMap, ChannelPosition, PlaybackStreamParams, Prop, Props, SampleFormat, SampleSpec,
    };
    use pulseaudio::{AsPlaybackSource, Client, PlaybackStream};

    use super::{choose_linux_sample_rate, mix_into_f32_le_bytes_zero_alloc, pulse_buffer_bytes};
    use crate::mixer::MixerState;
    use crate::{
        AtomicVehicleParams, AudioError, AudioMailbox, mix_into_i16_zero_alloc,
        open_stream_across_hosts, open_stream_with, sync_mixer_inputs,
    };

    const PULSE_CONNECT_TIMEOUT: Duration = Duration::from_secs(2);
    const PULSE_DROP_TIMEOUT: Duration = Duration::from_millis(500);

    /// Active Linux audio output stream (pure-Rust PipeWire-Pulse/PulseAudio socket or runtime
    /// `dlopen("libasound.so.2")` ALSA PCM fallback).
    pub(crate) enum LinuxAudioStream {
        Pulse(#[allow(dead_code)] PulseAudioStream),
        AlsaDlopen { _stream: AlsaDlopenStream },
    }

    pub(crate) struct PulseAudioStream {
        // Drop order matters: delete `stream` before dropping `client`'s reactor.
        stream: Option<PlaybackStream>,
        mixer_slot: super::PulseMixerSlot<MixerState>,
        sync_delete_on_drop: AtomicBool,
        _client: Client,
    }

    impl Drop for PulseAudioStream {
        fn drop(&mut self) {
            self.mixer_slot.cancel();
            if let Some(stream) = self.stream.take() {
                if self.sync_delete_on_drop.load(Ordering::Acquire) {
                    // Never block indefinitely on an unresponsive PulseAudio/PipeWire socket (`A3-O1-2`).
                    let _ = super::run_bounded_drop("rbr-pulse-drop", PULSE_DROP_TIMEOUT, move || {
                        let _ = pollster::block_on(stream.delete());
                    });
                } else {
                    drop(stream);
                }
            }
        }
    }

    #[derive(Clone, Copy)]
    enum LinuxHostKind {
        PulseSocket,
        AlsaDlopen,
    }

    pub(crate) fn open_linux_output_stream(
        mixer: MixerState,
        shared_params: Arc<AtomicVehicleParams>,
        mailbox: Arc<AudioMailbox>,
    ) -> std::result::Result<(LinuxAudioStream, u32), (AudioError, Box<MixerState>)> {
        open_stream_across_hosts(
            [LinuxHostKind::PulseSocket, LinuxHostKind::AlsaDlopen],
            mixer,
            |kind, m| match kind {
                LinuxHostKind::PulseSocket => open_pulse_socket_stream(
                    m,
                    Arc::clone(&shared_params),
                    Arc::clone(&mailbox),
                ),
                LinuxHostKind::AlsaDlopen => open_alsa_dlopen_stream(
                    m,
                    Arc::clone(&shared_params),
                    Arc::clone(&mailbox),
                ),
            },
        )
    }

    fn connect_pulse_with_timeout() -> std::result::Result<(Client, u32), String> {
        let (tx, rx) = mpsc::channel();
        let _ = thread::Builder::new()
            .name("rbr-pulse-connect".to_string())
            .spawn(move || {
                let res = Client::from_env(c"rbr-forever")
                    .map_err(|e| format!("pulseaudio socket connect failed: {e}"))
                    .map(|client| {
                        let server_rate = pollster::block_on(client.server_info())
                            .ok()
                            .map(|info| info.sample_spec.sample_rate);
                        let sr = choose_linux_sample_rate(server_rate);
                        (client, sr)
                    });
                let _ = tx.send(res);
            });
        match rx.recv_timeout(PULSE_CONNECT_TIMEOUT) {
            Ok(res) => res,
            Err(_) => Err("pulseaudio socket connect timed out".to_string()),
        }
    }

    fn open_pulse_socket_stream(
        mut mixer: MixerState,
        shared_params: Arc<AtomicVehicleParams>,
        mailbox: Arc<AudioMailbox>,
    ) -> std::result::Result<(LinuxAudioStream, u32), (AudioError, Box<MixerState>)> {
        let (client, sample_rate) = match connect_pulse_with_timeout() {
            Ok(pair) => pair,
            Err(msg) => return Err((AudioError::Device(msg), Box::new(mixer))),
        };

        // Prepare DSP chains at the negotiated rate BEFORE exposing `mixer` to the audio callback,
        // and store it inside `Arc<Mutex<Option<MixerState>>>` + `canceled` flag so even if the
        // detached PulseAudio connect/uncork thread times out while still holding an `Arc` clone,
        // the caller ALWAYS recovers the exact prepared `MixerState` losslessly for ALSA fallback
        // (`A3-O1-2`).
        mixer.prepare(sample_rate as f32);
        let mixer_slot = super::PulseMixerSlot::new(mixer);
        let recover_slot = |slot: &super::PulseMixerSlot<MixerState>,
                            msg: String|
         -> (AudioError, Box<MixerState>) {
            let recovered = slot.cancel_and_recover().unwrap_or_else(|| {
                MixerState::new(
                    sample_rate as f32,
                    crate::EngineSynth::load_for_car(std::path::Path::new(""), ""),
                    [None, None, None],
                    [None, None, None],
                )
            });
            (AudioError::Device(msg), Box::new(recovered))
        };

        let (target_length, minimum_request_length) = pulse_buffer_bytes(sample_rate, 2, 4);
        let mut props = Props::new();
        props.set(Prop::MediaName, CString::new("Richard Burns Rally").unwrap());
        props.set(Prop::MediaRole, CString::new("game").unwrap());
        let params = PlaybackStreamParams {
            sample_spec: SampleSpec {
                format: SampleFormat::Float32Le,
                channels: 2,
                sample_rate,
            },
            channel_map: ChannelMap::new([
                ChannelPosition::FrontLeft,
                ChannelPosition::FrontRight,
            ]),
            buffer_attr: BufferAttr {
                max_length: u32::MAX,
                target_length,
                pre_buffering: u32::MAX,
                minimum_request_length,
                ..Default::default()
            },
            props,
            flags: StreamFlags {
                start_corked: true,
                adjust_latency: true,
                ..Default::default()
            },
            ..Default::default()
        };

        let cb_slot = mixer_slot.clone_handle();
        let callback = move |buf: &mut [u8]| {
            let mixed = cb_slot.try_with_active(|m| {
                sync_mixer_inputs(m, &shared_params, &mailbox);
                mix_into_f32_le_bytes_zero_alloc(m, buf, 2);
            });
            if !mixed {
                buf.fill(0);
            }
            buf.len()
        };
        let (tx, rx) = mpsc::channel();
        let client_for_create = client.clone();
        let create_slot = mixer_slot.clone_handle();
        let _ = thread::Builder::new()
            .name("rbr-pulse-open".to_string())
            .spawn(move || {
                let r = pollster::block_on(client_for_create.create_playback_stream(
                    params,
                    callback.as_playback_source(),
                ))
                .map_err(|e| format!("pulseaudio create_playback_stream failed: {e}"));
                if create_slot.is_canceled() {
                    drop(r);
                    return;
                }
                let _ = tx.send(r);
            });
        let stream = match rx.recv_timeout(PULSE_CONNECT_TIMEOUT) {
            Ok(Ok(s)) => s,
            Ok(Err(e)) => return Err(recover_slot(&mixer_slot, e)),
            Err(_) => {
                return Err(recover_slot(
                    &mixer_slot,
                    "pulseaudio create_playback_stream timed out".to_string(),
                ));
            }
        };

        // Timeout-guard `uncork()` as well (`A3-O1-2`): move `stream` into a bounded worker thread
        // and return it on success so an unresponsive server cannot block fallback to ALSA.
        let (utx, urx) = mpsc::channel();
        let uncork_slot = mixer_slot.clone_handle();
        let _ = thread::Builder::new()
            .name("rbr-pulse-uncork".to_string())
            .spawn(move || {
                let res = pollster::block_on(stream.uncork())
                    .map(|()| stream)
                    .map_err(|e| format!("pulseaudio uncork failed: {e}"));
                if uncork_slot.is_canceled() {
                    drop(res);
                    return;
                }
                let _ = utx.send(res);
            });
        let stream = match urx.recv_timeout(PULSE_CONNECT_TIMEOUT) {
            Ok(Ok(s)) => s,
            Ok(Err(e)) => return Err(recover_slot(&mixer_slot, e)),
            Err(_) => {
                return Err(recover_slot(
                    &mixer_slot,
                    "pulseaudio uncork timed out".to_string(),
                ));
            }
        };

        Ok((
            LinuxAudioStream::Pulse(PulseAudioStream {
                stream: Some(stream),
                mixer_slot,
                sync_delete_on_drop: AtomicBool::new(true),
                _client: client,
            }),
            sample_rate,
        ))
    }

    // =========================================================================
    // Runtime `dlopen("libasound.so.2")` ALSA PCM fallback (0 build-time headers)
    // =========================================================================

    const RTLD_NOW: c_int = 0x0002;
    const RTLD_LOCAL: c_int = 0x0000;
    const SND_PCM_STREAM_PLAYBACK: c_int = 0;
    const SND_PCM_FORMAT_S16_LE: c_int = 2;
    const SND_PCM_FORMAT_FLOAT_LE: c_int = 14;
    const SND_PCM_ACCESS_RW_INTERLEAVED: c_int = 3;
    const ALSA_CHUNK_FRAMES: usize = 256;

    type SndPcmOpenFn =
        unsafe extern "C" fn(*mut *mut c_void, *const c_char, c_int, c_int) -> c_int;
    type SndPcmSetParamsFn =
        unsafe extern "C" fn(*mut c_void, c_int, c_int, c_uint, c_uint, c_int, c_uint) -> c_int;
    type SndPcmWriteiFn = unsafe extern "C" fn(*mut c_void, *const c_void, c_ulong) -> c_long;
    type SndPcmRecoverFn = unsafe extern "C" fn(*mut c_void, c_int, c_int) -> c_int;
    type SndPcmDropFn = unsafe extern "C" fn(*mut c_void) -> c_int;
    type SndPcmCloseFn = unsafe extern "C" fn(*mut c_void) -> c_int;

    unsafe extern "C" {
        fn dlopen(filename: *const c_char, flags: c_int) -> *mut c_void;
        fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
        fn dlclose(handle: *mut c_void) -> c_int;
    }

    #[derive(Clone, Copy)]
    enum AlsaPcmFormat {
        Float32Le,
        S16Le,
    }

    struct AlsaRuntimeLib {
        handle: *mut c_void,
        pcm_open: SndPcmOpenFn,
        pcm_set_params: SndPcmSetParamsFn,
        pcm_writei: SndPcmWriteiFn,
        pcm_recover: SndPcmRecoverFn,
        pcm_drop: SndPcmDropFn,
        pcm_close: SndPcmCloseFn,
    }

    // SAFETY: `AlsaRuntimeLib` holds an immutable process-wide `dlopen` handle and function
    // pointers loaded once at probe time and closed exclusively on Drop.
    unsafe impl Send for AlsaRuntimeLib {}

    impl Drop for AlsaRuntimeLib {
        fn drop(&mut self) {
            if !self.handle.is_null() {
                // SAFETY: `handle` was returned by a matching `dlopen`.
                unsafe {
                    let _ = dlclose(self.handle);
                }
            }
        }
    }

    impl AlsaRuntimeLib {
        fn load() -> std::result::Result<Self, String> {
            let mut handle = std::ptr::null_mut();
            for name in [c"libasound.so.2", c"libasound.so"] {
                // SAFETY: `name` is a valid static NUL-terminated C string.
                let h = unsafe { dlopen(name.as_ptr(), RTLD_NOW | RTLD_LOCAL) };
                if !h.is_null() {
                    handle = h;
                    break;
                }
            }
            if handle.is_null() {
                return Err("libasound.so.2 unavailable".to_string());
            }

            let resolve = |sym: &CStr| -> std::result::Result<*mut c_void, String> {
                // SAFETY: `handle` is valid and `sym` is a valid static NUL-terminated C string.
                let ptr = unsafe { dlsym(handle, sym.as_ptr()) };
                if ptr.is_null() {
                    Err(format!("missing libasound symbol {:?}", sym))
                } else {
                    Ok(ptr)
                }
            };

            let loaded = (|| -> std::result::Result<Self, String> {
                let pcm_open: SndPcmOpenFn =
                    // SAFETY: ALSA ABI signature for `snd_pcm_open`.
                    unsafe { std::mem::transmute(resolve(c"snd_pcm_open")?) };
                let pcm_set_params: SndPcmSetParamsFn =
                    // SAFETY: ALSA ABI signature for `snd_pcm_set_params`.
                    unsafe { std::mem::transmute(resolve(c"snd_pcm_set_params")?) };
                let pcm_writei: SndPcmWriteiFn =
                    // SAFETY: ALSA ABI signature for `snd_pcm_writei`.
                    unsafe { std::mem::transmute(resolve(c"snd_pcm_writei")?) };
                let pcm_recover: SndPcmRecoverFn =
                    // SAFETY: ALSA ABI signature for `snd_pcm_recover`.
                    unsafe { std::mem::transmute(resolve(c"snd_pcm_recover")?) };
                let pcm_drop: SndPcmDropFn =
                    // SAFETY: ALSA ABI signature for `snd_pcm_drop`.
                    unsafe { std::mem::transmute(resolve(c"snd_pcm_drop")?) };
                let pcm_close: SndPcmCloseFn =
                    // SAFETY: ALSA ABI signature for `snd_pcm_close`.
                    unsafe { std::mem::transmute(resolve(c"snd_pcm_close")?) };
                Ok(Self {
                    handle,
                    pcm_open,
                    pcm_set_params,
                    pcm_writei,
                    pcm_recover,
                    pcm_drop,
                    pcm_close,
                })
            })();

            if loaded.is_err() {
                // SAFETY: `handle` was opened above and not transferred on error.
                unsafe {
                    let _ = dlclose(handle);
                }
            }
            loaded
        }
    }

    struct AlsaPcmHandle {
        lib: AlsaRuntimeLib,
        pcm: *mut c_void,
    }

    // SAFETY: `AlsaPcmHandle` is owned exclusively by one thread at a time (opened on caller,
    // moved into the dedicated ALSA writer thread, and closed there before exit).
    unsafe impl Send for AlsaPcmHandle {}

    impl Drop for AlsaPcmHandle {
        fn drop(&mut self) {
            if !self.pcm.is_null() {
                // SAFETY: `pcm` was opened by `snd_pcm_open` using `self.lib`.
                unsafe {
                    let _ = (self.lib.pcm_drop)(self.pcm);
                    let _ = (self.lib.pcm_close)(self.pcm);
                }
                self.pcm = std::ptr::null_mut();
            }
        }
    }

    pub(crate) struct AlsaDlopenStream {
        shutdown: Arc<AtomicBool>,
        worker: Option<JoinHandle<()>>,
    }

    impl Drop for AlsaDlopenStream {
        fn drop(&mut self) {
            self.shutdown.store(true, Ordering::Release);
            if let Some(handle) = self.worker.take() {
                let _ = handle.join();
            }
        }
    }

    fn probe_alsa_pcm() -> std::result::Result<(AlsaPcmHandle, AlsaPcmFormat, u32), String> {
        let lib = AlsaRuntimeLib::load()?;
        let candidates = [
            (AlsaPcmFormat::Float32Le, SND_PCM_FORMAT_FLOAT_LE, 48_000u32),
            (AlsaPcmFormat::S16Le, SND_PCM_FORMAT_S16_LE, 48_000u32),
            (AlsaPcmFormat::S16Le, SND_PCM_FORMAT_S16_LE, 44_100u32),
        ];
        let mut last_err = String::from("no usable ALSA PCM playback device");
        for dev in [c"pipewire", c"pulse", c"default"] {
            let mut pcm = std::ptr::null_mut();
            // SAFETY: `pcm` out-pointer and `dev` C string are valid.
            let rc = unsafe { (lib.pcm_open)(&mut pcm, dev.as_ptr(), SND_PCM_STREAM_PLAYBACK, 0) };
            if rc < 0 || pcm.is_null() {
                last_err = format!("snd_pcm_open({dev:?}) failed ({rc})");
                continue;
            }
            for (fmt_kind, alsa_fmt, rate) in candidates {
                // SAFETY: `pcm` is an open ALSA playback handle.
                let set_rc = unsafe {
                    (lib.pcm_set_params)(
                        pcm,
                        alsa_fmt,
                        SND_PCM_ACCESS_RW_INTERLEAVED,
                        2,
                        rate,
                        1,
                        25_000,
                    )
                };
                if set_rc == 0 {
                    return Ok((AlsaPcmHandle { lib, pcm }, fmt_kind, rate));
                }
                last_err = format!("snd_pcm_set_params({dev:?}, {rate}Hz) failed ({set_rc})");
            }
            // SAFETY: close handle that failed parameter negotiation before trying next device.
            unsafe {
                let _ = (lib.pcm_close)(pcm);
            }
        }
        Err(last_err)
    }

    fn open_alsa_dlopen_stream(
        mixer: MixerState,
        shared_params: Arc<AtomicVehicleParams>,
        mailbox: Arc<AudioMailbox>,
    ) -> std::result::Result<(LinuxAudioStream, u32), (AudioError, Box<MixerState>)> {
        let (pcm_handle, fmt_kind, sample_rate) = match probe_alsa_pcm() {
            Ok(v) => v,
            Err(msg) => return Err((AudioError::Device(msg), Box::new(mixer))),
        };
        let shutdown = Arc::new(AtomicBool::new(false));
        let mut pcm_slot = Some(pcm_handle);

        open_stream_with(
            mixer,
            sample_rate,
            |cb_mixer| {
                let pcm_handle = pcm_slot
                    .take()
                    .ok_or_else(|| "ALSA PCM handle already consumed".to_string())?;
                let stop_flag = Arc::clone(&shutdown);
                let worker = thread::Builder::new()
                    .name("rbr-alsa-out".to_string())
                    .spawn(move || {
                        let mut f32_buf = [0.0f32; ALSA_CHUNK_FRAMES * 2];
                        let mut i16_buf = [0i16; ALSA_CHUNK_FRAMES * 2];
                        while !stop_flag.load(Ordering::Acquire) {
                            let (data_ptr, frames_to_write) = match fmt_kind {
                                AlsaPcmFormat::Float32Le => {
                                    if let Ok(mut m) = cb_mixer.try_lock() {
                                        sync_mixer_inputs(&mut m, &shared_params, &mailbox);
                                        m.mix_interleaved(&mut f32_buf, 2);
                                    } else {
                                        f32_buf.fill(0.0);
                                    }
                                    (f32_buf.as_ptr().cast::<c_void>(), ALSA_CHUNK_FRAMES)
                                }
                                AlsaPcmFormat::S16Le => {
                                    if let Ok(mut m) = cb_mixer.try_lock() {
                                        sync_mixer_inputs(&mut m, &shared_params, &mailbox);
                                        mix_into_i16_zero_alloc(&mut m, &mut i16_buf, 2);
                                    } else {
                                        i16_buf.fill(0);
                                    }
                                    (i16_buf.as_ptr().cast::<c_void>(), ALSA_CHUNK_FRAMES)
                                }
                            };

                            let mut written = 0usize;
                            while written < frames_to_write && !stop_flag.load(Ordering::Acquire) {
                                let byte_stride = match fmt_kind {
                                    AlsaPcmFormat::Float32Le => 8usize,
                                    AlsaPcmFormat::S16Le => 4usize,
                                };
                                // SAFETY: `written < frames_to_write`, pointer stays within stack buffer.
                                let ptr = unsafe {
                                    data_ptr.cast::<u8>().add(written * byte_stride).cast::<c_void>()
                                };
                                let rem = (frames_to_write - written) as c_ulong;
                                // SAFETY: `pcm_handle.pcm` is open and buffer holds `rem` stereo frames.
                                let rc = unsafe { (pcm_handle.lib.pcm_writei)(pcm_handle.pcm, ptr, rem) };
                                if rc >= 0 {
                                    let n = (rc as usize).min(frames_to_write - written);
                                    if n == 0 {
                                        break;
                                    }
                                    written += n;
                                } else {
                                    // SAFETY: attempt standard ALSA xrun/suspend recovery (`silent = 1`).
                                    let rec = unsafe {
                                        (pcm_handle.lib.pcm_recover)(pcm_handle.pcm, rc as c_int, 1)
                                    };
                                    if rec < 0 {
                                        return;
                                    }
                                }
                            }
                        }
                        // `pcm_handle` drops here on the worker thread cleanly (`snd_pcm_drop` + `close`).
                        drop(pcm_handle);
                    })
                    .map_err(|e| format!("failed to spawn ALSA audio thread: {e}"))?;
                Ok::<_, String>(LinuxAudioStream::AlsaDlopen {
                    _stream: AlsaDlopenStream {
                        shutdown,
                        worker: Some(worker),
                    },
                })
            },
            |_| Ok::<(), String>(()),
        )
    }
}

#[cfg(target_os = "linux")]
pub(crate) use platform::{LinuxAudioStream, open_linux_output_stream};

/// Cross-platform timeout-safe mixer ownership slot used by `open_pulse_socket_stream` (`A3-O1-2`,
/// `A3-R1-4`): even when a detached worker still holds a cloned handle, `cancel_and_recover`
/// marks the slot canceled so callbacks immediately output silence and extracts the exact state `T`.
#[cfg(any(target_os = "linux", test))]
pub(crate) struct PulseMixerSlot<T> {
    slot: std::sync::Arc<std::sync::Mutex<Option<T>>>,
    canceled: std::sync::Arc<std::sync::atomic::AtomicBool>,
}

#[cfg(any(target_os = "linux", test))]
impl<T> PulseMixerSlot<T> {
    pub(crate) fn new(value: T) -> Self {
        Self {
            slot: std::sync::Arc::new(std::sync::Mutex::new(Some(value))),
            canceled: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
        }
    }

    pub(crate) fn clone_handle(&self) -> Self {
        Self {
            slot: std::sync::Arc::clone(&self.slot),
            canceled: std::sync::Arc::clone(&self.canceled),
        }
    }

    pub(crate) fn cancel(&self) {
        self.canceled
            .store(true, std::sync::atomic::Ordering::Release);
    }

    pub(crate) fn is_canceled(&self) -> bool {
        self.canceled.load(std::sync::atomic::Ordering::Acquire)
    }

    pub(crate) fn try_with_active<F>(&self, f: F) -> bool
    where
        F: FnOnce(&mut T),
    {
        if !self.is_canceled()
            && let Ok(mut guard) = self.slot.try_lock()
            && let Some(val) = guard.as_mut()
        {
            f(val);
            return true;
        }
        false
    }

    pub(crate) fn cancel_and_recover(&self) -> Option<T> {
        self.cancel();
        self.slot
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .take()
    }
}

/// Runs a potentially blocking cleanup operation (`PlaybackStream::delete()`) on a named thread
/// bounded by `timeout` (`A3-O1-2`, `A3-R1-4`), returning `true` if cleanup completed in time.
#[cfg(any(target_os = "linux", test))]
pub(crate) fn run_bounded_drop<F>(thread_name: &str, timeout: std::time::Duration, work: F) -> bool
where
    F: FnOnce() + Send + 'static,
{
    let (tx, rx) = std::sync::mpsc::channel();
    let spawned = std::thread::Builder::new()
        .name(thread_name.to_string())
        .spawn(move || {
            work();
            let _ = tx.send(());
        });
    spawned.is_ok() && rx.recv_timeout(timeout).is_ok()
}

#[cfg(test)]
mod timeout_slot_tests {
    use super::{PulseMixerSlot, run_bounded_drop};
    use std::sync::{Arc, Condvar, Mutex};
    use std::time::Duration;

    #[test]
    fn outer_r1_a3_pulse_timeout_slot_recovers_state_while_worker_holds_arc() {
        let slot = PulseMixerSlot::new(vec![42u32, 99u32]);
        // Simulate a hung PulseAudio open/uncork callback still holding a cloned handle.
        let worker_handle = slot.clone_handle();

        let mut mutated = false;
        assert!(worker_handle.try_with_active(|v| {
            v.push(7);
            mutated = true;
        }));
        assert!(mutated);

        let recovered = slot.cancel_and_recover();
        assert_eq!(
            recovered,
            Some(vec![42u32, 99u32, 7u32]),
            "PulseMixerSlot::cancel_and_recover must extract exact state even while worker holds clone"
        );
        assert!(worker_handle.is_canceled());
        assert!(
            !worker_handle.try_with_active(|_| panic!("canceled callback must not run")),
            "canceled PulseMixerSlot must reject callback access"
        );

        // A3-R1-4: bounded drop helper returns `true` for prompt cleanup and `false` on hung socket.
        assert!(run_bounded_drop("rbr-pulse-drop-test-ok", Duration::from_millis(200), || {}));
        let gate = Arc::new((Mutex::new(false), Condvar::new()));
        let gate_bg = Arc::clone(&gate);
        let finished = run_bounded_drop("rbr-pulse-drop-test-hang", Duration::from_millis(25), move || {
            let (lock, cv) = &*gate_bg;
            let mut done = lock.lock().unwrap();
            while !*done {
                done = cv.wait(done).unwrap();
            }
        });
        assert!(
            !finished,
            "run_bounded_drop must return false when stream.delete() hangs past timeout"
        );
        let (lock, cv) = &*gate;
        *lock.lock().unwrap() = true;
        cv.notify_all();
    }

    #[test]
    fn full_game_outer_r1_a3a_7_zero_channel_zero_alloc_clears_buffer() {
        let eng = crate::engine_synth::EngineSynth::load_for_car(
            std::path::Path::new("nonexistent"),
            "synthetic",
        );
        let mut mixer = crate::mixer::MixerState::new(48_000.0, eng, [None, None, None], [None, None, None]);
        let mut raw_bytes = vec![0xA5u8; 64];
        super::mix_into_f32_le_bytes_zero_alloc(&mut mixer, &mut raw_bytes, 0);
        assert!(
            raw_bytes.iter().all(|&b| b == 0),
            "channels==0 must silence raw f32 byte buffer instead of retaining stale bytes"
        );
        let mut raw_i32 = vec![0x5555_5555i32; 16];
        crate::mix_into_i32_zero_alloc(&mut mixer, &mut raw_i32, 0);
        assert!(
            raw_i32.iter().all(|&s| s == 0),
            "channels==0 must silence i32 PCM buffer instead of retaining stale samples"
        );
    }
}
