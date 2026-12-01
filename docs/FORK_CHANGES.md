# Fork Changes

**Farlink minirtc** is a modified version of **minirtc** (<https://github.com/kunkundi/minirtc>),
forked at upstream base commit `c3b26b8`. Fork modification date range: **2026-11-25 – 2026-11-30**.

This file is the prominent notice of modification required by the GNU Lesser General
Public License v3 §5(a) (which inherits the same clause from the GNU General Public
License v3). It records that this work has been modified relative to the upstream project,
gives the relevant dates, and summarizes the nature of the changes. The authoritative,
line-level detail is the git history of this repository (fork commits are prefixed
`[feat]` / `[fix]` / `[chore]` / `[test]`).

## Summary of modifications

The fork extends upstream minirtc in these independent areas:

- Desktop clients can change the recurring-gap video reserve for a connected peer with `MiniRtcSetVideoGapCompensation`. Disabling it removes the reserve from queued frame deadlines while preserving the base jitter delay.
- The signaling login no longer negotiates a public announcement catalog. The catalog cache, parser and `MiniRtcSetAnnouncementCacheDirectory` API have been removed.

- The video receiver acknowledges late RTP arrivals in congestion feedback even after discarding their frame. It also acknowledges negotiated repair packets when local FEC decoding is off. Only packets received on the network contribute to this feedback.

- **Desktop scheduling** — codec writes run with submitted frames and ignore small, brief bitrate changes; significant decreases and lower user caps take effect on the next frame. The allocator reserves measured outbound data in place of the binary 10% activity reserve. Direct steady-state probes take one bounded step and respect settled loss; startup probing is unchanged. Network statistics count actual video RTP arrivals, excluding locally reconstructed packets, and normalize throughput by elapsed report time.

- **High frame-rate capture/encode** — frame-rate tiers beyond 60 fps (30/60/90/120/144),
  a GPU-native CVPixelBuffer scaler for the macOS send path, encoder-throughput-driven
  adaptation, and per-cause frame-drop counters on the public traffic-stats struct.
- **Relative-mouse input transport** — the channel support used by the controller-side
  relative-mouse / game mode.
- **Bounded audio jitter buffer** — a receive-side jitter buffer with reorder absorption
  for the Opus audio path.
- **Adaptive video playout (jitter) buffer (D4)** — an RTP-anchored minimum-arrival
  scheduler on the video receive path that re-times completed-frame delivery to absorb
  network jitter instead of displaying it as frozen-and-bursting video. Zero-jitter
  links converge to zero added delay. Frames retain decode order even when a lower
  jitter target or a re-anchored clock gives a newer frame an earlier deadline.
  Continuous playback keeps its original time base across RTP timestamp wraps.
  When delivery repeatedly stops mid-motion, the receiver gradually builds
  enough playout delay to cover the observed interruption (up to 120 ms).
  An isolated outage adds no reserve. It drains after 1.5 s without recurrence.
  `MINIRTC_GAP_RESERVE=0` disables this additional delay for latency-sensitive sessions.
  `MINIRTC_GAP_SLACK_MS` sets how many milliseconds of a recurring gap the
  receiver leaves uncovered (0–32). More slack reduces input feedback delay.
  Network timing uses frame assembly timestamps, and recovery of
  later packets cannot skip release of already assembled, due frames.
  The optional window estimator subtracts the live window's minimum offset so
  a steady change in path delay is not mistaken for persistent jitter.
  `MINIRTC_TRACE_VIDEO_GAPS=1` logs capture, assembly and decode-admission
  intervals for gaps of at least 45 ms at the receiver's assembly queue exit.
  Superseded deltas drop only behind a complete newer keyframe. Controlled by
  `MiniRtcParams::disable_video_jitter_buffer` and reported through the
  `video_target_delay_ms`/`audio_target_delay_ms` traffic-stats fields.
  The target-delay estimator ships in two shapes: the legacy RFC3550-style
  EWMA estimator remains the shipping default in exactly its wave-4 D4
  behavior, and a sliding-window p95 jitter estimator is available strictly
  as an opt-in (`MINIRTC_PLAYOUT_ESTIMATOR=window`; unset or any other value
  keeps the legacy estimator). The opt-in exists because same-binary A/B
  measured cadence parity rather than a net win, at +3-6 ms median latency
  cost on typical WAN — parity does not justify a silent default change.
- A fully assembled keyframe can restart a stream with older packets still
  missing. The receiver retires only NACKs through the admitted keyframe.
- On Windows, the hardware Media Foundation encoder copies retained CPU NV12
  frames straight into its input sample. CPU rescaling and OpenH264 fallback
  continue to accept packed input.
- **0 Hz screenshare (D5)** — an allocation-free static-frame detector that suppresses
  redundant capture/encode of unchanged screen content down to 0 Hz with a low-rate
  heartbeat, recovering instantly on the first changed frame.
- **Loss-aware media recovery (D3)** — binary-band loss-aware RTX suppression with a
  per-packet cap, a continuous 1%-quantized FEC protection curve with a 35% heavy-loss
  ceiling, and an FIR minimum-interval throttle (hard floor plus a bounded bypass).
- **48 kHz stereo Opus with DTX (D11)** — backward-compatible SDP negotiation of
  two-channel Opus at 96 kbps with OPUS_APPLICATION_AUDIO, falling back to the legacy
  mono 32 kbps VOIP shape when either peer does not advertise stereo.
- **Hardware encoder cold-start priming (macOS)** — a once-per-process minimal
  hardware VideoToolbox session created on a worker thread at transport setup so
  the ~337 ms one-time encoder-subsystem cold start overlaps connection setup
  instead of serializing inside the first frame's encode task; gated on hardware
  acceleration so software-encoded sessions never pay it.
- **Dynamic FPS-cap degradation ladder (D6a)** — a per-stream frame-rate cap that
  steps down 144/120→96→60→48 *before* spatial resolution is touched, so high-FPS
  screen content preserves native pixels under bandwidth pressure. The cap is
  enforced at admission (cadence + rate-control dropper) and judged against the
  effective cap rather than the configured ceiling; a proactive bandwidth-mapping
  trade recomputes the affordable resolution at the lower bitrate coefficient
  (∝ sqrt(fps/30)) instead of locking in a low resolution at full frame rate.
  Step-up is gated on native-resolution recovery to avoid oscillation. Codec rate
  updates are posted to the encode queue outside the transport lock to avoid an
  ABBA deadlock against the encoder output callback. Env-gated by
  `MINIRTC_FPS_CAP_LADDER` (default on; `=0` restores the static cap for A/B).
- **4 MiB UDP socket buffers (D7a)** — the bundled libnice is patched to request
  4 MiB send/receive socket buffers (best-effort, clamped by the OS rmem/wmem
  ceiling) instead of the small defaults, reducing kernel-level packet drops on
  high-bitrate high-frame-rate LAN/WAN sessions.
- **macOS hardware HEVC 4:4:4 10-bit true color (D10)** — end-to-end support for
  chroma-format negotiation and encode/decode of 4:4:4 10-bit HEVC on Apple
  Silicon. Chroma is negotiated at connection time via a new SDP attribute
  (`a=x-minirtc-video-444:1`); when either peer does not advertise it the stream
  falls back to 4:2:0. The emitted Sequence Parameter Set is parsed at runtime
  (`hevc_sps_chroma.h`) to verify the effective chroma format with a fallback
  chain, and the VideoToolbox encoder/decoder plus the CVPixelBuffer scaler carry
  the extended pixel formats. Default remains 4:2:0.
- **High-bitrate ceiling (D2)** — the network/encoder bitrate ceilings are
  raised from 20/30 Mbps to 80/100 Mbps so crisp 4K60, high-frame-rate and
  4:4:4 10-bit sessions are no longer throttled below what a clean LAN or
  fast WAN can carry. The ceiling is a limit, not a target: congestion control
  still discovers the real path capacity, so constrained links are unaffected.
  Every consumer of the retired compile-time constants — the congestion-control
  initial `TargetRateConstraints.max_data_rate`, the probe controller's
  fallback maximum, the web QoS estimator clamps, the encoder backends'
  default max bitrate, and the `MiniRtcUpdateVideoBitrateLimit` acceptance
  bound — now resolves one process-wide value. Exact same-binary A/B of the
  old and new ceilings is available through the
  `MINIRTC_MAX_NETWORK_BITRATE_BPS` / `MINIRTC_MAX_ENCODER_BITRATE_BPS`
  environment overrides (values in [1M, 500M] replace the default; anything
  else keeps it). The direct/relay start-bitrate validation range follows the
  same ceiling, and `CongestionControl::SetMaxTargetBitrate` is pinned by a
  unit test to propagate into the live `max_data_rate_` rather than only the
  probe allocation. The direct-path start bitrate default is raised from
  2.5 Mbps to 8 Mbps (probing kept on) — measured equal-or-smoother than the
  2.5 Mbps start on a constrained 4 Mbps WAN across every aggregate metric,
  while ending the low-quality opening seconds on fast LANs; the relay start
  stays at the conservative 1.5 Mbps.
- **Wave-5A low-latency data path** — the interactive/transport latency overhaul:
  - `RingBuffer` is now a mutex-guarded MPMC bounded queue (upstream had zero
    synchronization across producer/consumer threads — an MPMC stress lost
    29225/40000 packets with 401 duplicates) plus a `Data` type-punning UB fix
    and rule-of-five correctness; TSan-clean.
  - KCP data channels flush immediately: `ikcp_flush` right after `ikcp_send`
    and after `ikcp_input`/`ikcp_recv`, nodelay interval tightened to 5 ms, and
    `KcpUpdateTimer::ProcessDelayHintMs` feeds `ikcp_check` deadlines into the
    run loop (try_lock, never blocking). `RtpDataSender::Enqueue` wakes the
    sender thread via `RequestProcess`, so datagrams hit the socket in ~15 µs
    instead of up to 5 ms of poll latency (drain cap 10 → 256).
  - The pacer runs at sub-millisecond precision: hold-back tightened
    5 ms/3 pkts → 500 µs/1 pkt, microsecond process scheduling with a 100 µs
    spin floor, a direct-path burst interval of half the frame interval
    (8 ms @60fps, clamped 5–10, `MINIRTC_DIRECT_BURST_MS` override) replacing
    the fixed 40 ms batching, an RTX fast lane capping debt-imposed wait at one
    burst interval, and a Sunshine-derived FEC minimum-parity floor
    (ratio > 0 ⇒ ≥ 1 repair per flushed block, ≥ 2 at implied loss ≳ 3%).
  - Measured on an in-process loopback link (`tests/data_channel_latency_test`):
    reliable one-way p50 9309 µs → 15–24 µs, RTT p50 18285 µs → 40–69 µs, with
    500/500 in-order delivery under 20 ms RTT + 2% loss.
- **Wave-5B visual quality & decoder** — the crisp-static-frame and
  encode/decode-quality overhaul:
  - Crisp Static Frame Refresh: a new `ZeroHzFrameDetector::Verdict::kQualityRefresh`
    issued exactly once per settle (never looping while static, re-arming only on
    fresh motion) drives a high-budget P-frame refinement pass so static text/sharp
    UI converges to near-lossless quality without a keyframe storm.
  - Sunshine-derived VideoToolbox rate control: `DataRateLimits` is omitted
    entirely under `EnableLowLatencyRateControl` (the hard per-frame ceiling
    starved static-content refinement), GOP is infinite with on-demand keyframes
    for screen content, `EnableLTR=false`. Measured `tests/vt_crisp_refresh_quality_test`:
    +4.4 dB early-static H.264 PSNR, +1.3 dB HEVC.
  - Decoder: `kVTDecompressionPropertyKey_RealTime` on the decode session and a
    single-pass zero-intermediate-copy `CMBlockBuffer` assembly path.
- **Wave-6A zero-hop inline decode & zero-copy reassembly** — the video decode
  pipeline loses its remaining queue hop and its last redundant copy:
  - Inline VideoToolbox decode admission: steady-state frames submit directly
    into the VT decode session from the network thread
    (`CanDecodeInline`/`TryDecodeInline`, try_lock-gated, parameter-set byte
    comparison; session creation/recovery stays on `task_queue_decode_`),
    removing the task-queue hop entirely for the common path. Exact
    `kMaxDecodeBacklog=2` admission with keyframe-recovery bypass, a per-stream
    `on_worker` ordering counter, and playout-burst release-time re-admission
    through `deferred_playout_` (a new keyframe supersedes leading deferred
    deltas). `MINIRTC_INLINE_DECODE=0` forces the legacy hop for same-binary A/B.
  - Single-copy RTP reassembly: H.265 single/FU, H.264 single-NAL/FU-A and AV1
    assemble directly into one capacity-allocated `ReceivedFrame` write buffer
    instead of a copy chain (`Size()==0` until the `SetSize` seal; dead
    `nv12_data_`/`EnsureFrameBufferCapacity`/`incomplete_frame_list_` removed).
  - End-to-end BT.709 color: the decoder natively requests `420f` full-range
    output, and the encoder propagates the input matrix onto the
    VTCompressionSession color properties once per session (input attachments
    never reach the VUI; session properties emit primaries/transfer/matrix),
    so BT.709 capture round-trips Y=0/2/253/255 unclamped in both H.264 and HEVC.
- **Wave-6B wide-block RS-FEC & FEC-aware NACK** — loss recovery scales to
  keyframe-sized bursts:
  - Wide-block NEON GF(256) Reed-Solomon: fast-path caps raised to
    `k <= 48, r <= 16` (credit/burst ceilings 4800 → 24000 bytes), negotiated
    via a new `a=x-minirtc-fec-wide:48-16` SDP attribute echoed in the answer
    only when offered. The coefficient matrix is width-independent, so legacy
    `rs-v1` blocks (`k <= 16, r <= 4`) produce bit-for-bit identical repair
    bytes regardless of wide mode — legacy peers fall back losslessly.
    Measured on Apple Silicon: a 45-packet keyframe burst unrecoverable under
    legacy 16/4 (0/10 trials) is recovered 10/10 bit-exact under wide 48/16,
    hot-cache encode ~36 µs / decode ~41 µs per block.
  - FEC-aware NACK hold-off: `NackRequester::SetFecActive` (wired from
    `RtpVideoReceiver::SetFecEnabled`) extends the first-NACK hold-off to
    clamp(rtt/3, 6, 12) ms for isolated 1–2 packet gaps while FEC is active so
    in-flight repairs satisfy the loss before a redundant RTX fires, while
    burst losses (missing run >= 3) bypass the hold-off entirely.
- **Wave-7 send-path correctness & observability** — the native-frame
  materialization seal and the Windows send-side observability overhaul:
  - Native-frame materialization `SetSize()` seal fix: the Wave-6A capacity
    constructor intentionally leaves `Size()==0` until an explicit
    `SetSize()` seal, but three decode/materialize paths either sealed too
    early or never sealed at all. `RawFrame` now seals only after the CPU
    copy succeeds (`src/frame/raw_frame.h`), the D3D11/WMF decoder publishes
    the logical size exactly once after the copy *and* the staging-texture
    unmap complete instead of before the copy
    (`src/media/video/decode/wmf/d3d11_video_decoder.cpp`), and the Harmony
    decoder seals only after the I420→NV12 conversion succeeds
    (`src/media/video/decode/harmony/harmony_video_decoder.cpp`). Sealing
    early exposed partial pixels as valid frames; never sealing discarded
    every frame. Verified by `native_frame_materialization_test`.
  - `peer_connection.h` C++20/MSVC fix: the anonymous `typedef struct {…}`
    is ill-formed under C++20 rules and rejected by MSVC; the tag is now
    named `PeerConnectionParams` with zero behaviour change.
  - Video send-stage funnel counters & 5 s stall detector
    (`src/transport/ice_transport_controller.{h,cpp}`,
    `src/transport/ice_transport.cpp`): every video frame is now accounted
    at each admission stage (paused / bitrate / not-ready / cadence /
    rate-control / pacer / encode-queue / zero-hz / task-generation /
    task-not-ready / codec-create / materialize / scale) plus encode calls,
    encode failures and encode callbacks, emitted once per stream at session
    teardown as a machine-readable funnel. A monotonic encoder-eligible
    watermark — restarted whenever frames die at a guard that is not the
    encoder's fault — arms a one-shot stall WARN when a stream has submitted
    frames but produced zero encode output for 5 continuous seconds, making
    a silent zero-encoded session decidable. Transport role in the session
    summary now derives from `video_send_frames_in` (frames actually offered
    to the encoder) rather than `frames_encoded` or stream configuration, so
    a host whose encoder rejects every frame is still correctly labelled a
    sender.
  - WMF encoder admission/init observability
    (`src/media/video/encode/wmf/wmf_video_encoder.cpp`): `Initialize()`
    failure now keeps the HRESULT in a release-mode WARN (previously the
    per-MFT Configure detail was DEBUG-only and invisible in release), and
    the admission guard plus the not-initialized reject path keep atomic
    consecutive-reject streak counters that log the first reject and every
    300th thereafter with full frame/geometry context, resetting on any
    accepted frame.
  - New tests: `native_frame_materialization_test` (seal-contract
    regression) and `wmf_encode_synthetic_test` (synthetic NV12 frames
    driven through the real WMF encoder pipeline).

## Modified upstream files

| File | Nature of change |
|------|------------------|
| `src/api/minirtc.h` | Frame-rate tiers, high-fps flag, per-cause drop counters on the stats struct. |
| `src/ice/ice_agent.h` | ICE agent support for the audio/main-context playout path. |
| `src/media/audio/decode/audio_decoder.cpp` | Jitter-buffer-backed decode integration. |
| `src/media/audio/decode/audio_decoder.h` | Declarations for the above. |
| `src/media/media_codec.h` | Frame-rate tiers, codec negotiation metadata, dynamic target-frame-rate setter, and chroma-format capability. |
| `src/media/resolution_adapter/resolution_adapter.cpp` | Encoder-throughput-driven resolution adaptation. |
| `src/media/resolution_adapter/video_adaptation_policy.h` | Adaptation policy for high frame-rate, plus the dynamic FPS-cap ladder policy (D6a). |
| `src/media/video/encode/openh264/openh264_encoder.cpp` | Frame-rate / adaptation adjustments. |
| `src/media/video/encode/video_encoder_factory.cpp` | Process-wide one-time hardware encoder priming entry point. |
| `src/media/video/encode/video_encoder_factory.h` | Declarations for the above. |
| `src/media/video/encode/video_toolbox/video_toolbox_encoder.h` | In-flight encode accounting and priming session declarations. |
| `src/media/video/encode/video_toolbox/video_toolbox_encoder.mm` | High-frame-rate encode, in-flight admission, and hardware encoder priming. |
| `src/pc/direct_peer.cpp` | Direct-peer signaling for new capabilities. |
| `src/pc/peer_connection.cpp` | Frame-rate normalization generalization. |
| `src/qos/congestion_control.cpp` | Congestion-control adjustments for high frame-rate, and the D2 ceiling resolution for the initial target-rate constraints. |
| `src/qos/web/web_qos_controller.cpp` | D2 ceiling resolution for the web estimator clamps. |
| `src/common/bitrate_limits.h` | D2 raised network/encoder ceilings (80/100 Mbps), process-wide env-overridable cap resolution, and start-bitrate validation against the resolved cap. |
| `src/qos/congestion_control.h` | Declarations for the above. |
| `src/qos/probe_controller.cc` | Probe/start-bitrate adjustments; the fallback probing maximum resolves the D2 process ceiling. |
| `src/qos/probe_controller.h` | Declarations for the above. |
| `src/rtc/minirtc_inner.cpp` | API glue for new capabilities. |
| `src/statistics/io_statistics.cpp` | Per-cause drop-counter plumbing. |
| `src/transport/channel/audio_channel_receive.cpp` | Jitter-buffer-backed audio receive channel. |
| `src/transport/channel/audio_channel_receive.h` | Declarations for the above. |
| `src/transport/channel/rtp_audio_receiver.cpp` | Jitter-buffer integration and drop accounting. |
| `src/transport/channel/rtp_audio_receiver.h` | Declarations for the above. |
| `src/transport/datachannel_transport.cpp` | Datachannel transport adjustments. |
| `src/transport/ice_transport.cpp` | ICE transport adjustments. |
| `src/transport/ice_transport.h` | Declarations for the above. |
| `src/transport/ice_transport_controller.cpp` | Encode admission, per-cause counters, scaler integration, encoder-throughput-ceiling recovery, resolution-upgrade probing, the dynamic FPS-cap degradation ladder (D6a), and the D2-ceiling-bound bitrate-limit acceptance. |
| `src/transport/ice_transport_controller.h` | Declarations for the above. |
| `xmake.lua` | Build wiring for scaler/jitter sources. |
| `src/media/video/decode/video_toolbox/video_toolbox_decoder.mm` | 4:4:4 10-bit HEVC decode and pixel-format handling (D10). |
| `src/pc/peer_connection.h` | Chroma-format negotiation declarations (D10). |
| `src/pc/minirtc_connection.cpp` | Chroma-format connection wiring (D10). |
| `src/ice/ice_utils.h` | SDP attribute helpers for chroma negotiation (D10). |
| `thirdparty/libnice/xmake.lua` | libnice build config for the socket-buffer patch (D7a). |
| `src/ringbuffer/ringbuffer.h` | Wave-5A mutex-guarded MPMC bounded queue and `Data` type-punning UB / rule-of-five fixes. |
| `src/transport/channel/rtp_data_sender.cpp` | Wave-5A event-driven sender wakeup via `RequestProcess` and drain cap 10 → 256. |
| `src/transport/channel/data_channel_send.cpp` | Wave-5A immediate `ikcp_flush` after `ikcp_send`, tightened nodelay interval, deadline-driven `KcpUpdateTimer` (`ProcessDelayHintMs` from `ikcp_check`, try_lock). |
| `src/transport/channel/data_channel_send.h` | Declarations for the above. |
| `src/transport/channel/data_channel_receive.cpp` | Wave-5A immediate `ikcp_flush` after `ikcp_input`/`ikcp_recv` so ACKs never wait out the update poll. |
| `src/transport/channel/data_channel_receive.h` | Declarations for the above. |
| `src/transport/paced_sender/paced_sender.cpp` | Wave-5A sub-ms pacing (500 µs/1 pkt holdback, µs-precision scheduling with 100 µs spin floor), 8 ms @60fps direct-burst interval, RTX fast lane. |
| `src/qos/pacing_controller.cc` | Wave-5A direct-burst interval plumbing into the pacing budget. |
| `src/fec/rtp_fec.cpp` | Wave-5A Sunshine-derived minimum-parity floor inside the existing credit/rate budget caps and RS-v1 wire format. |
| `src/media/video/encode/video_toolbox/video_toolbox_encoder.mm` | Wave-5B Sunshine-derived `DataRateLimits` omission under LowLatencyRC, infinite on-demand screen-content GOP, `EnableLTR=false`, high-budget crisp-refresh encode. |
| `src/media/video/encode/video_toolbox/video_toolbox_encoder.h` | Declarations for the above. |
| `src/media/video/encode/openh264/openh264_encoder.cpp` | Wave-5B crisp-refresh high-budget pass for the software encoder. |
| `src/media/video/encode/openh264/openh264_encoder.h` | Declarations for the above. |
| `src/media/media_codec.h` | Wave-5B crisp-refresh encode-hint plumbing. |
| `src/media/video/decode/video_toolbox/video_toolbox_decoder.mm` | Wave-5B `RealTime` decode session and single-pass zero-intermediate-copy `CMBlockBuffer` assembly. |
| `src/transport/zero_hz_frame_detector.h` | Wave-5B `kQualityRefresh` crisp-static-refresh verdict. |
| `src/transport/ice_transport_controller.cpp` | Wave-5A direct-burst interval derivation, Wave-5B crisp-refresh verdict dispatch and infinite-GOP wiring. |
| `src/frame/video_frame.cpp` | Wave-6A capacity-constructor semantics (`Size()==0` until the `SetSize` seal) for single-copy reassembly. |
| `src/frame/video_frame.h` | Wave-6A `Capacity()` accessor and constructor declarations. |
| `src/frame/received_frame.h` | Wave-6A `IsKeyFrame`/`SetKeyFrame` plumbing for decode admission. |
| `src/common/copy_on_write_buffer.h` | Wave-6A zero-size null-data fix underlying the capacity frames. |
| `src/transport/channel/rtp_video_receiver.cpp` | Wave-6A single-copy direct-write RTP frame reassembly, `on_worker` ordering counter, exact `kMaxDecodeBacklog` admission and deferred-playout re-admission; Wave-6B `SetFecActive` wiring into the NACK requester. |
| `src/transport/channel/rtp_video_receiver.h` | Declarations for the above. |
| `src/media/video/decode/video_toolbox/video_toolbox_decoder.mm` | Wave-6A zero-hop inline decode (`CanDecodeInline`/`TryDecodeInline`), native `420f` full-range output, CPU-fallback `SetSize` publish fix. |
| `src/media/video/decode/video_toolbox/video_toolbox_decoder.h` | Declarations for the above. |
| `src/media/video/encode/video_toolbox/video_toolbox_encoder.mm` | Wave-6A input-matrix propagation onto VTCompressionSession color properties (once per session). |
| `src/media/media_codec.h` | Wave-6A decode-admission/backlog metadata plumbing. |
| `src/fec/rs_small.h` | Wave-6B wide fast-path caps `k <= 48, r <= 16` (width-independent coefficient matrix keeps legacy blocks bit-exact). |
| `src/fec/rtp_fec.cpp` | Wave-6B wide-block scaling of source/repair caps, credit ceiling and FecRateBudget burst ceiling under `a=x-minirtc-fec-wide:48-16` negotiation. |
| `src/fec/rtp_fec.h` | Declarations for the above. |
| `src/transport/ice_transport.cpp` | Wave-6B wide-FEC SDP attribute emission/echo and process-wide negotiation flag. |
| `src/qos/nack_requester.cc` | Wave-6B FEC-aware isolated-gap first-NACK hold-off with burst bypass. |
| `src/qos/nack_requester.h` | Declarations for the above. |
| `src/frame/raw_frame.h` | Wave-7 native-frame materialization `SetSize()` seal only after the CPU copy succeeds. |
| `src/media/video/decode/wmf/d3d11_video_decoder.cpp` | Wave-7 logical size published exactly once after the copy and staging unmap complete. |
| `src/media/video/decode/harmony/harmony_video_decoder.cpp` | Wave-7 `SetSize()` seal only after the I420→NV12 conversion succeeds. |
| `src/pc/peer_connection.h` | Wave-7 anonymous `typedef struct` named `PeerConnectionParams` for C++20/MSVC conformance. |
| `src/transport/ice_transport_controller.cpp` | Wave-7 video send-stage funnel counters, monotonic encoder-eligible watermark, 5 s zero-output stall WARN, teardown funnel emission. |
| `src/transport/ice_transport_controller.h` | Declarations for the above. |
| `src/transport/ice_transport.cpp` | Wave-7 transport role derived from `video_send_frames_in` rather than `frames_encoded`/stream configuration. |
| `src/media/video/encode/wmf/wmf_video_encoder.cpp` | Wave-7 `Initialize()` HRESULT WARN in release plus atomic admission/not-initialized reject streak counters. |

## Added files

| File | Purpose |
|------|---------|
| `src/media/audio/jitter/audio_jitter_buffer.cpp` | Bounded audio jitter buffer implementation. |
| `src/media/audio/jitter/audio_jitter_buffer.h` | Bounded audio jitter buffer interface. |
| `src/media/video/scale/cvpixelbuffer_scaler.h` | GPU-native CVPixelBuffer scaler interface. |
| `src/media/video/scale/cvpixelbuffer_scaler.mm` | GPU-native CVPixelBuffer scaler implementation. |
| `src/transport/encoder_throughput_ceiling.h` | Rung-granular encoder-throughput ceiling state with re-probe backoff. |
| `src/media/video/playout/video_playout_buffer.cpp` | Adaptive video playout (jitter) buffer implementation (D4). |
| `src/media/video/playout/video_playout_buffer.h` | Adaptive video playout buffer interface. |
| `src/media/video/playout/video_playout_buffer_test.cpp` | Deterministic unit test for the playout buffer. |
| `src/transport/zero_hz_frame_detector.h` | Allocation-free static-frame detector for 0 Hz screenshare (D5). |
| `tests/zero_hz_detector_test.cpp` | Unit test for the 0 Hz detector. |
| `tests/rtx_suppression_test.cpp` | Unit test for loss-aware RTX suppression (D3A). |
| `tests/fec_curve_test.cpp` | Unit test for the continuous FEC protection curve (D3B). |
| `tests/fir_throttle_test.cpp` | Unit test for the FIR minimum-interval throttle (D3C). |
| `src/media/hevc_sps_chroma.h` | Runtime HEVC Sequence Parameter Set chroma-format parser and fallback chain (D10). |
| `tests/hevc_sps_chroma_test.cpp` | Unit test for the HEVC SPS chroma parser (D10). |
| `thirdparty/libnice/patches/socket_buffer_0.1.24.patch` | Patch raising libnice UDP socket buffers to 4 MiB (D7a). |
| `tests/data_channel_latency_test.cpp` | Wave-5A RingBuffer MPMC stress plus loopback data-channel latency/loss harness. |
| `tests/fec_parity_floor_test.cpp` | Wave-5A minimum-parity-floor test for the RS-v1 FEC sender. |
| `tests/shim/log.h` | Self-contained log shim keeping FEC tests free of the spdlog dependency. |
| `tests/vt_crisp_refresh_quality_test.mm` | Wave-5B VideoToolbox crisp-refresh PSNR/latency verification on real Apple Silicon (HEVC and H.264). |
| `tests/inline_decode_and_reassembly_test.mm` | Wave-6A hardware test: capacity contract, 420f BT.709 round-trip extremes unclamped (H.264 + HEVC), inline-decode classification matrix, recovery queued-decode. |
| `tests/wide_fec_and_nack_test.cpp` | Wave-6B NEON wide-block codec stress, wire-level sustained-credit recovery, legacy rs-v1 bit-exactness, SDP fallback, keyframe-burst comparison, NACK timing contract. |
| `tests/native_frame_materialization_test.cpp` | Wave-7 native-frame materialization seal-contract regression test. |
| `tests/wmf_encode_synthetic_test.cpp` | Wave-7 synthetic NV12 frames driven through the real WMF encoder pipeline. |
