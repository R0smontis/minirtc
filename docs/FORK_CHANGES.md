# Fork Changes

**Farlink minirtc** is a modified version of **minirtc** (<https://github.com/kunkundi/minirtc>),
forked at upstream base commit `c3b26b8`. Fork modification date range: **2026-11-25 – 2026-11-27**.

This file is the prominent notice of modification required by the GNU Lesser General
Public License v3 §5(a) (which inherits the same clause from the GNU General Public
License v3). It records that this work has been modified relative to the upstream project,
gives the relevant dates, and summarizes the nature of the changes. The authoritative,
line-level detail is the git history of this repository (fork commits are prefixed
`[feat]` / `[fix]` / `[chore]` / `[test]`).

## Summary of modifications

The fork extends upstream minirtc in these independent areas:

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
  links converge to zero added delay; P-frame chains are never orphaned and superseded
  deltas drop only behind a complete newer keyframe. Controlled by
  `MiniRtcParams::disable_video_jitter_buffer` and reported through the
  `video_target_delay_ms`/`audio_target_delay_ms` traffic-stats fields.
  The target-delay estimator ships in two shapes: the legacy RFC3550-style
  EWMA estimator remains the shipping default in exactly its wave-4 D4
  behavior, and a sliding-window p95 jitter estimator is available strictly
  as an opt-in (`MINIRTC_PLAYOUT_ESTIMATOR=window`; unset or any other value
  keeps the legacy estimator). The opt-in exists because same-binary A/B
  measured cadence parity rather than a net win, at +3-6 ms median latency
  cost on typical WAN — parity does not justify a silent default change.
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
