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

## Modified upstream files

| File | Nature of change |
|------|------------------|
| `src/api/minirtc.h` | Frame-rate tiers, high-fps flag, per-cause drop counters on the stats struct. |
| `src/ice/ice_agent.h` | ICE agent support for the audio/main-context playout path. |
| `src/media/audio/decode/audio_decoder.cpp` | Jitter-buffer-backed decode integration. |
| `src/media/audio/decode/audio_decoder.h` | Declarations for the above. |
| `src/media/media_codec.h` | Frame-rate tiers and codec negotiation metadata. |
| `src/media/resolution_adapter/resolution_adapter.cpp` | Encoder-throughput-driven resolution adaptation. |
| `src/media/resolution_adapter/video_adaptation_policy.h` | Adaptation policy for high frame-rate. |
| `src/media/video/encode/openh264/openh264_encoder.cpp` | Frame-rate / adaptation adjustments. |
| `src/media/video/encode/video_encoder_factory.cpp` | Process-wide one-time hardware encoder priming entry point. |
| `src/media/video/encode/video_encoder_factory.h` | Declarations for the above. |
| `src/media/video/encode/video_toolbox/video_toolbox_encoder.h` | In-flight encode accounting and priming session declarations. |
| `src/media/video/encode/video_toolbox/video_toolbox_encoder.mm` | High-frame-rate encode, in-flight admission, and hardware encoder priming. |
| `src/pc/direct_peer.cpp` | Direct-peer signaling for new capabilities. |
| `src/pc/peer_connection.cpp` | Frame-rate normalization generalization. |
| `src/qos/congestion_control.cpp` | Congestion-control adjustments for high frame-rate. |
| `src/qos/congestion_control.h` | Declarations for the above. |
| `src/qos/probe_controller.cc` | Probe/start-bitrate adjustments. |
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
| `src/transport/ice_transport_controller.cpp` | Encode admission, per-cause counters, scaler integration, encoder-throughput-ceiling recovery and resolution-upgrade probing. |
| `src/transport/ice_transport_controller.h` | Declarations for the above. |
| `xmake.lua` | Build wiring for scaler/jitter sources. |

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
