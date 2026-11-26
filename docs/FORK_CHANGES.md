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

The fork extends upstream minirtc in four independent areas:

- **High frame-rate capture/encode** — frame-rate tiers beyond 60 fps (30/60/90/120/144),
  a GPU-native CVPixelBuffer scaler for the macOS send path, encoder-throughput-driven
  adaptation, and per-cause frame-drop counters on the public traffic-stats struct.
- **Relative-mouse input transport** — the channel support used by the controller-side
  relative-mouse / game mode.
- **Bounded audio jitter buffer** — a receive-side jitter buffer with reorder absorption
  for the Opus audio path.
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
