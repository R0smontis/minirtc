/*
 * Copyright (c) 2026 Farlink contributors
 *
 * SPDX-License-Identifier: GPL-3.0-only
 */

// Deterministic coverage for ResolutionAdapter's aspect-preserving spatial
// fit and its resolution ladder, plus a microbenchmark of the three queries.
//
// The adapter used to build the whole bitrate-limit table on every call just
// to read the smallest tier's area, then rounded both scaled dimensions down
// to even and rejected the tier when the result fell one pixel pair below the
// 320x180 floor. Low-bitrate mapping consequently returned -1 for 3440x1440,
// 16:10, 4:3/5:4 and odd-sized sources, and upward probes could stop short of
// the quality ceiling or jump to an area-exact but visibly squashed cap fill.
//
// The checks below drive the real implementation over desktop, ultrawide,
// portrait, 16:10, 4:3/5:4, odd-sized and sub-tier sources at 30/60/90/120/144
// fps, all three quality tiers, all three degradation preferences, and a dense
// bitrate sweep. `xmake b resolution_adapter_fit_test` builds it; the
// microbench prints ns/call and the allocation test proves the hot path no
// longer allocates.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <new>
#include <utility>
#include <vector>

#include "resolution_adapter.h"

namespace {

using minirtc::ResolutionAdapter;

int g_failures = 0;
int64_t g_allocations = 0;
bool g_count_allocations = false;

void Expect(bool condition, const char* message, int src_w, int src_h,
            int quality, int preference, int fps, int w = 0, int h = 0,
            long long value = 0) {
  if (condition) return;
  ++g_failures;
  if (g_failures <= 40) {
    std::fprintf(stderr,
                 "FAIL: %s src=%dx%d quality=%d preference=%d fps=%d "
                 "got=%dx%d value=%lld\n",
                 message, src_w, src_h, quality, preference, fps, w, h, value);
  }
}

bool IsEven(int value) { return value >= 2 && (value & 1) == 0; }

int64_t Area(int w, int h) { return static_cast<int64_t>(w) * h; }

int64_t AspectError(int w, int h, int src_w, int src_h) {
  const int64_t error = static_cast<int64_t>(w) * src_h -
                        static_cast<int64_t>(h) * src_w;
  return error < 0 ? -error : error;
}

constexpr int64_t kTierFloorArea = 320 * 180;

int QualityCap(MiniRtcVideoQuality quality) {
  switch (quality) {
    case MiniRtcVideoQualityHigh:
      return 3840 * 2160;
    case MiniRtcVideoQualityMedium:
      return 1920 * 1080;
    default:
      return 1280 * 720;
  }
}

struct SourceSize {
  int width;
  int height;
  const char* name;
};

// One emitted size: even, never larger than the source, inside the floor and
// the quality/source ceiling, and within two even pixels of the source shape.
void CheckFit(const char* what, const SourceSize& src, int quality,
              int preference, int fps, int w, int h, int64_t floor_area,
              int64_t cap_area) {
  Expect(IsEven(w) && IsEven(h), what, src.width, src.height, quality,
         preference, fps, w, h);
  Expect(w <= src.width && h <= src.height, "upscaled source", src.width,
         src.height, quality, preference, fps, w, h);
  const int64_t area = Area(w, h);
  Expect(area >= floor_area, "below tier floor", src.width, src.height,
         quality, preference, fps, w, h, floor_area);
  Expect(area <= cap_area, "above quality ceiling", src.width, src.height,
         quality, preference, fps, w, h, cap_area);
  Expect(AspectError(w, h, src.width, src.height) <=
             2 * (static_cast<int64_t>(src.width) + src.height),
         "aspect drift", src.width, src.height, quality, preference, fps, w, h,
         AspectError(w, h, src.width, src.height));
}


// The hot queries read the tier floor as a constant and the ceiling from
// GetMaxPixelsForQuality instead of materializing GetBitrateLimits(). Keep
// those bounds tied to the public table so the optimization cannot drift.
void TestTierBoundsMatchBitrateLimits() {
  for (const MiniRtcVideoQuality quality :
       {MiniRtcVideoQualityLow, MiniRtcVideoQualityMedium,
        MiniRtcVideoQualityHigh}) {
    ResolutionAdapter adapter(quality, 60);
    const auto limits = adapter.GetBitrateLimits();
    Expect(!limits.empty(), "empty bitrate-limit table", 0, 0, quality, 0, 60);
    if (limits.empty()) continue;
    Expect(Area(limits.front().width, limits.front().height) == kTierFloorArea,
           "tier floor drifted from the bitrate table", 0, 0, quality, 0, 60,
           limits.front().width, limits.front().height, kTierFloorArea);
    Expect(Area(limits.back().width, limits.back().height) ==
               QualityCap(quality),
           "quality ceiling drifted from the bitrate table", 0, 0, quality, 0,
           60, limits.back().width, limits.back().height,
           QualityCap(quality));
  }
}

void TestResolutionGrid() {
  const SourceSize sources[] = {
      {1920, 1080, "1920x1080"}, {2560, 1440, "2560x1440"},
      {3440, 1440, "3440x1440"}, {3840, 2160, "3840x2160"},
      {4096, 2160, "4096x2160"}, {5120, 1440, "5120x1440"},
      {3840, 1600, "3840x1600"}, {2560, 1600, "2560x1600"},
      {1920, 1200, "1920x1200"}, {1680, 1050, "1680x1050"},
      {1440, 900, "1440x900"},   {1366, 768, "1366x768"},
      {1600, 900, "1600x900"},   {1280, 1024, "1280x1024"},
      {1024, 768, "1024x768"},   {800, 600, "800x600"},
      {640, 480, "640x480"},     {480, 360, "480x360"},
      {320, 180, "320x180"},     {1921, 1081, "1921x1081"},
      {1365, 767, "1365x767"},   {1441, 901, "1441x901"},
      {1080, 1920, "1080x1920"}, {1200, 1920, "1200x1920"},
      {900, 1600, "900x1600"},   {3440, 17, "3440x17"},
      {17, 3440, "17x3440"},     {600, 100, "600x100"},
      {100, 600, "100x600"},     {241, 259, "241x259"},
      {321, 181, "321x181"},
      {301, 199, "301x199"},     {301, 171, "301x171"},
      {3, 2, "3x2"},             {2, 2, "2x2"},
  };
  const int frame_rates[] = {15, 24, 30, 60, 90, 120, 144};
  const MiniRtcVideoQuality qualities[] = {MiniRtcVideoQualityLow,
                                           MiniRtcVideoQualityMedium,
                                           MiniRtcVideoQualityHigh};
  const MiniRtcVideoDegradationPreference preferences[] = {
      MiniRtcVideoDegradationPreference::MaintainResolution,
      MiniRtcVideoDegradationPreference::Balanced,
      MiniRtcVideoDegradationPreference::MaintainFrameRate};
  const int bitrates[] = {1,       16000,   100000,  500000,
                          1000000, 2000000, 4000000, 8000000,
                          std::numeric_limits<int>::max()};

  for (const SourceSize& src : sources) {
    const int64_t even_source_area = Area(src.width & ~1, src.height & ~1);
    for (const MiniRtcVideoQuality quality : qualities) {
      const int64_t cap_area =
          std::min<int64_t>(QualityCap(quality),
                            static_cast<int64_t>(src.width) * src.height);
      const int64_t fit_cap = std::min(cap_area, even_source_area);
      const int64_t floor_area = std::min(kTierFloorArea, even_source_area);
      for (const MiniRtcVideoDegradationPreference preference : preferences) {
        const int preference_value = static_cast<int>(preference);
        for (const int fps : frame_rates) {
          ResolutionAdapter adapter(quality, fps,
                                    MiniRtcVideoContentType::ScreenContent,
                                    preference);
          int64_t previous_area = -1;
          for (const int bitrate : bitrates) {
            int w = -1;
            int h = -1;
            const int rc =
                adapter.GetResolution(bitrate, src.width, src.height, &w, &h);
            Expect(rc == 0, "GetResolution failed", src.width, src.height,
                   quality, preference_value, fps, w, h, bitrate);
            if (rc != 0) continue;
            CheckFit("GetResolution", src, quality, preference_value, fps, w, h,
                     floor_area, fit_cap);
            if (preference ==
                MiniRtcVideoDegradationPreference::MaintainResolution) {
              Expect(previous_area < 0 || Area(w, h) == previous_area,
                     "maintain-resolution varies with bitrate", src.width,
                     src.height, quality, preference_value, fps, w, h,
                     bitrate);
            } else {
              Expect(Area(w, h) >= previous_area,
                     "mapping decreased with bitrate", src.width, src.height,
                     quality, preference_value, fps, w, h, bitrate);
            }
            previous_area = Area(w, h);
          }

          int startup_w = -1;
          int startup_h = -1;
          const int startup_rc =
              adapter.GetStartupResolution(src.width, src.height, &startup_w,
                                           &startup_h);
          Expect(startup_rc == 0, "GetStartupResolution failed", src.width,
                 src.height, quality, preference_value, fps, startup_w,
                 startup_h);
          if (startup_rc == 0) {
            CheckFit("startup", src, quality, preference_value, fps, startup_w,
                     startup_h, floor_area,
                     std::min<int64_t>(fit_cap, 1280 * 720));
          }

          // Descend from the quality/source top to the floor, then climb back.
          int top_w = -1;
          int top_h = -1;
          Expect(adapter.GetResolution(std::numeric_limits<int>::max(),
                                       src.width, src.height, &top_w,
                                       &top_h) == 0,
                 "top resolution failed", src.width, src.height, quality,
                 preference_value, fps, top_w, top_h);
          if (top_w <= 0) continue;
          CheckFit("top", src, quality, preference_value, fps, top_w, top_h,
                   floor_area, fit_cap);
          Expect(fit_cap - Area(top_w, top_h) <
                     2 * std::max(top_w, top_h) + 4,
                 "top far below ceiling", src.width, src.height, quality,
                 preference_value, fps, top_w, top_h, fit_cap);

          std::vector<std::pair<int, int>> ladder;
          ladder.push_back({top_w, top_h});
          int current_w = top_w;
          int current_h = top_h;
          bool ladder_ok = true;
          for (int guard = 0; guard < 64; ++guard) {
            const auto next = adapter.GetNextLowerResolution(
                current_w, current_h, src.width, src.height);
            if (next.first <= 0) break;
            if (!IsEven(next.first) || !IsEven(next.second) ||
                next.first > src.width || next.second > src.height ||
                next.first >= current_w || next.second >= current_h ||
                Area(next.first, next.second) >= Area(current_w, current_h) ||
                Area(next.first, next.second) < floor_area) {
              Expect(false, "invalid downward rung", src.width, src.height,
                     quality, preference_value, fps, next.first, next.second,
                     Area(current_w, current_h));
              ladder_ok = false;
              break;
            }
            ladder.push_back(next);
            current_w = next.first;
            current_h = next.second;
          }
          if (!ladder_ok) continue;
          const auto bottom = ladder.back();
          Expect(Area(bottom.first, bottom.second) <
                     floor_area + 2 * (bottom.first + bottom.second) + 4,
                 "downward ladder stopped above the floor", src.width,
                 src.height, quality, preference_value, fps, bottom.first,
                 bottom.second, floor_area);
          Expect(adapter
                         .GetNextLowerResolution(bottom.first, bottom.second,
                                                 src.width, src.height)
                         .first == -1,
                 "floor did not terminate the ladder", src.width, src.height,
                 quality, preference_value, fps, bottom.first, bottom.second);

          int up_w = bottom.first;
          int up_h = bottom.second;
          bool up_ok = true;
          for (int guard = 0; guard < 64; ++guard) {
            const auto next = adapter.GetNextHigherResolution(
                up_w, up_h, src.width, src.height);
            if (next.first <= 0) break;
            if (!IsEven(next.first) || !IsEven(next.second) ||
                next.first > src.width || next.second > src.height ||
                Area(next.first, next.second) <= Area(up_w, up_h) ||
                Area(next.first, next.second) > fit_cap) {
              Expect(false, "invalid upward rung", src.width, src.height,
                     quality, preference_value, fps, next.first, next.second,
                     Area(up_w, up_h));
              up_ok = false;
              break;
            }
            up_w = next.first;
            up_h = next.second;
          }
          if (!up_ok) continue;
          // The target-based top rounds to the nearest even shape; the
          // climb may end one even step above it at the largest
          // aspect-consistent size under the ceiling, never beyond.
          Expect(Area(up_w, up_h) >= Area(top_w, top_h) &&
                     Area(up_w, up_h) - Area(top_w, top_h) <=
                         2 * std::max(up_w, up_h) + 4 &&
                     Area(up_w, up_h) <= fit_cap,
                 "upward ladder did not converge under the ceiling", src.width,
                 src.height, quality, preference_value, fps, up_w, up_h,
                 Area(top_w, top_h));
          Expect(adapter
                         .GetNextHigherResolution(up_w, up_h, src.width,
                                                  src.height)
                         .first == -1,
                 "upward ladder is not terminal", src.width, src.height,
                 quality, preference_value, fps, up_w, up_h);
        }
      }
    }
  }
}

void TestDenseBitrateSweep() {
  const SourceSize sources[] = {{1920, 1080, "1920x1080"},
                                {3440, 1440, "3440x1440"},
                                {5120, 1440, "5120x1440"},
                                {800, 600, "800x600"},
                                {1024, 768, "1024x768"},
                                {2400, 1080, "2400x1080"},
                                {1080, 1920, "1080x1920"},
                                {1921, 1081, "1921x1081"}};
  const MiniRtcVideoDegradationPreference preferences[] = {
      MiniRtcVideoDegradationPreference::Balanced,
      MiniRtcVideoDegradationPreference::MaintainFrameRate};
  constexpr int kSteps = 300;
  for (const SourceSize& src : sources) {
    const int64_t even_source_area = Area(src.width & ~1, src.height & ~1);
    const int64_t floor_area = std::min(kTierFloorArea, even_source_area);
    for (const auto preference : preferences) {
      for (const int fps : {15, 30, 144}) {
        for (const MiniRtcVideoQuality quality :
             {MiniRtcVideoQualityLow, MiniRtcVideoQualityHigh}) {
          ResolutionAdapter adapter(quality, fps,
                                    MiniRtcVideoContentType::ScreenContent,
                                    preference);
          int64_t previous_area = -1;
          for (int step = 0; step < kSteps; ++step) {
            const double t = static_cast<double>(step) / (kSteps - 1);
            const int bitrate = static_cast<int>(
                std::exp(std::log(1.0) * (1.0 - t) + std::log(3.0e7) * t));
            int w = -1;
            int h = -1;
            const int rc =
                adapter.GetResolution(bitrate, src.width, src.height, &w, &h);
            Expect(rc == 0, "dense sweep failed", src.width, src.height, quality,
                   static_cast<int>(preference), fps, w, h, bitrate);
            if (rc != 0) continue;
            Expect(IsEven(w) && IsEven(h) && w <= src.width &&
                       h <= src.height && Area(w, h) >= floor_area &&
                       AspectError(w, h, src.width, src.height) <=
                           2 * (static_cast<int64_t>(src.width) + src.height),
                   "dense sweep fit", src.width, src.height, quality,
                   static_cast<int>(preference), fps, w, h, bitrate);
            Expect(Area(w, h) >= previous_area, "dense sweep not monotonic",
                   src.width, src.height, quality,
                   static_cast<int>(preference), fps, w, h, bitrate);
            previous_area = Area(w, h);
          }
        }
      }
    }
  }
}

void TestPreferenceAndFrameRateSwitches() {
  const SourceSize sources[] = {{1920, 1080, "1920x1080"},
                                {3440, 1440, "3440x1440"},
                                {5120, 1440, "5120x1440"},
                                {800, 600, "800x600"}};
  const int frame_rates[] = {15, 24, 30, 60, 90, 120, 144};
  for (const SourceSize& src : sources) {
    for (const int64_t bitrate : {16000, 500000, 4000000}) {
      for (const auto preference :
           {MiniRtcVideoDegradationPreference::Balanced,
            MiniRtcVideoDegradationPreference::MaintainFrameRate}) {
        ResolutionAdapter switched(MiniRtcVideoQualityHigh, 30,
                                   MiniRtcVideoContentType::ScreenContent,
                                   preference);
        int64_t previous_area = -1;
        for (const int fps : frame_rates) {
          switched.SetPreferences(MiniRtcVideoQualityHigh, fps, preference);
          int w = -1;
          int h = -1;
          const int rc = switched.GetResolution(
              static_cast<int>(bitrate), src.width, src.height, &w, &h);
          Expect(rc == 0, "frame-rate switch failed", src.width, src.height,
                 MiniRtcVideoQualityHigh, static_cast<int>(preference), fps, w,
                 h, bitrate);
          if (rc != 0) continue;
          Expect(IsEven(w) && IsEven(h) && w <= src.width && h <= src.height,
                 "frame-rate switch fit", src.width, src.height,
                 MiniRtcVideoQualityHigh, static_cast<int>(preference), fps, w,
                 h);
          // The bitrate coefficient grows as sqrt(fps), so the same budget
          // affords no more pixels at a higher frame rate.
          Expect(previous_area < 0 || Area(w, h) <= previous_area,
                 "frame-rate switch raised the mapping", src.width, src.height,
                 MiniRtcVideoQualityHigh, static_cast<int>(preference), fps, w,
                 h, bitrate);
          previous_area = Area(w, h);
        }

        // A switched adapter must behave exactly like a fresh one built with
        // the same final preferences.
        ResolutionAdapter fresh(MiniRtcVideoQualityHigh,
                                frame_rates[std::size(frame_rates) - 1],
                                MiniRtcVideoContentType::ScreenContent,
                                preference);
        int switched_w = -1;
        int switched_h = -1;
        int fresh_w = -1;
        int fresh_h = -1;
        switched.GetResolution(static_cast<int>(bitrate), src.width,
                               src.height, &switched_w, &switched_h);
        fresh.GetResolution(static_cast<int>(bitrate), src.width, src.height,
                            &fresh_w, &fresh_h);
        Expect(switched_w == fresh_w && switched_h == fresh_h,
               "switched adapter diverged from fresh", src.width, src.height,
               MiniRtcVideoQualityHigh, static_cast<int>(preference),
               frame_rates[std::size(frame_rates) - 1], switched_w,
               switched_h);
      }
    }
  }
}

void TestOddAndTinySources() {
  {
    ResolutionAdapter adapter(MiniRtcVideoQualityHigh, 60);
    const int src_w = 1921;
    const int src_h = 1081;
    int w = 0;
    int h = 0;
    Expect(adapter.GetResolution(std::numeric_limits<int>::max(), src_w, src_h,
                                 &w, &h) == 0,
           "odd source top failed", src_w, src_h, MiniRtcVideoQualityHigh,
           static_cast<int>(
               MiniRtcVideoDegradationPreference::MaintainResolution),
           60, w, h);
    Expect(w == 1920 && h == 1080, "odd source top is not the even native fit",
           src_w, src_h, MiniRtcVideoQualityHigh,
           static_cast<int>(
               MiniRtcVideoDegradationPreference::MaintainResolution),
           60, w, h);
    const auto above = adapter.GetNextHigherResolution(w, h, src_w, src_h);
    Expect(above.first == -1, "odd native size stepped past the source", src_w,
           src_h, MiniRtcVideoQualityHigh,
           static_cast<int>(
               MiniRtcVideoDegradationPreference::MaintainResolution),
           60, above.first, above.second);
    const auto lower = adapter.GetNextLowerResolution(4000, 2000, src_w, src_h);
    Expect(lower.first == 1920 && lower.second == 1080,
           "above-source downgrade is not the even source", src_w, src_h,
           MiniRtcVideoQualityHigh,
           static_cast<int>(
               MiniRtcVideoDegradationPreference::MaintainResolution),
           60, lower.first, lower.second);
  }

  // A source smaller than the 320x180 tier must fit the largest even source
  // size instead of demanding the unreachable tier floor.
  for (const SourceSize& src :
       {SourceSize{301, 171, "301x171"}, SourceSize{3, 2, "3x2"},
        SourceSize{2, 2, "2x2"}}) {
    ResolutionAdapter adapter(
        MiniRtcVideoQualityLow, 30, MiniRtcVideoContentType::ScreenContent,
        MiniRtcVideoDegradationPreference::Balanced);
    int w = -1;
    int h = -1;
    const int rc = adapter.GetResolution(1, src.width, src.height, &w, &h);
    Expect(rc == 0, "sub-tier source failed", src.width, src.height,
           MiniRtcVideoQualityLow,
           static_cast<int>(MiniRtcVideoDegradationPreference::Balanced), 30, w,
           h);
    if (rc == 0) {
      Expect(w == (src.width & ~1) && h == (src.height & ~1),
             "sub-tier source is not the largest even fit", src.width,
             src.height, MiniRtcVideoQualityLow,
             static_cast<int>(MiniRtcVideoDegradationPreference::Balanced), 30,
             w, h);
    }
    int startup_w = -1;
    int startup_h = -1;
    Expect(adapter.GetStartupResolution(src.width, src.height, &startup_w,
                                        &startup_h) == 0 &&
               IsEven(startup_w) && IsEven(startup_h) &&
               startup_w <= src.width && startup_h <= src.height,
           "sub-tier startup invalid", src.width, src.height,
           MiniRtcVideoQualityLow,
           static_cast<int>(MiniRtcVideoDegradationPreference::Balanced), 30,
           startup_w, startup_h);
  }
}

void TestInvalidInputs() {
  ResolutionAdapter adapter(MiniRtcVideoQualityHigh, 60);
  int w = 0;
  int h = 0;
  Expect(adapter.GetResolution(0, 1920, 1080, &w, &h) == -1, "zero bitrate",
         1920, 1080, MiniRtcVideoQualityHigh, 0, 60);
  Expect(adapter.GetResolution(16000, 0, 1080, &w, &h) == -1, "zero width", 0,
         1080, MiniRtcVideoQualityHigh, 0, 60);
  Expect(adapter.GetResolution(16000, 1920, 1080, nullptr, &h) == -1,
         "null output", 1920, 1080, MiniRtcVideoQualityHigh, 0, 60);
  Expect(adapter.GetStartupResolution(1, 1080, &w, &h) == -1, "one-pixel source",
         1, 1080, MiniRtcVideoQualityHigh, 0, 60);
  Expect(adapter.GetNextLowerResolution(0, 0, 1920, 1080).first == -1,
         "lower with zero size", 1920, 1080, MiniRtcVideoQualityHigh, 0, 60);
  Expect(adapter.GetNextHigherResolution(0, 0, 1920, 1080).first == -1,
         "higher with zero size", 1920, 1080, MiniRtcVideoQualityHigh, 0, 60);
}

void TestHotPathAllocations() {
  ResolutionAdapter adapter(
      MiniRtcVideoQualityHigh, 60, MiniRtcVideoContentType::ScreenContent,
      MiniRtcVideoDegradationPreference::Balanced);
  const SourceSize sources[] = {{1920, 1080, "1920x1080"},
                                {3440, 1440, "3440x1440"},
                                {5120, 1440, "5120x1440"},
                                {800, 600, "800x600"},
                                {1921, 1081, "1921x1081"}};
  g_allocations = 0;
  g_count_allocations = true;
  for (const SourceSize& src : sources) {
    for (int i = 0; i < 256; ++i) {
      int w = 0;
      int h = 0;
      adapter.GetResolution(16000, src.width, src.height, &w, &h);
      adapter.GetResolution(std::numeric_limits<int>::max(), src.width,
                            src.height, &w, &h);
      const auto lower = adapter.GetNextLowerResolution(
          src.width, src.height, src.width, src.height);
      const auto higher =
          adapter.GetNextHigherResolution(960, 540, src.width, src.height);
      (void)lower;
      (void)higher;
    }
  }
  g_count_allocations = false;
  Expect(g_allocations == 0, "hot query allocated", 0, 0,
         MiniRtcVideoQualityHigh, 0, 60, 0, 0, g_allocations);
}

void RunMicrobenchmark() {
  using Clock = std::chrono::steady_clock;
  struct BenchCase {
    const char* name;
    int src_w;
    int src_h;
    int w;
    int h;
  };
  const BenchCase cases[] = {{"1920x1080", 1920, 1080, 1280, 720},
                             {"3440x1440", 3440, 1440, 1484, 620},
                             {"5120x1440", 5120, 1440, 1484, 416},
                             {"800x600", 800, 600, 278, 208},
                             {"1921x1081", 1921, 1081, 1280, 720}};
  constexpr int kIterations = 200000;
  ResolutionAdapter adapter(
      MiniRtcVideoQualityHigh, 60, MiniRtcVideoContentType::ScreenContent,
      MiniRtcVideoDegradationPreference::Balanced);
  for (const BenchCase& bench : cases) {
    int64_t sink = 0;
    auto measure = [&](auto&& query) {
      const auto start = Clock::now();
      for (int i = 0; i < kIterations; ++i) sink += query();
      const auto end = Clock::now();
      return std::chrono::duration<double, std::nano>(end - start).count() /
             kIterations;
    };
    const double low_bitrate = measure([&] {
      int w = 0;
      int h = 0;
      adapter.GetResolution(16000, bench.src_w, bench.src_h, &w, &h);
      return static_cast<int64_t>(w) + h;
    });
    const double max_bitrate = measure([&] {
      int w = 0;
      int h = 0;
      adapter.GetResolution(std::numeric_limits<int>::max(), bench.src_w,
                            bench.src_h, &w, &h);
      return static_cast<int64_t>(w) + h;
    });
    const double lower = measure([&] {
      const auto next =
          adapter.GetNextLowerResolution(bench.w, bench.h, bench.src_w,
                                         bench.src_h);
      return static_cast<int64_t>(next.first) + next.second;
    });
    const double higher = measure([&] {
      const auto next =
          adapter.GetNextHigherResolution(bench.w, bench.h, bench.src_w,
                                          bench.src_h);
      return static_cast<int64_t>(next.first) + next.second;
    });
    std::printf(
        "bench %-10s low=%7.1f ns max=%7.1f ns lower=%7.1f ns "
        "higher=%7.1f ns sink=%lld\n",
        bench.name, low_bitrate, max_bitrate, lower, higher,
        static_cast<long long>(sink));
  }
}

}  // namespace

// Count allocations for the hot-query test. The block above is in an
// unnamed namespace, so these definitions see its counters.
void* operator new(std::size_t size) {
  if (g_count_allocations) ++g_allocations;
  if (void* pointer = std::malloc(size)) return pointer;
  throw std::bad_alloc();
}
void operator delete(void* pointer) noexcept { std::free(pointer); }
void operator delete(void* pointer, std::size_t) noexcept { std::free(pointer); }
void* operator new[](std::size_t size) {
  if (g_count_allocations) ++g_allocations;
  if (void* pointer = std::malloc(size)) return pointer;
  throw std::bad_alloc();
}
void operator delete[](void* pointer) noexcept { std::free(pointer); }
void operator delete[](void* pointer, std::size_t) noexcept {
  std::free(pointer);
}

int main() {
  TestTierBoundsMatchBitrateLimits();
  TestResolutionGrid();
  TestDenseBitrateSweep();
  TestPreferenceAndFrameRateSwitches();
  TestOddAndTinySources();
  TestInvalidInputs();
  TestHotPathAllocations();
  RunMicrobenchmark();
  if (g_failures == 0) {
    std::printf("PASS: resolution adapter aspect-fit ladder tests\n");
    return 0;
  }
  std::printf("FAILURES: %d\n", g_failures);
  return 1;
}
