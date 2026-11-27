/*
 * @Author: DI JUNKUN
 * @Date: 2025-09-25
 * Copyright (c) 2023 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _RS_SMALL_H_
#define _RS_SMALL_H_

#include "fec_encoder.h"

namespace minirtc {
// Bounded fast path for the live RTP configuration. Larger offline blocks keep
// using OpenFEC. The repair coefficients are obtained through its public API,
// so rs-v1 retains the exact same systematic code and symbol IDs.
//
// Wide-block upgrade (wave 6B): the GF(256) Reed-Solomon construction itself
// scales to any k + r <= 255, so the live fast path now covers k <= 48 and
// r <= 16. The legacy wire cap of k <= 16 / r <= 4 is enforced by the RTP
// layer (rtp_fec.cpp) whenever the peer did not negotiate wide-block support,
// which keeps rs-v1 bit-exact: for a given (k, r) the Cauchy/Vandermonde
// coefficients extracted from OpenFEC do not depend on the fast-path array
// widths at all, so a k = 16 / r = 4 block produces byte-identical repairs
// whether or not the wider tables exist.
constexpr size_t kRsSmallMaxSourcesLegacy = 16;
constexpr size_t kRsSmallMaxRepairsLegacy = 4;
constexpr size_t kRsSmallMaxSources = 48;
constexpr size_t kRsSmallMaxRepairs = 16;
bool SupportsSmallRs(size_t k, size_t r);
// Internal entry points: sizes/IDs/ownership have been validated by the owning
// FecEncoder/FecDecoder wrapper. No caller memory is retained in the cache.
bool EncodeSmallRs(const FecSymbols& sources, size_t r, FecSymbols* repairs);
bool DecodeSmallRs(size_t k, size_t r, size_t size,
                   const std::vector<bool>& seen, FecSymbols* symbols);
}  // namespace minirtc
#endif
