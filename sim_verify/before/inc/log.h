// Simulation stub for minirtc's spdlog-based log.h.
// The production receiver/requester code uses these macros; in the harness
// they compile to no-ops (or stderr at verbosity) so the decision logic is
// exercised unmodified.
#ifndef _SIM_LOG_STUB_H_
#define _SIM_LOG_STUB_H_

#include <cstdio>

#ifndef SIM_LOG_VERBOSE
#define LOG_TRACE(...) ((void)0)
#define LOG_DEBUG(...) ((void)0)
#define LOG_INFO(...) ((void)0)
#define LOG_WARN(...) ((void)0)
#define LOG_ERROR(...) ((void)0)
#else
#define LOG_TRACE(...) do { std::fprintf(stderr, "[trace] "); std::fprintf(stderr, __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#define LOG_DEBUG(...) do { std::fprintf(stderr, "[debug] "); std::fprintf(stderr, __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#define LOG_INFO(...) do { std::fprintf(stderr, "[info] "); std::fprintf(stderr, __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#define LOG_WARN(...) do { std::fprintf(stderr, "[warn] "); std::fprintf(stderr, __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#define LOG_ERROR(...) do { std::fprintf(stderr, "[err] "); std::fprintf(stderr, __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#endif

#endif  // _SIM_LOG_STUB_H_
