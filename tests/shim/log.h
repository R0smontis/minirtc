// Minimal shim of minirtc's log.h for unit-testing objects that only use
// the LOG_* macros. Formatting is not needed; compile-time string validation
// is preserved by keeping the macro stream-like.
#ifndef _LOG_H_SHIM_
#define _LOG_H_SHIM_
#include <cstdio>
namespace minirtc {
template <typename... Args> inline void ShimLog(const char*, Args...) {}
}
#define LOG_WARN(...) ::minirtc::ShimLog(__VA_ARGS__)
#define LOG_INFO(...) ::minirtc::ShimLog(__VA_ARGS__)
#define LOG_ERROR(...) ::minirtc::ShimLog(__VA_ARGS__)
#define LOG_DEBUG(...) ::minirtc::ShimLog(__VA_ARGS__)
#endif
