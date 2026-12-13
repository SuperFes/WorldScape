#pragma once

// Brackets code that must touch raw buffers (C APIs, argv, mapped memory). Every use is an audit
// point: keep the bracketed region minimal and expose only safe types (span, string, RAII) from it.
#if defined(__clang__)
#define WS_UNSAFE_BUFFER_BEGIN                                                                     \
    _Pragma("clang diagnostic push") _Pragma("clang diagnostic ignored \"-Wunsafe-buffer-usage\"")
#define WS_UNSAFE_BUFFER_END _Pragma("clang diagnostic pop")
#else
#define WS_UNSAFE_BUFFER_BEGIN
#define WS_UNSAFE_BUFFER_END
#endif
