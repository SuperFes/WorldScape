option(WS_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(WS_BUILD_TESTS "Build unit tests" ON)
set(WS_SANITIZE "" CACHE STRING "Semicolon-separated sanitizers, e.g. address;undefined or thread")
option(WS_USE_LIBCXX "Build against LLVM libc++ instead of the platform default" OFF)
option(WS_USE_SYSTEM_PACKAGES "Prefer installed packages over pinned downloads where available" OFF)

# Global so dependencies share the same standard library ABI.
if(WS_USE_LIBCXX)
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-stdlib=libc++>)
    add_link_options(-stdlib=libc++)
endif()

if(WS_USE_SYSTEM_PACKAGES)
    set(CPM_USE_LOCAL_PACKAGES ON)
endif()

if(NOT CMAKE_CXX_COMPILER_LAUNCHER)
    find_program(WS_CCACHE ccache)
    if(WS_CCACHE)
        set(CMAKE_CXX_COMPILER_LAUNCHER "${WS_CCACHE}")
    endif()
endif()

# Applied to every WorldScape target; third-party targets keep their own flags.
function(ws_target_defaults target)
    target_compile_features(${target} PUBLIC cxx_std_23)
    set_target_properties(${target} PROPERTIES CXX_EXTENSIONS OFF)

    if(MSVC)
        # /fp:precise keeps IEEE semantics and never contracts a*b+c, matching -ffp-contract=off.
        target_compile_options(${target} PRIVATE /W4 /permissive- /utf-8 /Zc:__cplusplus /Zc:preprocessor /fp:precise)
        if(WS_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE /WX)
        endif()
        target_compile_definitions(${target} PRIVATE _MSVC_STL_HARDENING=1 _CRT_SECURE_NO_WARNINGS)
    else()
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wpedantic
            -Wconversion -Wsign-conversion -Wshadow -Wold-style-cast
            -Wnon-virtual-dtor -Woverloaded-virtual -Wcast-align
            -Wnull-dereference -Wdouble-promotion -Wimplicit-fallthrough
            # Clang fuses a*b+c into FMA by default and GCC does not; results must match exactly.
            -ffp-contract=off
            -ftrivial-auto-var-init=zero)
        if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
            # Raw pointer arithmetic and unchecked buffer access are allowed only in wrapper code,
            # each use opted out locally with WS_UNSAFE_BUFFER_BEGIN/END.
            target_compile_options(${target} PRIVATE -Werror=unsafe-buffer-usage)
        endif()
        if(WS_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE -Werror)
        endif()
        # Bounds and precondition checks in the standard library, in every build type.
        target_compile_definitions(${target} PRIVATE
            _GLIBCXX_ASSERTIONS
            $<IF:$<CONFIG:Debug>,_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_DEBUG,_LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_FAST>)
        # Some toolchains predefine a lower level; undefine first so ours wins without a warning.
        target_compile_options(${target} PRIVATE
            "$<$<NOT:$<CONFIG:Debug>>:-U_FORTIFY_SOURCE;-D_FORTIFY_SOURCE=3>")
    endif()
endfunction()

# Global rather than per-target so dependencies are instrumented too (required for thread).
if(WS_SANITIZE)
    list(JOIN WS_SANITIZE "," ws_sanitizers)
    if(MSVC)
        add_compile_options(/fsanitize=${ws_sanitizers})
    else()
        add_compile_options(-fsanitize=${ws_sanitizers} -fno-omit-frame-pointer -fno-sanitize-recover=all)
        add_link_options(-fsanitize=${ws_sanitizers})
    endif()
endif()
