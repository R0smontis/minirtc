set_project("minirtc")
set_version("0.0.1")
set_license("LGPL-3.0-only")

option("USE_CUDA")
    set_default(false)
    set_showmenu(true)
    set_description("Use CUDA for hardware codec acceleration")
option_end()

option("MINIRTC_ENABLE_AOM")
    set_default(false)
    set_showmenu(true)
    set_description("Build the optional libaom codec backends (AV1 uses SVT-AV1 and dav1d by default)")
option_end()

option("CUDA_DIR")
    set_default("")
    set_showmenu(true)
    set_description("CUDA SDK directory (auto-detected if empty)")
option_end()

option("MINIRTC_INCLUDE_VIRTUAL_ICE_INTERFACES")
    set_default(false)
    set_showmenu(true)
    set_description("Gather ICE candidates from VPN/TUN interfaces")
option_end()

function get_cuda_dir()
    local dir = get_config("CUDA_DIR")
    if dir and dir ~= "" then return dir end
    dir = os.getenv("CUDA_PATH") or os.getenv("CUDA_HOME")
    if dir then return dir end
    -- common default paths
    local defaults = {"/usr/local/cuda", "/opt/cuda"}
    for _, d in ipairs(defaults) do
        if os.isdir(d) then return d end
    end
    return nil
end

add_rules("mode.release", "mode.debug")
set_languages("c++17")
set_encodings("utf-8")

if is_mode("debug") then
    add_defines("SPDLOG_ACTIVE_LEVEL=SPDLOG_LEVEL_DEBUG")
else
    add_defines("SPDLOG_ACTIVE_LEVEL=SPDLOG_LEVEL_INFO")
end

set_installdir("$(projectdir)/out")

add_defines("ASIO_STANDALONE", "ASIO_HAS_STD_TYPE_TRAITS", "ASIO_HAS_STD_SHARED_PTR", 
    "ASIO_HAS_STD_ADDRESSOF", "ASIO_HAS_STD_ATOMIC", "ASIO_HAS_STD_CHRONO", 
    "ASIO_HAS_CSTDINT", "ASIO_HAS_STD_ARRAY",  "ASIO_HAS_STD_SYSTEM_ERROR",
    "NOMINMAX", "WIN32_LEAN_AND_MEAN")
add_defines("USE_CUDA=" .. (is_config("USE_CUDA", true) and "1" or "0"))

local is_iphoneos = is_plat("iphoneos")
local is_android = is_plat("android")
local is_harmony = is_plat("harmony")
if is_plat("windows") then
    -- The MSVC gettext port omits this prototype when resolving relative
    -- catalog directories. An implicit int return truncates the x64 pointer.
    local header = path.join(os.scriptdir(), "thirdparty/libintl/windows_wgetcwd.h")
    add_requireconfs("**.libintl", {version = "1.0", override = true,
        configs = {cflags = '/FI"' .. header .. '"'}})
end
if is_harmony then
    add_requireconfs("**.usrsctp", {configs = {cxflags = "-D_GNU_SOURCE"}})
end
local libnice_configs = {
    shared = false,
    include_virtual_interfaces =
        is_config("MINIRTC_INCLUDE_VIRTUAL_ICE_INTERFACES", true)
}
-- iOS uses VideoToolbox exclusively for H.264; software AV1 remains available.
if is_android then
    -- Meson consumes Python only as a host-side build tool during Android
    -- cross-compilation; use the installed host interpreter.
    add_requireconfs("**.python", {system = true})
end
if is_iphoneos then
    -- The iOS build prepares host Python with pip, setuptools and wheel.
    -- Xmake 3.1.1's strict library dependency check otherwise tries to rebuild
    -- system Python because it has no Xmake dependency manifest.
    add_requireconfs("**.python", {system = true})
    -- Host Python needs the certificate bundle as data. System-library probing
    -- would incorrectly pass the iOS deployment target to the macOS compiler.
    add_requireconfs("**.ca-certificates", {system = false})
    add_defines("MINIRTC_IOS=1")
    add_requires("asio 1.32.0", "nlohmann_json 3.11.3", "spdlog 1.14.1",
        "websocketpp 0.8.2", "libsrtp v2.7.0",
        "openfec 1.4.2", "libopus 1.5.1", "libyuv 2025.8.14",
        "concurrentqueue 1.0.4", {system = false}, {configs = {shared = false}})
    add_requires("libnice 0.1.24",
        {system = false, configs = libnice_configs})
    add_requireconfs("**.libnice", {version = "0.1.24", override = true,
        configs = libnice_configs})
    add_packages("asio", "nlohmann_json", "spdlog", "libnice",
        "websocketpp", "libsrtp", "openfec", "libopus", "libyuv",
        "concurrentqueue")
    add_requires("dav1d 1.4.3", {system = false}, {configs = {shared = false, tools = false}})
    add_requires("svt-av1 v3.0.2", {system = false}, {configs = {shared = false, tools = false}})
    add_packages("dav1d", "svt-av1")
else
    add_requires("asio 1.32.0", "nlohmann_json 3.11.3", "spdlog 1.14.1", "websocketpp 0.8.2", "libsrtp v2.7.0", "openfec 1.4.2", "libopus 1.5.1", "openh264 2.6.0", "dav1d 1.4.3", "libyuv 2025.8.14", "concurrentqueue 1.0.4", {system = false}, {configs = {shared = false}})
    add_requires("libnice 0.1.24",
        {system = false, configs = libnice_configs})
    add_requireconfs("**.libnice", {version = "0.1.24", override = true,
        configs = libnice_configs})
    add_packages("asio", "nlohmann_json", "spdlog", "libnice", "websocketpp", "libsrtp", "openfec", "libopus", "openh264", "dav1d", "libyuv", "concurrentqueue")
    add_requires("svt-av1 v3.0.2", {system = false, configs = {shared = false, tools = false}})
    add_packages("svt-av1")
end

if is_config("MINIRTC_ENABLE_AOM", true) then
    add_requires("aom 3.9.0", {system = false, configs = {shared = false}})
    add_packages("aom")
end

if is_plat("windows") and is_arch("x64") then
    -- MSVC x64 cannot compile libyuv's GNU-style inline assembly and silently
    -- builds scalar conversion/scaling kernels. clang-cl keeps the MSVC ABI
    -- while enabling the runtime-dispatched SSE/AVX kernels.
    add_requireconfs("libyuv", {configs = {toolchains = "clang-cl"}})
end

add_requires("kcp 1.7")
add_packages("kcp")
add_requires("libdatachannel 0.24.5",
    {system = false, configs = {shared = false, nice = true, media = true}})
add_packages("libdatachannel")

includes("thirdparty")

-- The GPL desktop application includes x265. Mobile products keep their
-- existing hardware-only HEVC policy and do not fetch either dependency.
local desktop_hevc = is_plat("windows", "linux", "macosx")
if desktop_hevc then
    includes("thirdparty/ffmpeg-hevc")
    if is_plat("linux") then
        add_requires("x265 4.1", {system = false, configs = {shared = false, pic = true}})
        add_requires("ffmpeg-hevc 7.1.6", {system = false, configs = {shared = false}})
    else
        add_requires("x265 4.1", "ffmpeg-hevc 7.1.6", {system = false, configs = {shared = false}})
    end
    add_defines("MINIRTC_DESKTOP_HEVC=1")
end

if is_os("windows") then
    add_defines("_WEBSOCKETPP_CPP11_INTERNAL_")
    add_cxflags("/WX")
    set_runtimes("MT")
elseif is_android then
    add_cxflags("-fPIC", "-Wno-unused-variable")
    add_syslinks("log", "android", "mediandk", "dl")
elseif is_os("linux") or is_harmony then
    add_cxflags("-fPIC", "-Wno-unused-variable") 
    add_syslinks("pthread")
elseif is_os("macosx") or is_iphoneos then
    -- add_ldflags("-fsanitize=address")
    add_cxflags("-Wno-unused-variable")
    add_frameworks("VideoToolbox", "CoreMedia", "CoreVideo", "Security",
        "Foundation", "SystemConfiguration")
end

-- Internal implementation headers are private to MiniRTC build targets.
add_includedirs("src/log")

target("log")
    set_kind("object")
    add_files("src/log/log.cpp")
    add_includedirs("src/api")

target("common")
    set_kind("object")
    add_deps("log")
    add_files("src/common/common.cpp", 
    "src/common/clock/system_clock.cpp", 
    "src/common/rtc_base/*.cc",
    "src/common/rtc_base/network/*.cc",
    "src/common/rtc_base/numerics/*.cc",
    "src/common/api/units/*.cc",
    "src/common/api/transport/*.cc",
    "src/common/api/clock/*.cc",
    "src/common/api/ntp/*.cc")
    if not is_os("windows") then
        remove_files("src/common/rtc_base/win32.cc")
    end
    add_includedirs("src/common", {public = true})

target("inih")
    set_kind("object")
    add_files("src/inih/ini.c", "src/inih/INIReader.cpp")
    add_includedirs("src/inih", {public = true})

target("ringbuffer")
    set_kind("object")
    add_files("src/ringbuffer/ringbuffer.cpp")
    add_includedirs("src/ringbuffer", {public = true})

target("thread")
    set_kind("object")
    add_deps("log")
    add_files("src/thread/*.cpp")
    add_includedirs("src/thread", {public = true})

target("frame")
    set_kind("object")
    add_deps("common")
    add_files("src/frame/*.cpp")
    add_includedirs("src/frame", "src/api", {public = true})

target("fec")
    set_kind("object")
    add_deps("log")
    add_files("src/fec/*.cpp")
    add_includedirs("src/fec", {public = true})

target("statistics")
    set_kind("object")
    add_deps("log")
    add_files("src/statistics/*.cpp")
    add_includedirs("src/statistics", {public = true})

target("ice")
    set_kind("object")
    add_deps("log", "common", "ws")
    add_files("src/ice/*.cpp")
    add_includedirs("src/ws", "src/ice", "src/api", {public = true})
    
target("ws")
    set_kind("object")
    add_deps("log")
    add_files("src/ws/*.cpp")
    if is_os("windows") then
        add_syslinks("iphlpapi", "ws2_32", {public = true})
    end
    add_includedirs("src/api")
    add_includedirs("src/ws", {public = true})

target("rtp")
    set_kind("object")
    add_deps("log", "common", "frame", "ringbuffer", "thread", "rtcp", "fec", "statistics")
    add_files("src/rtp/rtp_packet/*.cpp",
    "src/rtp/rtp_packetizer/*.cpp")
    add_includedirs("src/rtp/rtp_packet",
    "src/rtp/rtp_packetizer", {public = true})

target("srtp")
    set_kind("object")
    add_deps("log", "common")
    add_files("src/srtp/srtp_engine.cpp")
    add_includedirs("src/srtp", {public = true})

target("rtcp")
    set_kind("object")
    add_deps("log", "common")
    add_files("src/rtcp/*.cpp",
    "src/rtcp/rtcp_packet/*.cpp",
    "src/rtcp/rtp_feedback/*.cpp")
    add_includedirs("src/rtcp",
    "src/rtcp/rtcp_packet",
    "src/rtcp/rtcp_sender",
    "src/rtcp/rtp_feedback", {public = true})

target("qos")
    set_kind("object")
    add_deps("log", "rtp", "rtcp")
    add_files("src/qos/*.cc", 
    "src/qos/*.cpp",
    "src/qos/web/web_qos_controller.cpp")
    add_includedirs("src/qos", {public = true})

target("transport")
    set_kind("object")
    add_deps("log", "ws", "ice", "rtp", "rtcp", "srtp", "statistics", "media", "qos")
    add_files("src/transport/*.cpp",
    "src/transport/channel/*.cpp",
    "src/transport/paced_sender/*.cpp",
    "src/qos/web/web_media_handler.cpp")
    add_includedirs("src/media/resolution_adapter")
    add_includedirs("src/media/video/scale")
    add_includedirs("src/transport",
    "src/transport/channel",
    "src/transport/paced_sender", {public = true})

target("media")
    set_kind("object")
    add_deps("log", "frame", "common", "rtp")
    if desktop_hevc then
        add_packages("x265", "ffmpeg-hevc")
        add_files("src/media/video/hevc/*.cpp")
    end
    if is_harmony then
        add_files("src/media/video/decode/harmony/*.cpp")
        add_syslinks("native_media_codecbase", "native_media_core", "native_media_vdec", "hilog_ndk.z", {public = true})
    end
    if is_os("windows") then
        add_files("src/media/wmf/*.cpp",
        "src/media/video/encode/wmf/*.cpp",
        "src/media/video/encode/*.cpp",
        "src/media/video/decode/*.cpp",
        "src/media/video/decode/wmf/*.cpp",
        "src/media/video/encode/openh264/*.cpp",
        "src/media/video/decode/openh264/*.cpp",
        "src/media/video/encode/avt/*.cpp",
        "src/media/video/decode/dav1d/*.cpp")
        add_includedirs("src/media/video/encode",
        "src/media/video/decode",
        "src/media/video/decode/wmf",
        "src/media/video/encode/openh264",
        "src/media/video/decode/openh264",
        "src/media/video/encode/avt",
        "src/media/video/decode/dav1d", {public = true})
        add_syslinks("d3d11", "dxgi", "dxguid", "mfplat", "mf", "mfuuid",
            "wmcodecdspuuid", "ole32", "oleaut32", "strmiids", "winmm", {public = true})
        if is_arch("x64", "x86_64") or is_config("USE_CUDA", true) then
            add_files("src/media/video/encode/nvcodec/*.cpp",
                "src/media/nvcodec/NvEncoder.cpp",
                "src/media/nvcodec/nv_encoder_d3d11.cpp",
                "src/media/nvcodec/nvcodec_api.cpp")
            add_includedirs("src/media/video/encode/nvcodec", "src/media/nvcodec",
                "thirdparty/nvcodec/interface", {public = true})
        end
        if is_config("USE_CUDA", true) then
            add_files("src/media/video/decode/nvcodec/*.cpp",
                "src/media/nvcodec/NvDecoder.cpp", "src/media/nvcodec/NvEncoderCuda.cpp",
                "src/media/nvcodec/nvcodec_common.cpp")
            add_includedirs("src/media/video/decode/nvcodec",
                path.join(get_cuda_dir(), "include"), {public = true})
        end
    elseif is_os("linux") or is_android or is_harmony then
        add_files("src/media/video/encode/*.cpp",
        "src/media/video/decode/*.cpp",
        "src/media/video/encode/openh264/*.cpp",
        "src/media/video/decode/openh264/*.cpp",
        "src/media/video/encode/avt/*.cpp",
        "src/media/video/decode/dav1d/*.cpp")
        add_includedirs("src/media/video/encode",
        "src/media/video/decode",
        "src/media/video/encode/openh264",
        "src/media/video/decode/openh264",
        "src/media/video/encode/avt",
        "src/media/video/decode/dav1d", {public = true})
        if is_arch("x86_64") and is_config("USE_CUDA", true) then
            add_files("src/media/video/encode/nvcodec/*.cpp",
            "src/media/video/decode/nvcodec/*.cpp",
            "src/media/nvcodec/*.cpp")
            add_includedirs("src/media/video/encode/nvcodec",
            "src/media/video/decode/nvcodec",
            "src/media/nvcodec",
            "thirdparty/nvcodec/interface", {public = true})
            add_includedirs(path.join(get_cuda_dir(), "include"), {public = true})
        elseif is_arch("arm64", "aarch64") then
        end
    elseif is_os("macosx") then
        add_files("src/media/video/encode/*.cpp",
        "src/media/video/decode/*.cpp",
        "src/media/video/encode/openh264/*.cpp",
        "src/media/video/decode/openh264/*.cpp",
        "src/media/video/encode/video_toolbox/*.mm",
        "src/media/video/decode/video_toolbox/*.mm",
        "src/media/video/scale/*.mm",
        "src/media/video/encode/avt/*.cpp",
        "src/media/video/decode/dav1d/*.cpp")
        add_includedirs("src/media/video/encode",
        "src/media/video/decode",
        "src/media/video/encode/openh264",
        "src/media/video/decode/openh264",
        "src/media/video/encode/video_toolbox",
        "src/media/video/decode/video_toolbox",
        "src/media/video/scale",
        "src/media/video/encode/avt",
        "src/media/video/decode/dav1d", {public = true})
    elseif is_iphoneos then
        add_files("src/media/video/encode/*.cpp",
        "src/media/video/decode/*.cpp",
        "src/media/video/encode/video_toolbox/*.mm",
        "src/media/video/decode/video_toolbox/*.mm",
        "src/media/video/scale/*.mm",
        "src/media/video/encode/avt/*.cpp",
        "src/media/video/decode/dav1d/*.cpp")
        add_includedirs("src/media/video/encode",
        "src/media/video/decode",
        "src/media/video/encode/video_toolbox",
        "src/media/video/decode/video_toolbox",
        "src/media/video/scale",
        "src/media/video/encode/avt",
        "src/media/video/decode/dav1d", {public = true})
    end
    if is_android then
        add_files("src/media/mediacodec/*.cpp",
            "src/media/video/encode/mediacodec/*.cpp",
            "src/media/video/decode/mediacodec/*.cpp")
        add_includedirs("src/media/mediacodec")
    end
    if is_config("MINIRTC_ENABLE_AOM", true) then
        add_files("src/media/video/encode/aom/*.cpp",
            "src/media/video/decode/aom/*.cpp")
        add_includedirs("src/media/video/encode/aom",
            "src/media/video/decode/aom", {public = true})
    end
    add_files("src/media/audio/encode/*.cpp",
        "src/media/audio/decode/*.cpp",
        "src/media/audio/jitter/*.cpp",
        "src/media/resolution_adapter/*.cpp",
        "src/media/video/assemble_frame/*.cpp",
        "src/media/video/playout/*.cpp|*_test.cpp")
    add_includedirs("src/media/resolution_adapter")
    add_includedirs("src/media/audio/encode",
        "src/media/audio/decode",
        "src/media/audio/jitter",
        "src/media/video/assemble_frame",
        "src/media/video/playout",
        "src/api", "src/media", {public = true})

target("pc")
    set_kind("object")
    add_deps("log", "ws", "ice", "transport", "inih", "common")
    add_files("src/pc/*.cpp")
    add_includedirs("src/pc", "src/api", {public = true})

target("minirtc")
    set_kind("static")
    add_deps("log", "pc")
    if desktop_hevc then
        add_packages("x265", "ffmpeg-hevc", {public = true})
    end
    add_files("src/rtc/*.cpp")
    add_includedirs("src/rtc", "src/api")

    if is_os("windows") then
        add_syslinks("iphlpapi", "ws2_32", {public = true})
        if is_config("USE_CUDA", true) then
            add_syslinks("d3d11", "dxgi", {public = true})
            add_linkdirs("thirdparty/nvcodec/lib/x64")
            add_linkdirs(path.join(get_cuda_dir(), "lib/x64"))
        end
        add_links("Shell32", "Advapi32", "Dnsapi", "Shlwapi", "Crypt32", 
        "ws2_32", "User32", "Strmiids", "Mfuuid", "Mfplat", "Mf",
        "Secur32", "Bcrypt")
        -- add_links("cuda", "nvencodeapi", "nvcuvid")
    elseif is_os("linux") then
        if is_arch("x86_64") and is_config("USE_CUDA", true) then
            add_linkdirs("thirdparty/nvcodec/lib/x64")
            add_linkdirs("thirdparty/nvcodec/lib/linux/stubs/x86_64")
            add_linkdirs(path.join(get_cuda_dir(), "lib64"))
            -- add_links("cuda", "nvidia-encode", "nvcuvid")
        elseif is_arch("arm64", "aarch64") then
        end
    elseif is_os("macosx") then

    end

    add_installfiles("src/api/minirtc.h", "src/api/i444_frame.h", {prefixdir = "include"})

    -- add_rules("utils.symbols.export_all", {export_classes = true})
-- after_install(function (target)
--     os.rm("$(projectdir)/out/lib/*.a")
--     os.rm("$(projectdir)/out/include/log.h")
-- end)

-- Deterministic unit test for the video playout buffer. Self-contained: the
-- buffer, the frame base it carries, and the test driver are compiled together
-- so the test links without dragging in the whole media object graph. Not
-- built by default; `xmake b video_playout_buffer_test` builds it.
target("hevc_sps_chroma_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/hevc_sps_chroma_test.cpp")
    add_includedirs("src/ice", "src/media")

if desktop_hevc then
    target("i444_conversion_test")
        set_kind("binary")
        set_default(false)
        add_files("tests/i444_conversion_test.cpp")
        add_includedirs("src/api")
        if is_plat("linux") then
            add_syslinks("pthread")
        end
    target_end()

    target("hevc_444_roundtrip_test")
        set_kind("binary")
        set_default(false)
        add_files("tests/hevc_444_roundtrip_test.cpp")
        add_includedirs("src/common", "src/api", "src/frame", "src/media", "src/media/video/decode",
                        "src/media/video/encode", "src/media/video/hevc")
        add_deps("minirtc")
    target_end()
end

target("video_playout_buffer_test")
    set_kind("binary")
    set_default(false)
    add_files("src/media/video/playout/video_playout_buffer.cpp",
        "src/media/video/playout/video_playout_buffer_test.cpp",
        "src/frame/video_frame.cpp")
    add_includedirs("src/media/video/playout", "src/frame", "src/common",
        "src/api")

target("video_keyframe_recovery_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/video_keyframe_recovery_test.cpp")
    add_deps("minirtc")
    add_packages("spdlog")
    add_includedirs("src/api", "src/common", "src/log", "src/thread", "src/statistics",
        "src/rtp/rtp_packet", "src/rtcp", "src/rtcp/rtcp_packet", "src/rtcp/rtp_feedback",
        "src/transport/channel", "src/qos", "src/fec", "src/frame", "src/media/video/playout")

-- Regression: a media packet that arrives after its frame was abandoned must
-- still be reported to RFC 8888 congestion-control feedback as received;
-- otherwise the remote sender's loss tracker counts a delivered packet lost.
target("video_obsolete_arrival_feedback_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/video_obsolete_arrival_feedback_test.cpp")
    add_deps("minirtc")
    add_packages("spdlog")
    add_includedirs("src/api", "src/common", "src/log", "src/thread", "src/statistics",
        "src/rtp/rtp_packet", "src/rtcp", "src/rtcp/rtcp_packet", "src/rtcp/rtp_feedback",
        "src/transport/channel", "src/qos", "src/fec", "src/frame", "src/media/video/playout")

-- Wave-5A data-channel transport benchmark: RingBuffer MPMC stress plus a
-- loopback latency/loss harness wiring DataChannelSend to DataChannelReceive
-- over an in-process simulated link. Links the static minirtc library so
-- unreferenced media/ice objects are dropped; the data-channel pull chain is
-- small (rtp/rtcp/thread/kcp). Not built by default;
-- `xmake b data_channel_latency_test` builds it.
target("data_channel_latency_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/data_channel_latency_test.cpp")
    add_deps("minirtc")
    add_includedirs("src", "src/api", "src/common", "src/log", "src/thread",
        "src/ringbuffer", "src/statistics", "src/rtp/rtp_packet",
        "src/rtp/rtp_packetizer", "src/rtcp", "src/rtcp/rtcp_packet",
        "src/rtcp/rtp_feedback", "src/transport", "src/transport/channel",
        "src/transport/paced_sender", "src/qos", "src/ice", "src/ws",
        "src/fec", "src/frame", "src/media", "src/srtp")
    if is_os("macosx") then
        add_frameworks("VideoToolbox", "CoreMedia", "CoreVideo", "Security",
            "Foundation", "SystemConfiguration")
    end

-- Wave-5A minimum-parity-floor test for the RS-v1 FEC sender. Compiles the
-- production fec objects directly; the log shim under tests/shim avoids the
-- spdlog dependency so the binary stays self-contained.
target("fec_parity_floor_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/fec_parity_floor_test.cpp",
        "src/fec/rtp_fec.cpp",
        "src/fec/fec_adaptation_controller.cpp",
        "src/fec/fec_encoder.cpp",
        "src/fec/rs_small.cpp",
        "src/fec/fec_decoder.cpp")
    add_includedirs("tests/shim", "src", "src/api", "src/common", "src/fec")
    add_packages("openfec")
-- Wave-6B wide-block NEON GF(256) RS FEC (k <= 48, r <= 16) plus the
-- FEC-aware first-NACK hold-off. Compiles the production fec objects and
-- the real NackRequester with the same log shim as fec_parity_floor_test;
-- covers the 48/16 NEON encode+decode microbenchmark, the 45-packet
-- keyframe burst-recovery comparison against legacy 16/4 shaping, the
-- rs-v1 bit-exactness invariant, the SDP wide negotiation fall-back, and
-- the isolated-loss vs burst-loss NACK timing contract.
target("wide_fec_and_nack_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/wide_fec_and_nack_test.cpp",
        "src/fec/rtp_fec.cpp",
        "src/fec/fec_adaptation_controller.cpp",
        "src/fec/fec_encoder.cpp",
        "src/fec/rs_small.cpp",
        "src/fec/fec_decoder.cpp",
        "src/qos/nack_requester.cc",
        "src/qos/histogram.cc",
        "src/common/api/units/timestamp.cc",
        "src/common/api/units/time_delta.cc")
    add_includedirs("tests/shim", "src", "src/api", "src/common", "src/fec",
        "src/qos")
    if is_plat("windows") then
        add_files("src/log/log.cpp")
        add_includedirs("src/log")
        add_packages("spdlog")
    else
        -- nack_requester.cc quote-includes "log.h"; the root-scope src/log
        -- includedir precedes target-local ones, so only -iquote (searched
        -- before -I for quote-includes) lets the shim win over the real
        -- spdlog-backed header.
        add_cxflags("-iquote", path.join(os.scriptdir(), "tests/shim"))
    end
    add_packages("openfec")
-- The send-side regression replays compile only the QoS object graph.
local function congestion_replay_test(name)
    target(name)
        set_kind("binary")
        set_default(false)
        add_files("tests/" .. name .. ".cpp",
            "src/qos/congestion_control.cpp",
            "src/qos/send_side_bandwidth_estimation.cc",
            "src/qos/loss_based_bwe_v2.cc",
            "src/qos/delay_based_bwe.cc",
            "src/qos/aimd_rate_control.cc",
            "src/qos/probe_controller.cc",
            "src/qos/probe_bitrate_estimator.cc",
            "src/qos/acknowledged_bitrate_estimator.cc",
            "src/qos/acknowledged_bitrate_estimator_interface.cc",
            "src/qos/bitrate_estimator.cc",
            "src/qos/alr_detector.cc",
            "src/qos/packet_loss_tracker.cc",
            "src/qos/bwe_defines.cc",
            "src/qos/inter_arrival.cc",
            "src/qos/inter_arrival_delta.cc",
            "src/qos/trendline_estimator.cc",
            "src/qos/overuse_detector.cc",
            "src/qos/overuse_estimator.cc",
            "src/qos/link_capacity_estimator.cc",
            "src/qos/robust_throughput_estimator.cc",
            "src/qos/interval_budget.cc",
            "src/common/api/units/timestamp.cc",
            "src/common/api/units/time_delta.cc",
            "src/common/api/units/data_rate.cc",
            "src/common/api/transport/network_types.cc")
        local shim_dir = path.join(os.scriptdir(), "tests/shim")
        add_includedirs(shim_dir, "src", "src/qos", "src/common", "src/api",
            "src/log", "src/transport", "src/frame")
        if is_plat("windows") then
            add_files("src/log/log.cpp")
            add_packages("spdlog")
        else
            add_cxflags("-iquote", shim_dir)
        end
    target_end()
end

congestion_replay_test("congestion_random_loss_test")
congestion_replay_test("congestion_feedback_recovery_test")

-- Narrow regression for the SendSideBandwidthEstimation rate-test state
-- machine: RTT/severe-loss backoff must win, in_alr must not be tested, and a
-- feedback gap plus one late sample must not become a capacity conclusion.
-- `xmake b send_side_rate_test_guard_test`.
target("send_side_rate_test_guard_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/send_side_rate_test_guard_test.cpp",
        "src/qos/send_side_bandwidth_estimation.cc",
        "src/qos/loss_based_bwe_v2.cc",
        "src/qos/bwe_defines.cc",
        "src/common/api/units/timestamp.cc",
        "src/common/api/units/time_delta.cc",
        "src/common/api/units/data_rate.cc",
        "src/common/api/transport/network_types.cc")
    local guard_shim = path.join(os.scriptdir(), "tests/shim")
    add_includedirs(guard_shim, "src", "src/qos", "src/common", "src/api",
        "src/log", "src/transport", "src/frame")
    if is_plat("windows") then
        add_files("src/log/log.cpp")
        add_packages("spdlog")
    else
        add_cxflags("-iquote", guard_shim)
    end

-- Regression for low-output desktop probing: a probe burst absorbed by a
-- shallow queue, or a probe-only feedback report, must not be replayed into
-- the media delay trend and collapse the target to the encoded output.
-- `xmake b delay_based_bwe_probe_test`.
target("delay_based_bwe_probe_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/delay_based_bwe_probe_test.cpp",
        "src/qos/delay_based_bwe.cc",
        "src/qos/aimd_rate_control.cc",
        "src/qos/inter_arrival.cc",
        "src/qos/inter_arrival_delta.cc",
        "src/qos/trendline_estimator.cc",
        "src/qos/overuse_detector.cc",
        "src/qos/overuse_estimator.cc",
        "src/qos/link_capacity_estimator.cc",
        "src/qos/bwe_defines.cc",
        "src/common/api/units/timestamp.cc",
        "src/common/api/units/time_delta.cc",
        "src/common/api/units/data_rate.cc",
        "src/common/api/transport/network_types.cc")
    local probe_shim = path.join(os.scriptdir(), "tests/shim")
    add_includedirs(probe_shim, "src", "src/qos", "src/common", "src/api",
        "src/log", "src/transport", "src/frame")
    if is_plat("windows") then
        add_files("src/log/log.cpp")
        add_packages("spdlog")
    else
        add_cxflags("-iquote", probe_shim)
    end

-- ZeroHzFrameDetector unit test + microbenchmark: state machine coverage
-- (armed/idle/heartbeat/keyframe/geometry) plus the Wave-5B crisp-refresh
-- verdict contract (exactly one kQualityRefresh per settle, never looping
-- while static, re-arming only on fresh motion). Header-only target; links
-- CoreVideo on macOS for the CVPixelBuffer hashing path.
-- `xmake b zero_hz_detector_test && xmake r zero_hz_detector_test`.
target("zero_hz_detector_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/zero_hz_detector_test.cpp")
    add_includedirs("src", "src/api")
    if is_os("macosx") then
        add_frameworks("CoreVideo")
    end

-- Wave-6 regression test for native-frame materialization: exercises the real
-- NativeVideoFrameRef/RawFrame copy+seal path with known plane bytes, plus the
-- real OpenH264 production encoder as proof that a materialized frame is
-- usable encoder input. Portable: runs on every host platform.
-- `xmake b native_frame_materialization_test && xmake r native_frame_materialization_test`.
target("native_frame_materialization_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/native_frame_materialization_test.cpp",
        "src/frame/video_frame.cpp",
        "src/frame/native_nv12_frame.cpp",
        "src/common/clock/system_clock.cpp",
        "src/media/video/encode/openh264/openh264_encoder.cpp",
        "src/media/video/encode/h264_bitstream_parser.cpp",
        "src/log/log.cpp")
    add_includedirs("src", "src/api", "src/log", "src/frame", "src/common",
        "src/media", "src/media/video/encode",
        "src/media/video/encode/openh264")
    add_packages("spdlog", "openh264", "libyuv")
    if is_os("macosx") then
        add_frameworks("VideoToolbox", "CoreMedia", "CoreVideo",
            "Foundation")
    end

-- Windows-only offline exerciser for the real Media Foundation hardware
-- encode path. Feeds packed and retained CPU NV12 into the real
-- WmfVideoEncoder (H.264 and H.265), and verifies parseable Annex-B output at
-- 640x360 and at the exact Wave-6 host resolution class 2560x1440. No capture
-- device, no network; every step is deadline-bounded inside the production
-- encoder. `xmake b wmf_encode_synthetic_test && xmake r wmf_encode_synthetic_test`.
if is_os("windows") then
    target("wmf_encode_synthetic_test")
        set_kind("binary")
        set_default(false)
        add_files("tests/wmf_encode_synthetic_test.cpp",
            "src/frame/video_frame.cpp",
            "src/frame/native_nv12_frame.cpp",
            "src/common/clock/system_clock.cpp",
            "src/media/wmf/wmf_utils.cpp",
            "src/media/video/encode/wmf/wmf_video_encoder.cpp",
            "src/media/video/encode/h264_bitstream_parser.cpp",
            "src/media/video/encode/openh264/openh264_encoder.cpp",
            "src/log/log.cpp")
        add_includedirs("src", "src/api", "src/log", "src/frame", "src/common",
            "src/media", "src/media/wmf", "src/media/video/encode",
            "src/media/video/encode/wmf",
            "src/media/video/encode/openh264")
        add_packages("spdlog", "openh264", "libyuv")
        add_syslinks("mfplat", "mf", "mfuuid", "ole32", "oleaut32",
            "strmiids")
    target_end()
end

-- Shared recipe for the macOS-only VideoToolbox hardware tests. Each test
-- binary is self-contained: it compiles the real encoder/decoder objects
-- plus the frame/clock support they pull in, so no minirtc library target
-- is needed. Not built by default; `xmake b <name>` builds one.
local vt_hardware_test_sources = {
    "src/media/video/encode/video_toolbox/video_toolbox_encoder.mm",
    "src/media/video/decode/video_toolbox/video_toolbox_decoder.mm",
    "src/media/video/encode/h264_bitstream_parser.cpp",
    "src/frame/video_frame.cpp",
    "src/frame/raw_frame.cpp",
    "src/frame/native_nv12_frame.cpp",
    "src/frame/audio_frame.cpp",
    "src/common/clock/system_clock.cpp",
    "src/log/log.cpp"}

local function vt_hardware_test(name)
    target(name)
        set_kind("binary")
        set_default(false)
        add_files("tests/" .. name .. ".mm")
        for _, source in ipairs(vt_hardware_test_sources) do
            add_files(source)
        end
        add_includedirs("src", "src/api", "src/log", "src/frame",
            "src/common", "src/media",
            "src/media/video/encode",
            "src/media/video/encode/video_toolbox",
            "src/media/video/encode/openh264",
            "src/media/video/decode",
            "src/media/video/decode/video_toolbox",
            "src/media/video/assemble_frame",
            "src/media/video/playout",
            "src/media/resolution_adapter")
        add_packages("spdlog", "openh264", "libyuv")
        add_frameworks("VideoToolbox", "CoreMedia", "CoreVideo",
            "Foundation")
    target_end()
end

if is_os("macosx") then
    -- VideoToolbox crisp-refresh quality verification on real Apple Silicon:
    -- encodes a scroll-then-settle sequence twice (crisp refresh off/on),
    -- decodes through the real VideoToolboxDecoder, and measures exact
    -- Y-plane PSNR against the ground-truth text frame plus per-frame decode
    -- latency. `xmake b vt_crisp_refresh_quality_test`.
    vt_hardware_test("vt_crisp_refresh_quality_test")

    -- Inline-decode capability probing and zero-copy reassembly contract
    -- verification: ReceivedFrame(capacity) contiguous-write/SetSize
    -- semantics, full-range BT.709 native 420f encode/decode round trip
    -- preserving extremes beyond [16,235], and CanDecodeInline
    -- classification (fresh/steady/IDR/param-change/recovery) for H.264
    -- and H.265. `xmake b inline_decode_and_reassembly_test`.
    vt_hardware_test("inline_decode_and_reassembly_test")
end

-- Deterministic spatial-fit and resolution-ladder test for the real
-- ResolutionAdapter: desktop, ultrawide, portrait, 16:10, 4:3/5:4, odd and
-- sub-tier sources across 30/60/90/120/144 fps, every quality tier and
-- degradation preference, a dense bitrate sweep, floor/ceiling probe
-- boundaries, a zero-allocation hot-path check, and an ns/call microbench.
-- `xmake b resolution_adapter_fit_test && xmake r resolution_adapter_fit_test`.
target("resolution_adapter_fit_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/resolution_adapter_fit_test.cpp",
        "src/media/resolution_adapter/resolution_adapter.cpp",
        "src/media/resolution_adapter/nv12_scaler.cpp",
        "src/frame/video_frame.cpp")
    add_includedirs("src", "src/api", "src/frame", "src/common",
        "src/media/resolution_adapter")
    add_packages("libyuv")

-- Frame-rate-priority regression: a resolution probe must not have its
-- frame-rate bar rewritten by a cadence change mid-trial; MaintainFrameRate
-- recovers the cap on encoder health instead of waiting forever for native
-- pixels; only Balanced/MaintainResolution proactively spend fps for pixels.
-- `xmake b mfr_fps_priority_test && xmake r mfr_fps_priority_test`.
target("mfr_fps_priority_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/mfr_fps_priority_test.cpp")
    add_includedirs("src", "src/api", "src/media/resolution_adapter", "src/transport")

-- SIMD parity and benchmark for SdrColor::Normalize + direct NV12Scale.
-- `xmake b sdr_color_simd_test && xmake r sdr_color_simd_test`.
target("sdr_color_simd_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/sdr_color_simd_test.cpp",
        "src/media/resolution_adapter/nv12_scaler.cpp")
    add_includedirs("src", "src/api", "src/media/resolution_adapter")
    add_packages("libyuv")

if is_os("windows") then
    target("nvenc_quality_and_latency_test")
        set_kind("binary")
        set_default(false)
        add_deps("media", "frame", "common", "log")
        add_files("tests/nvenc_quality_and_latency_test.cpp")
        add_includedirs("src", "src/api", "src/log", "src/frame", "src/common",
            "src/media", "src/media/nvcodec", "src/media/video/encode",
            "src/media/video/encode/nvcodec", "thirdparty/nvcodec/interface")
        add_packages("spdlog", "openh264", "libyuv", "svt-av1", "dav1d",
            "libopus")
        add_syslinks("d3d11", "dxgi", "mfplat", "mf", "mfuuid", "ole32",
            "oleaut32", "strmiids")
    target_end()

    target("d3d11_decode_roundtrip_test")
        set_kind("binary")
        set_default(false)
        add_deps("media", "frame", "common", "log")
        add_files("tests/d3d11_decode_roundtrip_test.cpp")
        add_includedirs("src", "src/api", "src/log", "src/frame", "src/common",
            "src/media", "src/media/nvcodec", "src/media/wmf",
            "src/media/video/encode", "src/media/video/encode/nvcodec",
            "src/media/video/decode", "src/media/video/decode/wmf",
            "thirdparty/nvcodec/interface")
        add_packages("spdlog", "openh264", "libyuv", "svt-av1", "dav1d",
            "libopus")
        add_syslinks("d3d11", "dxgi", "mfplat", "mf", "mfuuid", "ole32",
            "oleaut32", "strmiids", "opengl32", "user32", "gdi32")
    target_end()
end

target("svt_av1_roundtrip_test")
    set_kind("binary")
    set_default(false)
    add_deps("media", "frame", "common", "log")
    add_files("tests/svt_av1_roundtrip_test.cpp")
    add_includedirs("src", "src/api", "src/log", "src/frame", "src/common",
        "src/media", "src/media/video/encode", "src/media/video/encode/avt",
        "src/media/video/decode", "src/media/video/decode/dav1d")
    add_packages("spdlog", "openh264", "libyuv", "svt-av1", "dav1d", "libopus")
    if is_os("windows") then
        add_syslinks("d3d11", "dxgi", "mfplat", "mf", "mfuuid", "ole32",
            "oleaut32", "strmiids")
    end
target_end()

target("task_queue_precision_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/task_queue_precision_test.cpp",
        "src/thread/thread_base.cpp",
        "src/log/log.cpp")
    add_includedirs("src", "src/api", "src/log", "src/common", "src/thread")
    add_packages("spdlog", "concurrentqueue")
target_end()

target("pacing_config_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/pacing_config_test.cpp",
        "src/qos/pacing_controller.cc",
        "src/qos/bitrate_prober.cc",
        "src/qos/prioritized_packet_queue.cc",
        "src/rtp/rtp_packet/rtp_packet_to_send.cpp",
        "src/rtp/rtp_packet/rtp_packet.cpp",
        "src/common/api/clock/clock.cc",
        "src/common/clock/system_clock.cpp",
        "src/common/api/transport/network_types.cc",
        "src/common/api/units/timestamp.cc",
        "src/common/api/units/time_delta.cc",
        "src/common/api/units/data_rate.cc",
        "src/common/api/units/data_size.cc",
        "src/log/log.cpp")
    add_includedirs("src", "src/api", "src/common", "src/log", "src/qos",
        "src/transport", "src/transport/paced_sender", "src/fec", "src/ice",
        "src/rtcp", "src/rtcp/rtcp_packet", "src/rtcp/rtp_feedback", "src/rtp",
        "src/rtp/rtp_packet", "src/ws")
    add_packages("spdlog", "asio")
target_end()

target("video_packet_loss_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/video_packet_loss_test.cpp")
    add_includedirs("src/statistics")
target_end()

target("ice_address_policy_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/ice_address_policy_test.cpp", "src/ws/direct_route.cpp")
    add_includedirs("src/ice", "src/common", "src/ws")
    if is_os("windows") then
        add_syslinks("iphlpapi", "ws2_32")
    end
    add_packages("asio")
target_end()

target("ice_relay_upgrade_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/ice_relay_upgrade_test.cpp", "src/ice/punch_config.cpp",
        "src/ice/punch_protocol.cpp", "src/ice/punch_scheduler.cpp",
        "src/ice/punch_coordinator.cpp")
    add_includedirs("src/ice", "src/api")
    add_packages("libnice", "nlohmann_json")
target_end()

target("rtp_cow_and_fec_bench_test")
    set_kind("binary")
    set_default(false)
    add_files("tests/rtp_cow_and_fec_bench_test.cpp",
        "src/rtp/rtp_packet/rtp_packet.cpp",
        "src/rtp/rtp_packet/rtp_packet_h264.cpp",
        "src/fec/rtp_fec.cpp",
        "src/fec/fec_adaptation_controller.cpp",
        "src/fec/fec_encoder.cpp",
        "src/fec/rs_small.cpp",
        "src/fec/fec_decoder.cpp",
        "src/log/log.cpp")
    add_includedirs("src", "src/api", "src/log", "src/common", "src/fec",
        "src/rtp", "src/rtp/rtp_packet")
    add_packages("spdlog", "openfec")
target_end()

target("rtp_rx_and_qos_bench_test")
    set_kind("binary")
    set_default(false)
    add_deps("rtp", "rtcp", "qos", "fec", "common", "log")
    add_files("tests/rtp_rx_and_qos_bench_test.cpp")
    add_includedirs("src", "src/api", "src/log", "src/common", "src/fec",
        "src/qos", "src/rtp", "src/rtp/rtp_packet", "src/rtcp",
        "src/rtcp/rtp_feedback")
    add_packages("spdlog", "openfec")
target_end()
