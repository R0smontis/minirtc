-- Only the native HEVC decoder, plus dynamically loaded NVENC on x64 PCs.
-- No ffmpeg tools, media protocols, format demuxers or CUDA SDK dependency.
package("ffmpeg-hevc")
    set_homepage("https://ffmpeg.org")
    set_description("Desktop HEVC RExt codecs for MiniRTC")
    set_license("LGPL-2.1-or-later")
    add_urls("https://ffmpeg.org/releases/ffmpeg-$(version).tar.xz")
    add_versions("7.1.6", "d1406dea139dba8b99409d78222272fe25fe30cc5dad7e11c70874f45e4ed17f")
    -- Part of the build hash, so an installed copy without the change is rebuilt.
    add_configs("nvenc_seamless_rate", {description = "Change the NVENC bitrate without restarting the stream.",
        default = true, type = "boolean"})
    add_links("avcodec", "avutil")
    if is_plat("linux") then
        add_syslinks("dl", "m", "pthread")
    elseif is_plat("windows") then
        add_syslinks("bcrypt", "user32", "ole32")
        add_deps("msys2", {configs = {msystem = "UCRT64", base_devel = true, make = true}})
    end
    if is_arch("x64", "x86_64") then
        add_deps("nasm~host", {host = true})
        if is_plat("windows", "linux") then
            add_resources("7.1.6", "nvcodec",
                "https://github.com/FFmpeg/nv-codec-headers/archive/refs/tags/n12.2.72.0.tar.gz",
                "dbeaec433d93b850714760282f1d0992b1254fc3b5a6cb7d76fc1340a1e47563")
        end
    end

    on_install("windows", "linux", "macosx", function (package)
        import("package.tools.autoconf")
        local configs = {"--disable-everything", "--disable-autodetect", "--disable-programs",
            "--disable-doc", "--disable-network", "--disable-debug", "--disable-shared",
            "--enable-static", "--disable-avdevice", "--disable-avfilter", "--disable-avformat",
            "--disable-swresample", "--disable-swscale", "--enable-decoder=hevc"}
        configs.host = ""
        if package:is_plat("windows", "linux") and package:is_arch("x64", "x86_64") then
            local headers = os.dirs(path.join(package:resourcedir("nvcodec"), "**", "ffnvcodec"))[1]
            assert(headers, "missing nv-codec-headers")
            os.cp(headers, "ffnvcodec")
            -- A pinned header-only SDK needs no system pkg-config file. Run
            -- FFmpeg's compiler checks against it even under MSVC/MSYS2.
            io.replace("configure", [[check_pkg_config ffnvcodec "ffnvcodec >= 12.1.14.0"]],
                [[check_cc ffnvcodec "$ffnv_hdr_list" "NV_ENCODE_API_FUNCTION_LIST api;" -I. ||
    check_pkg_config ffnvcodec "ffnvcodec >= 12.1.14.0"]], {plain = true})
            -- FFmpeg resets NVENC and forces an IDR for every bitrate change.
            -- A desktop stream follows the network estimate all the time, so
            -- each change showed as a pulse of blur across the whole picture.
            if package:config("nvenc_seamless_rate") then
                local _, count = io.replace("libavcodec/nvenc.c",
                    "            params.resetEncoder = 1;\n            params.forceIDR = 1;\n", "", {plain = true})
                assert(count == 1, "nvenc.c: bitrate reconfiguration has changed")
            end
            table.insert(configs, "--enable-ffnvcodec")
            table.insert(configs, "--enable-nvenc")
            table.insert(configs, "--enable-encoder=hevc_nvenc")
        end
        local opt = {}
        if package:is_plat("windows") then
            table.insert(configs, "--target-os=win32")
            table.insert(configs, "--toolchain=msvc")
            table.insert(configs, "--enable-w32threads")
            table.insert(configs, "--extra-cflags=-" .. package:runtimes())
            opt.envs = autoconf.buildenvs(package)
            if not opt.envs.PATH then
                local msvc = package:toolchain("msvc")
                opt.envs.PATH = os.joinenvs(os.getenv("PATH"), msvc:runenvs())
            end
        else
            table.insert(configs, "--enable-pic")
            table.insert(configs, "--enable-pthreads")
            if package:is_plat("macosx") then
                table.insert(configs, "--target-os=darwin")
                table.insert(configs, "--cc=clang")
            elseif package:has_tool("cc", "clang") then
                table.insert(configs, "--cc=clang")
            end
        end
        autoconf.install(package, configs, opt)
        if package:is_plat("windows") then
            for _, lib in ipairs(os.files(package:installdir("lib", "*.a"))) do
                os.mv(lib, (lib:gsub("^(.+[\\/])lib(.+)%.a$", "%1%2.lib")))
            end
        end
    end)

    on_test(function (package)
        assert(package:has_cfuncs("avcodec_find_decoder", {includes = "libavcodec/avcodec.h"}))
    end)
package_end()
