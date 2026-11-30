const std = @import("std");
const builtin = @import("builtin");
const emsdk_source = @import("emsdk_source.zig");
// C header -> Zig bindings. Zig 0.17 removed `@cImport`; translate-c is the
// `translate_c` package now (Aro-based), driven from the build graph.
const Translator = @import("translate_c").Translator;

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    // iOS SDK path — passed by the consumer's build.zig for cross-compilation.
    const ios_sdk_path = b.option([]const u8, "ios_sdk_path", "iOS SDK path for cross-compilation");

    const box2d_dep = b.dependency("box2d_c", .{
        .target = target,
        .optimize = optimize,
    });

    const box2d_lib = box2d_dep.artifact("box2d");

    // Plugin module — exports Components and Systems for the engine
    const mod = b.addModule("labelle_box2d", .{
        .root_source_file = b.path("src/root.zig"),
        .target = target,
        .optimize = optimize,
    });
    mod.linkLibrary(box2d_lib);

    // `box2d_c`: Zig bindings for `box2d/box2d.h`, imported by src/root.zig.
    // This is what `@cImport(@cInclude("box2d/box2d.h"))` did inside the
    // source before Zig 0.17. The header comes from the include tree the
    // box2d library installs (the same tree `linkLibrary` exposes).
    //
    // `@cImport` took its include paths and macros from the module that
    // contained it. A translate-c run does not: every libc sysroot and macro
    // below is therefore given to BOTH the box2d C compile and the
    // translation (same design as labelle-bgfx / labelle-audio).
    const box2d_headers = box2d_lib.getEmittedIncludeTree();
    const bindings: Translator = .init(b.dependency("translate_c", .{}), .{
        .name = "box2d_c",
        .c_source_file = box2d_headers.path(b, "box2d/box2d.h"),
        .target = target,
        .optimize = optimize,
        // `@cImport` gave every struct field a zero default, so
        // `b2.b2Vec2{ .x = 1 }` or `b2.b2QueryFilter{}` compiled. The
        // package leaves that off by default; `b2` is public API of this
        // plugin, so keep the old shape.
        .default_init = true,
    });
    bindings.addIncludePath(box2d_headers);
    mod.addImport("box2d_c", bindings.mod);

    // iOS cross-compilation: add SDK system include paths so box2d C code
    // and the header translation can find math.h, mach/mach_time.h, etc.
    if (ios_sdk_path) |sdk| {
        const include_path = b.graph.cwdRelativePath(b.pathJoin(&.{ sdk, "usr/include" }));
        box2d_lib.root_module.addSystemIncludePath(include_path);
        bindings.addSystemIncludePath(include_path);
    }

    // WASM cross-compilation: Zig does not ship libc headers for
    // `wasm32-emscripten`, so the box2d C compile cannot find
    // <math.h>/<stdlib.h>/etc. (35x `'math.h' file not found` in
    // box2d/math_functions.h). Those headers live in emscripten's SDK
    // sysroot. Plumb the sysroot include path into both the box2d C
    // library artifact (where the C sources compile) and the header
    // translation — mirrors the iOS `ios_sdk_path` block above and
    // labelle-sokol's emsdk fix. Gated strictly on `.emscripten` so
    // desktop / iOS / Android builds are untouched.
    if (target.result.os.tag == .emscripten) {
        if (emscriptenSysroot(b)) |sysroot_include| {
            box2d_lib.root_module.addSystemIncludePath(sysroot_include);
            bindings.addSystemIncludePath(sysroot_include);
        }

        // box2d's core.h maps the WASM CPU branch (`B2_CPU_WASM`) onto
        // `B2_SIMD_SSE2`, which `#include <emmintrin.h>` — x86 SSE2
        // intrinsics. Emscripten only emulates those when the C
        // compile enables wasm SIMD (`-msimd128`); the Zig build of
        // box2d_c uses `-mcpu baseline` for wasm32, so the SSE2
        // intrinsics fail to compile. Force box2d's scalar
        // (`B2_SIMD_NONE`) path — a fully supported box2d
        // configuration — by defining `BOX2D_DISABLE_SIMD`. Define it
        // on both the C library compile AND the header translation, so
        // the bindings are generated under the configuration the
        // library is compiled with. Only for emscripten; desktop /
        // iOS / Android keep their native SIMD path.
        box2d_lib.root_module.addCMacro("BOX2D_DISABLE_SIMD", "1");
        bindings.defineCMacro("BOX2D_DISABLE_SIMD", "1");
    }

    // Android cross-compilation: Zig ships no libc headers for the
    // Android target, so box2d's C sources cannot find <math.h> etc.
    // (35x `'math.h' file not found` in box2d/math_functions.h). Those
    // headers live in the Android NDK sysroot. Plumb the NDK sysroot
    // include paths into both the box2d C library artifact (where the C
    // sources compile) and the header translation — mirrors the iOS
    // `ios_sdk_path` and emscripten blocks above, and labelle-bgfx's own
    // Android sysroot wiring. Gated on the Android ABI so desktop / iOS /
    // wasm builds are untouched.
    if (target.result.abi == .android or target.result.abi == .androideabi) {
        const ndk = androidNdk(b, target);
        for ([_]*std.Build.Module{ box2d_lib.root_module, mod }) |m| {
            for (ndk.includes) |p| m.addSystemIncludePath(p);
            m.addLibraryPath(ndk.lib_dir);
            m.addCMacro("__ANDROID_API__", ndk.api);
            // Android .so consumers need PIC in every archived .o.
            m.pic = true;
        }
        for (ndk.includes) |p| bindings.addSystemIncludePath(p);
        bindings.defineCMacro("__ANDROID_API__", ndk.api);
        bindings.mod.pic = true;
    }

    // labelle-core: injected by the assembler at build time via addImport.
    // When building standalone (tests, remote fetch), use the lazy dependency.
    if (b.dependencyLazy("labelle_core", .{ .target = target, .optimize = optimize })) |core_dep| {
        mod.addImport("labelle-core", core_dep.module("labelle-core"));
    } else |_| {}

    // Test step — compiles and analyses src/root.zig standalone.
    const tests = b.addTest(.{ .root_module = mod });
    const test_step = b.step("test", "Run unit tests");
    test_step.dependOn(&b.addRunArtifact(tests).step);

    // The emsdk-source decision (which emscripten a wasm build compiles
    // against) is std-only and pure: run its tests on the host. Only when
    // this package is the root — a consumer's `test` step is not ours.
    if (b.isRoot()) {
        const emsdk_source_tests = b.addTest(.{
            .root_module = b.createModule(.{
                .root_source_file = b.path("emsdk_source.zig"),
                .target = b.graph.host,
            }),
        });
        test_step.dependOn(&b.addRunArtifact(emsdk_source_tests).step);
    }
}

/// An environment variable read at configure time. The environment is not
/// part of the configure cache key in Zig 0.17 (`FOO=a zig build` then
/// `FOO=b zig build` would not re-run `build()`), so every read poisons the
/// cache: the configure then runs on each `zig build`, as on 0.16.
fn configureEnv(b: *std.Build, key: []const u8) ?[]const u8 {
    b.graph.poisonCache();
    return b.graph.environ_map.get(key);
}

/// Whether `path` exists, probed at configure time (poisons the configure
/// cache: the filesystem outside the package is not a declared input).
fn configureExists(b: *std.Build, path: []const u8) bool {
    b.graph.poisonCache();
    std.Io.Dir.cwd().access(b.graph.io, path, .{}) catch return false;
    return true;
}

/// The emscripten libc include dir for a wasm32-emscripten build.
///
/// Source (emsdk_source.zig, the rule labelle-bgfx, labelle-imgui and
/// labelle-audio use): a valid `EMSDK` (`upstream/emscripten/emcc` +
/// `.emscripten`, as labelle-web's provider exports it) supplies the
/// sysroot, under `EM_CACHE` when set, filled at configure time when cold;
/// the emsdk package is then not fetched at all (labelle-assembler#823).
/// Otherwise `dependencyLazy` fetches the package on first use, as before;
/// its sysroot is populated by the backend's emsdk install (the same
/// package, deduplicated by hash). Null on the configure pass before the
/// package is fetched (the build runner fetches it and runs build() again).
fn emscriptenSysroot(b: *std.Build) ?std.Build.LazyPath {
    const BuildFs = struct {
        b: *std.Build,
        pub fn exists(self: @This(), path: []const u8) bool {
            self.b.graph.poisonCache();
            std.Io.Dir.cwd().access(self.b.graph.io, path, .{}) catch |err| switch (err) {
                error.FileNotFound => return false,
                // Anything else (permissions, I/O) is not "missing": report it
                // rather than silently falling back to the package.
                else => std.debug.panic("emsdk: cannot check EMSDK path '{s}': {s}", .{ path, @errorName(err) }),
            };
            return true;
        }
    };
    const source = emsdk_source.resolve(b.allocator, configureEnv(b, "EMSDK"), .{
        .emcc_name = emsdk_source.emccName(builtin.target.os.tag),
        .em_cache = configureEnv(b, "EM_CACHE"),
    }, BuildFs{ .b = b });
    switch (source) {
        .external => |ext| {
            emsdk_source.ensureSysroot(b, ext);
            return b.graph.cwdRelativePath(ext.sysroot);
        },
        .package => {
            const emsdk = b.dependencyLazy("emsdk", .{}) catch return null;
            return emsdk.path("upstream/emscripten/cache/sysroot/include");
        },
    }
}

const AndroidNdk = struct {
    /// Bionic's `usr/include` and `usr/include/<triple>`.
    includes: [2]std.Build.LazyPath,
    /// `usr/lib/<triple>/<api>`.
    lib_dir: std.Build.LazyPath,
    /// The `__ANDROID_API__` level, matching the toolkit's default Android
    /// min_sdk (28).
    api: []const u8,
};

/// The Android NDK sysroot include/library paths + API level a C compile
/// (and the header translation) needs to find Bionic's
/// <math.h>/<stdlib.h>/etc. Mirrors labelle-bgfx's `applyNdkSysroot`.
/// Panics with an actionable message if the NDK can't be located (only
/// called on the Android path).
fn androidNdk(b: *std.Build, target: std.Build.ResolvedTarget) AndroidNdk {
    const sysroot = androidNdkSysroot(b) orelse
        @panic("Could not find Android NDK. Set ANDROID_NDK_HOME or ANDROID_HOME.");
    const triple: []const u8 = switch (target.result.cpu.arch) {
        .aarch64 => "aarch64-linux-android",
        .x86_64 => "x86_64-linux-android",
        .arm, .thumb => "arm-linux-androideabi",
        .x86 => "i686-linux-android",
        else => @panic("unsupported Android arch for box2d"),
    };
    const api = "28";
    return .{
        .includes = .{
            b.graph.cwdRelativePath(b.pathJoin(&.{ sysroot, "usr/include" })),
            b.graph.cwdRelativePath(b.pathJoin(&.{ sysroot, "usr/include", triple })),
        },
        .lib_dir = b.graph.cwdRelativePath(b.pathJoin(&.{ sysroot, "usr/lib", triple, api })),
        .api = api,
    };
}

/// Locate the Android NDK sysroot, mirroring labelle-bgfx's resolver:
/// `ANDROID_NDK_HOME` first, then `ANDROID_HOME/ndk/<latest>`. Uses the
/// `std.Io.Dir` APIs. Returns null if neither resolves to an existing
/// sysroot. Reads the environment and probes the filesystem at configure
/// time, so it poisons the configure cache (see `configureEnv`).
fn androidNdkSysroot(b: *std.Build) ?[]const u8 {
    const io = b.graph.io;
    const host_tag = switch (builtin.target.os.tag) {
        .linux => "linux-x86_64",
        .macos => "darwin-x86_64",
        .windows => "windows-x86_64",
        else => "linux-x86_64",
    };
    // 1. ANDROID_NDK_HOME
    if (configureEnv(b, "ANDROID_NDK_HOME")) |ndk_home| {
        const sysroot = b.pathJoin(&.{ ndk_home, "toolchains", "llvm", "prebuilt", host_tag, "sysroot" });
        if (configureExists(b, sysroot)) return sysroot;
    }
    // 2. ANDROID_HOME/ndk/<latest>
    if (configureEnv(b, "ANDROID_HOME")) |home| {
        const ndk_dir = b.pathJoin(&.{ home, "ndk" });
        var dir = std.Io.Dir.cwd().openDir(io, ndk_dir, .{ .iterate = true }) catch return null;
        defer dir.close(io);
        var latest: ?[]const u8 = null;
        var iter = dir.iterate();
        while (iter.next(io) catch null) |entry| {
            if (entry.kind == .directory) {
                if (latest) |prev| {
                    if (std.mem.order(u8, entry.name, prev) == .gt) {
                        b.allocator.free(prev);
                        latest = b.allocator.dupe(u8, entry.name) catch null;
                    }
                } else {
                    latest = b.allocator.dupe(u8, entry.name) catch null;
                }
            }
        }
        if (latest) |version| {
            defer b.allocator.free(version);
            const sysroot = b.pathJoin(&.{ ndk_dir, version, "toolchains", "llvm", "prebuilt", host_tag, "sysroot" });
            if (configureExists(b, sysroot)) return sysroot;
        }
    }
    return null;
}
