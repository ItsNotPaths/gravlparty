const std = @import("std");

pub const Real = enum { f32, f64 };

// The world as a library of its own, for a host that needs nothing else (rbr-native). sim/build.zig takes module()
// beside the games, at f32
pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{ .preferred_optimize_mode = .ReleaseFast });
    const real = b.option(Real, "real", "the world's real type, f32 if not given") orelse .f32;

    const static = b.addLibrary(.{ .linkage = .static, .name = "world", .root_module = module(b, b.path("."), target, optimize, real) });
    static.bundle_compiler_rt = true; // its memset and kin are weak: a C runtime's own win
    b.installArtifact(static);

    const test_step = b.step("test", "run the world's tests, in f32 and in f64");
    for ([_]Real{ .f32, .f64 }) |width| {
        const tests = b.addTest(.{ .root_module = b.createModule(.{
            .root_source_file = b.path("tests/world.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "world", .module = module(b, b.path("."), target, optimize, width) }},
        }) });
        test_step.dependOn(&b.addRunArtifact(tests).step);
    }
}

// src/root.zig in the given directory, at one real type
pub fn module(b: *std.Build, directory: std.Build.LazyPath, target: std.Build.ResolvedTarget, optimize: std.builtin.OptimizeMode, real: Real) *std.Build.Module {
    const options = b.addOptions();
    options.addOption(Real, "real", real);
    const world = b.createModule(.{ .root_source_file = directory.path(b, "src/root.zig"), .target = target, .optimize = optimize, .pic = true });
    world.addOptions("world_options", options);
    return world;
}
