const std = @import("std");

// The world as a library of its own, for a host that needs nothing else (rbr-native). sim/build.zig takes src/root.zig
// as the module "world" beside the games
pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{ .preferred_optimize_mode = .ReleaseFast });

    const world = b.createModule(.{ .root_source_file = b.path("src/root.zig"), .target = target, .optimize = optimize, .pic = true });
    const static = b.addLibrary(.{ .linkage = .static, .name = "world", .root_module = world });
    static.bundle_compiler_rt = true; // its memset and kin are weak: a C runtime's own win
    b.installArtifact(static);

    const tests = b.addTest(.{ .root_module = b.createModule(.{
        .root_source_file = b.path("tests/world.zig"),
        .target = target,
        .optimize = optimize,
        .imports = &.{.{ .name = "world", .module = world }},
    }) });
    b.step("test", "run the world's tests").dependOn(&b.addRunArtifact(tests).step);
}
