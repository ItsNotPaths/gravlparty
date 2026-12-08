const std = @import("std");
const world_build = @import("world/build.zig");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{ .preferred_optimize_mode = .ReleaseFast });

    // the world on its own (world/build.zig), which the games' code imports as "world"; f32, as the games are
    const world = world_build.module(b, b.path("world"), target, optimize, .f32);

    const mod = b.createModule(.{
        .root_source_file = b.path("src/sim.zig"),
        .target = target,
        .optimize = optimize,
        .pic = true,
    });
    games(b, mod, world);

    // static for the Odin hosts, shared for Python ctypes; not on Windows, where its import library is sim.lib too
    const static = b.addLibrary(.{ .linkage = .static, .name = "sim", .root_module = mod });
    static.bundle_compiler_rt = true; // its memset and kin are weak: a C runtime's own win
    b.installArtifact(static);
    if (target.result.os.tag != .windows) b.installArtifact(b.addLibrary(.{ .linkage = .dynamic, .name = "sim", .root_module = mod }));

    const test_step = b.step("test", "run sim tests");

    // tests/<name>.zig imports src/<name>.zig as <name>, the made-up cars and surfaces as "data"
    const data = b.createModule(.{ .root_source_file = b.path("data/data.zig") });
    for ([_][]const u8{ "d3", "fh", "dr1", "material", "fork", "rollback", "seats", "abi" }) |name| {
        const root = b.createModule(.{ .root_source_file = b.path(b.fmt("src/{s}.zig", .{name})), .target = target, .optimize = optimize });
        games(b, root, world);
        const tests = b.addTest(.{ .root_module = b.createModule(.{
            .root_source_file = b.path(b.fmt("tests/{s}.zig", .{name})),
            .target = target,
            .optimize = optimize,
            .imports = &.{ .{ .name = name, .module = root }, .{ .name = "data", .module = data } },
        }) });
        test_step.dependOn(&b.addRunArtifact(tests).step);
    }
    const world_tests = b.addTest(.{ .root_module = b.createModule(.{
        .root_source_file = b.path("world/tests/world.zig"),
        .target = target,
        .optimize = optimize,
        .imports = &.{.{ .name = "world", .module = world }},
    }) });
    test_step.dependOn(&b.addRunArtifact(world_tests).step);
}

// a games' module: the world, and sim_create's car (sim.zig)
fn games(b: *std.Build, module: *std.Build.Module, world: *std.Build.Module) void {
    module.addImport("world", world);
    module.addAnonymousImport("generic_car", .{ .root_source_file = b.path("data/cars/hatch.zon") });
}
