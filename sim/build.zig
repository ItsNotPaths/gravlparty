const std = @import("std");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{ .preferred_optimize_mode = .ReleaseFast });

    const mod = b.createModule(.{
        .root_source_file = b.path("src/sim.zig"),
        .target = target,
        .optimize = optimize,
        .pic = true,
    });
    generic(b, mod);

    // static for the Odin hosts, shared for Python ctypes; not on Windows, where its import library is sim.lib too
    const static = b.addLibrary(.{ .linkage = .static, .name = "sim", .root_module = mod });
    static.bundle_compiler_rt = true; // its memset and kin are weak: a C runtime's own win
    b.installArtifact(static);
    if (target.result.os.tag != .windows) b.installArtifact(b.addLibrary(.{ .linkage = .dynamic, .name = "sim", .root_module = mod }));

    const test_step = b.step("test", "run sim tests");

    // tests/<tests>.zig imports src/<root>.zig as <root>, the made-up cars and surfaces as "data"
    const Suite = struct { tests: []const u8, root: []const u8 };
    const suites = [_]Suite{
        .{ .tests = "d3", .root = "d3" },             .{ .tests = "fh", .root = "fh" },       .{ .tests = "dr1", .root = "dr1" },
        .{ .tests = "material", .root = "material" }, .{ .tests = "fork", .root = "fork" },   .{ .tests = "rollback", .root = "rollback" },
        .{ .tests = "world", .root = "world" },       .{ .tests = "games", .root = "world" }, .{ .tests = "abi", .root = "abi" },
    };
    const data = b.createModule(.{ .root_source_file = b.path("data/data.zig") });
    for (suites) |suite| {
        const root = b.createModule(.{ .root_source_file = b.path(b.fmt("src/{s}.zig", .{suite.root})), .target = target, .optimize = optimize });
        generic(b, root);
        const tests = b.addTest(.{ .root_module = b.createModule(.{
            .root_source_file = b.path(b.fmt("tests/{s}.zig", .{suite.tests})),
            .target = target,
            .optimize = optimize,
            .imports = &.{ .{ .name = suite.root, .module = root }, .{ .name = "data", .module = data } },
        }) });
        test_step.dependOn(&b.addRunArtifact(tests).step);
    }
}

// sim_create's car (sim.zig)
fn generic(b: *std.Build, m: *std.Build.Module) void {
    m.addAnonymousImport("generic_car", .{ .root_source_file = b.path("data/cars/hatch.zon") });
}
