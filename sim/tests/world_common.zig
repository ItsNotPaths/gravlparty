// What tests/world.zig and tests/games.zig share: the tarmac level, the poses, the restore check
const std = @import("std");
const root = @import("world");
const data = @import("data");

const sim = root.sim;
const exports = root.exports;
const World = root.world.World;
const mesh = root.mesh;
const expect = std.testing.expect;

pub const max_slots = 16; // the tests' worlds
pub const max_snapshot_size = max_slots * root.world.max_slot_size;
pub const dt = sim.d3_dt;
pub const steps = 150;
var files: std.heap.ArenaAllocator = .init(std.heap.page_allocator); // parsed test data, kept until exit

// flat tarmac, a wall across the way ahead, 30 m along -y, facing +y
pub fn level() !mesh.Mesh {
    return tarmac(&(ground_triangles ++ wall_triangles));
}

pub const ground_triangles = [2]mesh.Triangle{
    .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, 0),
    .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, 0),
};

pub const wall_triangles = [2]mesh.Triangle{
    .fromCorners(.{ .{ -50, -30, 0 }, .{ -50, -30, 5 }, .{ 50, -30, 0 } }, 0),
    .fromCorners(.{ .{ 50, -30, 0 }, .{ -50, -30, 5 }, .{ 50, -30, 5 } }, 0),
};

pub fn tarmac(triangles: []const mesh.Triangle) !mesh.Mesh {
    const materials = try root.zon.parse([]root.material.Material, std.testing.allocator, files.allocator(), data.materials);
    return mesh.Mesh.init(sim.allocator, triangles, materials[root.material.find(materials, "TSD*".*).?..][0..1]);
}

pub fn tarmacLevel() !root.level.Level {
    var next: root.level.Level = .{};
    try next.setTrack(try level());
    return next;
}

// two cars head on: slot 0 from the origin along -y, slot 3 from y = -14 back toward it, 0.6 m apart across
pub const poses = [2]sim.State{
    .{ .position = .{ 0, 0, 0.39 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
    .{ .position = .{ 0.6, -14, 0.39 }, .axes = .{ .{ -1, 0, 0 }, .{ 0, -1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
};
pub const taken = [2]usize{ 0, 3 };

pub fn boxAt(x: f32, y: f32, z: f32) sim.State {
    return .{ .position = .{ x, y, z }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) };
}

// a snapshot after 30 steps, the hashes of a run from there, then the same hashes again from the snapshot. step_world:
// the world's step number step, with its hosts' steps around it
pub fn expectRestoredRunsSame(world: *World, step_world: *const fn (*World, usize) void) !void {
    for (0..30) |step| step_world(world, step);
    var size: u32 = undefined;
    try expect(exports.world_snapshot_size(world, &size));
    var saved: [max_snapshot_size]u8 = undefined;
    try expect(exports.world_snapshot(world, &saved, size));
    var first: [steps]u64 = undefined;
    for (&first, 30..) |*hash, step| {
        step_world(world, step);
        try expect(exports.world_hash(world, hash));
    }
    try expect(exports.world_restore(world, &saved, size));
    for (first, 30..) |hash, step| {
        step_world(world, step);
        var again: u64 = undefined;
        try expect(exports.world_hash(world, &again));
        try expect(again == hash);
    }
}

// two 50 m strips side by side along y, sharing the edge at x = 0: surface 0 left of it, surface 1 right
pub fn strips(surface: u32) [4]exports.LevelTriangle {
    return .{
        .{ .corners = .{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 0, 50, 0 } }, .surface = 0 },
        .{ .corners = .{ .{ 0, 50, 0 }, .{ -50, -50, 0 }, .{ 0, -50, 0 } }, .surface = 0 },
        .{ .corners = .{ .{ 0, 50, 0 }, .{ 0, -50, 0 }, .{ 50, 50, 0 } }, .surface = surface },
        .{ .corners = .{ .{ 50, 50, 0 }, .{ 0, -50, 0 }, .{ 50, -50, 0 } }, .surface = surface },
    };
}
