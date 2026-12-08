// The world of a match on made-up bodies: hatches hosted by the tests, solid and loose boxes, props. A restored world
// runs the same bits, and the C ABI refuses what it cannot do.
const std = @import("std");
const root = @import("world");

const abi = root.abi;
const mesh = root.mesh;
const exports = root.exports;
const World = root.world.World;
const expect = std.testing.expect;
const Real = root.vec.Real;

test {
    _ = @import("sine_cosine.zig");
}
const max_slots = 16; // the tests' worlds
const max_snapshot_size = max_slots * root.world.max_slot_size;
const dt: Real = 0.04; // s, the tests' step: D3's
const steps = 150;

// flat ground and a wall across the way ahead, 30 m along -y, facing +y
const ground_triangles = [2]mesh.Triangle{
    .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, 0),
    .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, 0),
};

const wall_triangles = [2]mesh.Triangle{
    .fromCorners(.{ .{ -50, -30, 0 }, .{ -50, -30, 5 }, .{ 50, -30, 0 } }, 0),
    .fromCorners(.{ .{ 50, -30, 0 }, .{ -50, -30, 5 }, .{ 50, -30, 5 } }, 0),
};

// two cars head on: slot 0 from the origin along -y, slot 3 from y = -14 back toward it, 0.6 m apart across
const poses = [2]abi.State{
    .{ .position = .{ 0, 0, 0.39 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
    .{ .position = .{ 0.6, -14, 0.39 }, .axes = .{ .{ -1, 0, 0 }, .{ 0, -1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
};
const taken = [2]usize{ 0, 3 };

fn boxAt(x: Real, y: Real, z: Real) abi.State {
    return .{ .position = .{ x, y, z }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) };
}

// a snapshot after 30 steps, the hashes of a run from there, then the same hashes again from the snapshot. step_world:
// the world's step number step, with its hosts' steps around it
fn expectRestoredRunsSame(world: *World, step_world: *const fn (*World, usize) void) !void {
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
fn strips(surface: u32) [4]exports.LevelTriangle {
    return .{
        .{ .corners = .{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 0, 50, 0 } }, .surface = 0 },
        .{ .corners = .{ .{ 0, 50, 0 }, .{ -50, -50, 0 }, .{ 0, -50, 0 } }, .surface = 0 },
        .{ .corners = .{ .{ 0, 50, 0 }, .{ 0, -50, 0 }, .{ 50, 50, 0 } }, .surface = surface },
        .{ .corners = .{ .{ 50, 50, 0 }, .{ 0, -50, 0 }, .{ 50, -50, 0 } }, .surface = surface },
    };
}

// the ground and the wall, every triangle meeting a hull as the D3 track does
const level_triangles = ground_triangles ++ wall_triangles;
const level_surfaces = [1]root.contact.Surface{root.contact.track_surface};
const pack = root.pack;

// the made-up car: the hatch's hull, mass and inertia (sim/data/cars/hatch.zon), hosted. The tests are its host:
// wheels that hold its height and keep it level, and nothing that drives or brakes it, so it coasts
const hatch_corners = [7][8][3]Real{
    .{ // body, rear right
        .{ -0.7, 1.85, -0.07 }, .{ -0.7, 0.6, -0.07 }, .{ -0.7, 1.85, 0.25 }, .{ -0.7, 0.6, 0.25 },
        .{ 0, 1.85, -0.07 },    .{ 0, 0.6, -0.07 },    .{ 0, 1.85, 0.25 },    .{ 0, 0.6, 0.25 },
    },
    .{ // body, middle right
        .{ -0.7, 0.6, -0.07 }, .{ -0.7, -0.7, -0.07 }, .{ -0.7, 0.6, 0.25 }, .{ -0.7, -0.7, 0.25 },
        .{ 0, 0.6, -0.07 },    .{ 0, -0.7, -0.07 },    .{ 0, 0.6, 0.25 },    .{ 0, -0.7, 0.25 },
    },
    .{ // body, front right
        .{ -0.7, -0.7, -0.07 }, .{ -0.7, -1.95, -0.07 }, .{ -0.7, -0.7, 0.25 }, .{ -0.7, -1.95, 0.25 },
        .{ 0, -0.7, -0.07 },    .{ 0, -1.95, -0.07 },    .{ 0, -0.7, 0.25 },    .{ 0, -1.95, 0.25 },
    },
    .{ // body, rear left
        .{ 0, 1.85, -0.07 },   .{ 0, 0.6, -0.07 },   .{ 0, 1.85, 0.25 },   .{ 0, 0.6, 0.25 },
        .{ 0.7, 1.85, -0.07 }, .{ 0.7, 0.6, -0.07 }, .{ 0.7, 1.85, 0.25 }, .{ 0.7, 0.6, 0.25 },
    },
    .{ // body, middle left
        .{ 0, 0.6, -0.07 },   .{ 0, -0.7, -0.07 },   .{ 0, 0.6, 0.25 },   .{ 0, -0.7, 0.25 },
        .{ 0.7, 0.6, -0.07 }, .{ 0.7, -0.7, -0.07 }, .{ 0.7, 0.6, 0.25 }, .{ 0.7, -0.7, 0.25 },
    },
    .{ // body, front left
        .{ 0, -0.7, -0.07 },   .{ 0, -1.95, -0.07 },   .{ 0, -0.7, 0.25 },   .{ 0, -1.95, 0.25 },
        .{ 0.7, -0.7, -0.07 }, .{ 0.7, -1.95, -0.07 }, .{ 0.7, -0.7, 0.25 }, .{ 0.7, -1.95, 0.25 },
    },
    .{ // cabin
        .{ -0.55, 1.1, 0.45 }, .{ -0.55, -0.7, 0.45 }, .{ -0.55, 1.1, 0.85 }, .{ -0.55, -0.7, 0.85 },
        .{ 0.55, 1.1, 0.45 },  .{ 0.55, -0.7, 0.45 },  .{ 0.55, 1.1, 0.85 },  .{ 0.55, -0.7, 0.85 },
    },
};
const hatch_pieces = pieces: {
    var pieces: [hatch_corners.len]exports.Piece = undefined;
    for (&pieces, &hatch_corners) |*piece, *corners| piece.* = .{ .corners = corners, .corner_count = corners.len };
    break :pieces pieces;
};
const hatch: exports.FreeBody = .{ .mass = 1200, .inertia = .{ 1800, 420, 2100 }, .margin = 0.1, .friction = 0.4, .softness = 50000, .pieces = &hatch_pieces, .piece_count = hatch_pieces.len };

// a hatch at pose in an open slot, coasting where it faces (-y in its body frame) at speed, m/s
fn addHatch(world: *World, slot: usize, pose: abi.State, speed: Real) !void {
    var moving = pose;
    for (&moving.velocity, pose.axes[1]) |*velocity, forward| velocity.* = -forward * speed;
    try expect(exports.world_add_hosted_car(world, @intCast(slot), &hatch, &moving));
}

// the tests as the hatches' host: the world's step, then each hatch moves, its wheels holding its height and level
fn stepHatches(world: *World) void {
    world.step(dt);
    for (world.slots) |*slot| switch (slot.*) {
        .hosted => |*car| {
            car.state.velocity[2] = 0;
            car.state.angular_velocity[0] = 0;
            car.state.angular_velocity[1] = 0;
            car.state = root.body.advance(car.state, dt);
        },
        else => {},
    };
}

fn stepHatchesNumbered(world: *World, _: usize) void {
    stepHatches(world);
}

// two hatches head on at 3 m/s each, in the slots taken
fn twoHatches(world: *World) !void {
    try world.setTriangles(&level_triangles, &level_surfaces);
    for (taken, poses) |slot, pose| try addHatch(world, slot, pose, 3);
}

test "two hatches head on move only as their host moves them until they meet; then the crash is reported" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try twoHatches(&world);
    var alone: [taken.len]root.body.State = undefined;
    for (&alone, taken) |*state, slot| state.* = world.slots[slot].hosted.state;
    var crashed = false;
    for (0..steps) |_| {
        stepHatches(&world);
        crashed = crashed or world.hit_count > 0;
        if (crashed) continue;
        for (&alone, taken) |*state, slot| {
            state.* = root.body.advance(state.*, dt);
            try expect(std.meta.eql(state.*, world.slots[slot].hosted.state));
        }
    }
    try expect(crashed);
    try expect(world.hits[0].first == taken[0] and world.hits[0].second == taken[1]);
}

test "the C ABI refuses a kind out of range and a null world" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try expect(!exports.world_set_kinds_meet(null, 0, 0, false));
    try expect(!exports.world_set_kinds_meet(&world, 4, 0, false));
    try expect(!exports.world_set_kinds_meet(&world, 0, 4, false));
    try expect(world.meets.table[0][0]);
}

test "a world of 64 slots, as RBR's: 64 bodies dropped in a row all rest on the track, and a restore runs the same" {
    const world = exports.world_create(64) orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    var count: u32 = undefined;
    try expect(exports.world_slots(world, &count) and count == 64);
    try world.setTriangles(&level_triangles, &level_surfaces);
    for (0..64) |slot| try expect(exports.world_add_body(world, @intCast(slot), &box, &boxAt(@as(Real, @floatFromInt(slot % 8)) * 2 - 7, @as(Real, @floatFromInt(slot / 8)) * 2 - 7, 1)));
    for (0..60) |_| try expect(exports.world_step(world, dt));
    var size: u32 = undefined;
    try expect(exports.world_snapshot_size(world, &size));
    var saved: [64 * root.world.max_slot_size]u8 = undefined;
    try expect(exports.world_snapshot(world, &saved, size));
    var first: u64 = undefined;
    for (0..20) |_| try expect(exports.world_step(world, dt));
    try expect(exports.world_hash(world, &first));
    try expect(exports.world_restore(world, &saved, size));
    for (0..20) |_| try expect(exports.world_step(world, dt));
    var again: u64 = undefined;
    try expect(exports.world_hash(world, &again) and again == first);
    for (0..64) |slot| {
        var state: abi.State = undefined;
        try expect(exports.world_get_state(world, @intCast(slot), &state));
        try expectRestsAt(state, box_rest);
    }
}

test "world_create refuses no slots and more than the most, and world_slots a null world" {
    try expect(exports.world_create(0) == null);
    try expect(exports.world_create(root.world.max_slot_count + 1) == null);
    var count: u32 = undefined;
    try expect(!exports.world_slots(null, &count));
    const world = exports.world_create(1) orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    try expect(!exports.world_slots(world, null));
}

test "a restored world runs the same bits, through a crash" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try twoHatches(&world);
    try expectRestoredRunsSame(&world, stepHatchesNumbered);
}

test "a restore needs the same slots taken and the same size, and changes nothing when refused" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try twoHatches(&world);
    const size = world.snapshotSize();
    var saved: [max_snapshot_size]u8 = undefined;
    world.snapshot(saved[0..size]);
    stepHatches(&world);
    const moved = world.hash();

    try expect(!exports.world_restore(&world, &saved, size - 1)); // cut short
    try expect(!exports.world_restore(&world, &saved, size + 1));
    var other_kind = saved;
    other_kind[0] = 0; // slot 0 open in the snapshot
    try expect(!exports.world_restore(&world, &other_kind, size));
    other_kind[0] = 7; // no such kind
    try expect(!exports.world_restore(&world, &other_kind, size));
    try expect(world.hash() == moved);

    try expect(exports.world_remove(&world, 3)); // a leave after the snapshot
    try expect(!exports.world_restore(&world, &saved, size));
}

test "the C ABI refuses null pointers, slots out of range, taken or open slots and bad steps" {
    var state: abi.State = undefined;
    var number: u32 = undefined;
    var hash: u64 = undefined;
    var bytes: [4]u8 = undefined;
    var hits: [4]root.Hit = undefined;
    try expect(!exports.world_remove(null, 0));
    try expect(!exports.world_step(null, dt));
    try expect(!exports.world_get_state(null, 0, &state));
    try expect(!exports.world_hits(null, &hits, hits.len, &number));
    try expect(!exports.world_snapshot_size(null, &number));
    try expect(!exports.world_snapshot(null, &bytes, bytes.len));
    try expect(!exports.world_restore(null, &bytes, bytes.len));
    try expect(!exports.world_hash(null, &hash));
    exports.world_destroy(null);

    const world = exports.world_create(max_slots) orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    try expect(exports.world_add_hosted_car(world, 0, &hatch, &poses[0]));
    try expect(!exports.world_add_hosted_car(world, 0, &hatch, &poses[1])); // taken
    try expect(!exports.world_remove(world, 1)); // open
    try expect(!exports.world_remove(world, max_slots));
    try expect(!exports.world_get_state(world, 1, &state));
    try expect(!exports.world_get_state(world, max_slots, &state));
    try expect(!exports.world_get_state(world, 0, null));
    try expect(exports.world_get_state(world, 0, &state));
    try expect(!exports.world_step(world, 0));
    try expect(!exports.world_step(world, std.math.nan(Real)));
    try expect(exports.world_step(world, dt));
    try expect(!exports.world_snapshot(world, &bytes, bytes.len)); // too small for one car
    try expect(!exports.world_hits(world, null, 4, &number));
    try expect(!exports.world_hits(world, &hits, 4, null));
    try expect(exports.world_hits(world, &hits, 4, &number) and number == 0);
    var level_hits: [4]root.world.LevelHit = undefined;
    try expect(!exports.world_level_hits(null, &level_hits, level_hits.len, &number));
    try expect(!exports.world_level_hits(world, null, 4, &number));
    try expect(!exports.world_level_hits(world, &level_hits, 4, null));
    try expect(exports.world_level_hits(world, &level_hits, 4, &number) and number == 0);
    var prop_hits: [4]root.world.PropHit = undefined;
    try expect(!exports.world_prop_hits(null, &prop_hits, prop_hits.len, &number));
    try expect(!exports.world_prop_hits(world, null, 4, &number));
    try expect(!exports.world_prop_hits(world, &prop_hits, 4, null));
    try expect(exports.world_prop_hits(world, &prop_hits, 4, &number) and number == 0);
}

// free bodies: a made-up box the size of a hay bale, 0.5 x 0.4 x 0.9 m with its margin
const box_corners = [8][3]Real{
    .{ -0.22, 0.42, -0.17 }, .{ -0.22, -0.42, -0.17 }, .{ -0.22, 0.42, 0.17 }, .{ -0.22, -0.42, 0.17 },
    .{ 0.22, 0.42, -0.17 },  .{ 0.22, -0.42, -0.17 },  .{ 0.22, 0.42, 0.17 },  .{ 0.22, -0.42, 0.17 },
};
const box_pieces = [1]exports.Piece{.{ .corners = &box_corners, .corner_count = box_corners.len }};
const box: exports.FreeBody = .{ .mass = 25, .inertia = .{ 2.0, 0.85, 2.2 }, .margin = 0.03, .friction = 0.6, .softness = 1000, .pieces = &box_pieces, .piece_count = 1 };
const box_rest = 0.22; // m, its centre on the track: half its core, its margin, the track's

fn expectRestsAt(state: abi.State, height: Real) !void {
    try expect(@abs(state.position[2] - height) < 0.03);
    try expect(@sqrt(@reduce(.Add, @as(@Vector(3, Real), state.velocity) * @as(@Vector(3, Real), state.velocity))) < 0.05);
    try expect(state.axes[2][2] > 0.99);
}

test "a free body dropped on the track comes to rest on it, and a loose one slid into another pushes it" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_add_body(&world, 2, &box, &boxAt(0, 0, 1)));
    try expect(exports.world_add_loose_body(&world, 0, &box, &boxAt(3, 0, 1)));
    try expect(exports.world_add_loose_body(&world, 1, &box, &boxAt(-6, 0, box_rest)));
    var sliding = boxAt(-7.5, 0, box_rest);
    sliding.velocity[0] = 6;
    try expect(exports.world_add_loose_body(&world, 2, &box, &sliding));
    for (0..100) |_| {
        try expect(exports.world_step(&world, dt));
        try expect(exports.world_step_loose(&world, dt));
    }
    var state: abi.State = undefined;
    try expect(exports.world_get_state(&world, 2, &state));
    try expectRestsAt(state, box_rest);
    try expect(exports.world_get_loose_state(&world, 0, &state));
    try expectRestsAt(state, box_rest);
    try expect(exports.world_get_loose_state(&world, 1, &state));
    try expect(state.position[0] > -5.9); // pushed
    var slid: abi.State = undefined;
    try expect(exports.world_get_loose_state(&world, 2, &slid));
    try expect(slid.position[0] < state.position[0] - 0.4); // not through it
}

test "a body dropped on the track: a level hit names its slot, under it, pushing up" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_add_body(&world, 2, &box, &boxAt(1, -3, 1)));
    var landed = false;
    for (0..40) |_| {
        try expect(exports.world_step(&world, dt));
        var hits: [max_slots]root.world.LevelHit = undefined;
        var count: u32 = undefined;
        try expect(exports.world_level_hits(&world, &hits, hits.len, &count));
        for (hits[0..count]) |hit| {
            landed = true;
            try expect(hit.slot == 2 and hit.impulse > 0);
            try expect(hit.normal[2] > 0.99);
            try expect(@abs(hit.point[0] - 1) < 0.3 and @abs(hit.point[1] + 3) < 0.3 and @abs(hit.point[2]) < 0.05);
        }
    }
    try expect(landed);
}

test "a free body dropped on another rests on it: solid on solid, loose on solid, loose on loose" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    const stacked = box_rest + 0.4; // two halves of a core, two margins
    try expect(exports.world_add_body(&world, 0, &box, &boxAt(0, 0, box_rest)));
    try expect(exports.world_add_body(&world, 1, &box, &boxAt(0, 0, stacked + 0.3)));
    try expect(exports.world_add_body(&world, 2, &box, &boxAt(3, 0, box_rest)));
    try expect(exports.world_add_loose_body(&world, 0, &box, &boxAt(3, 0, stacked + 0.3)));
    try expect(exports.world_add_loose_body(&world, 1, &box, &boxAt(-3, 0, box_rest)));
    try expect(exports.world_add_loose_body(&world, 2, &box, &boxAt(-3, 0, stacked + 0.3)));
    for (0..150) |_| {
        try expect(exports.world_step(&world, dt));
        try expect(exports.world_step_loose(&world, dt));
    }
    var state: abi.State = undefined;
    for ([2]u32{ 0, 2 }) |slot| {
        try expect(exports.world_get_state(&world, slot, &state));
        try expectRestsAt(state, box_rest);
    }
    try expect(exports.world_get_state(&world, 1, &state));
    try expectRestsAt(state, stacked);
    try expect(exports.world_get_loose_state(&world, 1, &state));
    try expectRestsAt(state, box_rest);
    for ([2]u32{ 0, 2 }) |index| {
        try expect(exports.world_get_loose_state(&world, index, &state));
        try expectRestsAt(state, stacked);
    }
}

// a hatch in slot 0 coasts ahead (-y) at 6 m/s into a box 6 m on; the other world has no box
fn intoBox(with_box: *World, without: *World, add: *const fn (*World) bool) !void {
    for ([2]*World{ with_box, without }) |world| {
        try world.setTriangles(&level_triangles, &level_surfaces);
        try addHatch(world, 0, poses[0], 6);
    }
    try expect(add(with_box));
}

fn looseBox(world: *World) bool {
    return exports.world_add_loose_body(world, 0, &box, &boxAt(0, -6, box_rest));
}

fn solidBox(world: *World) bool {
    return exports.world_add_body(world, 1, &box, &boxAt(0, -6, box_rest));
}

test "a loose body never changes a car's bits, and the car pushes it" {
    var with_box = try World.init(max_slots);
    defer with_box.deinit();
    var without = try World.init(max_slots);
    defer without.deinit();
    try intoBox(&with_box, &without, looseBox);
    for (0..100) |_| {
        for ([2]*World{ &with_box, &without }) |world| {
            stepHatches(world);
            world.stepLoose(dt);
        }
        try expect(std.meta.eql(with_box.slots[0].hosted.state, without.slots[0].hosted.state));
    }
    var state: abi.State = undefined;
    try expect(exports.world_get_loose_state(&with_box, 0, &state));
    try expect(state.position[1] < -7);
}

test "a solid body pushes back on the car, and the hit names its slot" {
    var with_box = try World.init(max_slots);
    defer with_box.deinit();
    var without = try World.init(max_slots);
    defer without.deinit();
    try intoBox(&with_box, &without, solidBox);
    var hit = false;
    for (0..100) |_| {
        for ([2]*World{ &with_box, &without }) |world| stepHatches(world);
        for (with_box.hits[0..with_box.hit_count]) |each| {
            if (each.first != 0 or each.second != 1 or hit) continue;
            hit = true; // the first: the car, coasting along -y, pushed back at a point ahead of it
            try expect(each.normal[1] > 0.9);
            try expect(each.point[1] < with_box.slots[0].hosted.state.position[1]);
        }
    }
    try expect(hit);
    try expect(!std.meta.eql(with_box.slots[0].hosted.state, without.slots[0].hosted.state));
    var state: abi.State = undefined;
    try expect(exports.world_get_state(&with_box, 1, &state));
    try expect(state.position[1] < -7);
}

test "a restored world runs the same bits with a solid body; a loose one stays out of the snapshot" {
    var world = try World.init(max_slots);
    defer world.deinit();
    var unused = try World.init(max_slots);
    defer unused.deinit();
    try intoBox(&world, &unused, solidBox);
    try expectRestoredRunsSame(&world, stepHatchesNumbered);

    const size = world.snapshotSize();
    try expect(looseBox(&world));
    try expect(world.snapshotSize() == size);
    var saved: [max_snapshot_size]u8 = undefined;
    world.snapshot(saved[0..size]);
    const hash = world.hash();
    for (0..10) |_| world.stepLoose(dt);
    try expect(world.hash() == hash);
    var before: abi.State = undefined;
    try expect(exports.world_get_loose_state(&world, 0, &before));
    try expect(exports.world_restore(&world, &saved, size));
    var after: abi.State = undefined;
    try expect(exports.world_get_loose_state(&world, 0, &after));
    try expect(std.meta.eql(before, after));
}

test "the C ABI refuses a free body it cannot step, and places it can't take" {
    const world = exports.world_create(max_slots) orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    var state: abi.State = undefined;
    const pose = boxAt(0, 0, 1);
    try expect(!exports.world_add_body(null, 0, &box, &pose));
    try expect(!exports.world_add_body(world, 0, null, &pose));
    try expect(!exports.world_add_body(world, 0, &box, null));
    try expect(!exports.world_add_body(world, max_slots, &box, &pose));
    try expect(!exports.world_add_loose_body(null, 0, &box, &pose));
    try expect(!exports.world_add_loose_body(world, exports.world_loose_places(), &box, &pose));
    try expect(!exports.world_remove_loose_body(null, 0));
    try expect(!exports.world_remove_loose_body(world, 0)); // open
    try expect(!exports.world_get_loose_state(world, 0, &state)); // open
    try expect(!exports.world_step_loose(null, dt));
    try expect(!exports.world_step_loose(world, 0));
    try expect(!exports.world_step_loose(world, std.math.inf(Real)));

    var bad_pose = pose;
    bad_pose.position[0] = std.math.nan(Real);
    try expect(!exports.world_add_body(world, 0, &box, &bad_pose));
    const nan = std.math.nan(Real);
    const empty_piece = [1]exports.Piece{.{ .corners = &box_corners, .corner_count = 0 }};
    const null_piece = [1]exports.Piece{.{ .corners = null, .corner_count = 8 }};
    const nan_corners = [1][3]Real{.{ nan, 0, 0 }};
    const nan_piece = [1]exports.Piece{.{ .corners = &nan_corners, .corner_count = 1 }};
    const many_corners: [root.contact.max_corners + 1][3]Real = @splat(.{ 0, 0, 0 });
    const many_piece = [1]exports.Piece{.{ .corners = &many_corners, .corner_count = many_corners.len }};
    var bad = [_]exports.FreeBody{ box, box, box, box, box, box, box, box, box, box, box, box };
    bad[0].pieces = null;
    bad[1].piece_count = 0;
    bad[2].pieces = &empty_piece;
    bad[3].pieces = &null_piece;
    bad[4].pieces = &nan_piece;
    bad[5].pieces = &many_piece;
    bad[6].mass = 0;
    bad[7].inertia[1] = -1;
    bad[8].softness = 0;
    bad[9].margin = std.math.inf(Real);
    bad[10].crush_speed = 0;
    bad[11].crush_speed = nan;
    for (&bad) |*body| {
        try expect(!exports.world_add_body(world, 0, body, &pose));
        try expect(!exports.world_add_loose_body(world, 0, body, &pose));
    }
    try expect(world.slots[0] == .open and world.loose[0] == null);

    try expect(exports.world_add_body(world, 0, &box, &pose));
    try expect(!exports.world_add_body(world, 0, &box, &pose)); // taken
    try expect(!exports.world_add_hosted_car(world, 0, &hatch, &poses[0])); // taken
    try expect(exports.world_add_loose_body(world, 0, &box, &pose));
    try expect(!exports.world_add_loose_body(world, 0, &box, &pose)); // taken
    try expect(exports.world_step(world, dt));
    try expect(exports.world_get_state(world, 0, &state));
    try expect(exports.world_remove(world, 0));
    try expect(exports.world_remove_loose_body(world, 0));
    try expect(world.slots[0] == .open and world.loose[0] == null);
}

// the hatch with no vehicle and no gravity, turned and flown into what stands at y = -30: each step it moves, then its
// contacts are solved
const Into = union(enum) {
    wall,
    fixed_box, // the slab, moved by no push
    box: Real, // the slab of this mass, kg, solid: its inertia scales with it
};

const Flight = struct { car: root.body.State, box: root.body.State, car_mass: Real };

// along: it travels where it faces, else along -y. crush_speed: the hatch hull's
const Start = struct { turn_degrees: Real = 10, speed: Real = 12, along: bool = false, crush_speed: Real = root.hull.default_crush_speed, steps: usize = 60 };

fn flyInto(into: Into, start: Start) !Flight {
    const turn = std.math.degreesToRadians(start.turn_degrees);
    const forward = @Vector(3, Real){ @sin(turn), -@cos(turn), 0 };
    const travel = if (start.along) forward else @Vector(3, Real){ 0, -1, 0 };
    var car_state: root.body.State = .{ .position = .{ 0.3, -24, 2 }, .axes = .{ .{ @cos(turn), @sin(turn), 0 }, .{ -@sin(turn), @cos(turn), 0 }, .{ 0, 0, 1 } }, .velocity = travel * @as(@Vector(3, Real), @splat(start.speed)), .angular_velocity = @splat(0) };
    var wall = try root.mesh.Mesh.init(abi.allocator, &wall_triangles);
    defer wall.deinit();
    var level_pose = root.contact.still;
    const slab = [8]@Vector(3, Real){ .{ -50, -0.5, -2.5 }, .{ 50, -0.5, -2.5 }, .{ -50, 0.5, -2.5 }, .{ 50, 0.5, -2.5 }, .{ -50, -0.5, 2.5 }, .{ 50, -0.5, 2.5 }, .{ -50, 0.5, 2.5 }, .{ 50, 0.5, 2.5 } };
    const pieces = [1][]const @Vector(3, Real){&slab};
    var box_state = root.contact.still;
    box_state.position = .{ 0, -30.5, 2.5 }; // its face at y = -30, as the wall's
    const box_hull = blk: {
        var hull = root.contact.level_hull;
        hull.pieces = &pieces;
        break :blk hull;
    };
    var car_corners: [hatch_corners.len][8]@Vector(3, Real) = undefined;
    var car_pieces: [hatch_corners.len][]const @Vector(3, Real) = undefined;
    for (&car_corners, &car_pieces, hatch_corners) |*corners, *piece, given| {
        for (corners, given) |*corner, value| corner.* = value;
        piece.* = corners;
    }
    const car_hull: root.hull.Hull = .{ .pieces = &car_pieces, .margin = hatch.margin, .friction = hatch.friction, .softness = hatch.softness, .crush_speed = start.crush_speed };
    const car: root.contact.Body = .of(.{ .mass = hatch.mass, .inertia = hatch.inertia }, car_hull, &car_state, .car);
    const bodies = [2]root.contact.Body{ car, switch (into) {
        .wall => root.contact.levelBody(&level_pose),
        .fixed_box => slabOf(1, box_hull, &box_state).fixed(),
        .box => |mass| slabOf(mass, box_hull, &box_state),
    } };
    for (0..start.steps) |_| {
        car_state = root.body.advance(car_state, dt);
        box_state = root.body.advance(box_state, dt);
        var found: [root.contact.max_contacts]root.contact.Pair = undefined;
        const pairs = switch (into) {
            .wall => root.contact.collideLevel(&bodies, 1, .{}, &wall, &.{root.contact.track_surface}, &found, dt),
            .fixed_box, .box => root.contact.collide(&bodies, .{}, &found, dt),
        };
        var hits: [1]root.Hit = undefined;
        var fixed: root.solver.FixedScratch(root.contact.max_contacts, bodies.len) = .{};
        _ = root.solver.solve(&bodies, pairs, dt, fixed.scratch(), &hits);
    }
    return .{ .car = car_state, .box = box_state, .car_mass = hatch.mass };
}

// the 100 x 1 x 5 m slab as a solid of the mass
fn slabOf(mass: Real, hull: root.hull.Hull, state: *root.body.State) root.contact.Body {
    const inertia = @Vector(3, Real){ 1 + 25, 100 * 100 + 25, 100 * 100 + 1 } * @as(@Vector(3, Real), @splat(mass / 12));
    return .of(.{ .mass = mass, .inertia = inertia }, hull, state, .free);
}

// a static is a body that nothing moves: the same contacts and rows, whatever it is made of
test "a car hits a wall, a box of the same face that nothing moves and a very heavy one alike" {
    const wall = (try flyInto(.wall, .{})).car;
    const fixed_box = (try flyInto(.fixed_box, .{})).car;
    const heavy_box = (try flyInto(.{ .box = 1e9 }, .{})).car;
    try expect(wall.velocity[1] > 0); // it hit and came off
    try expectNear(wall, fixed_box, 0.005); // two triangles against one box: the same face, other pieces
    try expectNear(fixed_box, heavy_box, 1e-4);
}

// one shape, one car, the slab from 1 kg to 1e8 kg: nothing outside pushes, so the two keep the car's momentum; the
// heavier the slab, the more the car comes back off it, until it comes off as off the wall
test "a car into the same slab at rising masses keeps its momentum and comes off it more, to the wall's" {
    const wall = (try flyInto(.wall, .{})).car;
    var last_rebound = -std.math.inf(Real);
    var last_gap = std.math.inf(Real);
    var lightest_speed: Real = undefined;
    for ([_]Real{ 1, 10, 100, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8 }, 0..) |mass, index| {
        const flight = try flyInto(.{ .box = mass }, .{});
        const brought = flight.car_mass * 12;
        const momentum = flight.car.velocity * @as(@Vector(3, Real), @splat(flight.car_mass)) + flight.box.velocity * @as(@Vector(3, Real), @splat(mass));
        try expect(@reduce(.Max, @abs(momentum - @Vector(3, Real){ 0, -brought, 0 })) < 1e-4 * brought);
        const rebound = flight.car.velocity[1]; // along +y: back off the slab
        try expect(rebound >= last_rebound);
        last_rebound = rebound;
        const gap = @reduce(.Max, @abs(flight.car.velocity - wall.velocity));
        try expect(gap <= last_gap);
        last_gap = gap;
        if (index == 0) lightest_speed = -rebound;
    }
    try expect(lightest_speed > 11.9); // a 1 kg slab barely slows it
    try expect(last_gap < 0.01); // 1e8 kg: as the wall
}

// level props: a 0.6 x 0.6 x 1.2 m post, tall enough for the hatch's hull to meet, of a mass, sleeping again after
// 0.5 s under 0.1 m/s and 0.1 rad/s
const post_corners = [8][3]Real{
    .{ -0.3, -0.3, -0.6 }, .{ 0.3, -0.3, -0.6 }, .{ -0.3, 0.3, -0.6 }, .{ 0.3, 0.3, -0.6 },
    .{ -0.3, -0.3, 0.6 },  .{ 0.3, -0.3, 0.6 },  .{ -0.3, 0.3, 0.6 },  .{ 0.3, 0.3, 0.6 },
};
const post_pieces = [1]exports.Piece{.{ .corners = &post_corners, .corner_count = post_corners.len }};
const post_rest = 0.65; // m, its centre on the track: half its core, its margin, the track's

fn propModel(mass: Real) exports.PropModel {
    const inertia = @Vector(3, Real){ 0.36 + 1.44, 0.36 + 1.44, 0.36 + 0.36 } * @as(@Vector(3, Real), @splat(mass / 12));
    const body: exports.FreeBody = .{ .mass = mass, .inertia = inertia, .margin = 0.03, .friction = 0.6, .softness = 1000, .pieces = &post_pieces, .piece_count = 1 };
    return .{ .body = body, .settle = .{ .settle = @backingInt(exports.Settle.after), .delay = 0.5, .speed = 0.1, .spin = 0.1 }, .ground = true, .loose = false };
}

fn placeAt(model: u32, x: Real, y: Real, z: Real) exports.PropPlacement {
    return .{ .model = model, .position = .{ x, y, z }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } } };
}

// the slot the prop is awake in
fn propSlot(world: *const World, index: u32) ?u32 {
    return switch (world.props.places[index]) {
        .placed, .asleep, .loose, .lost, .held => null,
        .awake => |slot| slot,
    };
}

// the hatch from poses[0] coasting along -y at 12 m/s, with props on the ground ahead
fn coastAtProps(world: *World, models: []const exports.PropModel, placements: []const exports.PropPlacement) !void {
    try world.setTriangles(&level_triangles, &level_surfaces);
    try addHatch(world, 0, poses[0], 12);
    try expect(exports.world_set_props(world, models.ptr, @intCast(models.len), placements.ptr, @intCast(placements.len)));
}

fn carSpeed(world: *const World) Real {
    return -world.slots[0].hosted.state.velocity[1];
}

test "a car wakes a sleeping prop into a slot: a light one is shoved along, a heavy one stops it" {
    for ([_]Real{ 25, 4000 }) |mass| {
        var world = try World.init(max_slots);
        defer world.deinit();
        try coastAtProps(&world, &.{propModel(mass)}, &.{placeAt(0, 0, -8, post_rest)});
        try expect(propSlot(&world, 0) == null);
        for (0..25) |_| stepHatches(&world);
        try expect(propSlot(&world, 0) != null);
        var state: abi.State = undefined;
        try expect(exports.world_get_prop_state(&world, 0, &state));
        if (mass < 100) {
            try expect(carSpeed(&world) > 10);
            try expect(state.position[1] < -10); // shoved
        } else {
            try expect(carSpeed(&world) < 4);
        }
    }
}

test "a prop wakes past the slots kept for cars" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try expect(!exports.world_keep_car_slots(&world, max_slots + 1));
    try expect(exports.world_keep_car_slots(&world, 8));
    try coastAtProps(&world, &.{propModel(25)}, &.{placeAt(0, 0, -8, post_rest)});
    for (0..25) |_| stepHatches(&world);
    try expect(propSlot(&world, 0).? == 8);
}

test "with no slot open a prop stays asleep, a static the car stops at, and the hit is kept" {
    var world = try World.init(1); // the car's
    defer world.deinit();
    try coastAtProps(&world, &.{propModel(25)}, &.{placeAt(0, 0, -8, post_rest)});
    var struck: Real = 0;
    for (0..50) |_| {
        stepHatches(&world);
        var hits: [8]root.world.PropHit = undefined;
        var count: u32 = undefined;
        try expect(exports.world_prop_hits(&world, &hits, hits.len, &count));
        for (hits[0..count]) |hit| {
            try expect(hit.slot == 0 and hit.prop == 0);
            try expect(hit.normal[1] > 0.9); // the way out for the car, back along +y
            struck += hit.impulse;
        }
    }
    try expect(struck > 0.8 * 1200 * 12); // the hatch's 1200 kg at 12 m/s, near all of it stopped by the post
    try expect(propSlot(&world, 0) == null);
    try expect(@abs(carSpeed(&world)) < 0.5);
    try expect(world.props.places[0] == .placed);
}

test "a woken prop settles and sleeps again where it lies, handing its slot back" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 0, -2.5, post_rest)}, 1));
    var sliding = boxAt(0, 0, box_rest);
    sliding.velocity[1] = -6;
    try expect(exports.world_add_body(&world, 0, &box, &sliding)); // knocks it, both slide on and stop apart
    var woke = false;
    for (0..150) |_| {
        world.step(dt);
        woke = woke or propSlot(&world, 0) != null;
    }
    try expect(woke);
    try expect(propSlot(&world, 0) == null); // asleep again
    for (world.slots[1..]) |slot| try expect(slot == .open);
    const pose = world.props.places[0].asleep;
    try expect(pose.position[1] < -2.6); // where it was knocked to
    try expect(@abs(pose.position[2] - post_rest) < 0.03);
}

const part_rule: exports.SettleRule = .{ .settle = @backingInt(exports.Settle.after), .delay = 0.5, .speed = 0.5, .spin = 1 };

test "a settling body comes to rest and sleeps in its slot; one knocked into it wakes it and moves it" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_add_settling_body(&world, 2, &box, &boxAt(0, 0, 1), &part_rule));
    for (0..300) |_| world.step(dt);
    try expect(world.slots[2].free.rest.asleep);
    var lying: abi.State = undefined;
    try expect(exports.world_get_state(&world, 2, &lying));
    try expectRestsAt(lying, box_rest);
    for (0..50) |_| world.step(dt);
    var still: abi.State = undefined;
    try expect(exports.world_get_state(&world, 2, &still));
    try expect(std.meta.eql(still, lying)); // asleep, it does not move at all

    var sliding = boxAt(-1.5, 0, box_rest);
    sliding.velocity[0] = 6;
    try expect(exports.world_add_body(&world, 0, &box, &sliding));
    var woke = false;
    for (0..120) |_| {
        world.step(dt);
        woke = woke or !world.slots[2].free.rest.asleep;
    }
    try expect(woke);
    var knocked: abi.State = undefined;
    try expect(exports.world_get_state(&world, 2, &knocked));
    try expect(knocked.position[0] > lying.position[0] + 0.2);
}

test "a rollback crosses a solid body's sleep, the same bits" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_add_settling_body(&world, 2, &box, &boxAt(0, 0, 1), &part_rule));
    var before_buffer: [max_snapshot_size]u8 = undefined;
    const before = saveWorld(&world, &before_buffer);
    var hashes: [300]u64 = undefined;
    for (&hashes) |*hash| {
        world.step(dt);
        hash.* = world.hash();
    }
    try expect(world.slots[2].free.rest.asleep);
    try expect(world.restore(before));
    try expect(!world.slots[2].free.rest.asleep);
    for (hashes) |hash| {
        world.step(dt);
        try expect(world.hash() == hash);
    }
    try expect(world.slots[2].free.rest.asleep);
}

test "a rollback crosses a held prop's release both ways, the same bits" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    const held = [1]exports.PropModel{propModel(25)};
    var first: u32 = undefined;
    try expect(exports.world_add_held_props(&world, &held, 1, &first));
    var before_buffer: [max_snapshot_size]u8 = undefined;
    const before = saveWorld(&world, &before_buffer);
    for (0..5) |_| world.step(dt);
    try expect(exports.world_release_prop(&world, first, &boxAt(0, 0, 2)));
    var hashes: [400]u64 = undefined;
    for (&hashes) |*hash| {
        world.step(dt);
        hash.* = world.hash();
    }
    try expect(world.props.places[first] == .asleep); // it slept again and handed its slot back
    var after_buffer: [max_snapshot_size]u8 = undefined;
    const after = saveWorld(&world, &after_buffer);

    try expect(world.restore(before));
    try expect(world.props.places[first] == .held);
    try expect(world.restore(after));
    try expect(world.hash() == hashes[hashes.len - 1]);
    try expect(world.restore(before));
    for (0..5) |_| world.step(dt);
    try expect(exports.world_release_prop(&world, first, &boxAt(0, 0, 2)));
    for (hashes) |hash| {
        world.step(dt);
        try expect(world.hash() == hash);
    }
}

test "a held prop is outside the world and takes no slot; the level's props keep their places when one is added" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const placements = [1]exports.PropPlacement{placeAt(0, 0, -8, post_rest)};
    try coastAtProps(&world, &.{propModel(25)}, &placements);
    var awake_in: ?u32 = null;
    for (0..40) |_| {
        stepHatches(&world);
        awake_in = awake_in orelse propSlot(&world, 0);
    }
    const slot = awake_in orelse return error.NeverWoke;
    const held = [2]exports.PropModel{ propModel(25), propModel(25) };
    var first: u32 = undefined;
    try expect(exports.world_add_held_props(&world, &held, 2, &first));
    try expect(first == 1);
    try expect(world.props.places[0] == .awake and world.props.places[0].awake == slot);
    var state: abi.State = undefined;
    try expect(!exports.world_get_prop_state(&world, first, &state));
    for (world.slots) |occupant| if (occupant == .prop) try expect(occupant.prop.index == 0);
    for (0..40) |_| stepHatches(&world);
    try expect(world.props.places[first] == .held and world.props.places[first + 1] == .held);
}

test "the C ABI releases only a held prop, at a pose a step can take, into an open slot" {
    var world = try World.init(1);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    var loose = propModel(25);
    loose.loose = true;
    var first: u32 = undefined;
    try expect(!exports.world_add_held_props(&world, &[1]exports.PropModel{loose}, 1, &first));
    try expect(!exports.world_add_held_props(&world, &[1]exports.PropModel{propModel(25)}, 0, &first));
    try expect(!exports.world_add_held_props(&world, &[1]exports.PropModel{propModel(25)}, 1, null));
    try expect(world.props.places.len == 0);
    try expect(exports.world_add_held_props(&world, &[2]exports.PropModel{ propModel(25), propModel(25) }, 2, &first));

    var broken = boxAt(0, 0, 2);
    broken.position[0] = std.math.nan(Real);
    try expect(!exports.world_release_prop(&world, first, &broken));
    try expect(!exports.world_release_prop(&world, first + 2, &boxAt(0, 0, 2))); // past the props
    try expect(!exports.world_release_prop(&world, first, null));
    try expect(exports.world_release_prop(&world, first, &boxAt(0, 0, 2)));
    try expect(!exports.world_release_prop(&world, first, &boxAt(0, 0, 2))); // awake, not held
    try expect(!exports.world_release_prop(&world, first + 1, &boxAt(3, 0, 2))); // the one slot is taken
    try expect(world.props.places[first + 1] == .held);
}

test "the C ABI refuses a settling body's rule it cannot use" {
    var world = try World.init(max_slots);
    defer world.deinit();
    var out_of_range = part_rule;
    out_of_range.settle = 2;
    try expect(!exports.world_add_settling_body(&world, 2, &box, &boxAt(0, 0, 1), &out_of_range));
    var negative = part_rule;
    negative.speed = -1;
    try expect(!exports.world_add_settling_body(&world, 2, &box, &boxAt(0, 0, 1), &negative));
    try expect(!exports.world_add_settling_body(&world, 2, &box, &boxAt(0, 0, 1), null));
    try expect(world.slots[2] == .open);
}

test "a prop shoved into another wakes it" {
    var world = try World.init(max_slots);
    defer world.deinit();
    var placements: [5]exports.PropPlacement = undefined;
    for (&placements, 0..) |*placement, index| placement.* = placeAt(0, 0, -8 - 1.0 * @as(Real, @floatFromInt(index)), post_rest);
    try coastAtProps(&world, &.{propModel(25)}, &placements);
    var woken: usize = 0;
    for (0..40) |_| stepHatches(&world);
    for (0..placements.len) |index| {
        var state: abi.State = undefined;
        try expect(exports.world_get_prop_state(&world, @intCast(index), &state));
        if (state.position[1] < placements[index].position[1] - 0.1) woken += 1;
    }
    try expect(woken >= 3);
}

test "a loose body rests on a sleeping prop and never wakes it" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 0, 0, post_rest)}, 1));
    try expect(exports.world_add_loose_body(&world, 0, &box, &boxAt(0, 0, 1.6)));
    for (0..100) |_| {
        world.step(dt);
        world.stepLoose(dt);
        try expect(propSlot(&world, 0) == null);
    }
    var state: abi.State = undefined;
    try expect(exports.world_get_loose_state(&world, 0, &state));
    try expect(state.position[2] > 1.3); // on top of the post
}

// a box slid into a post: the post wakes by step 15, is shoved and sleeps again, moved, by step 150
fn knockedPost(world: *World) !void {
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_set_props(world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 0, -2.5, post_rest)}, 1));
    var sliding = boxAt(0, 0, box_rest);
    sliding.velocity[1] = -6;
    try expect(exports.world_add_body(world, 0, &box, &sliding));
}

fn saveWorld(world: *const World, out: *[max_snapshot_size]u8) []u8 {
    const size = world.snapshotSize();
    world.snapshot(out[0..size]);
    return out[0..size];
}

test "a rollback crosses a wake and a sleep: from before the prop woke and from while it was awake, the same bits" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try knockedPost(&world);
    var before_buffer: [max_snapshot_size]u8 = undefined;
    const before = saveWorld(&world, &before_buffer);
    var awake_buffer: [max_snapshot_size]u8 = undefined;
    var awake: []u8 = &.{};
    var hashes: [150]u64 = undefined;
    for (&hashes, 0..) |*hash, step| {
        world.step(dt);
        hash.* = world.hash();
        if (step == 20) {
            try expect(propSlot(&world, 0) != null);
            awake = saveWorld(&world, &awake_buffer);
        }
    }
    try expect(world.props.places[0] == .asleep); // moved, its slot open again
    var after_buffer: [max_snapshot_size]u8 = undefined;
    const after = saveWorld(&world, &after_buffer);

    try expect(world.restore(before));
    try expect(world.props.places[0] == .placed);
    for (hashes) |hash| {
        world.step(dt);
        try expect(world.hash() == hash);
    }
    try expect(world.restore(awake));
    try expect(propSlot(&world, 0) != null);
    for (hashes[21..]) |hash| {
        world.step(dt);
        try expect(world.hash() == hash);
    }
    try expect(world.restore(before));
    try expect(world.restore(after)); // forward again: asleep where it was moved to
    try expect(world.hash() == hashes[hashes.len - 1]);
    try expect(world.props.places[0] == .asleep);
}

test "a prop knocked off the level falls, is lost and hands its slot back; a rollback crosses the loss" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    // beyond the wall, the post on the ground's far edge
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 0, -49.6, post_rest)}, 1));
    var sliding = boxAt(0, -46, box_rest);
    sliding.velocity[1] = -10;
    try expect(exports.world_add_body(&world, 0, &box, &sliding));
    var before_buffer: [max_snapshot_size]u8 = undefined;
    const before = saveWorld(&world, &before_buffer);
    var hashes: [600]u64 = undefined;
    var lost_at: ?usize = null;
    for (&hashes, 0..) |*hash, step| {
        world.step(dt);
        hash.* = world.hash();
        if (lost_at == null and world.props.places[0] == .lost) lost_at = step;
    }
    try expect(lost_at != null);
    for (world.slots) |slot| try expect(slot != .prop);
    var state: abi.State = undefined;
    try expect(!exports.world_get_prop_state(&world, 0, &state));
    var lost: bool = undefined;
    try expect(exports.world_prop_lost(&world, 0, &lost) and lost);
    try expect(!exports.world_prop_lost(&world, 1, &lost));
    try expect(!exports.world_prop_lost(&world, 0, null));
    var after_buffer: [max_snapshot_size]u8 = undefined;
    const after = saveWorld(&world, &after_buffer);

    try expect(world.restore(before));
    try expect(exports.world_prop_lost(&world, 0, &lost) and !lost);
    for (hashes) |hash| {
        world.step(dt);
        try expect(world.hash() == hash);
    }
    try expect(world.restore(before));
    try expect(world.restore(after));
    try expect(world.props.places[0] == .lost);
    try expect(world.hash() == hashes[hashes.len - 1]);
}

// a 25 kg post, loose: casts go through it, and a car pushes it and is never pushed by it
fn looseModel() exports.PropModel {
    var model = propModel(25);
    model.ground = false;
    model.loose = true;
    return model;
}

test "a loose prop is nothing to a car: the car shoves it off, the car and the snapshot as in a world without it" {
    var world = try World.init(max_slots);
    defer world.deinit();
    var without = try World.init(max_slots);
    defer without.deinit();
    try coastAtProps(&world, &.{looseModel()}, &.{placeAt(0, 0, -8, post_rest)});
    try coastAtProps(&without, &.{looseModel()}, &.{placeAt(0, 40, -8, post_rest)}); // far off the car's line
    var before_buffer: [max_snapshot_size]u8 = undefined;
    const before = saveWorld(&world, &before_buffer);
    var woke = false;
    for (0..150) |_| {
        stepHatches(&world);
        world.stepLoose(dt);
        stepHatches(&without);
        without.stepLoose(dt);
        try expect(world.hash() == without.hash());
        try expect(world.hit_count == 0 and world.prop_hit_count == 0);
        woke = woke or world.props.places[0] == .loose;
    }
    try expect(woke);
    try expect(propSlot(&world, 0) == null); // never in a slot
    var state: abi.State = undefined;
    try expect(exports.world_get_prop_state(&world, 0, &state));
    try expect(state.position[1] < -10);
    const after = world.props.places[0];
    try expect(world.restore(before));
    try expect(std.meta.eql(world.props.places[0], after)); // a restore leaves it as it is
}

test "a woken loose prop sleeps again where it stopped, handing its place back" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{looseModel()}, 1, &[_]exports.PropPlacement{placeAt(0, 0, -2.5, post_rest)}, 1));
    var sliding = boxAt(0, 0, box_rest);
    sliding.velocity[1] = -6;
    try expect(exports.world_add_body(&world, 0, &box, &sliding)); // knocks it on, and slides on itself
    var woke = false;
    for (0..150) |_| {
        world.step(dt);
        world.stepLoose(dt);
        woke = woke or world.props.places[0] == .loose;
    }
    try expect(woke);
    try expect(world.props.places[0] == .asleep);
    for (world.loose_props) |place| try expect(place == null);
    try expect(world.props.places[0].asleep.position[1] < -3);
}

test "a loose prop is never ground, not even one made to be" {
    var world = try World.init(max_slots);
    defer world.deinit();
    var model = looseModel();
    model.ground = true;
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{model}, 1, &[_]exports.PropPlacement{placeAt(0, 0, -2.5, post_rest)}, 1));
    try expect((try castDown(&world, 0, -2.5)).on == @backingInt(exports.CastOn.level));
}

test "a restore refuses a prop past the props or named twice, a car's slot as a prop's, and changes nothing" {
    var world = try World.init(4);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    const placements = [_]exports.PropPlacement{ placeAt(0, 0, -20, post_rest), placeAt(0, 4, -20, post_rest), placeAt(0, 8, -20, post_rest) };
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &placements, placements.len));
    try expect(exports.world_add_body(&world, 0, &box, &boxAt(0, 0, box_rest)));
    var moved = world.props.placements[2];
    moved.position[0] += 1;
    world.props.places[2] = .{ .asleep = moved };
    world.slots[1] = .{ .prop = .{ .index = 1, .state = world.props.placements[1], .still = 0 } };
    world.props.places[1] = .{ .awake = 1 };
    var good_buffer: [max_snapshot_size]u8 = undefined;
    const good = saveWorld(&world, &good_buffer);
    const hash = world.hash();
    const pose_size = pack.packedSize(root.body.State);
    const slots_size = good.len - 4 - (4 + pose_size) - 4; // then the count and one moved prop, then no lost ones
    const prop_at = 1 + pose_size + pack.packedSize(root.world.Rest); // slot 1's kind byte, after the solid body's pose and rest
    var bytes: [max_snapshot_size]u8 = undefined;

    @memcpy(bytes[0..good.len], good);
    std.mem.writeInt(u32, bytes[prop_at + 1 ..][0..4], 3, .little); // past the props
    try expect(!world.restore(bytes[0..good.len]));
    @memcpy(bytes[0..good.len], good);
    std.mem.writeInt(u32, bytes[slots_size + 4 ..][0..4], 1, .little); // the awake prop again, as moved
    try expect(!world.restore(bytes[0..good.len]));
    @memcpy(bytes[0..good.len], good);
    bytes[0] = 4; // the solid body's slot as a prop's
    try expect(!world.restore(bytes[0..good.len]));
    @memcpy(bytes[0..good.len], good);
    std.mem.writeInt(u32, bytes[slots_size..][0..4], 2, .little); // two moved props, one there
    try expect(!world.restore(bytes[0..good.len]));
    @memcpy(bytes[0..good.len], good);
    std.mem.writeInt(u32, bytes[good.len - 4 ..][0..4], 1, .little);
    std.mem.writeInt(u32, bytes[good.len..][0..4], 2, .little); // the moved prop again, as lost
    try expect(!world.restore(bytes[0 .. good.len + 4]));
    std.mem.writeInt(u32, bytes[good.len..][0..4], 3, .little); // lost past the props
    try expect(!world.restore(bytes[0 .. good.len + 4]));
    try expect(!world.restore(good[0 .. good.len - 1]));
    @memcpy(bytes[0..good.len], good);
    bytes[good.len] = 0;
    try expect(!world.restore(bytes[0 .. good.len + 1]));
    try expect(world.hash() == hash);
    try expect(world.restore(good));
    try expect(world.hash() == hash);
    world.props.places[2].asleep.position[0] += 1; // a moved prop's pose is in the hash
    try expect(world.hash() != hash);
}

test "the C ABI refuses props it cannot step and a prop's slot to remove" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const good = [_]exports.PropModel{propModel(25)};
    const at = [_]exports.PropPlacement{placeAt(0, 0, 0, post_rest)};
    try expect(!exports.world_set_props(null, &good, 1, &at, 1));
    try expect(!exports.world_set_props(&world, null, 1, &at, 1));
    try expect(!exports.world_set_props(&world, &good, 1, null, 1));
    try expect(!exports.world_set_props(&world, &good, 0, &at, 1));
    try expect(!exports.world_set_props(&world, &good, 1, &at, exports.max_props + 1));
    var past = at;
    past[0].model = 1;
    try expect(!exports.world_set_props(&world, &good, 1, &past, 1));
    var not_finite = at;
    not_finite[0].position[0] = std.math.nan(Real);
    try expect(!exports.world_set_props(&world, &good, 1, &not_finite, 1));
    var bad_settle = good;
    bad_settle[0].settle.settle = 2;
    try expect(!exports.world_set_props(&world, &bad_settle, 1, &at, 1));
    var negative = good;
    negative[0].settle.delay = -1;
    try expect(!exports.world_set_props(&world, &negative, 1, &at, 1));
    var no_mass = good;
    no_mass[0].body.mass = 0;
    try expect(!exports.world_set_props(&world, &no_mass, 1, &at, 1));
    try expect(world.props.places.len == 0);
    try expect(exports.world_set_props(&world, &good, 1, &at, 1));
    var state: abi.State = undefined;
    try expect(!exports.world_get_prop_state(&world, 1, &state));
    var index: u32 = undefined;
    try expect(!exports.world_slot_prop(&world, 0, &index)); // open
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_add_body(&world, 0, &box, &boxAt(0, 0, 1.6))); // dropped on it: its weight keeps it awake
    for (0..30) |_| world.step(dt);
    const slot = propSlot(&world, 0) orelse return error.TestUnexpectedResult;
    try expect(exports.world_slot_prop(&world, slot, &index) and index == 0);
    try expect(!exports.world_remove(&world, slot));
}

// positions m, velocities m/s and spins rad/s within tolerance
fn expectNear(first: root.body.State, second: root.body.State, tolerance: Real) !void {
    for ([_][2]@Vector(3, Real){ .{ first.position, second.position }, .{ first.velocity, second.velocity }, .{ first.angular_velocity, second.angular_velocity } }) |both| {
        try expect(@reduce(.Max, @abs(both[0] - both[1])) < tolerance);
    }
}

test "a level handed over as triangles holds bodies up, each surface with its own friction" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{ .{ .friction = 0.1, .softness = std.math.inf(Real) }, .{ .friction = 1.0, .softness = std.math.inf(Real) } };
    const triangles = strips(1);
    try expect(exports.world_set_triangles(&world, &triangles, triangles.len, &surfaces, surfaces.len));
    for ([_]Real{ -10, 10 }, 0..) |x, slot| {
        var sliding = boxAt(x, 0, box_rest);
        sliding.velocity[1] = -5;
        try expect(exports.world_add_body(&world, @intCast(slot), &box, &sliding));
    }
    for (0..60) |_| world.step(dt);
    var slick: abi.State = undefined;
    var rough: abi.State = undefined;
    try expect(exports.world_get_state(&world, 0, &slick));
    try expect(exports.world_get_state(&world, 1, &rough));
    try expectRestsAt(slick, box_rest);
    try expectRestsAt(rough, box_rest);
    try expect(slick.position[1] < rough.position[1] - 1); // slid farther on the slick strip
}

test "the C ABI refuses triangles it cannot file and changes nothing" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{.{ .friction = 0.5, .softness = std.math.inf(Real) }};
    const good = strips(0);
    try expect(!exports.world_set_triangles(null, &good, good.len, &surfaces, 1));
    try expect(!exports.world_set_triangles(&world, null, good.len, &surfaces, 1));
    try expect(!exports.world_set_triangles(&world, &good, good.len, null, 1));
    try expect(!exports.world_set_triangles(&world, &good, 0, &surfaces, 1));
    try expect(!exports.world_set_triangles(&world, &good, good.len, &surfaces, 0));
    try expect(!exports.world_set_triangles(&world, &good, exports.max_level_triangles + 1, &surfaces, 1));
    var past = good;
    past[0].surface = 1;
    try expect(!exports.world_set_triangles(&world, &past, past.len, &surfaces, 1));
    var not_finite = good;
    not_finite[1].corners[2][0] = std.math.nan(Real);
    try expect(!exports.world_set_triangles(&world, &not_finite, not_finite.len, &surfaces, 1));
    var far = good;
    far[1].corners[2][0] = 2 * exports.max_level_extent;
    try expect(!exports.world_set_triangles(&world, &far, far.len, &surfaces, 1));
    var no_area = good;
    no_area[2].corners[2] = no_area[2].corners[1];
    try expect(!exports.world_set_triangles(&world, &no_area, no_area.len, &surfaces, 1));
    const huge = [1]exports.LevelTriangle{.{ .corners = .{ .{ -1e5, -1e5, 0 }, .{ 1e5, -1e5, 0 }, .{ 0, 1e5, 0 } }, .surface = 0 }}; // 625 million cells
    try expect(!exports.world_set_triangles(&world, &huge, 1, &surfaces, 1));
    for ([_]exports.LevelSurface{ .{ .friction = -0.1, .softness = 1 }, .{ .friction = std.math.inf(Real), .softness = 1 }, .{ .friction = 0.5, .softness = 0 }, .{ .friction = 0.5, .softness = std.math.nan(Real) } }) |bad| {
        try expect(!exports.world_set_triangles(&world, &good, good.len, &.{bad}, 1));
    }
    try expect(world.level.mesh == null); // nothing changed
}

fn castDown(world: *World, x: Real, y: Real) !exports.WorldCast {
    var hit: exports.WorldCast = undefined;
    var found: bool = undefined;
    try expect(exports.world_cast(world, &.{ x, y, 3 }, &.{ x, y, -1 }, &hit, &found));
    try expect(found);
    return hit;
}

const box_top = box_rest + 0.17 + 0.03; // its core's top and its margin

test "a cast finds the nearest face: the level's triangle, a body's top with its motion, a sleeping prop" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{.{ .friction = 0.5, .softness = std.math.inf(Real) }};
    const triangles = strips(0);
    try expect(exports.world_set_triangles(&world, &triangles, triangles.len, &surfaces, 1));
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 5, 5, post_rest)}, 1));
    var moving = boxAt(0, 0, box_rest);
    moving.velocity = .{ 2, 0, 0 };
    try expect(exports.world_add_body(&world, 0, &box, &moving));
    try expect(exports.world_add_loose_body(&world, 0, &box, &boxAt(-5, 0, box_rest)));

    const ground = try castDown(&world, 5, 0);
    try expect(ground.on == @backingInt(exports.CastOn.level) and ground.index == 2); // the right strip's first
    try expect(@abs(ground.fraction - 0.75) < 1e-5 and ground.normal[2] == 1);

    const top = try castDown(&world, 0.1, 0.1);
    try expect(top.on == @backingInt(exports.CastOn.slot) and top.index == 0);
    try expect(@abs(top.point[2] - box_top) < 1e-3 and top.normal[2] > 0.999);
    try expect(@abs(top.velocity[0] - 2) < 1e-5);

    const post = try castDown(&world, 5, 5);
    try expect(post.on == @backingInt(exports.CastOn.prop) and post.index == 0);
    try expect(@abs(post.point[2] - (post_rest + 0.6 + 0.03)) < 1e-3 and post.velocity[0] == 0);

    const loose = try castDown(&world, -5, 0);
    try expect(loose.on == @backingInt(exports.CastOn.level)); // a loose body is never ground

    const past = try castDown(&world, 0.22 + 0.03 + 0.05, 0); // beside the box, past its margin
    try expect(past.on == @backingInt(exports.CastOn.level));

    var hit: exports.WorldCast = undefined;
    var found: bool = undefined;
    try expect(exports.world_cast(&world, &.{ 0, 0, box_rest }, &.{ 0, 0, -1 }, &hit, &found) and found); // from inside the box
    try expect(hit.on == @backingInt(exports.CastOn.level));
    try expect(exports.world_cast(&world, &.{ 80, 0, 3 }, &.{ 80, 0, -1 }, &hit, &found) and !found); // off the level
    try expect(exports.world_cast(&world, &.{ 5, 0, -1 }, &.{ 5, 0, 3 }, &hit, &found) and !found); // up through the level's back
}

test "casts go through a prop that is no ground, asleep and awake, and find one that is" {
    for ([2]bool{ true, false }) |ground| {
        var world = try World.init(max_slots);
        defer world.deinit();
        var model = propModel(25);
        model.ground = ground;
        try world.setTriangles(&level_triangles, &level_surfaces);
        try expect(exports.world_set_props(&world, &[_]exports.PropModel{model}, 1, &[_]exports.PropPlacement{placeAt(0, 0, -2.5, post_rest)}, 1));
        const asleep = try castDown(&world, 0, -2.5);
        try expect(asleep.on == @backingInt(if (ground) exports.CastOn.prop else exports.CastOn.level));
        var sliding = boxAt(0, 0, box_rest);
        sliding.velocity[1] = -6;
        try expect(exports.world_add_body(&world, 0, &box, &sliding));
        for (0..15) |_| world.step(dt);
        try expect(propSlot(&world, 0) != null);
        var state: abi.State = undefined;
        try expect(exports.world_get_prop_state(&world, 0, &state));
        const awake = try castDown(&world, state.position[0], state.position[1]);
        try expect(awake.on == @backingInt(if (ground) exports.CastOn.slot else exports.CastOn.level));
    }
}

test "a slot's own body is never its ground, and it stands only on kinds it meets" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{.{ .friction = 0.5, .softness = std.math.inf(Real) }};
    const triangles = strips(0);
    try expect(exports.world_set_triangles(&world, &triangles, triangles.len, &surfaces, 1));
    try expect(exports.world_add_body(&world, 0, &box, &boxAt(0, 0, box_rest)));
    try expect(exports.world_add_body(&world, 1, &box, &boxAt(0, 0, 2)));
    var hit: exports.WorldCast = undefined;
    var found: bool = undefined;
    try expect(exports.world_cast_for_slot(&world, 0, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, &found) and found);
    try expect(hit.on == @backingInt(exports.CastOn.level)); // through its own body
    try expect(exports.world_cast_for_slot(&world, 1, &.{ 0, 0, 1.5 }, &.{ 0, 0, -1 }, &hit, &found) and found);
    try expect(hit.on == @backingInt(exports.CastOn.slot) and hit.index == 0);
    try expect(exports.world_set_kinds_meet(&world, @backingInt(root.contact.Kind.free), @backingInt(root.contact.Kind.free), false));
    try expect(exports.world_cast_for_slot(&world, 1, &.{ 0, 0, 1.5 }, &.{ 0, 0, -1 }, &hit, &found) and found);
    try expect(hit.on == @backingInt(exports.CastOn.level));
    try expect(exports.world_cast(&world, &.{ 0, 0, 1.5 }, &.{ 0, 0, -1 }, &hit, &found) and found);
    try expect(hit.on == @backingInt(exports.CastOn.slot)); // anyone's cast stands on every body

    try expect(!exports.world_cast(null, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, &found));
    try expect(!exports.world_cast(&world, null, &.{ 0, 0, -1 }, &hit, &found));
    try expect(!exports.world_cast(&world, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, null, &found));
    try expect(!exports.world_cast(&world, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, null));
    try expect(!exports.world_cast(&world, &.{ std.math.nan(Real), 0, 1 }, &.{ 0, 0, -1 }, &hit, &found));
    try expect(!exports.world_cast(&world, &.{ 0, 0, 1 }, &.{ 0, 0, -1 - exports.max_cast_length }, &hit, &found));
    try expect(!exports.world_cast_for_slot(&world, 2, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, &found)); // open
    try expect(!exports.world_cast_for_slot(&world, max_slots, &.{ 0, 0, 1 }, &.{ 0, 0, -1 }, &hit, &found));
}

fn touchesOf(world: *World, slot: u32, pose: abi.State, out: []exports.WorldTouch) ![]exports.WorldTouch {
    var count: u32 = undefined;
    try expect(exports.world_touches(world, slot, &box, &pose, dt, out.ptr, @intCast(out.len), &count));
    return out[0..count];
}

fn allOn(touches: []const exports.WorldTouch, on: exports.CastOn, index: u32) bool {
    for (touches) |touch| if (touch.on != @backingInt(on) or touch.index != index) return false;
    return touches.len > 0;
}

test "a body's touches: the level's triangle, a slot's body with its motion, a sleeping prop; never its own slot's, and nothing moves" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{.{ .friction = 0.5, .softness = std.math.inf(Real) }};
    const triangles = strips(0);
    try expect(exports.world_set_triangles(&world, &triangles, triangles.len, &surfaces, 1));
    try expect(exports.world_set_props(&world, &[_]exports.PropModel{propModel(25)}, 1, &[_]exports.PropPlacement{placeAt(0, 5, 5, post_rest)}, 1));
    var moving = boxAt(0, 0, box_rest);
    moving.velocity = .{ 2, 0, 0 };
    try expect(exports.world_add_body(&world, 0, &box, &moving));
    try expect(exports.world_add_body(&world, 1, &box, &boxAt(20, 0, box_rest)));
    var buffer: [64]exports.WorldTouch = undefined;

    const sunk = 0.01; // m into what it rests on
    const ground = try touchesOf(&world, 1, boxAt(5, 0, box_rest - sunk), &buffer);
    try expect(allOn(ground, .level, 2)); // the right strip's first
    for (ground) |touch| try expect(touch.normal[2] > 0.999 and @abs(touch.depth - sunk) < 1e-3 and touch.velocity[0] == 0);

    const stacked = boxAt(0, 0, box_rest + 0.4 - sunk);
    const top = try touchesOf(&world, 1, stacked, &buffer);
    try expect(allOn(top, .slot, 0));
    for (top) |touch| try expect(touch.normal[2] > 0.999 and @abs(touch.velocity[0] - 2) < 1e-5);
    try expect((try touchesOf(&world, 0, stacked, &buffer)).len == 0); // its own body is not there for it

    const post = try touchesOf(&world, 1, boxAt(5, 5, post_rest + 0.6 + 0.03 + 0.2 - sunk), &buffer);
    try expect(allOn(post, .prop, 0));
    for (post) |touch| try expect(touch.normal[2] > 0.999 and touch.velocity[0] == 0);

    try expect((try touchesOf(&world, 1, boxAt(5, 0, 3), &buffer)).len == 0); // in the air
    try expect((try touchesOf(&world, 1, boxAt(5, 0, box_rest - sunk), buffer[0..1])).len == 1);

    var state: abi.State = undefined;
    try expect(exports.world_get_state(&world, 0, &state) and std.meta.eql(state, moving));
    try expect(!exports.world_get_state(&world, 2, &state)); // the post still asleep, no slot taken
}

test "the C ABI refuses touches it cannot find" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try expect(exports.world_add_body(&world, 0, &box, &boxAt(0, 0, box_rest)));
    var buffer: [4]exports.WorldTouch = undefined;
    var count: u32 = undefined;
    const pose = boxAt(0, 0, 1);
    try expect(exports.world_touches(&world, 0, &box, &pose, dt, &buffer, buffer.len, &count) and count == 0); // no level
    try expect(!exports.world_touches(null, 0, &box, &pose, dt, &buffer, buffer.len, &count));
    try expect(!exports.world_touches(&world, 0, null, &pose, dt, &buffer, buffer.len, &count));
    try expect(!exports.world_touches(&world, 0, &box, null, dt, &buffer, buffer.len, &count));
    try expect(!exports.world_touches(&world, 0, &box, &pose, dt, null, buffer.len, &count));
    try expect(!exports.world_touches(&world, 0, &box, &pose, dt, &buffer, buffer.len, null));
    try expect(!exports.world_touches(&world, 1, &box, &pose, dt, &buffer, buffer.len, &count)); // open
    try expect(!exports.world_touches(&world, max_slots, &box, &pose, dt, &buffer, buffer.len, &count));
    try expect(!exports.world_touches(&world, 0, &box, &boxAt(std.math.nan(Real), 0, 1), dt, &buffer, buffer.len, &count));
    try expect(!exports.world_touches(&world, 0, &box, &pose, 0, &buffer, buffer.len, &count));
    try expect(!exports.world_touches(&world, 0, &box, &pose, std.math.inf(Real), &buffer, buffer.len, &count));
    const empty_piece = [1]exports.Piece{.{ .corners = &box_corners, .corner_count = 0 }};
    var hollow = box;
    hollow.pieces = &empty_piece;
    try expect(!exports.world_touches(&world, 0, &hollow, &pose, dt, &buffer, buffer.len, &count));
    hollow.pieces = null;
    try expect(!exports.world_touches(&world, 0, &hollow, &pose, dt, &buffer, buffer.len, &count));
}

// the test as the hosted cars' host, slots[i] held along -y at along[i] when given: each car's vehicle step up to its
// new velocity is gravity and the hold; then the world's step; then each one's move
fn stepHosted(world: *World, slots: []const u32, along: []const ?Real) !void {
    for (slots, along) |slot, speed| {
        var body = try hostedBody(world, slot);
        body.velocity[2] -= 9.81 * dt;
        if (speed) |held| body.velocity[1] = held;
        try setHosted(world, slot, body);
    }
    world.step(dt);
    for (slots) |slot| try setHosted(world, slot, root.body.advance(try hostedBody(world, slot), dt));
}

fn hostedBody(world: *const World, slot: u32) !root.body.State {
    var state: abi.State = undefined;
    try expect(exports.world_get_state(world, slot, &state));
    return abi.fromAbi(state);
}

fn setHosted(world: *World, slot: u32, body: root.body.State) !void {
    const state = abi.toAbi(body);
    try expect(exports.world_set_hosted_state(world, slot, &state));
}

test "a hosted car moves only as its host moves it, and the world holds it on the track" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_add_hosted_car(&world, 0, &box, &boxAt(0, 0, 1)));
    const before = abi.toAbi(try hostedBody(&world, 0)); // the C form: the vectors' padding is no state
    world.step(dt); // in the air: nothing to solve, nothing moves it
    const after = abi.toAbi(try hostedBody(&world, 0));
    try expect(std.mem.eql(u8, std.mem.asBytes(&before), std.mem.asBytes(&after)));
    for (0..100) |_| try stepHosted(&world, &.{0}, &.{null});
    var state: abi.State = undefined;
    try expect(exports.world_get_state(&world, 0, &state));
    try expectRestsAt(state, box_rest);
}

// a hosted car in slot 0 held at 3 m/s along -y into a body in slot 1, 3 m on, of kind
fn hostedInto(world: *World, kind: enum { solid, hosted }) !void {
    try world.setTriangles(&level_triangles, &level_surfaces);
    try expect(exports.world_add_hosted_car(world, 0, &box, &boxAt(0, 0, box_rest)));
    try expect(switch (kind) {
        .solid => exports.world_add_body(world, 1, &box, &boxAt(0, -3, box_rest)),
        .hosted => exports.world_add_hosted_car(world, 1, &box, &boxAt(0, -3, box_rest)),
    });
}

// steps the cars of hostedInto, the struck one too when it is hosted; true: slot 0 hit slot 1
fn hostedRun(world: *World, struck: enum { solid, hosted }) !bool {
    var hit = false;
    for (0..60) |_| {
        switch (struck) {
            .solid => try stepHosted(world, &.{0}, &.{-3}),
            .hosted => try stepHosted(world, &.{ 0, 1 }, &.{ -3, null }),
        }
        for (world.hits[0..world.hit_count]) |each| hit = hit or (each.first == 0 and each.second == 1);
    }
    return hit;
}

test "a hosted car pushes a solid body, and the hit names its slot" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try hostedInto(&world, .solid);
    try expect(try hostedRun(&world, .solid));
    var state: abi.State = undefined;
    try expect(exports.world_get_state(&world, 1, &state));
    try expect(state.position[1] < -3.5);
}

test "a hosted car is a car: with car on car off it passes through another, on it pushes it" {
    for ([2]bool{ false, true }) |meet| {
        var world = try World.init(max_slots);
        defer world.deinit();
        try hostedInto(&world, .hosted);
        try expect(exports.world_set_kinds_meet(&world, @backingInt(root.contact.Kind.car), @backingInt(root.contact.Kind.car), meet));
        try expect(try hostedRun(&world, .hosted) == meet);
        var state: abi.State = undefined;
        try expect(exports.world_get_state(&world, 1, &state));
        try expect((state.position[1] < -3.2) == meet);
    }
}

test "a restored world with a hosted car runs the same bits" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try hostedInto(&world, .solid);
    for (0..10) |_| try stepHosted(&world, &.{0}, &.{-3});
    var size: u32 = undefined;
    try expect(exports.world_snapshot_size(&world, &size));
    var saved: [max_snapshot_size]u8 = undefined;
    try expect(exports.world_snapshot(&world, &saved, size));
    var first: [40]u64 = undefined;
    for (&first) |*hash| {
        try stepHosted(&world, &.{0}, &.{-3});
        try expect(exports.world_hash(&world, hash));
    }
    try expect(exports.world_restore(&world, &saved, size));
    for (first) |hash| {
        try stepHosted(&world, &.{0}, &.{-3});
        var again: u64 = undefined;
        try expect(exports.world_hash(&world, &again));
        try expect(again == hash);
    }
}

test "the C ABI refuses a hosted car it cannot step, and a state for a slot not a hosted car's" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const pose = boxAt(0, 0, 1);
    try expect(!exports.world_add_hosted_car(null, 0, &box, &pose));
    try expect(!exports.world_add_hosted_car(&world, 0, null, &pose));
    try expect(!exports.world_add_hosted_car(&world, 0, &box, null));
    try expect(!exports.world_add_hosted_car(&world, max_slots, &box, &pose));
    try expect(exports.world_add_hosted_car(&world, 0, &box, &pose));
    try expect(!exports.world_add_hosted_car(&world, 0, &box, &pose)); // taken
    try expect(exports.world_add_body(&world, 1, &box, &pose));
    try expect(!exports.world_set_hosted_state(null, 0, &pose));
    try expect(!exports.world_set_hosted_state(&world, 0, null));
    try expect(!exports.world_set_hosted_state(&world, 1, &pose)); // a solid body's
    try expect(!exports.world_set_hosted_state(&world, 2, &pose)); // open
    try expect(!exports.world_set_hosted_state(&world, max_slots, &pose));
    var bad = pose;
    bad.velocity[0] = std.math.nan(Real);
    try expect(!exports.world_set_hosted_state(&world, 0, &bad));
    var state: abi.State = undefined;
    try expect(exports.world_get_state(&world, 0, &state));
    try expect(std.mem.eql(u8, std.mem.asBytes(&state), std.mem.asBytes(&pose)));
    try expect(exports.world_remove(&world, 0));
    try expect(!exports.world_set_hosted_state(&world, 0, &pose));
}

// the heading's angle from +x, counter-clockwise; the hatch faces -y in its body frame
fn heading(state: root.body.State) Real {
    return std.math.atan2(-state.axes[1][1], -state.axes[1][0]);
}

// 50 mph at 45 degrees to the wall: past its crush speed the front gives way and slides, so the hull is turned along
// the wall and leaves along it. Rigid, the corner holds the full friction of the hit and the car spins about it
test "a hard glancing hit past the crush speed slides along the wall; a rigid hull pins its corner and spins" {
    const crushed = (try flyInto(.wall, .{ .turn_degrees = 45, .speed = 22.4, .along = true, .steps = 30 })).car;
    try expect(@abs(heading(crushed)) < std.math.degreesToRadians(3.0)); // along +x, the wall's way
    try expect(crushed.velocity[0] > 8);
    const rigid = (try flyInto(.wall, .{ .turn_degrees = 45, .speed = 22.4, .along = true, .crush_speed = std.math.inf(Real), .steps = 30 })).car;
    try expect(heading(rigid) < std.math.degreesToRadians(-90.0)); // turned the other way, past square to the wall
}

// 8 m/s at 10 degrees to the wall closes at 1.4 m/s: under the crush speed, the scrape is the rigid one to the bit
test "a scrape under the crush speed is untouched by it" {
    const start: Start = .{ .turn_degrees = 80, .speed = 8, .along = true, .steps = 120 };
    var rigid_start = start;
    rigid_start.crush_speed = std.math.inf(Real);
    const rigid = (try flyInto(.wall, rigid_start)).car;
    const crushed = (try flyInto(.wall, start)).car;
    try expect(@reduce(.Max, @abs(rigid.velocity)) < 7.5); // it rubbed the wall
    try expect(std.meta.eql(rigid, crushed));
}
