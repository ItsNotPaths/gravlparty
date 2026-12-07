// The C ABI against what C can hand it: null pointers, values that would panic deep in a step, sizes that do not
// match, snapshot bytes that name no enum tag. Each is refused, and the car or world stays as it was.
const std = @import("std");
const abi = @import("abi");

const sim = abi.sim;
const view = abi.view;
const fork = abi.fork;
const exports = abi.world_exports;
const pack = abi.pack;
const expect = std.testing.expect;

const coupe_path = "data/cars/coupe.zon";
const materials_path = "data/materials/generic.zon";
const nan = std.math.nan(f32);
const infinity = std.math.inf(f32);

const pose: sim.State = .{ .position = .{ 0, 0.45, 0 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) };

const alone: [sim.most_seats]sim.Input = @splat(.{});

// seat 0's input, the other seats empty
fn stepAlone(car: *sim.Sim, seat_input: sim.Input, dt: f32) bool {
    var inputs = alone;
    inputs[0] = seat_input;
    return sim.sim_step(car, &inputs, inputs.len, dt);
}

fn hashOf(car: *const sim.Sim) !u64 {
    var hash: u64 = undefined;
    try expect(sim.sim_hash(car, &hash));
    return hash;
}

test "every Sim export refuses null pointers, seats past the seats and empty seats" {
    var state: sim.State = undefined;
    var view_state: view.CarView = undefined;
    var number: u32 = undefined;
    var gear: i32 = undefined;
    var length: f32 = undefined;
    var hash: u64 = undefined;
    var bytes: [4]u8 = undefined;
    var corners: [1][3][3]f32 = undefined;
    var codes: [1][4]u8 = undefined;
    var dr1_state: *abi.dr1_car.State = undefined;
    var hits: [4]abi.Hit = undefined;
    sim.sim_destroy(null);
    try expect(!sim.sim_load_track(null, "a", "b"));
    try expect(!sim.sim_load_dr1_track(null, "a", "b"));
    try expect(!sim.sim_load_dr1_level(null, "a", "b", "c", 0));
    try expect(!sim.sim_load_d3_car(null, 0, "a", "b", &pose));
    try expect(!sim.sim_load_dr1_car(null, 0, "a", "b", &pose, 0));
    try expect(!sim.sim_load_dr1_car_on_level(null, 0, "a", "b", &pose));
    try expect(!sim.sim_load_fh_car(null, "a", "b", &pose));
    try expect(!sim.sim_dt(null, 0, &length));
    try expect(!sim.sim_dr1_state(null, 0, &dr1_state));
    try expect(!sim.sim_track_height(null, 0, 0, &length));
    try expect(!sim.sim_set_state(null, 0, &pose));
    try expect(!sim.sim_get_state(null, 0, &state));
    try expect(!sim.sim_snapshot_size(null, &number));
    try expect(!sim.sim_snapshot(null, &bytes, bytes.len));
    try expect(!sim.sim_restore(null, &bytes, bytes.len));
    try expect(!sim.sim_hash(null, &hash));
    try expect(!sim.sim_step(null, &alone, alone.len, sim.d3_dt));
    try expect(!sim.sim_remove_car(null, 0));
    try expect(!sim.sim_fh_gearbox(null, 0));
    try expect(!view.sim_load_mesh(null, &corners, &codes, 1, materials_path));
    try expect(!view.view_track_triangle_count(null, &number));
    try expect(!view.view_track_triangles(null, &corners, &codes, 1, &number));
    try expect(!view.view_car(null, 0, &view_state));
    try expect(!view.view_top_gear(null, 0, &number));
    try expect(!view.view_gear(null, 0, &gear));
    try expect(!fork.sim_collide_cars(null, 0, sim.d3_dt));
    try expect(!fork.sim_hits(null, 4, &number));
    try expect(!fork.sim_hits(&hits, 4, null));

    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    try expect(!sim.sim_load_track(car, null, "b"));
    try expect(!sim.sim_load_d3_car(car, 0, null, materials_path, &pose));
    try expect(!sim.sim_load_d3_car(car, 0, "a", null, &pose));
    try expect(!sim.sim_load_d3_car(car, 0, "a", materials_path, null));
    try expect(!sim.sim_dt(car, 0, null));
    try expect(!sim.sim_dr1_state(car, 0, null));
    try expect(!sim.sim_track_height(car, 0, 0, null));
    try expect(!sim.sim_set_state(car, 0, null));
    try expect(!sim.sim_get_state(car, 0, null));
    try expect(!sim.sim_snapshot_size(car, null));
    try expect(!sim.sim_snapshot(car, null, sim.d3_snapshot_size));
    try expect(!sim.sim_restore(car, null, sim.d3_snapshot_size));
    try expect(!sim.sim_hash(car, null));
    try expect(!sim.sim_step(car, null, sim.most_seats, sim.d3_dt));
    try expect(!sim.sim_step(car, &alone, alone.len - 1, sim.d3_dt));
    try expect(!view.sim_load_mesh(car, null, &codes, 1, materials_path));
    try expect(!view.sim_load_mesh(car, &corners, null, 1, materials_path));
    try expect(!view.sim_load_mesh(car, &corners, &codes, 1, null));
    try expect(!view.view_car(car, 0, null));
    try expect(!view.view_gear(car, 0, null));
    try expect(!view.view_top_gear(car, 0, null));
    try expect(!fork.sim_collide_cars(&[_]?*sim.Sim{ car, null }, 2, sim.d3_dt));

    try expect(!sim.sim_load_d3_car(car, sim.most_seats, "data/cars/hatch.zon", materials_path, &pose));
    try expect(!sim.sim_load_dr1_car(car, sim.most_seats, coupe_path, materials_path, &pose, 0));
    try expect(!sim.sim_get_state(car, sim.most_seats, &state));
    for ([_]u32{ 1, sim.most_seats }) |seat| { // empty, past the seats
        try expect(!sim.sim_get_state(car, seat, &state));
        try expect(!sim.sim_set_state(car, seat, &pose));
        try expect(!sim.sim_dt(car, seat, &length));
        try expect(!sim.sim_dr1_state(car, seat, &dr1_state));
        try expect(!sim.sim_remove_car(car, seat));
        try expect(!view.view_car(car, seat, &view_state));
        try expect(!view.view_gear(car, seat, &gear));
        try expect(!view.view_top_gear(car, seat, &number));
    }
    try expect(sim.sim_remove_car(car, 0));
    try expect(!sim.sim_get_state(car, 0, &state));
}

test "values that would panic in a step are refused, and the car stays as it was" {
    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    const before = try hashOf(car);
    for ([_]f32{ 0, -sim.d3_dt, nan, infinity, sim.max_dt * 2 }) |dt| try expect(!stepAlone(car, .{}, dt));
    for ([_]f32{ nan, infinity }) |bad| {
        try expect(!stepAlone(car, .{ .throttle = bad }, sim.d3_dt));
        try expect(!stepAlone(car, .{ .steer = bad }, sim.d3_dt));
        var bad_pose = pose;
        bad_pose.velocity[1] = bad;
        try expect(!sim.sim_set_state(car, 0, &bad_pose));
        try expect(!sim.sim_load_dr1_car(car, 0, coupe_path, materials_path, &bad_pose, 0));
    }
    for ([_]f64{ std.math.nan(f64), std.math.inf(f64), 1e300 }) |sea_level| try expect(!sim.sim_load_dr1_car(car, 0, coupe_path, materials_path, &pose, sea_level));
    try expect(before == try hashOf(car));
    var length: f32 = undefined;
    try expect(sim.sim_dt(car, 0, &length) and length == sim.d3_dt); // still the D3 car
    try expect(stepAlone(car, .{}, sim.max_dt));
    var inputs = alone;
    inputs[1].throttle = nan; // an empty seat's input is not read
    try expect(sim.sim_step(car, &inputs, inputs.len, sim.d3_dt));
}

test "a mesh needs 1 to max triangles, finite corners and a materials file" {
    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    var corners = [1][3][3]f32{.{ .{ 0, 0, 0 }, .{ 0, 0, 1 }, .{ 1, 0, 0 } }};
    const codes = [1][4]u8{"TSD*".*};
    var number: u32 = undefined;
    try expect(!view.sim_load_mesh(car, &corners, &codes, 0, materials_path));
    try expect(!view.sim_load_mesh(car, &corners, &codes, (1 << 24) + 1, materials_path));
    try expect(!view.sim_load_mesh(car, &corners, &codes, 1, "no/such/materials.zon"));
    corners[0][1][2] = nan;
    try expect(!view.sim_load_mesh(car, &corners, &codes, 1, materials_path));
    try expect(!view.view_track_triangle_count(car, &number)); // no track yet
    corners[0][1][2] = 1;
    try expect(view.sim_load_mesh(car, &corners, &codes, 1, materials_path));
    try expect(view.view_track_triangle_count(car, &number) and number == 1);
}

test "values a car has none of are false, not a marker" {
    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    var gear: i32 = undefined;
    var top: u32 = undefined;
    var height: f32 = undefined;
    var dr1_state: *abi.dr1_car.State = undefined;
    try expect(!view.view_gear(car, 0, &gear)); // a D3 gear is the input's
    try expect(!view.view_top_gear(car, 0, &top));
    try expect(!sim.sim_track_height(car, 0, 0, &height)); // no track
    try expect(!sim.sim_dr1_state(car, 0, &dr1_state));
    try expect(sim.sim_load_dr1_car(car, 0, coupe_path, materials_path, &pose, 0));
    try expect(!stepAlone(car, .{}, sim.dr1_dt)); // DR1 needs a track
    try expect(sim.sim_dr1_state(car, 0, &dr1_state));
    try expect(view.view_gear(car, 0, &gear));
}

test "sim_collide_cars refuses a car twice, too many cars and a bad dt" {
    var cars: [9]*sim.Sim = undefined;
    for (&cars) |*car| car.* = sim.sim_create() orelse return error.OutOfMemory;
    defer for (cars) |car| sim.sim_destroy(car);
    var list: [9]?*sim.Sim = undefined;
    for (&list, cars) |*entry, car| entry.* = car;
    try expect(!fork.sim_collide_cars(&list, 9, sim.d3_dt));
    try expect(!fork.sim_collide_cars(&[_]?*sim.Sim{ cars[0], cars[0] }, 2, sim.d3_dt));
    try expect(!fork.sim_collide_cars(&list, 2, infinity));
    try expect(fork.sim_collide_cars(&list, 8, sim.d3_dt));
}

// the packed offset of T's first exhaustive enum
fn firstEnum(comptime T: type) ?usize {
    switch (@typeInfo(T)) {
        .@"struct" => |struct_info| {
            var offset: usize = 0;
            inline for (struct_info.field_types) |Type| {
                if (firstEnum(Type)) |inside| return offset + inside;
                offset += pack.packedSize(Type);
            }
            return null;
        },
        .array => |array_info| return firstEnum(array_info.child),
        .@"enum" => |enum_info| return if (enum_info.mode == .exhaustive) 0 else null,
        else => return null,
    }
}

test "a snapshot whose enum bytes name no tag is refused, and nothing changes" {
    @setEvalBranchQuota(100_000);
    const at = comptime firstEnum(abi.dr1_car.State).?;
    const car = sim.sim_create() orelse return error.OutOfMemory;
    defer sim.sim_destroy(car);
    try expect(sim.sim_load_dr1_car(car, 0, coupe_path, materials_path, &pose, 0));
    var size: u32 = undefined;
    try expect(sim.sim_snapshot_size(car, &size));
    var saved: [1 << 16]u8 = undefined;
    try expect(size <= saved.len and sim.sim_snapshot(car, &saved, size));
    try expect(!sim.sim_snapshot(car, &saved, size - 1));
    try expect(!sim.sim_restore(car, &saved, size + 1));
    const before = try hashOf(car);
    saved[1 + at] = 0xff; // after seat 0's game byte
    try expect(!sim.sim_restore(car, &saved, size));
    try expect(before == try hashOf(car));
}

test "the world refuses a dt it cannot step" {
    var world = try abi.world.World.init(16);
    defer world.deinit();
    try expect(!exports.world_step(&world, infinity));
    try expect(!exports.world_step(&world, sim.max_dt * 2));
    try expect(exports.world_step(&world, sim.d3_dt));
}
