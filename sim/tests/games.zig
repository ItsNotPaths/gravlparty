// D3 and DR1 cars as the world's slot kinds, on made-up hatches (sim/data/cars/hatch.zon) and a coupe (coupe.zon,
// DR1): a car runs its own Sim's bits until it meets a body, a restored world runs the same bits, and the C ABI refuses
// what it cannot do.
// (hole world-game-slots :tags (world) :sev missing-system) these move to the games layer with the slot kinds: D3 and DR1 host their cars around world_step
const std = @import("std");
const root = @import("world");
const common = @import("world_common.zig");

const sim = root.sim;
const exports = root.exports;
const World = root.world.World;
const pack = root.pack;
const expect = std.testing.expect;
const max_slots = common.max_slots;
const dt = common.dt;
const steps = common.steps;
const level = common.level;
const poses = common.poses;
const taken = common.taken;

const hatch_path = "data/cars/hatch.zon";
const coupe_path = "data/cars/coupe.zon";
const materials_path = "data/materials/generic.zon";

fn input(step: usize, car: usize) sim.Input {
    return .{ .throttle = 1, .gear = 1 + @as(i32, @intCast(step / 60)), .steer = if (car == 0) 0.1 * @sin(@as(f32, @floatFromInt(step)) / 9) else 0 };
}

fn inputs(step: usize) [max_slots]sim.Input {
    var all: [max_slots]sim.Input = @splat(.{});
    for (taken, 0..) |slot, car| all[slot] = input(step, car);
    return all;
}

fn twoCars(world: *World) !void {
    try world.level.setTrack(try level());
    for (taken, poses) |slot, pose| try expect(exports.world_add_d3_car(world, @intCast(slot), hatch_path, &pose));
}

fn stateBytes(world: *const World, slot: usize) [sim.d3_snapshot_size]u8 {
    var bytes: [sim.d3_snapshot_size]u8 = undefined;
    var cursor: [*]u8 = &bytes;
    pack.move(&world.slots[slot].d3.state, &cursor, .save);
    return bytes;
}

// one Sim per car of twoCars, at rest where its car starts
fn twoSims() ![2]sim.Sim {
    var sims: [2]sim.Sim = .{ .{}, .{} };
    for (&sims, poses) |*one, pose| {
        try one.level.setTrack(try level());
        one.game.d3.body = sim.fromAbi(pose);
        root.force.rest(one.car, &one.game.d3);
    }
    return sims;
}

// a car's step in the world is its Sim's step until it meets another body; then the world solves the pair
test "a D3 car runs the same bits as its own Sim until the cars crash, and the crash is reported" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try twoCars(&world);
    var sims = try twoSims();
    defer for (&sims) |*one| one.level.deinit();
    var crashed = false;
    for (0..steps) |step| {
        world.step(&inputs(step), dt);
        crashed = crashed or world.hit_count > 0;
        if (crashed) continue;
        for (&sims, taken, 0..) |*one, slot, car| {
            try expect(sim.sim_step(one, &input(step, car), dt));
            var expected: [sim.d3_snapshot_size]u8 = undefined;
            try expect(sim.sim_snapshot(one, &expected, (&expected).len));
            try expect(std.mem.eql(u8, &expected, &stateBytes(&world, slot)));
        }
    }
    try expect(crashed);
    try expect(world.hits[0].first == taken[0] and world.hits[0].second == taken[1]);
}

test "with car on car off, crashing D3 cars pass through each other: each runs its Sim's bits throughout" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try twoCars(&world);
    try expect(exports.world_set_kinds_meet(&world, @backingInt(root.contact.Kind.car), @backingInt(root.contact.Kind.car), false));
    var sims = try twoSims();
    defer for (&sims) |*one| one.level.deinit();
    var passed = false;
    for (0..steps) |step| {
        world.step(&inputs(step), dt);
        try expect(world.hit_count == 0);
        for (&sims, taken, 0..) |*one, slot, car| {
            try expect(sim.sim_step(one, &input(step, car), dt));
            var expected: [sim.d3_snapshot_size]u8 = undefined;
            try expect(sim.sim_snapshot(one, &expected, (&expected).len));
            try expect(std.mem.eql(u8, &expected, &stateBytes(&world, slot)));
        }
        passed = passed or world.slots[taken[0]].d3.state.body.position[1] < world.slots[taken[1]].d3.state.body.position[1];
    }
    try expect(passed);
}

fn stepDriven(world: *World, step: usize) void {
    world.step(&inputs(step), dt);
}

test "a restored world with D3 cars runs the same bits, through a crash" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try twoCars(&world);
    try common.expectRestoredRunsSame(&world, stepDriven);
}

// a hatch in slot 1 from z = 0 north, a DR1 coupe in slot 5 from z = 12 south, on the same line
const mixed_poses = [2]sim.State{
    .{ .position = .{ 0, 0, 0.39 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
    .{ .position = .{ 0, -12, 0.45 }, .axes = .{ .{ -1, 0, 0 }, .{ 0, -1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
};
const hatch_slot = 1;
const coupe_slot = 5;
const drive: sim.Input = .{ .throttle = 1, .gear = 1 };

fn mixedInputs() [max_slots]sim.Input {
    var all: [max_slots]sim.Input = @splat(.{});
    all[hatch_slot] = drive;
    all[coupe_slot] = drive;
    return all;
}

fn mixedCars(world: *World) !void {
    try world.setLevel(try common.tarmacLevel());
    try expect(exports.world_add_d3_car(world, hatch_slot, hatch_path, &mixed_poses[0]));
    try expect(exports.world_add_dr1_car(world, coupe_slot, coupe_path, materials_path, &mixed_poses[1]));
}

fn dr1Bytes(world: *const World, slot: usize) [sim.dr1_snapshot_size]u8 {
    var bytes: [sim.dr1_snapshot_size]u8 = undefined;
    var cursor: [*]u8 = &bytes;
    pack.move(&world.slots[slot].dr1.game.state, &cursor, .save);
    return bytes;
}

fn distance(first: [3]f32, second: [3]f32) f32 {
    const offset: @Vector(3, f32) = @as(@Vector(3, f32), first) - @as(@Vector(3, f32), second);
    return @sqrt(@reduce(.Add, offset * offset));
}

test "a DR1 car in the world runs the same bits as in its own Sim, and stays out of the car pairs" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try mixedCars(&world);
    var hatch: sim.Sim = .{};
    defer hatch.level.deinit();
    try hatch.level.setTrack(try level());
    hatch.game.d3.body = sim.fromAbi(mixed_poses[0]);
    root.force.rest(hatch.car, &hatch.game.d3);
    var coupe: sim.Sim = .{};
    defer {
        sim.allocator.free(coupe.game.dr1.track_materials);
        if (coupe.files) |*car_files| car_files.deinit();
        coupe.level.deinit();
    }
    try coupe.level.setTrack(try level());
    try expect(sim.sim_load_dr1_car_on_level(&coupe, coupe_path, materials_path, &mixed_poses[1]));

    var closest: f32 = std.math.inf(f32);
    for (0..240) |_| {
        world.step(&mixedInputs(), sim.dr1_dt);
        try expect(sim.sim_step(&hatch, &drive, sim.dr1_dt));
        try expect(sim.sim_step(&coupe, &drive, sim.dr1_dt));
        var expected_hatch: [sim.d3_snapshot_size]u8 = undefined;
        try expect(sim.sim_snapshot(&hatch, &expected_hatch, (&expected_hatch).len));
        try expect(std.mem.eql(u8, &expected_hatch, &stateBytes(&world, hatch_slot)));
        var expected_coupe: [sim.dr1_snapshot_size]u8 = undefined;
        try expect(sim.sim_snapshot(&coupe, &expected_coupe, (&expected_coupe).len));
        try expect(std.mem.eql(u8, &expected_coupe, &dr1Bytes(&world, coupe_slot)));
        try expect(world.hit_count == 0);
        var hatch_state: sim.State = undefined;
        var coupe_state: sim.State = undefined;
        try expect(exports.world_get_state(&world, hatch_slot, &hatch_state));
        try expect(exports.world_get_state(&world, coupe_slot, &coupe_state));
        closest = @min(closest, distance(hatch_state.position, coupe_state.position));
    }
    try expect(closest < 1); // they drove through each other
}

fn stepMixed(world: *World, _: usize) void {
    world.step(&mixedInputs(), sim.dr1_dt);
}

test "a restored world with a DR1 car runs the same bits" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try mixedCars(&world);
    try common.expectRestoredRunsSame(&world, stepMixed);
}

test "a DR1 car added before the level fits to it, sea level and materials, when the level comes" {
    var world = try World.init(max_slots);
    defer world.deinit();
    try expect(exports.world_add_dr1_car(&world, 0, coupe_path, materials_path, &mixed_poses[1]));
    const before = world.hash();
    for (0..10) |_| world.step(&mixedInputs(), sim.dr1_dt);
    try expect(world.hash() == before); // DR1 needs a mesh
    var next = try common.tarmacLevel();
    next.sea_level = 120;
    try world.setLevel(next);
    try expect(exports.world_add_dr1_car(&world, 1, coupe_path, materials_path, &mixed_poses[1]));
    var all: [max_slots]sim.Input = @splat(.{});
    all[0] = drive;
    all[1] = drive;
    for (0..120) |_| {
        world.step(&all, sim.dr1_dt);
        try expect(std.mem.eql(u8, &dr1Bytes(&world, 0), &dr1Bytes(&world, 1)));
    }
}

test "the C ABI refuses a D3 track, a D3 car and a DR1 car it cannot load, and taken slots" {
    try expect(!exports.world_load_track(null, "a", "b"));
    try expect(!exports.world_add_d3_car(null, 0, hatch_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(null, 0, coupe_path, materials_path, &poses[0]));

    const world = exports.world_create(max_slots) orelse return error.OutOfMemory;
    defer exports.world_destroy(world);
    try expect(!exports.world_load_track(world, null, "b"));
    try expect(!exports.world_load_track(world, "no/such/track.jpk", "no/such/materials.zon"));
    try expect(!exports.world_add_d3_car(world, max_slots, hatch_path, &poses[0]));
    try expect(!exports.world_add_d3_car(world, 0, null, &poses[0]));
    try expect(!exports.world_add_d3_car(world, 0, hatch_path, null));
    try expect(!exports.world_add_d3_car(world, 0, "no/such/car.zon", &poses[0]));
    try expect(world.slots[0] == .open);
    try expect(!exports.world_add_dr1_car(world, max_slots, coupe_path, materials_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, null, materials_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, coupe_path, null, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, coupe_path, materials_path, null));
    try expect(!exports.world_add_dr1_car(world, 0, "no/such/car.zon", materials_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, coupe_path, "no/such/materials.zon", &poses[0]));
    try expect(world.slots[0] == .open);
    try expect(exports.world_add_d3_car(world, 0, hatch_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(world, 0, coupe_path, materials_path, &poses[1])); // taken
    try expect(!exports.world_add_d3_car(world, 0, hatch_path, &poses[1])); // taken
    var bytes: [4]u8 = undefined;
    try expect(!exports.world_snapshot(world, &bytes, bytes.len)); // too small for one car
}

// the level's wall, or a slab of the wall's shape, face and material standing on the ground there, of a mass, kg
const Into = union(enum) { wall, box: f32 };

// the hatch on the ground, settled, then coasting at 12 m/s along -y into what stands at y = -30. 3 s
const Drive = struct { car: root.body.State, nearest: f32, box_moved: f32 }; // nearest: the car's least y, m

fn driveInto(into: Into) !Drive {
    var world = try World.init(max_slots);
    defer world.deinit();
    try world.level.setTrack(try switch (into) {
        .wall => level(),
        .box => common.tarmac(&common.ground_triangles),
    });
    try expect(exports.world_add_d3_car(&world, 0, hatch_path, &poses[0]));
    const slab_corners = [8][3]f32{ .{ -50, -0.5, -2.5 }, .{ 50, -0.5, -2.5 }, .{ -50, 0.5, -2.5 }, .{ 50, 0.5, -2.5 }, .{ -50, -0.5, 2.5 }, .{ 50, -0.5, 2.5 }, .{ -50, 0.5, 2.5 }, .{ 50, 0.5, 2.5 } };
    const slab_pieces = [1]exports.Piece{.{ .corners = &slab_corners, .corner_count = slab_corners.len }};
    const slab_at = common.boxAt(0, -30.5, 2.5 + 2 * root.contact.level_hull.margin);
    switch (into) {
        .wall => {},
        .box => |mass| {
            const inertia = @Vector(3, f32){ 1 + 25, 100 * 100 + 25, 100 * 100 + 1 } * @as(@Vector(3, f32), @splat(mass / 12));
            const slab: exports.FreeBody = .{ .mass = mass, .inertia = inertia, .margin = root.contact.level_hull.margin, .friction = root.contact.level_hull.friction, .softness = 1e9, .pieces = &slab_pieces, .piece_count = 1 };
            try expect(exports.world_add_body(&world, 1, &slab, &slab_at));
        },
    }
    const none: [max_slots]sim.Input = @splat(.{});
    for (0..25) |_| world.step(&none, dt);
    const car = &world.slots[0].d3;
    car.state.body.velocity = -car.state.body.axes[1] * @as(@Vector(3, f32), @splat(12));
    for (&car.state.wheels, car.car.wheels) |*wheel, fitted| wheel.spin = 12 / fitted.radius;
    var nearest = std.math.inf(f32);
    for (0..75) |_| {
        world.step(&none, dt);
        nearest = @min(nearest, car.state.body.position[1]);
    }
    const box_moved = switch (world.slots[1]) {
        .free => |free| @reduce(.Max, @abs(free.state.position - @as(@Vector(3, f32), slab_at.position))),
        else => 0,
    };
    return .{ .car = car.state.body, .nearest = nearest, .box_moved = box_moved };
}

// on its wheels the ground and tyres take part, so nothing keeps the momentum; a light slab is shoved along, and the
// heavier the slab the sooner the car stops, until it stops as at the wall
test "a car on its wheels into the same slab at rising masses stops sooner, to where the wall stops it" {
    const wall = try driveInto(.wall);
    var last_nearest = -std.math.inf(f32);
    for ([_]f32{ 10, 100, 1e3, 1e4, 1e5, 1e6, 1e8 }) |mass| {
        const into_slab = try driveInto(.{ .box = mass });
        try expect(into_slab.nearest >= last_nearest - 0.001);
        last_nearest = into_slab.nearest;
        if (mass <= 100) {
            try expect(-into_slab.car.velocity[1] > 10); // barely slowed
            try expect(into_slab.box_moved > 1); // shoved along
        }
        if (mass >= 1e5) {
            try expect(@abs(into_slab.nearest - wall.nearest) < 0.002);
            try expect(@reduce(.Max, @abs(into_slab.car.velocity - wall.car.velocity)) < 0.02);
            try expect(into_slab.box_moved < 0.01);
        }
    }
}

test "a D3 car and a level handed over as triangles never meet: the wheels need a track's materials" {
    var world = try World.init(max_slots);
    defer world.deinit();
    const surfaces = [_]exports.LevelSurface{.{ .friction = 0.5, .softness = std.math.inf(f32) }};
    const good = common.strips(0);
    try expect(exports.world_add_d3_car(&world, 0, hatch_path, &poses[0]));
    try expect(!exports.world_set_triangles(&world, &good, good.len, &surfaces, 1));
    try expect(world.level.track == null);
    try expect(exports.world_remove(&world, 0));
    try expect(exports.world_set_triangles(&world, &good, good.len, &surfaces, 1));
    try expect(!exports.world_add_d3_car(&world, 0, hatch_path, &poses[0]));
    try expect(!exports.world_add_dr1_car(&world, 0, coupe_path, materials_path, &mixed_poses[1]));
}
