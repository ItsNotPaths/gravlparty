// D3 and DR1 cars in a Sim's seats, sharing its world, on made-up hatches (sim/data/cars/hatch.zon) and a coupe
// (coupe.zon, DR1): a car runs its own Sim's bits until it meets another, a restored Sim runs the same bits.
const std = @import("std");
const root = @import("seats");
const data = @import("data");

const sim = root.sim;
const exports = root.exports;
const pack = root.pack;
const Track = root.track.Track;
const Triangle = root.track.Triangle;
const expect = std.testing.expect;
const dt = sim.d3_dt;
const steps = 150;

// two cars head on: seat 0 from the origin along -y, seat 3 from y = -14 back toward it, 0.6 m apart across
const poses = [2]sim.State{
    .{ .position = .{ 0, 0, 0.39 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
    .{ .position = .{ 0.6, -14, 0.39 }, .axes = .{ .{ -1, 0, 0 }, .{ 0, -1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
};
const taken = [2]usize{ 0, 3 };

const hatch_path = "data/cars/hatch.zon";
const coupe_path = "data/cars/coupe.zon";
const materials_path = "data/materials/generic.zon";
var files: std.heap.ArenaAllocator = .init(std.heap.page_allocator); // parsed test data, kept until exit

const ground_triangles = [2]Triangle{
    .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, 0),
    .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, 0),
};

const wall_triangles = [2]Triangle{
    .fromCorners(.{ .{ -50, -30, 0 }, .{ -50, -30, 5 }, .{ 50, -30, 0 } }, 0),
    .fromCorners(.{ .{ 50, -30, 0 }, .{ -50, -30, 5 }, .{ 50, -30, 5 } }, 0),
};

// flat tarmac, a wall across the way ahead, 30 m along -y, facing +y
fn level() !Track {
    return tarmac(&(ground_triangles ++ wall_triangles));
}

fn tarmac(triangles: []const Triangle) !Track {
    const materials = try root.zon.parse([]root.material.Material, std.testing.allocator, files.allocator(), data.materials);
    return Track.init(sim.allocator, triangles, materials[root.material.find(materials, "TSD*".*).?..][0..1]);
}

fn input(step: usize, car: usize) sim.Input {
    return .{ .throttle = 1, .gear = 1 + @as(i32, @intCast(step / 60)), .steer = if (car == 0) 0.1 * @sin(@as(f32, @floatFromInt(step)) / 9) else 0 };
}

fn inputs(step: usize) [sim.most_seats]sim.Input {
    var all: [sim.most_seats]sim.Input = @splat(.{});
    for (taken, 0..) |seat, car| all[seat] = input(step, car);
    return all;
}

fn stepSeats(target: *sim.Sim, all: [sim.most_seats]sim.Input, step_dt: f32) !void {
    try expect(sim.sim_step(target, &all, all.len, step_dt));
}

// seat 0's input, the other seats empty
fn stepAlone(target: *sim.Sim, seat_input: sim.Input, step_dt: f32) !void {
    var all: [sim.most_seats]sim.Input = @splat(.{});
    all[0] = seat_input;
    try stepSeats(target, all, step_dt);
}

// hatches in the seats taken, head on, on the tarmac with its wall
fn twoCars() !sim.Sim {
    var both: sim.Sim = try .init();
    try both.setTrack(try level());
    for (taken, poses) |seat, pose| try expect(sim.sim_load_d3_car(&both, @intCast(seat), hatch_path, materials_path, &pose));
    return both;
}

// one Sim per car of twoCars, its car in seat 0
fn twoAlone() ![2]sim.Sim {
    var alone: [2]sim.Sim = .{ try .init(), try .init() };
    for (&alone, poses) |*one, pose| {
        try one.setTrack(try level());
        try expect(sim.sim_load_d3_car(one, 0, hatch_path, materials_path, &pose));
    }
    return alone;
}

fn d3Bytes(target: *const sim.Sim, seat: usize) [sim.d3_snapshot_size]u8 {
    var bytes: [sim.d3_snapshot_size]u8 = undefined;
    var cursor: [*]u8 = &bytes;
    pack.move(&target.seats[seat].?.game.d3, &cursor, .save);
    return bytes;
}

fn dr1Bytes(target: *const sim.Sim, seat: usize) [sim.dr1_snapshot_size]u8 {
    var bytes: [sim.dr1_snapshot_size]u8 = undefined;
    var cursor: [*]u8 = &bytes;
    pack.move(&target.seats[seat].?.game.dr1.state, &cursor, .save);
    return bytes;
}

// a car's step among the seats is its own Sim's until it meets another; then the world solves the pair
test "a D3 car runs the same bits as alone in its own Sim until the cars crash, and the crash is reported" {
    var both = try twoCars();
    defer both.deinit();
    var alone = try twoAlone();
    defer for (&alone) |*one| one.deinit();
    var crashed = false;
    for (0..steps) |step| {
        try stepSeats(&both, inputs(step), dt);
        crashed = crashed or both.world.hit_count > 0;
        if (crashed) continue;
        for (&alone, taken, 0..) |*one, seat, car| {
            try stepAlone(one, input(step, car), dt);
            try expect(std.mem.eql(u8, &d3Bytes(one, 0), &d3Bytes(&both, seat)));
        }
    }
    try expect(crashed);
    try expect(both.world.hits[0].first == taken[0] and both.world.hits[0].second == taken[1]);
}

test "with car on car off, crashing D3 cars pass through each other: each runs its own Sim's bits throughout" {
    var both = try twoCars();
    defer both.deinit();
    try expect(exports.world_set_kinds_meet(&both.world, @backingInt(root.contact.Kind.car), @backingInt(root.contact.Kind.car), false));
    var alone = try twoAlone();
    defer for (&alone) |*one| one.deinit();
    var passed = false;
    for (0..steps) |step| {
        try stepSeats(&both, inputs(step), dt);
        try expect(both.world.hit_count == 0);
        for (&alone, taken, 0..) |*one, seat, car| {
            try stepAlone(one, input(step, car), dt);
            try expect(std.mem.eql(u8, &d3Bytes(one, 0), &d3Bytes(&both, seat)));
        }
        passed = passed or both.seats[taken[0]].?.game.d3.body.position[1] < both.seats[taken[1]].?.game.d3.body.position[1];
    }
    try expect(passed);
}

// a snapshot after 30 steps, the hashes of a run from there, then the same hashes again from the snapshot
fn expectRestoredRunsSame(target: *sim.Sim, all: *const fn (usize) [sim.most_seats]sim.Input, step_dt: f32) !void {
    for (0..30) |step| try stepSeats(target, all(step), step_dt);
    var size: u32 = undefined;
    try expect(sim.sim_snapshot_size(target, &size));
    var saved: [1 << 16]u8 = undefined;
    try expect(size <= saved.len and sim.sim_snapshot(target, &saved, size));
    var first: [steps]u64 = undefined;
    for (&first, 30..) |*hash, step| {
        try stepSeats(target, all(step), step_dt);
        try expect(sim.sim_hash(target, hash));
    }
    try expect(sim.sim_restore(target, &saved, size));
    for (first, 30..) |hash, step| {
        try stepSeats(target, all(step), step_dt);
        var again: u64 = undefined;
        try expect(sim.sim_hash(target, &again));
        try expect(again == hash);
    }
}

test "a restored Sim with D3 cars runs the same bits, through a crash" {
    var both = try twoCars();
    defer both.deinit();
    try expectRestoredRunsSame(&both, inputs, dt);
}

test "a restore needs the same seats taken by the same games, and changes nothing when refused" {
    var both = try twoCars();
    defer both.deinit();
    var size: u32 = undefined;
    try expect(sim.sim_snapshot_size(&both, &size));
    var saved: [1 << 16]u8 = undefined;
    try expect(sim.sim_snapshot(&both, &saved, size));
    try stepSeats(&both, inputs(0), dt);
    var moved: u64 = undefined;
    try expect(sim.sim_hash(&both, &moved));

    try expect(!sim.sim_restore(&both, &saved, size - 1)); // cut short
    try expect(!sim.sim_restore(&both, &saved, size + 1));
    var other = saved;
    other[0] = 2; // seat 0 a DR1 car in the snapshot
    try expect(!sim.sim_restore(&both, &other, size));
    other[0] = 7; // no such game
    try expect(!sim.sim_restore(&both, &other, size));
    var hash: u64 = undefined;
    try expect(sim.sim_hash(&both, &hash) and hash == moved);

    try expect(sim.sim_remove_car(&both, 3)); // a leave after the snapshot
    try expect(!sim.sim_restore(&both, &saved, size));
}

// a hatch in seat 1 from y = 0 along -y, a DR1 coupe in seat 5 from y = -12 back toward it, on the same line
const mixed_poses = [2]sim.State{
    .{ .position = .{ 0, 0, 0.39 }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
    .{ .position = .{ 0, -12, 0.45 }, .axes = .{ .{ -1, 0, 0 }, .{ 0, -1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) },
};
const hatch_seat = 1;
const coupe_seat = 5;
const drive: sim.Input = .{ .throttle = 1, .gear = 1 };

fn mixedInputs(_: usize) [sim.most_seats]sim.Input {
    var all: [sim.most_seats]sim.Input = @splat(.{});
    all[hatch_seat] = drive;
    all[coupe_seat] = drive;
    return all;
}

fn mixedCars() !sim.Sim {
    var both: sim.Sim = try .init();
    try both.setTrack(try level());
    try expect(sim.sim_load_d3_car(&both, hatch_seat, hatch_path, materials_path, &mixed_poses[0]));
    try expect(sim.sim_load_dr1_car_on_level(&both, coupe_seat, coupe_path, materials_path, &mixed_poses[1]));
    return both;
}

fn distance(first: [3]f32, second: [3]f32) f32 {
    const offset: @Vector(3, f32) = @as(@Vector(3, f32), first) - @as(@Vector(3, f32), second);
    return @sqrt(@reduce(.Add, offset * offset));
}

test "a DR1 car in a seat runs the same bits as alone, and stays out of the car pairs" {
    var both = try mixedCars();
    defer both.deinit();
    var hatch: sim.Sim = try .init();
    defer hatch.deinit();
    try hatch.setTrack(try level());
    try expect(sim.sim_load_d3_car(&hatch, 0, hatch_path, materials_path, &mixed_poses[0]));
    var coupe: sim.Sim = try .init();
    defer coupe.deinit();
    try coupe.setTrack(try level());
    try expect(sim.sim_load_dr1_car_on_level(&coupe, 0, coupe_path, materials_path, &mixed_poses[1]));

    var closest: f32 = std.math.inf(f32);
    for (0..240) |_| {
        try stepSeats(&both, mixedInputs(0), sim.dr1_dt);
        try stepAlone(&hatch, drive, sim.dr1_dt);
        try stepAlone(&coupe, drive, sim.dr1_dt);
        try expect(std.mem.eql(u8, &d3Bytes(&hatch, 0), &d3Bytes(&both, hatch_seat)));
        try expect(std.mem.eql(u8, &dr1Bytes(&coupe, 0), &dr1Bytes(&both, coupe_seat)));
        try expect(both.world.hit_count == 0);
        var hatch_state: sim.State = undefined;
        var coupe_state: sim.State = undefined;
        try expect(sim.sim_get_state(&both, hatch_seat, &hatch_state));
        try expect(sim.sim_get_state(&both, coupe_seat, &coupe_state));
        closest = @min(closest, distance(hatch_state.position, coupe_state.position));
    }
    try expect(closest < 1); // they drove through each other
}

test "a restored Sim with a DR1 car runs the same bits" {
    var both = try mixedCars();
    defer both.deinit();
    try expectRestoredRunsSame(&both, mixedInputs, sim.dr1_dt);
}

test "a DR1 car loaded before the level fits to it, sea level and materials, when the level comes" {
    var both: sim.Sim = try .init();
    defer both.deinit();
    try expect(sim.sim_load_dr1_car(&both, 0, coupe_path, materials_path, &mixed_poses[1], 0));
    var before: u64 = undefined;
    try expect(sim.sim_hash(&both, &before));
    try expect(!sim.sim_step(&both, &mixedInputs(0), sim.most_seats, sim.dr1_dt)); // DR1 needs a mesh
    var after: u64 = undefined;
    try expect(sim.sim_hash(&both, &after) and after == before);
    try both.setTrack(try level());
    both.level.sea_level = 120;
    try both.fitLevel();
    try expect(sim.sim_load_dr1_car_on_level(&both, 1, coupe_path, materials_path, &mixed_poses[1]));
    var all: [sim.most_seats]sim.Input = @splat(.{});
    all[0] = drive;
    all[1] = drive;
    for (0..120) |_| {
        try stepSeats(&both, all, sim.dr1_dt);
        try expect(std.mem.eql(u8, &dr1Bytes(&both, 0), &dr1Bytes(&both, 1)));
    }
}

// the level's wall, or a slab of the wall's shape, face and material standing on the ground there, of a mass, kg
const Into = union(enum) { wall, box: f32 };

// the hatch on the ground, settled, then coasting at 12 m/s along -y into what stands at y = -30. 3 s
const Drive = struct { car: root.body.State, nearest: f32, box_moved: f32 }; // nearest: the car's least y, m

fn driveInto(into: Into) !Drive {
    var alone: sim.Sim = try .init();
    defer alone.deinit();
    try alone.setTrack(try switch (into) {
        .wall => level(),
        .box => tarmac(&ground_triangles),
    });
    try expect(sim.sim_load_d3_car(&alone, 0, hatch_path, materials_path, &poses[0]));
    const slab_corners = [8][3]f32{ .{ -50, -0.5, -2.5 }, .{ 50, -0.5, -2.5 }, .{ -50, 0.5, -2.5 }, .{ 50, 0.5, -2.5 }, .{ -50, -0.5, 2.5 }, .{ 50, -0.5, 2.5 }, .{ -50, 0.5, 2.5 }, .{ 50, 0.5, 2.5 } };
    const slab_pieces = [1]exports.Piece{.{ .corners = &slab_corners, .corner_count = slab_corners.len }};
    const slab_at: sim.State = .{ .position = .{ 0, -30.5, 2.5 + 2 * root.contact.level_hull.margin }, .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } }, .velocity = @splat(0), .angular_velocity = @splat(0) };
    switch (into) {
        .wall => {},
        .box => |mass| {
            const inertia = @Vector(3, f32){ 1 + 25, 100 * 100 + 25, 100 * 100 + 1 } * @as(@Vector(3, f32), @splat(mass / 12));
            const slab: exports.FreeBody = .{ .mass = mass, .inertia = inertia, .margin = root.contact.level_hull.margin, .friction = root.contact.level_hull.friction, .softness = 1e9, .pieces = &slab_pieces, .piece_count = 1 };
            try expect(exports.world_add_body(&alone.world, 1, &slab, &slab_at)); // seat 1 is empty
        },
    }
    for (0..25) |_| try stepAlone(&alone, .{}, dt);
    const seat = &alone.seats[0].?;
    const car = &seat.game.d3;
    car.body.velocity = -car.body.axes[1] * @as(@Vector(3, f32), @splat(12));
    for (&car.wheels, seat.car.wheels) |*wheel, fitted| wheel.spin = 12 / fitted.radius;
    var nearest = std.math.inf(f32);
    for (0..75) |_| {
        try stepAlone(&alone, .{}, dt);
        nearest = @min(nearest, car.body.position[1]);
    }
    const box_moved = switch (alone.world.slots[1]) {
        .free => |free| @reduce(.Max, @abs(free.state.position - @as(@Vector(3, f32), slab_at.position))),
        else => 0,
    };
    return .{ .car = car.body, .nearest = nearest, .box_moved = box_moved };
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
