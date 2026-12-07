const std = @import("std");
const body_model = @import("shared/body.zig");
const ground = @import("shared/ground.zig");
const vec = @import("shared/vec.zig");
const Mesh = @import("shared/mesh.zig").Mesh;
const zon = @import("zon.zig");
const material_model = @import("material.zig");
pub const Level = @import("world/level.zig").Level;
const World = @import("world/world.zig").World;
const pack = @import("shared/pack.zig");
const Material = material_model.Material;
const force = @import("d3/force.zig");
pub const Car = @import("car.zig").Car;
const dr1_car = @import("dr1/car.zig");
const dr1_body = @import("dr1/body.zig");
const dr1_ground = @import("dr1/ground.zig");
const dr1_input = @import("dr1/input.zig");
const dr1_world = @import("dr1/world.zig");
const spec = @import("dr1/spec.zig");
const fh_car = @import("fh/car.zig");
const fh_spec = @import("fh/spec.zig");
const fh_gearbox = @import("fh/gearbox.zig");

comptime {
    _ = @import("view.zig"); // render and HUD exports, plain mesh tracks
    _ = @import("d3/exports.zig"); // the D3 model function by function, for the diff tools
    _ = @import("dr1/exports.zig"); // the same for DR1
    _ = @import("fh/exports.zig"); // single FH functions, for the recompiled-game checks
    _ = @import("fork/exports.zig"); // parts with no game behind them (car against car)
    _ = @import("world/exports.zig"); // the world of a match: a level and its bodies in slots
}

// sim_create's car: made up, no game's data (sim/data/cars/hatch.zon)
pub const default_car: Car = @import("generic_car");
const splat = vec.splat;

pub const Input = extern struct { steer: f32 = 0, throttle: f32 = 0, brake: f32 = 0, gear: i32 = 0, clutch: f32 = 0, handbrake: bool = false }; // gear 1..5, 10 reverse, else neutral

pub const State = extern struct {
    position: [3]f32,
    axes: [3][3]f32, // body axes in world: left, back, up (z up, right handed)
    velocity: [3]f32,
    angular_velocity: [3]f32, // world frame
};

const start: body_model.State = .{ // wheels just touching flat ground
    .position = .{ 0, 0, 0.39 },
    .axes = .{ .{ 1, 0, 0 }, .{ 0, 1, 0 }, .{ 0, 0, 1 } },
    .velocity = splat(0),
    .angular_velocity = splat(0),
};

pub const d3_dt: f32 = 0.04; // s, one D3 vehicle step; force.step runs its substeps
pub const dr1_dt: f32 = 1.0 / 60.0;

pub const most_seats = 8; // seat n is the world's slot n

// One car in a Sim: what it is, its game's state, and the materials it borrows from on another level
pub const Seat = struct {
    car: Car,
    game: Game,
    materials: []const Material = &.{}, // the car's own; sim_create's car has none
    files: ?std.heap.ArenaAllocator = null, // holds car and materials; null: sim_create's static car

    fn deinit(seat: *Seat) void {
        switch (seat.game) {
            .dr1 => |*dr1| allocator.free(dr1.track_materials),
            .d3, .fh => {},
        }
        if (seat.files) |*files| files.deinit();
    }
};

// The level, the world its cars meet, and up to most_seats cars, as RBR's Sim. A D3 car with a hull is a hosted car
// in its seat's slot: its vehicle step, the world's one solve, its body back. A DR1 car takes no slot (it was never
// in the car pairs); an FH car is seat 0's alone and keeps its own hull path
pub const Sim = struct {
    level: Level = .{},
    world: World,
    seats: [most_seats]?Seat = @splat(null),

    pub fn init() !Sim {
        var world: World = try .init(most_seats);
        world.car_slots = most_seats;
        return .{ .world = world };
    }

    pub fn deinit(sim: *Sim) void {
        for (0..most_seats) |index| sim.leave(index);
        sim.world.deinit();
        sim.level.deinit();
    }

    // the made-up car (sim/data/cars/hatch.zon) at rest at start in seat 0, on flat ground
    pub fn withMadeUpCar() !Sim {
        var sim: Sim = try .init();
        var state: force.State = .{ .body = start, .engine = .{ .rate = default_car.engine.idle, .mean = default_car.engine.idle } };
        force.rest(default_car, &state);
        sim.sit(0, .{ .car = default_car, .game = .{ .d3 = state } });
        return sim;
    }

    // the taken seat; null: past most_seats or empty
    pub fn taken(sim: *Sim, index: u32) ?*Seat {
        if (index >= most_seats) return null;
        return if (sim.seats[index]) |*seat| seat else null;
    }

    pub fn seen(sim: *const Sim, index: u32) ?*const Seat {
        if (index >= most_seats) return null;
        return if (sim.seats[index]) |*seat| seat else null;
    }

    // seat index empty; its car and its world slot go
    pub fn leave(sim: *Sim, index: usize) void {
        const seat = &(sim.seats[index] orelse return);
        if (sim.world.slots[index] != .open) sim.world.remove(index);
        seat.deinit();
        sim.seats[index] = null;
    }

    // seat index takes seat, the car before it leaving; a D3 car with a hull joins the world
    pub fn sit(sim: *Sim, index: usize, seat: Seat) void {
        sim.leave(index);
        sim.seats[index] = seat;
        const d3 = switch (seat.game) {
            .d3 => |d3| d3,
            .dr1, .fh => return,
        };
        const hull = seat.car.hull orelse return;
        sim.world.addHosted(index, .{ .body = .{ .mass = seat.car.mass, .inertia = seat.car.inertia, .hull = hull }, .state = d3.body, .files = .init(allocator) });
    }

    // a D3 car's body into its world slot, after anything but the step moved it
    pub fn toWorld(sim: *Sim, index: usize) void {
        const seat = &(sim.seats[index] orelse return);
        switch (sim.world.slots[index]) {
            .hosted => |*hosted| hosted.state = seat.game.d3.body,
            .open, .free, .prop => {},
        }
    }

    // the level's track; the world takes its triangles, each material meeting a hull as the D3 track does; the cars fit
    pub fn setTrack(sim: *Sim, mesh: Mesh) !void {
        try sim.level.setTrack(mesh);
        try sim.fitNewLevel();
    }

    // after the level changed: the world takes the track's triangles, then the cars fit
    pub fn fitNewLevel(sim: *Sim) !void {
        if (sim.level.track) |track| try sim.world.setTriangles(track.triangles, sim.level.surfaces);
        try sim.fitLevel();
    }

    // a new level or car: the stand-ins take the cars' real materials, the track's materials are seat 0's car's views
    // (material.borrow), each DR1 car takes its own views and the level's sea level
    // (hole seat-material-views :tags (world) :sev missing-system) the D3 and FH cars past seat 0 read the track's materials as fitted to seat 0's car; each needs its own views, as a DR1 car has
    pub fn fitLevel(sim: *Sim) !void {
        for (&sim.seats) |*held| if (held.*) |*seat| switch (seat.game) {
            .dr1 => |*dr1| setSeaLevel(&dr1.state, spec.seaLevelRaw(sim.level.sea_level)),
            .d3, .fh => {},
        };
        const track = if (sim.level.track) |*track| track else return;
        for (sim.seats) |held| if (held) |seat| sim.level.fill(seat.materials);
        if (sim.seats[0]) |first| fitMaterials(first.game, first.materials, sim.level.materials, track.materials);
        const views = try allocator.alloc(Material, sim.level.materials.len);
        defer allocator.free(views);
        for (&sim.seats) |*held| if (held.*) |*seat| switch (seat.game) {
            .dr1 => |*dr1| {
                fitMaterials(.dr1, seat.materials, sim.level.materials, views);
                const by_track = try dr1Ground(views);
                allocator.free(dr1.track_materials);
                dr1.track_materials = by_track;
            },
            .d3, .fh => {},
        };
    }
};

pub const GameKind = std.meta.Tag(Game);

// the level's materials as a car of game reads them, by material index: one of the car's own list (own) stays as it
// is, unless its bumps are in another model; others borrow what they lack from own (material.borrow)
pub fn fitMaterials(game: GameKind, own: []const Material, level_materials: []const Material, views: []Material) void {
    var borrowed: std.EnumSet(material_model.Field) = .empty;
    var counts: std.EnumArray(material_model.How, u32) = .initFill(0);
    for (views, level_materials) |*view, material| view.* = fitMaterial(game, own, material, &borrowed, &counts);
    if (borrowed.count() > 0) logBorrowed(@tagName(game), level_materials[0].origin(), borrowed, counts);
}

fn fitMaterial(game: GameKind, own: []const Material, material: Material, borrowed: *std.EnumSet(material_model.Field), counts: *std.EnumArray(material_model.How, u32)) Material {
    const model = bumpsModel(game);
    const fits = if (model) |bumps_tag| std.meta.activeTag(material.bumps) == bumps_tag else true;
    if (fits and own.len > 0 and std.mem.eql(u8, material.origin(), own[0].origin())) return material;
    const index, const how = material_model.match(material, own) orelse return withBumpsOf(material, model);
    if (how == .default) log.warn("{s}: no {s} match, {s}", .{ std.mem.sliceTo(&material.name, 0), @tagName(game), std.mem.sliceTo(&own[index].name, 0) });
    counts.getPtr(how).* += 1;
    const out, const taken = material_model.borrow(material, own[index]);
    borrowed.setUnion(taken);
    return withBumpsOf(out, model);
}

// a DR1 car's ground materials from its fitted views, by the track's material index; allocator owns them
pub fn dr1Ground(views: []const Material) ![]dr1_ground.Material {
    const by_track = try allocator.alloc(dr1_ground.Material, views.len);
    for (by_track, views) |*ground_material, material| ground_material.* = spec.groundMaterial(material);
    return by_track;
}

// the bumps model a step reads; null: none
fn bumpsModel(game: GameKind) ?material_model.Model {
    return switch (game) {
        .d3 => .by_time,
        .dr1 => .by_distance,
        .fh => null,
    };
}

// bumps in another model than the step reads: none
fn withBumpsOf(material: Material, model: ?material_model.Model) Material {
    const bumps_model = model orelse return material;
    if (std.meta.activeTag(material.bumps) == bumps_model) return material;
    var out = material;
    out.bumps = material_model.smooth(bumps_model);
    return out;
}

const log = std.log.scoped(.material);

fn logBorrowed(car: []const u8, level: []const u8, borrowed: std.EnumSet(material_model.Field), counts: std.EnumArray(material_model.How, u32)) void {
    var names: [256]u8 = undefined;
    var writer: std.Io.Writer = .fixed(&names);
    var fields = borrowed.iterator();
    while (fields.next()) |field| writer.print(" {s}", .{@tagName(field)}) catch {};
    log.info("{s} car on a {s} level borrows{s}; matches: {} exact, {} family, {} table, {} DEFA", .{
        car, level, writer.buffered(), counts.get(.exact), counts.get(.family), counts.get(.table), counts.get(.default),
    });
}

fn setSeaLevel(state: *dr1_car.State, raw: u64) void {
    state.sea_level_raw = raw;
    state.aerodynamics.sea_level_raw = raw;
}

pub const Game = union(enum) { d3: force.State, dr1: Dr1, fh: Fh }; // the tag is the origin of the car's materials

pub const Fh = struct { parameters: fh_car.Params, state: fh_car.State };

pub const Dr1 = struct {
    state: dr1_car.State,
    track_materials: []dr1_ground.Material = &.{}, // by the track's material index

    pub fn ground(dr1: *const Dr1, car: Car, track: *const Mesh) dr1_ground.Ground {
        return spec.groundOf(car, dr1.state, track, dr1.track_materials.ptr);
    }

    // the car, then the physics world (its integration, the hull if the car has one)
    pub fn step(dr1: *Dr1, car: Car, track: *const Mesh, input: Input, dt: f32) void {
        dr1_input.apply(&dr1.state, input);
        const pose = dr1.state.body.rows;
        dr1_car.frame(&dr1.state, dt, dr1.ground(car, track));
        dr1_world.step(car, &dr1.state, pose, track, dt);
    }
};

// the vehicle step alone: it moves the car; its contacts come after
pub fn stepD3Vehicle(car: Car, state: *force.State, level: *Level, input: Input, dt: f32) void {
    force.step(car, state, input, level.surface(), dt);
    force.drawWheels(car, state);
}

pub const allocator = std.heap.page_allocator;

pub fn fromAbi(abi_state: State) body_model.State {
    return .{ .position = abi_state.position, .axes = .{ abi_state.axes[0], abi_state.axes[1], abi_state.axes[2] }, .velocity = abi_state.velocity, .angular_velocity = abi_state.angular_velocity };
}

pub fn toAbi(state: body_model.State) State {
    return .{ .position = state.position, .axes = .{ state.axes[0], state.axes[1], state.axes[2] }, .velocity = state.velocity, .angular_velocity = state.angular_velocity };
}

// The C ABI. Every export checks its pointers and values; false: nothing written or changed

pub const max_dt: f32 = 1; // s

// past it the steps' integer counts overflow
pub fn validDt(dt: f32) bool {
    return dt > 0 and dt <= max_dt;
}

pub fn validInput(input: Input) bool {
    for ([_]f32{ input.steer, input.throttle, input.brake, input.clutch }) |value| if (!std.math.isFinite(value)) return false;
    return true;
}

pub fn validState(state: State) bool {
    for (state.position ++ state.axes[0] ++ state.axes[1] ++ state.axes[2] ++ state.velocity ++ state.angular_velocity) |value| if (!std.math.isFinite(value)) return false;
    return true;
}

// m; seaLevelRaw takes it as whole mm in an i64
pub fn validSeaLevel(metres: f64) bool {
    return std.math.isFinite(metres) and @abs(metres) <= 100_000;
}

// the made-up friction-circle car (sim/data/cars/hatch.zon) in seat 0 on flat ground, without surfaces to borrow from
pub export fn sim_create() ?*Sim {
    const sim = allocator.create(Sim) catch return null;
    sim.* = Sim.withMadeUpCar() catch {
        allocator.destroy(sim);
        return null;
    };
    return sim;
}

pub export fn sim_destroy(sim: ?*Sim) void {
    const target = sim orelse return;
    target.deinit();
    allocator.destroy(target);
}

// a D3 level: its track.jpk and its materials (import/d3.py: <out>/d3/materials.zon); no sea level (0)
pub export fn sim_load_track(sim: ?*Sim, jpk_path: ?[*:0]const u8, materials_path: ?[*:0]const u8) bool {
    const target = sim orelse return false;
    target.level.load(jpk_path orelse return false, materials_path orelse return false, .d3) catch return false;
    target.fitNewLevel() catch return false;
    return true;
}

// a DR1 track.jpk and a surface_materials.xml for its material codes: stand-ins until a DR1 car brings its materials;
// sea level 0 until sim_load_dr1_car gives one
pub export fn sim_load_dr1_track(sim: ?*Sim, jpk_path: ?[*:0]const u8, materials_path: ?[*:0]const u8) bool {
    const target = sim orelse return false;
    target.level.load(jpk_path orelse return false, materials_path orelse return false, .dr1) catch return false;
    target.fitNewLevel() catch return false;
    return true;
}

// a DR1 level: the track, its real materials (materials.zon, spec.save) and its sea level in m (Engine::s_seaLevel)
pub export fn sim_load_dr1_level(sim: ?*Sim, jpk_path: ?[*:0]const u8, codes_path: ?[*:0]const u8, materials_path: ?[*:0]const u8, sea_level: f64) bool {
    const target = sim orelse return false;
    if (!validSeaLevel(sea_level)) return false;
    var files: std.heap.ArenaAllocator = .init(allocator);
    defer files.deinit();
    const all = zon.load([]Material, allocator, files.allocator(), std.mem.span(materials_path orelse return false)) catch return false;
    target.level.load(jpk_path orelse return false, codes_path orelse return false, .dr1) catch return false;
    target.level.fill(all);
    target.level.sea_level = sea_level;
    target.fitNewLevel() catch return false;
    return true;
}

const CarFiles = struct { sim: *Sim, seat: usize, car_path: [*:0]const u8, materials_path: [*:0]const u8, pose: State };

// null: a null pointer, a seat past most_seats, or a pose that is not finite
fn carFiles(sim: ?*Sim, seat: u32, car_path: ?[*:0]const u8, materials_path: ?[*:0]const u8, pose: ?*const State) ?CarFiles {
    const at = (pose orelse return null).*;
    if (!validState(at) or seat >= most_seats) return null;
    return .{ .sim = sim orelse return null, .seat = seat, .car_path = car_path orelse return null, .materials_path = materials_path orelse return null, .pose = at };
}

// The calls that name a car take its seat, 0 up to most_seats; a car loaded into a taken seat takes the place of the
// one there

// a car for the friction-circle step (sim/data/cars/hatch.zon, import/d3.py) at rest at the pose, with its surfaces
// to borrow from on another level
pub export fn sim_load_d3_car(sim: ?*Sim, seat: u32, car_path: ?[*:0]const u8, materials_path: ?[*:0]const u8, pose: ?*const State) bool {
    const files = carFiles(sim, seat, car_path, materials_path, pose) orelse return false;
    loadD3(files) catch return false;
    files.sim.fitLevel() catch return false;
    return true;
}

fn loadD3(load: CarFiles) !void {
    var files: std.heap.ArenaAllocator = .init(allocator);
    errdefer files.deinit();
    const car = try zon.load(Car, allocator, files.allocator(), std.mem.span(load.car_path));
    const materials = try zon.load([]Material, allocator, files.allocator(), std.mem.span(load.materials_path));
    var state: force.State = .{ .body = fromAbi(load.pose), .engine = .{ .rate = car.engine.idle, .mean = car.engine.idle } };
    force.rest(car, &state);
    load.sim.sit(load.seat, .{ .car = car, .game = .{ .d3 = state }, .materials = materials, .files = files });
}

// a DR1 car from its files (spec.save), at rest at the pose, undamaged, on any level or none.
// sea_level: m, set as the level's (sim_load_dr1_car_on_level takes the level's)
pub export fn sim_load_dr1_car(sim: ?*Sim, seat: u32, car_path: ?[*:0]const u8, materials_path: ?[*:0]const u8, pose: ?*const State, sea_level: f64) bool {
    const files = carFiles(sim, seat, car_path, materials_path, pose) orelse return false;
    if (!validSeaLevel(sea_level)) return false;
    loadDr1(files, sea_level) catch return false;
    files.sim.level.sea_level = sea_level;
    files.sim.fitLevel() catch return false;
    return true;
}

pub export fn sim_load_dr1_car_on_level(sim: ?*Sim, seat: u32, car_path: ?[*:0]const u8, materials_path: ?[*:0]const u8, pose: ?*const State) bool {
    const files = carFiles(sim, seat, car_path, materials_path, pose) orelse return false;
    loadDr1(files, files.sim.level.sea_level) catch return false;
    files.sim.fitLevel() catch return false;
    return true;
}

fn loadDr1(load: CarFiles, sea_level: f64) !void {
    var files: std.heap.ArenaAllocator = .init(allocator);
    errdefer files.deinit();
    const car = try zon.load(Car, allocator, files.allocator(), std.mem.span(load.car_path));
    const materials = try zon.load([]Material, allocator, files.allocator(), std.mem.span(load.materials_path));
    const state = spec.init(car, rowsOf(load.pose), spec.seaLevelRaw(sea_level), spec.undamaged);
    load.sim.sit(load.seat, .{ .car = car, .game = .{ .dr1 = .{ .state = state } }, .materials = materials, .files = files });
}

// a car for the curve-table tyre step from its file (sim/data/cars, import/fh1.py) at rest at the pose, with the
// surfaces it borrows from on another level, in seat 0: FH is frozen on its own hull path, outside the world. Its
// gearbox starts in the manual mode (sim_fh_gearbox)
pub export fn sim_load_fh_car(sim: ?*Sim, car_path: ?[*:0]const u8, materials_path: ?[*:0]const u8, pose: ?*const State) bool {
    const files = carFiles(sim, 0, car_path, materials_path, pose) orelse return false;
    loadFh(files) catch return false;
    files.sim.fitLevel() catch return false;
    return true;
}

fn loadFh(load: CarFiles) !void {
    var files: std.heap.ArenaAllocator = .init(allocator);
    errdefer files.deinit();
    const car = try zon.load(Car, allocator, files.allocator(), std.mem.span(load.car_path));
    const params = try fh_spec.parameters(car);
    const materials = try zon.load([]Material, allocator, files.allocator(), std.mem.span(load.materials_path));
    load.sim.sit(load.seat, .{ .car = car, .game = .{ .fh = .{ .parameters = params, .state = fh_car.rest(params, fromAbi(load.pose)) } }, .materials = materials, .files = files });
}

// false: an empty seat
pub export fn sim_remove_car(sim: ?*Sim, seat: u32) bool {
    const target = sim orelse return false;
    _ = target.taken(seat) orelse return false;
    target.leave(seat);
    return true;
}

// the step the seat's car expects: 1/60 s for DR1 and FH
pub export fn sim_dt(sim: ?*const Sim, seat: u32, out: ?*f32) bool {
    const target = (sim orelse return false).seen(seat) orelse return false;
    const result = out orelse return false;
    result.* = switch (target.game) {
        .d3 => d3_dt,
        .dr1, .fh => dr1_dt,
    };
    return true;
}

// the DR1 car's state, for the tools; false for other cars
pub export fn sim_dr1_state(sim: ?*Sim, seat: u32, out: ?**dr1_car.State) bool {
    const target = (sim orelse return false).taken(seat) orelse return false;
    const result = out orelse return false;
    switch (target.game) {
        .dr1 => |*dr1| result.* = &dr1.state,
        .d3, .fh => return false,
    }
    return true;
}

// the track height under x, y (a ray from 1 km above); false: no track there
pub export fn sim_track_height(sim: ?*const Sim, x: f32, y: f32, out: ?*f32) bool {
    const target = sim orelse return false;
    const result = out orelse return false;
    const track = if (target.level.track) |*track| track else return false;
    const hit = track.raycast(.{ x, y, 1000 }, .{ x, y, -1000 }) orelse return false;
    result.* = 1000 - 2000 * hit.fraction;
    return true;
}

// body rows: left, back, up, position
pub fn rowsOf(abi_state: State) [4][4]f32 {
    const axes = abi_state.axes;
    return .{ .{ axes[0][0], axes[0][1], axes[0][2], 0 }, .{ axes[1][0], axes[1][1], axes[1][2], 0 }, .{ axes[2][0], axes[2][1], axes[2][2], 0 }, .{ abi_state.position[0], abi_state.position[1], abi_state.position[2], 1 } };
}

pub fn toAbiDr1(body: dr1_body.RigidBody) State {
    return .{ .position = xyz(body.rows[3]), .axes = .{ xyz(body.rows[0]), xyz(body.rows[1]), xyz(body.rows[2]) }, .velocity = xyz(body.velocity), .angular_velocity = xyz(body.angular_velocity) };
}

fn xyz(row: [4]f32) [3]f32 {
    return row[0..3].*;
}

// DR1: the car at rest at the pose again (engine, gearbox, wheels), then moving as the state says; the damage stays
pub export fn sim_set_state(sim: ?*Sim, seat: u32, abi_state: ?*const State) bool {
    const owner = sim orelse return false;
    const target = owner.taken(seat) orelse return false;
    const state = (abi_state orelse return false).*;
    if (!validState(state)) return false;
    switch (target.game) {
        .d3 => |*d3| {
            d3.body = fromAbi(state);
            force.rest(target.car, d3);
            owner.toWorld(seat);
        },
        .dr1 => |*dr1| {
            dr1.state = spec.init(target.car, rowsOf(state), dr1.state.sea_level_raw, spec.damageOf(dr1.state));
            dr1.state.body.velocity = .{ state.velocity[0], state.velocity[1], state.velocity[2], 0 };
            dr1.state.body.angular_velocity = .{ state.angular_velocity[0], state.angular_velocity[1], state.angular_velocity[2], 0 };
            dr1_car.postUpdate(&dr1.state);
            dr1_car.endFrame(&dr1.state);
        },
        .fh => |*fh| {
            fh.state = fh_car.rest(fh.parameters, fromAbi(state));
            fh.state.body.velocity = state.velocity;
            fh.state.body.angular_velocity = state.angular_velocity;
        },
    }
    return true;
}

pub export fn sim_get_state(sim: ?*const Sim, seat: u32, out: ?*State) bool {
    const target = (sim orelse return false).seen(seat) orelse return false;
    const result = out orelse return false;
    result.* = switch (target.game) {
        .d3 => |d3| toAbi(d3.body),
        .dr1 => |dr1| toAbiDr1(dr1.state.body),
        .fh => |fh| toAbi(fh.state.body),
    };
    return true;
}

// Rollback: per seat a byte, empty or its car's game (Taken), then all that its sim_step and sim_collide_cars change
// (its game's state); then the world's snapshot. The cars, the level and the materials stay. FH cars have none: the
// snapshot exports refuse a Sim with one
pub const d3_snapshot_size = pack.packedSize(force.State);
pub const dr1_snapshot_size = pack.packedSize(dr1_car.State);

const Taken = enum(u8) { empty = 0, d3 = 1, dr1 = 2 };

// null: an FH car
fn takenOf(held: ?Seat) ?Taken {
    const seat = held orelse return .empty;
    return switch (seat.game) {
        .d3 => .d3,
        .dr1 => .dr1,
        .fh => null,
    };
}

fn stateSize(taken: Taken) u32 {
    return switch (taken) {
        .empty => 0,
        .d3 => d3_snapshot_size,
        .dr1 => dr1_snapshot_size,
    };
}

// the seats' part; null: an FH car
fn seatsSize(sim: *const Sim) ?u32 {
    var size: u32 = 0;
    for (sim.seats) |held| size += 1 + stateSize(takenOf(held) orelse return null);
    return size;
}

fn snapshotSize(sim: *const Sim) ?u32 {
    return (seatsSize(sim) orelse return null) + sim.world.snapshotSize();
}

pub export fn sim_snapshot_size(sim: ?*const Sim, out: ?*u32) bool {
    const target = sim orelse return false;
    const result = out orelse return false;
    result.* = snapshotSize(target) orelse return false;
    return true;
}

// size: sim_snapshot_size()
pub export fn sim_snapshot(sim: ?*const Sim, out: ?[*]u8, size: u32) bool {
    const target = sim orelse return false;
    const bytes = out orelse return false;
    const expected = snapshotSize(target) orelse return false;
    if (size != expected) return false;
    var cursor = bytes;
    for (&target.seats) |*held| saveSeat(held, &cursor);
    target.world.snapshot(cursor[0..target.world.snapshotSize()]);
    return true;
}

fn saveSeat(held: *const ?Seat, cursor: *[*]u8) void {
    const taken = takenOf(held.*).?; // the caller refused FH
    cursor.*[0] = @backingInt(taken);
    cursor.* += 1;
    const seat = &(held.* orelse return);
    switch (seat.game) {
        .d3 => |*d3| pack.move(d3, cursor, .save),
        .dr1 => |*dr1| pack.move(&dr1.state, cursor, .save),
        .fh => unreachable,
    }
}

// false, and nothing changed: another size, other seats taken or by other games, an enum's bytes that name no tag,
// or a world snapshot world_restore refuses
pub export fn sim_restore(sim: ?*Sim, source: ?[*]const u8, size: u32) bool {
    const target = sim orelse return false;
    const bytes = source orelse return false;
    const seats_size = seatsSize(target) orelse return false;
    if (size < seats_size) return false;
    var cursor = bytes;
    for (target.seats) |held| {
        const taken = takenOf(held).?; // seatsSize refused FH
        if (cursor[0] != @backingInt(taken)) return false;
        cursor += 1;
        const fits = switch (taken) {
            .empty => true,
            .d3 => pack.fits(force.State, &cursor),
            .dr1 => pack.fits(dr1_car.State, &cursor),
        };
        if (!fits) return false;
    }
    if (!target.world.restore(bytes[seats_size..size])) return false;
    cursor = bytes;
    for (&target.seats) |*held| {
        cursor += 1;
        const seat = &(held.* orelse continue);
        switch (seat.game) {
            .d3 => |*d3| pack.move(d3, &cursor, .load),
            .dr1 => |*dr1| pack.move(&dr1.state, &cursor, .load),
            .fh => unreachable,
        }
    }
    return true;
}

// over the seats' snapshot bytes, then the world's hash
pub export fn sim_hash(sim: ?*const Sim, out: ?*u64) bool {
    const target = sim orelse return false;
    const result = out orelse return false;
    _ = seatsSize(target) orelse return false;
    var hasher: std.hash.Wyhash = .init(0);
    var bytes: [1 + @max(d3_snapshot_size, dr1_snapshot_size)]u8 = undefined;
    for (&target.seats) |*held| {
        var cursor: [*]u8 = &bytes;
        saveSeat(held, &cursor);
        hasher.update(bytes[0 .. 1 + stateSize(takenOf(held.*).?)]);
    }
    const world_hash = target.world.hash();
    hasher.update(std.mem.asBytes(&world_hash));
    result.* = hasher.final();
    return true;
}

// inputs: one per seat, count most_seats; an empty seat's is not read. Each car's step up to the world's solve in seat
// order (a D3 car's vehicle step moves it; a DR1 car's own hull path; FH's), the one world_step, then each D3 car's
// body back. false, and nothing stepped: dt out of (0, max_dt], a car's input not finite, or a DR1 car without a
// track (DR1 needs a mesh)
pub export fn sim_step(sim: ?*Sim, inputs: ?[*]const Input, count: u32, dt: f32) bool {
    const target = sim orelse return false;
    const list = inputs orelse return false;
    if (count != most_seats or !validDt(dt)) return false;
    for (target.seats, list[0..count]) |held, input| {
        const seat = held orelse continue;
        if (!validInput(input)) return false;
        if (seat.game == .dr1 and target.level.track == null) return false;
    }
    for (&target.seats, list[0..count], 0..) |*held, input, index| {
        const seat = &(held.* orelse continue);
        switch (seat.game) {
            .d3 => |*d3| {
                stepD3Vehicle(seat.car, d3, &target.level, input, dt);
                target.toWorld(index);
            },
            .dr1 => |*dr1| dr1.step(seat.car, &target.level.track.?, input, dt),
            .fh => |*fh| stepFh(seat.car, fh, &target.level, input, dt),
        }
    }
    target.world.step(dt);
    for (&target.seats, 0..) |*held, index| {
        const seat = &(held.* orelse continue);
        switch (target.world.slots[index]) {
            .hosted => |hosted| seat.game.d3.body = hosted.state,
            .open, .free, .prop => {},
        }
    }
    return true;
}

// unsupported, frozen: keeps shared/chassis.zig (ws.md, workstream W)
fn stepFh(car: Car, fh: *Fh, level: *Level, input: Input, dt: f32) void {
    const gearbox = fh.parameters.gearbox;
    const gear = if (gearbox.mode == .automatic) automaticRequest(input.gear, fh.state.box.gear) else manualRequest(input.gear, gearbox.top);
    const step: fh_car.Input = .{ .throttle = input.throttle, .brake = input.brake, .handbrake = if (input.handbrake) 1 else 0, .steer = input.steer, .gear = gear, .clutch = input.clutch };
    fh_car.step(fh.parameters, &fh.state, step, level.surface(), dt);
    level.collideChassis(car, &fh.state.body, dt);
    fh_car.syncMomentum(fh.parameters, &fh.state);
}

// FH gear requests. The automatic box picks the forward gear: the input only selects reverse (10), neutral (0)
// or drive (1..9). The manual boxes take the gear as it is; past the top gear or below 0 it is neutral.
fn automaticRequest(gear: i32, current: usize) ?usize {
    if (gear == 10) return 10;
    if (gear < 1 or gear > 9) return 0;
    return if (current == 0 or current == 10) 1 else null;
}

fn manualRequest(gear: i32, top: usize) usize {
    if (gear == 10) return 10;
    return if (gear >= 1 and gear <= top) @intCast(gear) else 0;
}

// the FH gearbox mode: 0 automatic, 1 manual (the box works the clutch), 2 manual with the clutch pedal
// (Input.clutch), seat 0's. false for other cars
pub export fn sim_fh_gearbox(sim: ?*Sim, mode: u32) bool {
    const target = (sim orelse return false).taken(0) orelse return false;
    const fh = switch (target.game) {
        .fh => |*fh| fh,
        else => return false,
    };
    if (mode > 2) return false;
    fh.parameters.gearbox.mode = @fromBackingInt(@intCast(mode));
    fh_gearbox.shiftPoints(&fh.parameters.gearbox);
    fh.state.box.target = fh.state.box.gear;
    return true;
}
