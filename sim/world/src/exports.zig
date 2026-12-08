// The world in the C ABI (world.zig). Every export checks its pointers and slots; false: nothing changed
const std = @import("std");
const abi = @import("abi.zig");
const body_model = @import("body.zig");
const hull_model = @import("hull.zig");
const vec = @import("vec.zig");
const V3 = vec.V3;
const Real = vec.Real;
const mesh_model = @import("mesh.zig");
const contact = @import("contact.zig");
const solver = @import("solver.zig");
const world_model = @import("world.zig");
const level_model = @import("level.zig");

const World = world_model.World;
const max_loose = world_model.max_loose;
const allocator = abi.allocator;

// a world of slot_count open slots, its own count: 8 for a Sim's seats, 64 for RBR. null: 0 or past world max_slot_count, or no
// memory
pub export fn world_create(slot_count: u32) ?*World {
    if (slot_count == 0 or slot_count > world_model.max_slot_count) return null;
    const world = allocator.create(World) catch return null;
    world.* = World.init(slot_count) catch {
        allocator.destroy(world);
        return null;
    };
    return world;
}

pub export fn world_destroy(world: ?*World) void {
    const target = world orelse return;
    target.deinit();
    allocator.destroy(target);
}

pub export fn world_slots(world: ?*const World, count: ?*u32) bool {
    const target = world orelse return false;
    const written = count orelse return false;
    written.* = @intCast(target.slots.len);
    return true;
}

pub export fn world_loose_places() u32 {
    return max_loose;
}

// the bytes of one real in every type here: 4 for f32, 8 for f64. A binding of another width must not call further
pub export fn world_real_size() u32 {
    return @sizeOf(Real);
}

// a free body as C gives it: its hull in convex pieces, each its corners in the body frame (left, back, up)
pub const FreeBody = extern struct {
    mass: Real, // kg
    inertia: [3]Real, // body frame diagonal, kg m^2
    margin: Real, // m the shape reaches past its corners
    friction: Real,
    softness: Real, // N s/m: the normal impulse per m of depth a track contact may give
    crush_speed: Real = hull_model.default_crush_speed, // m/s closing past which it gives way and slides; infinite: rigid
    pieces: ?[*]const Piece,
    piece_count: u32,
};

pub const Piece = extern struct { corners: ?[*]const [3]Real, corner_count: u32 };

// the body copied into its own memory, at the pose with its motion; null: a null pointer, past contact.max_corners in
// all, or a value that would break a step
fn placeFree(given: ?*const FreeBody, pose: ?*const abi.State) ?world_model.Free {
    const body = given orelse return null;
    const start = pose orelse return null;
    if (!abi.validState(start.*)) return null;
    var files: std.heap.ArenaAllocator = .init(allocator);
    const free_body = copyBody(body.*, files.allocator()) catch {
        files.deinit();
        return null;
    };
    return .{ .body = free_body, .state = abi.fromAbi(start.*), .files = files };
}

fn copyBody(given: FreeBody, arena: std.mem.Allocator) !world_model.FreeBody {
    if (given.piece_count == 0 or given.piece_count > contact.max_corners) return error.InvalidBody;
    const given_pieces = (given.pieces orelse return error.InvalidBody)[0..given.piece_count];
    var corner_total: usize = 0;
    for (given_pieces) |piece| {
        if (piece.corners == null) return error.InvalidBody;
        corner_total += piece.corner_count;
        if (corner_total > contact.max_corners) return error.InvalidBody;
    }
    const pieces = try arena.alloc(hull_model.Piece, given_pieces.len);
    for (pieces, given_pieces) |*piece, given_piece| {
        const corners = try arena.alloc(V3, given_piece.corner_count);
        for (corners, given_piece.corners.?[0..given_piece.corner_count]) |*corner, value| corner.* = value;
        piece.* = corners;
    }
    const free_body: world_model.FreeBody = .{
        .mass = given.mass,
        .inertia = given.inertia,
        .hull = .{ .pieces = pieces, .margin = given.margin, .friction = given.friction, .softness = given.softness, .crush_speed = given.crush_speed },
    };
    const positive = given.mass > 0 and std.math.isFinite(given.mass) and for (given.inertia) |value| {
        if (!(value > 0 and std.math.isFinite(value))) break false;
    } else true;
    if (!positive or !contact.validHull(free_body.hull)) return error.InvalidBody;
    return free_body;
}

// a solid body at the pose, in an open slot: it pushes the cars and is in the snapshot
pub export fn world_add_body(world: ?*World, slot: u32, body: ?*const FreeBody, pose: ?*const abi.State) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .open) return false;
    target.addFree(slot, placeFree(body, pose) orelse return false);
    return true;
}

// a solid body as world_add_body's that sleeps by the rule, as a woken prop does, but in its own slot: asleep it does
// not move and is fixed to every other body until a push faster than the rule's speed wakes it. false and nothing
// changed: world_add_body's, or a settle value not finite, negative or out of range
pub export fn world_add_settling_body(world: ?*World, slot: u32, body: ?*const FreeBody, pose: ?*const abi.State, rule: ?*const SettleRule) bool {
    const target = world orelse return false;
    const given = rule orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .open) return false;
    const settle = settleOf(given.*) catch return false;
    var free = placeFree(body, pose) orelse return false;
    free.settle = settle;
    target.addFree(slot, free);
    return true;
}

// a car its host steps, at the pose, in an open slot. Each step, as a solid body's: the host steps its vehicle up to
// its new velocity and sets its state (world_set_hosted_state); world_step solves its contacts, the level's and the
// other bodies', as a car's; the host reads the state back and moves it
pub export fn world_add_hosted_car(world: ?*World, slot: u32, body: ?*const FreeBody, pose: ?*const abi.State) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .open) return false;
    target.addHosted(slot, placeFree(body, pose) orelse return false);
    return true;
}

// a hosted car's state after its host's step. false: not a hosted car's slot, or a state that would break a step
pub export fn world_set_hosted_state(world: ?*World, slot: u32, state: ?*const abi.State) bool {
    const target = world orelse return false;
    const given = state orelse return false;
    if (slot >= target.slots.len or target.slots[slot] != .hosted or !abi.validState(given.*)) return false;
    target.slots[slot].hosted.state = abi.fromAbi(given.*);
    return true;
}

// a loose body at the pose, in an open place: the solid ones push it, it never pushes them, it is not in
// the snapshot, and world_step_loose steps it
pub export fn world_add_loose_body(world: ?*World, index: u32, body: ?*const FreeBody, pose: ?*const abi.State) bool {
    const target = world orelse return false;
    if (index >= max_loose or target.loose[index] != null) return false;
    target.addLoose(index, placeFree(body, pose) orelse return false);
    return true;
}

// false: no loose body in the place
pub export fn world_remove_loose_body(world: ?*World, index: u32) bool {
    const target = world orelse return false;
    if (index >= max_loose or target.loose[index] == null) return false;
    target.removeLoose(index);
    return true;
}

pub const max_level_triangles = 1 << 22;
pub const max_level_surfaces = 1 << 16; // a triangle's material is a u16
pub const max_level_cells = 1 << 24; // the triangles' grid cells, summed: a level's memory
pub const max_level_extent = 1e6; // m, a corner's farthest from the origin on any axis

pub const LevelTriangle = extern struct { corners: [3][3]Real, surface: u32 }; // surface: into the surfaces given with it
pub const LevelSurface = extern struct { friction: Real, softness: Real }; // softness N s/m; infinite: rigid

// a level handed over as triangles, each with the surface a hull meets on it, as rb-rowser's ground and fixed props.
// Each game's wheels read their own surfaces. false and nothing changed: a null pointer; no triangles or surfaces, or
// too many; a corner not finite or past max_level_extent; a triangle with no area; a surface past the surfaces; a
// friction not finite or negative; a softness not over 0; more than max_level_cells grid cells
pub export fn world_set_triangles(world: ?*World, triangles: ?[*]const LevelTriangle, count: u32, surfaces: ?[*]const LevelSurface, surface_count: u32) bool {
    const target = world orelse return false;
    const build = buildLevel(triangles, count, surfaces, surface_count) orelse return false;
    target.installLevel(build);
    return true;
}

// a level as world_set_triangles takes it, built apart from any world, on any thread, for world_install_level; null:
// what world_set_triangles refuses, or no memory
pub export fn world_build_level(triangles: ?[*]const LevelTriangle, count: u32, surfaces: ?[*]const LevelSurface, surface_count: u32) ?*level_model.Build {
    const build = buildLevel(triangles, count, surfaces, surface_count) orelse return null;
    const own = allocator.create(level_model.Build) catch {
        var dropped = build;
        dropped.deinit();
        return null;
    };
    own.* = build;
    return own;
}

// the built level in place of the world's, the old one freed; the build is the world's after, never freed by the
// caller. false: a null pointer
pub export fn world_install_level(world: ?*World, build: ?*level_model.Build) bool {
    const target = world orelse return false;
    const given = build orelse return false;
    target.installLevel(given.*);
    allocator.destroy(given);
    return true;
}

// a built level never installed, freed
pub export fn world_free_level(build: ?*level_model.Build) void {
    const given = build orelse return;
    given.deinit();
    allocator.destroy(given);
}

fn buildLevel(triangles: ?[*]const LevelTriangle, count: u32, surfaces: ?[*]const LevelSurface, surface_count: u32) ?level_model.Build {
    const given = (triangles orelse return null)[0..count];
    const given_surfaces = (surfaces orelse return null)[0..surface_count];
    if (count == 0 or count > max_level_triangles or surface_count == 0 or surface_count > max_level_surfaces) return null;
    const own_surfaces = allocator.alloc(contact.Surface, surface_count) catch return null;
    defer allocator.free(own_surfaces);
    for (given_surfaces, own_surfaces) |surface, *own| {
        if (!(std.math.isFinite(surface.friction) and surface.friction >= 0 and surface.softness > 0)) return null; // NaN fails
        own.* = .{ .friction = surface.friction, .softness = surface.softness };
    }
    const own_triangles = allocator.alloc(mesh_model.Triangle, count) catch return null;
    defer allocator.free(own_triangles);
    var cells: u64 = 0;
    for (given, own_triangles) |triangle, *own| {
        if (triangle.surface >= surface_count) return null;
        var corners: [3]V3 = undefined;
        for (triangle.corners, &corners) |corner, *out| {
            for (corner) |value| if (!(@abs(value) <= max_level_extent)) return null; // NaN fails
            out.* = corner;
        }
        const area = vec.cross(corners[1] - corners[0], corners[2] - corners[0]);
        if (!(vec.dot(area, area) > 0)) return null;
        own.* = .fromCorners(corners, @intCast(triangle.surface));
        cells += own.cellCount();
        if (cells > max_level_cells) return null;
    }
    return level_model.Build.init(own_triangles, own_surfaces) catch null;
}

pub const max_cast_length = 1000; // m: a cast walks the grid cells under it

pub const CastOn = enum(u32) { level = 0, slot = 1, prop = 2 };

// a face a cast found; on: CastOn; index: the level's triangle, the slot or the prop; velocity: the face's at point
pub const WorldCast = extern struct { fraction: Real, point: [3]Real, normal: [3]Real, velocity: [3]Real, on: u32, index: u32 };

// the nearest face along from -> to: the level's triangles, the slots' bodies and the sleeping props; loose bodies
// are never ground. found false: no face. false: a null pointer, a point not finite, a cast longer than
// max_cast_length
pub export fn world_cast(world: ?*World, from: ?*const [3]Real, to: ?*const [3]Real, out: ?*WorldCast, found: ?*bool) bool {
    const target = world orelse return false;
    return castFor(target, .any, from orelse return false, to orelse return false, out orelse return false, found orelse return false);
}

// world_cast for the wheels of the car or body in slot: its own body is not its ground, and it stands only on the
// kinds it meets. false also: a slot out of range or open
pub export fn world_cast_for_slot(world: ?*World, slot: u32, from: ?*const [3]Real, to: ?*const [3]Real, out: ?*WorldCast, found: ?*bool) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len or target.slots[slot] == .open) return false;
    return castFor(target, .{ .slot = slot }, from orelse return false, to orelse return false, out orelse return false, found orelse return false);
}

fn castFor(world: *World, caster: world_model.Caster, from: *const [3]Real, to: *const [3]Real, out: *WorldCast, found: *bool) bool {
    const start: V3 = from.*;
    const end: V3 = to.*;
    for ([2][3]Real{ from.*, to.* }) |point| for (point) |value| if (!std.math.isFinite(value)) return false;
    if (!(vec.length(end - start) <= max_cast_length)) return false;
    const cast = world.cast(start, end, caster) orelse {
        found.* = false;
        return true;
    };
    const on, const index = onAbi(cast.on);
    out.* = .{ .fraction = cast.fraction, .point = cast.point, .normal = cast.normal, .velocity = cast.velocity, .on = on, .index = index };
    found.* = true;
    return true;
}

fn onAbi(on: world_model.On) struct { u32, u32 } {
    const kind: CastOn, const index = switch (on) {
        .level => |triangle| .{ .level, triangle },
        .slot => |slot| .{ .slot, slot },
        .prop => |prop| .{ .prop, prop },
    };
    return .{ @backingInt(kind), index };
}

// a body's touch: normal the way out for it; depth < 0 a gap its motion can close in the step; velocity the other
// side's, at point; on and index as a cast's
pub const WorldTouch = extern struct { point: [3]Real, normal: [3]Real, depth: Real, velocity: [3]Real, on: u32, index: u32 };

// what the body at the pose would touch as the body in slot does, from all but that slot: the level's triangles, the
// other slots' bodies and the sleeping props, out to what its motion can close in a step of dt. Nothing moves or
// wakes. At most limit, the ones found first; how many in count. false: a null pointer, a slot out of range or open,
// a body world_add_body refuses, a pose not finite, dt out of (0, sim max_dt]
pub export fn world_touches(world: ?*World, slot: u32, body: ?*const FreeBody, pose: ?*const abi.State, dt: Real, out: ?[*]WorldTouch, limit: u32, count: ?*u32) bool {
    const target = world orelse return false;
    const given = body orelse return false;
    const start = pose orelse return false;
    const list = out orelse return false;
    const written = count orelse return false;
    if (slot >= target.slots.len or target.slots[slot] == .open or !abi.validState(start.*) or !abi.validDt(dt)) return false;
    var memory: [contact.max_corners * (@sizeOf(hull_model.Piece) + @sizeOf(V3)) + 64]u8 align(16) = undefined;
    var fixed: std.heap.FixedBufferAllocator = .init(&memory);
    const free_body = copyBody(given.*, fixed.allocator()) catch return false;
    var found: [contact.max_contacts]world_model.Touch = undefined;
    const touches = target.touches(slot, free_body, abi.fromAbi(start.*), found[0..@min(limit, found.len)], dt);
    for (touches, list[0..touches.len]) |touch, *result| {
        const on, const index = onAbi(touch.on);
        result.* = .{ .point = touch.point, .normal = touch.normal, .depth = touch.depth, .velocity = touch.velocity, .on = on, .index = index };
    }
    written.* = @intCast(touches.len);
    return true;
}

// false: an open slot
pub export fn world_remove(world: ?*World, slot: u32) bool {
    const target = world orelse return false;
    if (slot >= target.slots.len) return false;
    switch (target.slots[slot]) {
        .open, .prop => return false, // a prop's slot is the world's: its sleep rule hands it back
        .free, .hosted => {},
    }
    target.remove(slot);
    return true;
}

// the loose bodies are not stepped: a rollback steps again. false: dt out of (0, sim max_dt]
pub export fn world_step(world: ?*World, dt: Real) bool {
    const target = world orelse return false;
    if (!abi.validDt(dt)) return false;
    target.step(dt);
    return true;
}

// once a real step, after world_step, never in a rollback's steps: the loose bodies
pub export fn world_step_loose(world: ?*World, dt: Real) bool {
    const target = world orelse return false;
    if (!abi.validDt(dt)) return false;
    target.stepLoose(dt);
    return true;
}

pub export fn world_get_state(world: ?*const World, slot: u32, out: ?*abi.State) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    if (slot >= target.slots.len) return false;
    switch (target.slots[slot]) {
        .open => return false,
        .free, .hosted => |free| result.* = abi.toAbi(free.state),
        .prop => |prop| result.* = abi.toAbi(prop.state),
    }
    return true;
}

pub export fn world_get_loose_state(world: ?*const World, index: u32, out: ?*abi.State) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    if (index >= max_loose) return false;
    const free = target.loose[index] orelse return false;
    result.* = abi.toAbi(free.state);
    return true;
}

// the slot pairs the last step pushed apart, at most limit, and how many in count; first < second, slots
pub export fn world_hits(world: ?*const World, out: ?[*]solver.Hit, limit: u32, count: ?*u32) bool {
    const target = world orelse return false;
    const list = out orelse return false;
    const written = count orelse return false;
    const taken = @min(target.hit_count, limit);
    @memcpy(list[0..taken], target.hits[0..taken]);
    written.* = @intCast(taken);
    return true;
}

pub const max_props = 1 << 16;

// a kind of level prop: its body, whether a woken one sleeps again after delay s still, under speed m/s and spin
// rad/s, resting on something nothing moves, and whether casts stand on it
pub const PropModel = extern struct {
    body: FreeBody,
    settle: SettleRule,
    ground: bool, // false: the wheels go through it, as RBR's cones and signs
    loose: bool, // true: out of rollback, pushed by solid bodies and never pushing one, as RBR's cones and signs
};

// when a woken body sleeps again: after delay s still, under speed m/s and spin rad/s, resting on something nothing
// moves; or never
pub const SettleRule = extern struct {
    settle: u32, // Settle
    delay: Real, // s
    speed: Real, // m/s
    spin: Real, // rad/s
};

pub const Settle = enum(u32) { never = 0, after = 1 }; // never: delay, speed and spin are not read

pub const PropPlacement = extern struct {
    model: u32, // into the models given with it
    position: [3]Real,
    axes: [3][3]Real, // rows: left, back, up
};

// the level's props, all asleep where placed; the old ones go, awake and held ones too. false and nothing changed: a null
// pointer, no models or more than max_props props, a model past the models, a body a step cannot take, a placement
// or settle value not finite, a negative settle value, a settle out of range
pub export fn world_set_props(world: ?*World, models: ?[*]const PropModel, model_count: u32, placements: ?[*]const PropPlacement, count: u32) bool {
    const target = world orelse return false;
    const given_models = (models orelse return false)[0..model_count];
    const given_placements = (placements orelse return false)[0..count];
    if (model_count == 0 or count > max_props) return false;
    var props: world_model.Props = .{};
    const built = buildProps(&props, given_models, given_placements);
    if (!built) {
        props.memory.deinit();
        return false;
    }
    target.setProps(props) catch {
        props.memory.deinit();
        return false;
    };
    return true;
}

fn buildProps(props: *world_model.Props, models: []const PropModel, placements: []const PropPlacement) bool {
    const arena = props.memory.allocator();
    props.models = arena.alloc(world_model.PropModel, models.len) catch return false;
    for (props.models, models) |*model, given| {
        model.* = .{ .body = copyBody(given.body, arena) catch return false, .settle = settleOf(given.settle) catch return false, .ground = given.ground, .loose = given.loose };
    }
    props.model_of = arena.alloc(u32, placements.len) catch return false;
    props.placements = arena.alloc(body_model.State, placements.len) catch return false;
    props.places = arena.alloc(world_model.PropPlace, placements.len) catch return false;
    @memset(props.places, .placed);
    for (placements, props.model_of, props.placements) |placement, *model, *placed| {
        if (placement.model >= models.len) return false;
        const pose: abi.State = .{ .position = placement.position, .axes = placement.axes, .velocity = @splat(0), .angular_velocity = @splat(0) };
        if (!abi.validState(pose)) return false;
        model.* = placement.model;
        placed.* = abi.fromAbi(pose);
    }
    return true;
}

fn settleOf(given: SettleRule) !world_model.Settle {
    switch (std.enums.fromInt(Settle, given.settle) orelse return error.InvalidProp) {
        .never => return .never,
        .after => {
            for ([3]Real{ given.delay, given.speed, given.spin }) |value| if (!(std.math.isFinite(value) and value >= 0)) return error.InvalidProp;
            return .{ .after = .{ .delay = given.delay, .speed = given.speed, .spin = given.spin } };
        },
    }
}

// where a level prop is and how it moves, asleep or awake; false: a null pointer, a prop past the props or one lost
pub export fn world_get_prop_state(world: ?*const World, index: u32, out: ?*abi.State) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    if (index >= target.props.places.len) return false;
    result.* = switch (target.props.places[index]) {
        .placed => abi.toAbi(target.props.placements[index]),
        .asleep => |pose| abi.toAbi(pose),
        .awake => |slot| abi.toAbi(target.slots[slot].prop.state),
        .loose => |place| abi.toAbi(target.loose_props[place].?.state),
        .lost, .held => return false,
    };
    return true;
}

// whether a level prop fell off the level and is gone; false: a null pointer or a prop past the props
pub export fn world_prop_lost(world: ?*const World, index: u32, lost: ?*bool) bool {
    const target = world orelse return false;
    const result = lost orelse return false;
    if (index >= target.props.places.len) return false;
    result.* = target.props.places[index] == .lost;
    return true;
}

// the level prop an awake prop's slot holds; false: a null pointer, a slot out of range or holding no prop
pub export fn world_slot_prop(world: ?*const World, slot: u32, index: ?*u32) bool {
    const target = world orelse return false;
    const result = index orelse return false;
    if (slot >= target.slots.len) return false;
    switch (target.slots[slot]) {
        .prop => |prop| result.* = prop.index,
        .open, .free, .hosted => return false,
    }
    return true;
}

// props held off the level, one per model, after the props there are, as a car's parts that can come off; each
// waits outside the world until world_release_prop. A restore puts one the snapshot does not name back held, so a
// rollback crosses a release. first: the first one's index. false and nothing changed: a null pointer, past
// max_props in all, a model world_set_props refuses, or a loose one: a held prop is in rollback
pub export fn world_add_held_props(world: ?*World, models: ?[*]const PropModel, count: u32, first: ?*u32) bool {
    const target = world orelse return false;
    const given = (models orelse return false)[0..count];
    const result = first orelse return false;
    if (count == 0 or count > max_props - target.props.places.len) return false;
    const held = allocator.alloc(world_model.PropModel, count) catch return false;
    defer allocator.free(held);
    const arena = target.props.memory.allocator();
    for (held, given) |*model, model_given| {
        if (model_given.loose) return false;
        model.* = .{ .body = copyBody(model_given.body, arena) catch return false, .settle = settleOf(model_given.settle) catch return false, .ground = model_given.ground, .loose = false };
    }
    result.* = target.addHeldProps(held) catch return false;
    return true;
}

// a held prop into the world at the pose, awake, in the lowest open slot past the cars' kept ones. false and nothing
// changed: a null pointer, a prop past the props or not held, a pose that would break a step, or no slot open
pub export fn world_release_prop(world: ?*World, index: u32, pose: ?*const abi.State) bool {
    const target = world orelse return false;
    const start = pose orelse return false;
    if (index >= target.props.places.len or target.props.places[index] != .held or !abi.validState(start.*)) return false;
    return target.releaseProp(index, abi.fromAbi(start.*));
}

// keeps the lowest count slots for cars: no prop wakes into one; a match's setting, before its first step. false: a
// null world or more than its slots
pub export fn world_keep_car_slots(world: ?*World, count: u32) bool {
    const target = world orelse return false;
    if (count > target.slots.len) return false;
    target.car_slots = count;
    return true;
}

// whether bodies of two kinds collide (contact.Kind: 0 car, 1 free body, 2 the level, 3 a level prop); a match's setting, before
// its first step. false: a null world or a kind out of range
pub export fn world_set_kinds_meet(world: ?*World, first: u32, second: u32, meet: bool) bool {
    const target = world orelse return false;
    const first_kind = std.enums.fromInt(contact.Kind, first) orelse return false;
    const second_kind = std.enums.fromInt(contact.Kind, second) orelse return false;
    target.meets.set(first_kind, second_kind, meet);
    return true;
}

// the slots the last step pushed off the level, at most limit, and how many in count
pub export fn world_level_hits(world: ?*const World, out: ?[*]world_model.LevelHit, limit: u32, count: ?*u32) bool {
    const target = world orelse return false;
    const list = out orelse return false;
    const written = count orelse return false;
    const taken = @min(target.level_hit_count, limit);
    @memcpy(list[0..taken], target.level_hits[0..taken]);
    written.* = @intCast(taken);
    return true;
}

// the slots the last step pushed off solid props asleep, at most limit, and how many in count
pub export fn world_prop_hits(world: ?*const World, out: ?[*]world_model.PropHit, limit: u32, count: ?*u32) bool {
    const target = world orelse return false;
    const list = out orelse return false;
    const written = count orelse return false;
    const taken = @min(target.prop_hit_count, limit);
    @memcpy(list[0..taken], target.prop_hits[0..taken]);
    written.* = @intCast(taken);
    return true;
}

pub export fn world_snapshot_size(world: ?*const World, out: ?*u32) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    result.* = target.snapshotSize();
    return true;
}

// size: world_snapshot_size()
pub export fn world_snapshot(world: ?*const World, out: ?[*]u8, size: u32) bool {
    const target = world orelse return false;
    const bytes = out orelse return false;
    if (size != target.snapshotSize()) return false;
    target.snapshot(bytes[0..size]);
    return true;
}

// false, and nothing changed: not one whole snapshot, a car or solid body joined or left since it was made, or a prop
// it names past the props or twice. Slots the sim fills with props may differ: a rollback crosses wakes and sleeps
pub export fn world_restore(world: ?*World, source: ?[*]const u8, size: u32) bool {
    const target = world orelse return false;
    const bytes = source orelse return false;
    return target.restore(bytes[0..size]);
}

pub export fn world_hash(world: ?*const World, out: ?*u64) bool {
    const target = world orelse return false;
    const result = out orelse return false;
    result.* = target.hash();
    return true;
}
