// The world of a match: one level and its cars in fixed slots (ws.md, workstream W). Made for an authoritative
// server with client rollback: every peer steps the same inputs by slot, restores the server's snapshots and
// compares hashes. Joins and leaves happen on steps the server has confirmed, so a rollback never crosses one: a
// restore needs the same slots taken. The world's level is a D3 level; a DR1 car borrows what its materials lack.
// Free bodies: solid ones take a slot and are in rollback; loose ones are not, and never push a solid one. Level props
// sleep where they lie, as statics, until a contact wakes one into a slot; the sleep rule hands the slot back. A loose
// prop is a loose body's kind: asleep it is nothing to a solid body, and it wakes into a loose place.
const std = @import("std");
const sim_model = @import("../sim.zig");
const body_model = @import("../shared/body.zig");
const force = @import("../d3/force.zig");
const dr1_car = @import("../dr1/car.zig");
const dr1_ground = @import("../dr1/ground.zig");
const spec = @import("../dr1/spec.zig");
const pack = @import("../shared/pack.zig");
const Car = @import("../car.zig").Car;
const Material = @import("../material.zig").Material;
const Level = @import("level.zig").Level;
const mesh_model = @import("../shared/mesh.zig");
const chassis = @import("../shared/chassis.zig");
const vec = @import("../shared/vec.zig");
const V3 = vec.V3;
const contact = @import("contact.zig");
const cast_model = @import("cast.zig");
const solver = @import("solver.zig");

const allocator = sim_model.allocator;
const Input = sim_model.Input;

pub const max_slot_count = 256; // cars and solid bodies; each world takes its own count, as 16 for D3, 64 for RBR
pub const max_loose = 16;
pub const max_loose_props = 64; // awake at once; RBR's cones and signs run to hundreds a stage
const gravity = 9.81; // m/s^2
const contacts_per_body = 16;
const lost_depth = 50; // m under the track's lowest corner where a falling prop is lost (ours) // a world's solve holds this many per body it can hold, as the 256 of 16 slots

// (hole world-game-slots :tags (world) :sev missing-system :needs (world-d3-tests)) D3 and DR1 cars are slot kinds of the world, stepped inside world.step and packed in its snapshot; their games should host them around world_step as RBR does
pub const Slot = union(enum) {
    open,
    d3: D3,
    dr1: Dr1,
    free: Free, // a solid body
    prop: PropSlot, // an awake level prop
    hosted: Free, // a car its host steps, as RBR's in Odin: its velocity before the solve, its move after; the world only solves its contacts
};

// whose ground a cast finds: anyone's, or a slot's car's, whose own body is never its ground and which stands only on
// the kinds its kind meets
pub const Caster = union(enum) { any, slot: u32 };

// what a cast or a touch met: the level's triangle, a slot's body or a sleeping prop
pub const On = union(enum) { level: u32, slot: u32, prop: u32 };

// a cast's face. velocity: the face's, at point
pub const Cast = struct { fraction: f32, point: V3, normal: V3, velocity: V3, on: On };

// a body's touch: normal the way out for it; depth < 0 a gap its motion can close in the step; velocity the other
// side's, at point
pub const Touch = struct { point: V3, normal: V3, depth: f32, velocity: V3, on: On };

fn slotKind(slot: Slot) contact.Kind {
    return switch (slot) {
        .open => unreachable, // a caster's slot holds a body
        .d3, .dr1, .hosted => .car,
        .free => .free,
        .prop => .prop,
    };
}

// a slot's body that the last step's solve pushed off the level: as solver.Hit, the normal the way out for the body
pub const LevelHit = extern struct { slot: u32, impulse: f32, speed: f32, point: [3]f32, normal: [3]f32 };

// a slot's body that the last step's solve pushed off a solid prop asleep: as LevelHit, and which prop
pub const PropHit = extern struct { slot: u32, prop: u32, impulse: f32, speed: f32, point: [3]f32, normal: [3]f32 };

// a body with no vehicle: gravity, the track, the other bodies
pub const FreeBody = struct {
    mass: f32,
    inertia: V3, // body frame diagonal, kg m^2
    hull: chassis.Hull,

    pub fn rigid(free_body: FreeBody) body_model.Body {
        return .{ .mass = free_body.mass, .inertia = free_body.inertia };
    }
};

pub const Free = struct {
    body: FreeBody,
    state: body_model.State,
    files: std.heap.ArenaAllocator, // holds the hull
    settle: Settle = .never, // a solid body's, as a prop's; it sleeps in its slot
    rest: Rest = .{},

    fn contactBody(free: *Free) contact.Body {
        return .of(free.body.rigid(), free.body.hull, &free.state, .free);
    }

    // its own step around the world's solve: gravity before it, the move after it. A car's vehicle step moves it
    // before the solve: the game ports move inside their steps
    fn fall(free: *Free, dt: f32) void {
        free.state.velocity[2] -= gravity * dt;
    }

    fn move(free: *Free, dt: f32) void {
        free.state = body_model.advance(free.state, dt);
    }
};

// a kind of level prop, its placements share it: its body, when a woken one sleeps again, whether casts stand on
// it (not one the wheels go through, as RBR's cones and signs: its VerySoft, read only by the wheel probes), and
// whether it is loose: out of rollback, pushed by solid bodies and never pushing one
pub const PropModel = struct { body: FreeBody, settle: Settle, ground: bool, loose: bool };

// RBR's rule: still for delay s, speed under speed m/s and spin under spin rad/s, resting on a body nothing moves.
// Or never: once woken it keeps its slot
pub const Settle = union(enum) {
    never,
    after: Rule,

    pub const Rule = struct { delay: f32, speed: f32, spin: f32 };

    fn slow(rule: Rule, state: body_model.State) bool {
        return vec.dot(state.velocity, state.velocity) < rule.speed * rule.speed and vec.dot(state.angular_velocity, state.angular_velocity) < rule.spin * rule.spin;
    }

    // a push that would move the body faster than it may move asleep wakes it: a hit, or a body's weight on it, not
    // the jitter of one resting against it. One that never sleeps again wakes on any push
    fn wakes(settle: Settle, mass: f32, impulse: f32) bool {
        return switch (settle) {
            .never => impulse > 0,
            .after => |rule| impulse / mass > rule.speed,
        };
    }
};

// a solid body's sleep: how long it has been still, and whether it sleeps where it lies. Asleep it neither falls nor
// moves and is fixed to every other body
pub const Rest = struct { still: f32 = 0, asleep: bool = false };

// where a level prop is: asleep where the level placed it, asleep at a pose it was moved to, awake in a slot, awake
// in a loose place, or lost: fallen off the level, gone; or held off the level until released, as a car's part. Asleep
// it has no motion and is a static to every body its kind meets
pub const PropPlace = union(enum) { placed, asleep: body_model.State, awake: u32, loose: u32, lost, held };

// a level's props: their kinds, where the level placed each one and where each one is
pub const Props = struct {
    memory: std.heap.ArenaAllocator = .init(allocator), // the models' hulls
    models: []PropModel = &.{},
    model_of: []u32 = &.{}, // per prop, into models
    placements: []body_model.State = &.{}, // per prop the level placed, with no motion; the props past them start held
    places: []PropPlace = &.{},
};

// an awake level prop: which prop, its state, how long it has been still
pub const PropSlot = struct {
    index: u32,
    state: body_model.State,
    still: f32, // s

    fn fall(prop: *PropSlot, dt: f32) void {
        prop.state.velocity[2] -= gravity * dt;
    }

    fn move(prop: *PropSlot, dt: f32) void {
        prop.state = body_model.advance(prop.state, dt);
    }
};

pub const D3 = struct {
    car: Car,
    state: force.State,
    files: std.heap.ArenaAllocator, // holds the car when it came from a file
};

// steps as sim_step does, on the world's tick; outside the car pairs: DR1's car-on-car was never ported
pub const Dr1 = struct {
    car: Car,
    game: sim_model.Dr1, // its state, its ground materials on the level
    materials: []const Material, // its own, to borrow from on the level
    files: std.heap.ArenaAllocator, // holds car and materials
};

const Kind = std.meta.Tag(Slot);
const d3_size = pack.packedSize(force.State);
const dr1_size = pack.packedSize(dr1_car.State);
const free_size = pack.packedSize(body_model.State);
const solid_size = free_size + pack.packedSize(Rest);
const prop_size = pack.packedSize(PropSlot);
pub const max_slot_size: u32 = 1 + @max(d3_size, dr1_size, free_size, prop_size); // its kind, then its state
const moved_size = 4 + free_size; // a moved prop in the snapshot: its index, its pose
const lost_size = 4; // a lost prop in the snapshot: its index

fn stateSize(slot: Slot) u32 {
    return switch (slot) {
        .open => 0,
        .d3 => d3_size,
        .dr1 => dr1_size,
        .free => solid_size,
        .hosted => free_size,
        .prop => prop_size,
    };
}

// the contacts of bodies[0..level] and of the level, bodies[level]: the track's first, so a stack settles from the
// ground up, then the bodies' with each other
fn collideAll(world_level: *Level, meets: contact.Meets, bodies: []const contact.Body, level: u16, found: []contact.Pair, dt: f32) []contact.Pair {
    var count: usize = 0;
    if (world_level.track) |*track| count = contact.collideLevel(bodies, level, meets, track, world_level.surfaces, found, dt).len;
    count += contact.collide(bodies[0..level], meets, found[count..], dt).len;
    return found[0..count];
}


// a DR1 car's ground materials on level, by the track's material index; none without a track
fn dr1Ground(own: []const Material, level: *const Level) ![]dr1_ground.Material {
    if (level.track == null) return &.{};
    const views = try allocator.alloc(Material, level.materials.len);
    defer allocator.free(views);
    sim_model.fitMaterials(.dr1, own, level.materials, views);
    return sim_model.dr1Ground(views);
}

pub const World = struct {
    memory: std.heap.ArenaAllocator, // the slots and the room, sized once
    level: Level = .{},
    slots: []Slot,
    loose: [max_loose]?Free = @splat(null), // outside the snapshot
    loose_props: [max_loose_props]?PropSlot = @splat(null), // outside the snapshot
    hits: []solver.Hit, // of the last step, slot to slot
    hit_count: usize = 0,
    level_hits: []LevelHit, // of the last step, one per slot and surface it met
    level_hit_count: usize = 0,
    prop_hits: []PropHit, // of the last step, a slot against a sleeping prop
    prop_hit_count: usize = 0,
    meets: contact.Meets = .{}, // which kinds collide: the match's setting, not in the snapshot
    car_slots: usize = 0, // the lowest slots, kept for the match's cars: no prop wakes into one; not in the snapshot
    props: Props = .{},
    room: Room,

    // a solve's working room for every body the world can hold: its slots, its loose places, its sleeping props and
    // the level. The contacts are the moving bodies': sleeping props meet nothing but them
    const Room = struct {
        bodies: []contact.Body,
        slot_of: []u32,
        sleeper_of: []u32, // a sleeping prop's body: its prop
        sleeper_boxes: [][2]V3, // per prop, its box where it sleeps; kept as it sleeps, set on a restore
        reaches: [][2]V3, // per moving body, the box it can reach in this step
        rested: []bool, // per slot, pushed off the level or a sleeping prop in the last solve
        loose_rested: [max_loose_props]bool, // per loose prop place, the same in the last loose solve
        loose_place_of: [max_loose_props]u32, // a loose solve's awake loose prop body: its place
        trials: [max_loose_props]body_model.State, // sleeping loose props a loose solve may wake, on copies
        copies: []body_model.State,
        before: []body_model.State, // the moving bodies' states before a solve that woke a prop
        claimed: []bool, // per prop, named once in a snapshot being restored
        found: []contact.Pair,
        hits: []solver.Hit,
        scratch: solver.Scratch,

        fn init(arena: std.mem.Allocator, slot_count: usize, prop_count: usize) !Room {
            const moving = slot_count + max_loose + 2 * max_loose_props + 1; // the trials move too
            const bodies = moving + prop_count;
            const contacts = moving * contacts_per_body;
            return .{
                .bodies = try arena.alloc(contact.Body, bodies),
                .slot_of = try arena.alloc(u32, slot_count),
                .sleeper_of = try arena.alloc(u32, prop_count),
                .sleeper_boxes = try arena.alloc([2]V3, prop_count),
                .reaches = try arena.alloc([2]V3, moving),
                .rested = try arena.alloc(bool, slot_count),
                .loose_rested = @splat(false),
                .loose_place_of = undefined,
                .trials = undefined,
                .copies = try arena.alloc(body_model.State, slot_count),
                .before = try arena.alloc(body_model.State, slot_count),
                .claimed = try arena.alloc(bool, prop_count),
                .found = try arena.alloc(contact.Pair, contacts),
                .hits = try arena.alloc(solver.Hit, contacts),
                .scratch = try .init(arena, contacts, bodies),
            };
        }
    };

    // slot_count open slots, 1 up to max_slot_count
    pub fn init(slot_count: usize) !World {
        std.debug.assert(slot_count > 0 and slot_count <= max_slot_count);
        var memory: std.heap.ArenaAllocator = .init(allocator);
        errdefer memory.deinit();
        const arena = memory.allocator();
        const slots = try arena.alloc(Slot, slot_count);
        @memset(slots, .open);
        const room: Room = try .init(arena, slot_count, 0);
        return .{
            .memory = memory,
            .slots = slots,
            .hits = try arena.alloc(solver.Hit, room.found.len),
            .level_hits = try arena.alloc(LevelHit, room.found.len),
            .prop_hits = try arena.alloc(PropHit, room.found.len),
            .room = room,
        };
    }

    pub fn deinit(world: *World) void {
        for (0..world.slots.len) |slot| if (world.slots[slot] != .open) world.remove(slot);
        for (0..max_loose) |index| if (world.loose[index] != null) world.removeLoose(index);
        world.props.memory.deinit();
        world.level.deinit();
        world.memory.deinit();
    }

    // the level's props, all asleep where props places them; the world takes props. The old props go, awake ones
    // too. On an error nothing changed and props stays the caller's
    pub fn setProps(world: *World, props: Props) !void {
        const room: Room = try .init(world.memory.allocator(), world.slots.len, props.places.len);
        for (world.slots) |*slot| if (slot.* == .prop) {
            slot.* = .open;
        };
        world.loose_props = @splat(null);
        world.props.memory.deinit();
        world.props = props;
        world.room = room;
        world.boxAllSleepers();
    }

    // the box a sleeping prop fills where it sleeps, for the scans of who can reach it
    fn boxSleeper(world: *World, index: u32) void {
        const pose = world.sleepingPose(index) orelse return;
        const model = world.propModel(index);
        world.room.sleeper_boxes[index] = contact.reachBox(.of(model.body.rigid(), model.body.hull, pose, .prop), 0);
    }

    fn boxAllSleepers(world: *World) void {
        for (0..world.props.places.len) |index| world.boxSleeper(@intCast(index));
    }

    // a slot's body in the pairs: a D3 car with a hull, a solid body, an awake prop
    fn pairBody(world: *World, slot: *Slot) ?contact.Body {
        return switch (slot.*) {
            .open, .dr1 => null,
            .d3 => |*d3| if (d3.car.hull) |hull| .of(d3.car.rigid(), hull, &d3.state.body, .car) else null,
            .free => |*free| if (free.rest.asleep) free.contactBody().fixed() else free.contactBody(),
            .hosted => |*hosted| .of(hosted.body.rigid(), hosted.body.hull, &hosted.state, .car),
            .prop => |*prop| .of(world.propModel(prop.index).body.rigid(), world.propModel(prop.index).body.hull, &prop.state, .prop),
        };
    }

    fn propModel(world: *const World, index: u32) PropModel {
        return world.props.models[world.props.model_of[index]];
    }

    // a sleeping prop's pose; null: awake or lost
    pub fn sleepingPose(world: *World, index: u32) ?*body_model.State {
        return switch (world.props.places[index]) {
            .placed => &world.props.placements[index],
            .asleep => |*pose| pose,
            .awake, .loose, .lost, .held => null,
        };
    }

    // the sleeping props a solid body meets: none loose
    fn solidSleepingPose(world: *World, index: u32) ?*body_model.State {
        if (world.propModel(index).loose) return null;
        return world.sleepingPose(index);
    }

    pub const Sleepers = enum { solid, all }; // which sleeping props a gather takes: the solid ones, or loose ones too

    // after bodies[0..count]: the sleeping props of which that a moving one of bodies[0..moving] can reach in the
    // next step, as bodies nothing moves; the new count
    fn gatherSleepers(world: *World, bodies: []contact.Body, moving: usize, count: usize, which: Sleepers, dt: f32) usize {
        const reaches = world.room.reaches[0..moving];
        for (reaches, bodies[0..moving]) |*reach, body| reach.* = contact.reachBox(body, dt);
        var next = count;
        for (world.room.sleeper_boxes, 0..) |box, index| {
            const pose = switch (which) {
                .solid => world.solidSleepingPose(@intCast(index)),
                .all => world.sleepingPose(@intCast(index)),
            } orelse continue;
            for (reaches) |reach| {
                if (!contact.overlaps(reach, box)) continue;
                const model = world.propModel(@intCast(index));
                bodies[next] = contact.Body.of(model.body.rigid(), model.body.hull, pose, .prop).fixed();
                world.room.sleeper_of[next - count] = @intCast(index);
                next += 1;
                break;
            }
        }
        return next;
    }

    // the nearest face along from -> to: the level's triangles met from in front, the slots' bodies and the sleeping
    // props, not the props that are no ground. A level of planes has no faces here; loose bodies are never ground, as they never push a solid body. A tie goes to the
    // level, then the slots, then the props, each by index
    pub fn cast(world: *World, from: V3, to: V3, caster: Caster) ?Cast {
        const ray = to - from;
        var best: ?Cast = null;
        if (world.level.track) |track| if (world.standsOn(caster, .level)) if (track.nearestFrontFace(from, to)) |hit| {
            best = .{ .fraction = hit.fraction, .point = from + ray * vec.splat(hit.fraction), .normal = track.triangles[hit.triangle].normal, .velocity = vec.splat(0), .on = .{ .level = hit.triangle } };
        };
        for (world.slots, 0..) |*slot, slot_index| {
            if (caster == .slot and caster.slot == slot_index) continue; // its own body
            const body = world.pairBody(slot) orelse continue;
            if (!world.standsOn(caster, body.kind)) continue;
            if (slot.* == .prop and !world.propModel(slot.prop.index).ground) continue;
            const face = cast_model.throughBody(body, from, ray) orelse continue;
            if (best != null and face.fraction >= best.?.fraction) continue;
            const point = from + ray * vec.splat(face.fraction);
            best = .{ .fraction = face.fraction, .point = point, .normal = face.normal, .velocity = body_model.pointVelocity(body.state.*, point), .on = .{ .slot = @intCast(slot_index) } };
        }
        if (!world.standsOn(caster, .prop)) return best;
        const reach: [2]V3 = .{ @min(from, to), @max(from, to) };
        for (world.room.sleeper_boxes, 0..) |box, index| {
            if (!contact.overlaps(reach, box)) continue;
            const pose = world.sleepingPose(@intCast(index)) orelse continue;
            const model = world.propModel(@intCast(index));
            if (!model.ground or model.loose) continue;
            const face = cast_model.throughBody(.of(model.body.rigid(), model.body.hull, pose, .prop), from, ray) orelse continue;
            if (best != null and face.fraction >= best.?.fraction) continue;
            best = .{ .fraction = face.fraction, .point = from + ray * vec.splat(face.fraction), .normal = face.normal, .velocity = vec.splat(0), .on = .{ .prop = @intCast(index) } };
        }
        return best;
    }

    // what a body at pose would touch as the body in slot does, from all but that slot: the level's triangles, the
    // other slots' bodies and the sleeping props, out to what its motion can close in the step. Nothing moves or
    // wakes. When out is full, the ones found first
    pub fn touches(world: *World, slot: usize, body: FreeBody, pose: body_model.State, out: []Touch, dt: f32) []Touch {
        var state = pose;
        const bodies = world.room.bodies;
        const slot_of = world.room.slot_of;
        bodies[0] = .of(body.rigid(), body.hull, &state, slotKind(world.slots[slot]));
        var count: usize = 1;
        for (world.slots, 0..) |*other, other_index| {
            if (other_index == slot) continue;
            bodies[count] = world.pairBody(other) orelse continue;
            slot_of[count] = @intCast(other_index);
            count += 1;
        }
        const moving = count;
        count = world.gatherSleepers(bodies, 1, count, .solid, dt);
        const found = world.room.found;
        var level_count: usize = 0;
        if (world.level.track) |*track| {
            const pair = [2]contact.Body{ bodies[0], world.level.body() };
            level_count = contact.collideLevel(&pair, 1, world.meets, track, world.level.surfaces, found, dt).len;
        }
        const pairs = found[0 .. level_count + contact.collideWith(bodies[0..count], world.meets, found[level_count..], dt).len];
        const written = @min(pairs.len, out.len);
        for (pairs[0..written], out[0..written], 0..) |pair, *touch, index| {
            const point = pair.contact.point;
            touch.* = .{ .point = point, .normal = pair.contact.normal, .depth = pair.contact.depth, .velocity = vec.splat(0), .on = undefined };
            if (index < level_count) {
                touch.on = .{ .level = pair.second_piece };
            } else if (pair.second < moving) {
                touch.on = .{ .slot = slot_of[pair.second] };
                touch.velocity = body_model.pointVelocity(bodies[pair.second].state.*, point);
            } else {
                touch.on = .{ .prop = world.room.sleeper_of[pair.second - moving] };
            }
        }
        return out[0..written];
    }

    // a slot's car stands only on the kinds its kind meets
    fn standsOn(world: *const World, caster: Caster, kind: contact.Kind) bool {
        return switch (caster) {
            .any => true,
            .slot => |slot| world.meets.between(slotKind(world.slots[slot]), kind),
        };
    }

    fn wakes(world: *const World, index: u32, impulse: f32) bool {
        const model = world.propModel(index);
        return model.settle.wakes(model.body.mass, impulse);
    }

    // a solid body asleep in the slot that the push wakes; true: it woke
    fn wakeSolid(world: *World, slot: usize, impulse: f32) bool {
        const free = switch (world.slots[slot]) {
            .free => |*free| free,
            else => return false,
        };
        if (!free.rest.asleep or !free.settle.wakes(free.body.mass, impulse)) return false;
        free.rest = .{};
        return true;
    }

    fn asleepSolid(world: *const World, slot: usize) bool {
        return switch (world.slots[slot]) {
            .free => |free| free.rest.asleep,
            else => false,
        };
    }

    // a sleeping prop into the lowest open slot past the cars' kept ones, falling as the others did this step; false:
    // no slot open, it stays asleep and a static for this contact
    fn wake(world: *World, index: u32, dt: f32) bool {
        const slot = world.openPropSlot() orelse return false;
        var prop: PropSlot = .{ .index = index, .state = world.sleepingPose(index).?.*, .still = 0 };
        prop.fall(dt);
        world.slots[slot] = .{ .prop = prop };
        world.props.places[index] = .{ .awake = @intCast(slot) };
        return true;
    }

    fn openPropSlot(world: *const World) ?usize {
        return for (world.slots[world.car_slots..], world.car_slots..) |slot, slot_index| {
            if (slot == .open) break slot_index;
        } else null;
    }

    // where a restore puts a prop the snapshot does not name
    fn startPlace(world: *const World, index: usize) PropPlace {
        return if (index < world.props.placements.len) .placed else .held;
    }

    // props held off the level, one per model, after the props there are; the first one's index. The models' hulls
    // are the props' memory's. On an error nothing changed
    pub fn addHeldProps(world: *World, models: []const PropModel) !u32 {
        const arena = world.props.memory.allocator();
        const old = world.props;
        const count = old.places.len + models.len;
        const room: Room = try .init(world.memory.allocator(), world.slots.len, count);
        const all_models = try arena.alloc(PropModel, old.models.len + models.len);
        const model_of = try arena.alloc(u32, count);
        const places = try arena.alloc(PropPlace, count);
        @memcpy(all_models[0..old.models.len], old.models);
        @memcpy(all_models[old.models.len..], models);
        @memcpy(model_of[0..old.places.len], old.model_of);
        for (model_of[old.places.len..], old.models.len..) |*model, index| model.* = @intCast(index);
        @memcpy(places[0..old.places.len], old.places);
        @memset(places[old.places.len..], .held);
        world.props.models = all_models;
        world.props.model_of = model_of;
        world.props.places = places;
        world.room = room;
        world.boxAllSleepers();
        return @intCast(old.places.len);
    }

    // a held prop awake at state in the lowest open slot past the cars' kept ones; false, and it stays held: no slot
    // open
    pub fn releaseProp(world: *World, index: u32, state: body_model.State) bool {
        const slot = world.openPropSlot() orelse return false;
        world.slots[slot] = .{ .prop = .{ .index = index, .state = state, .still = 0 } };
        world.props.places[index] = .{ .awake = @intCast(slot) };
        return true;
    }

    // an awake prop fallen lost_depth under the track's lowest corner; a level of planes holds every prop
    fn fellOff(world: *const World, state: body_model.State) bool {
        const track = world.level.track orelse return false;
        const lowest = track.lowest orelse return false;
        return state.position[2] < lowest - lost_depth;
    }

    fn lose(world: *World, slot: usize) void {
        world.props.places[world.slots[slot].prop.index] = .lost;
        world.slots[slot] = .open;
    }

    // a woken prop that has kept still long enough on something nothing moves sleeps again where it is
    fn settle(world: *World, slot: usize, dt: f32) void {
        const prop = &world.slots[slot].prop;
        const rule = switch (world.propModel(prop.index).settle) {
            .never => return,
            .after => |rule| rule,
        };
        const state = prop.state;
        prop.still = if (Settle.slow(rule, state) and world.room.rested[slot]) prop.still + dt else 0;
        if (prop.still <= rule.delay) return;
        var pose = state;
        pose.velocity = @splat(0);
        pose.angular_velocity = @splat(0);
        world.props.places[prop.index] = .{ .asleep = pose };
        world.boxSleeper(prop.index);
        world.slots[slot] = .open;
    }

    // a solid body that has kept still long enough on something nothing moves sleeps where it lies, keeping its slot
    fn settleSolid(world: *World, slot: usize, dt: f32) void {
        const free = &world.slots[slot].free;
        const rule = switch (free.settle) {
            .never => return,
            .after => |rule| rule,
        };
        free.rest.still = if (Settle.slow(rule, free.state) and world.room.rested[slot]) free.rest.still + dt else 0;
        if (free.rest.still <= rule.delay) return;
        free.state.velocity = @splat(0);
        free.state.angular_velocity = @splat(0);
        free.rest = .{ .asleep = true };
    }

    // a D3 car at rest at the pose in an open slot; the slot owns files
    pub fn addD3(world: *World, slot: usize, car: Car, files: std.heap.ArenaAllocator, pose: body_model.State) void {
        var state: force.State = .{ .body = pose, .engine = .{ .rate = car.engine.idle, .mean = car.engine.idle } };
        force.rest(car, &state);
        world.slots[slot] = .{ .d3 = .{ .car = car, .state = state, .files = files } };
    }

    // a solid body in an open slot
    pub fn addFree(world: *World, slot: usize, free: Free) void {
        world.slots[slot] = .{ .free = free };
    }

    // a car its host steps, in an open slot
    pub fn addHosted(world: *World, slot: usize, car: Free) void {
        world.slots[slot] = .{ .hosted = car };
    }

    // a loose body in an open place
    pub fn addLoose(world: *World, index: usize, free: Free) void {
        world.loose[index] = free;
    }

    pub fn removeLoose(world: *World, index: usize) void {
        if (world.loose[index]) |*free| free.files.deinit();
        world.loose[index] = null;
    }

    // a DR1 car at rest at the pose, undamaged, in an open slot, at the level's sea level; the slot owns files
    pub fn addDr1(world: *World, slot: usize, car: Car, materials: []const Material, files: std.heap.ArenaAllocator, pose: [4][4]f32) !void {
        const track_materials = try dr1Ground(materials, &world.level);
        const state = spec.init(car, pose, spec.seaLevelRaw(world.level.sea_level), spec.undamaged);
        world.slots[slot] = .{ .dr1 = .{ .car = car, .game = .{ .state = state, .track_materials = track_materials }, .materials = materials, .files = files } };
    }

    // a D3 level; the DR1 cars fit to it. On an error the old level and its fits stay
    pub fn loadTrack(world: *World, jpk_path: [*:0]const u8, materials_path: [*:0]const u8) !void {
        var next: Level = .{};
        errdefer next.deinit();
        try next.load(jpk_path, materials_path, .d3);
        try world.setLevel(next);
    }

    // a level handed over as triangles (Level.setTriangles). On an error the old level stays
    pub fn setTriangles(world: *World, triangles: []const mesh_model.Triangle, surfaces: []const contact.Surface) !void {
        var next: Level = .{};
        errdefer next.deinit();
        try next.setTriangles(triangles, surfaces);
        try world.setLevel(next);
    }

    // a D3 or DR1 car in a slot: their wheels read a track's materials
    pub fn hasGameWheels(world: *const World) bool {
        for (world.slots) |slot| switch (slot) {
            .open, .free, .prop, .hosted => {},
            .d3, .dr1 => return true,
        };
        return false;
    }

    // the world takes level, and the DR1 cars fit to it; on an error nothing changed and level stays the caller's.
    // A level with no tyres for the D3 and DR1 wheels is refused while one of their cars is in
    pub fn setLevel(world: *World, level: Level) !void {
        if (level.tyres == .own and world.hasGameWheels()) return error.CarsNeedTyres;
        const fits = try allocator.alloc([]dr1_ground.Material, world.slots.len);
        defer allocator.free(fits);
        @memset(fits, &.{});
        errdefer for (fits) |fit| allocator.free(fit);
        for (world.slots, fits) |slot, *fit| switch (slot) {
            .open, .d3, .free, .prop, .hosted => {},
            .dr1 => |dr1| fit.* = try dr1Ground(dr1.materials, &level),
        };
        world.level.deinit();
        world.level = level;
        for (world.slots, fits) |*slot, fit| switch (slot.*) {
            .open, .d3, .free, .prop, .hosted => {},
            .dr1 => |*dr1| {
                allocator.free(dr1.game.track_materials);
                dr1.game.track_materials = fit;
                dr1.game.state.sea_level_raw = spec.seaLevelRaw(level.sea_level);
                dr1.game.state.aerodynamics.sea_level_raw = dr1.game.state.sea_level_raw;
            },
        };
    }

    pub fn remove(world: *World, slot: usize) void {
        switch (world.slots[slot]) {
            .open => {},
            .d3 => |*d3| d3.files.deinit(),
            .dr1 => |*dr1| {
                allocator.free(dr1.game.track_materials);
                dr1.files.deinit();
            },
            .free, .hosted => |*free| free.files.deinit(),
            .prop => |prop| { // asleep where it is
                var pose = prop.state;
                pose.velocity = @splat(0);
                pose.angular_velocity = @splat(0);
                world.props.places[prop.index] = .{ .asleep = pose };
                world.boxSleeper(prop.index);
            },
        }
        world.slots[slot] = .open;
    }

    // each body's own step in slot order (a car's vehicle step, a solid body's fall; a hosted car's host stepped it); then one solve over every
    // contact, the level's and the pairs', so a body held between a wall and another is solved against both; then the
    // solid bodies move and the still props sleep. The loose bodies are not stepped: a rollback steps again, they are
    // not in it (stepLoose)
    pub fn step(world: *World, inputs: []const Input, dt: f32) void {
        std.debug.assert(inputs.len == world.slots.len);
        for (world.slots, inputs) |*slot, input| switch (slot.*) {
            .open => {},
            .d3 => |*d3| sim_model.stepD3Vehicle(d3.car, &d3.state, &world.level, input, dt),
            .dr1 => |*dr1| if (world.level.track) |*track| dr1.game.step(dr1.car, track, input, dt), // DR1 needs a mesh
            .free => |*free| if (!free.rest.asleep) free.fall(dt),
            .prop => |*prop| prop.fall(dt),
            .hosted => {},
        };
        world.collideSolid(dt);
        for (world.slots, 0..) |*slot, slot_index| switch (slot.*) {
            .open, .d3, .dr1, .hosted => {},
            .free => |*free| if (!free.rest.asleep) {
                free.move(dt);
                world.settleSolid(slot_index, dt);
            },
            .prop => |*prop| {
                prop.move(dt);
                if (world.fellOff(prop.state)) world.lose(slot_index) else world.settle(slot_index, dt);
            },
        };
    }

    // once a real step, after step: the loose bodies and loose props against the level, each other and the solid
    // ones; then the still loose props sleep and the fallen ones are lost
    pub fn stepLoose(world: *World, dt: f32) void {
        for (&world.loose) |*place| if (place.*) |*free| free.fall(dt);
        for (&world.loose_props) |*place| if (place.*) |*prop| prop.fall(dt);
        world.collideLoose(dt);
        for (&world.loose) |*place| if (place.*) |*free| free.move(dt);
        for (&world.loose_props, 0..) |*place, place_index| if (place.*) |*prop| {
            prop.move(dt);
            if (world.fellOff(prop.state)) {
                world.props.places[prop.index] = .lost;
                place.* = null;
            } else world.settleLoose(place_index, dt);
        };
    }

    // a sleeping loose prop into the lowest open loose place, at its state after the push; false: none open
    fn wakeLoose(world: *World, index: u32, state: body_model.State) bool {
        const place = for (world.loose_props, 0..) |place, place_index| {
            if (place == null) break place_index;
        } else return false;
        world.loose_props[place] = .{ .index = index, .state = state, .still = 0 };
        world.props.places[index] = .{ .loose = @intCast(place) };
        return true;
    }

    // as settle, for a loose prop in its place
    fn settleLoose(world: *World, place: usize, dt: f32) void {
        const prop = &world.loose_props[place].?;
        const rule = switch (world.propModel(prop.index).settle) {
            .never => return,
            .after => |rule| rule,
        };
        prop.still = if (Settle.slow(rule, prop.state) and world.room.loose_rested[place]) prop.still + dt else 0;
        if (prop.still <= rule.delay) return;
        var pose = prop.state;
        pose.velocity = @splat(0);
        pose.angular_velocity = @splat(0);
        world.props.places[prop.index] = .{ .asleep = pose };
        world.boxSleeper(prop.index);
        world.loose_props[place] = null;
    }

    // the slots' bodies against the level, each other and the sleeping props they reach, in one solve. A sleeping
    // prop the solve pushed hard enough wakes; then the moving bodies go back to where they were before it, and the contacts are
    // found and solved again with it awake, so it meets the level and its neighbours, which may wake in turn. A body
    // only near a sleeping prop, or resting against it, leaves it asleep. The hits kept by slot
    fn collideSolid(world: *World, dt: f32) void {
        const bodies = world.room.bodies;
        const slot_of = world.room.slot_of;
        var count: usize = 0;
        var moving: usize = undefined;
        var hits: []solver.Hit = undefined;
        while (true) {
            count = 0;
            for (world.slots, 0..) |*slot, slot_index| {
                bodies[count] = world.pairBody(slot) orelse continue;
                slot_of[count] = @intCast(slot_index);
                world.room.before[count] = bodies[count].state.*;
                count += 1;
            }
            moving = count;
            count = world.gatherSleepers(bodies, moving, count, .solid, dt);
            bodies[count] = world.level.body();
            const pairs = collideAll(&world.level, world.meets, bodies[0 .. count + 1], @intCast(count), world.room.found, dt);
            hits = solver.solve(bodies[0 .. count + 1], pairs, dt, world.room.scratch, world.room.hits);
            var woke = false;
            for (hits) |hit| {
                if (hit.second < moving) {
                    if (world.wakeSolid(slot_of[hit.first], hit.impulse) or world.wakeSolid(slot_of[hit.second], hit.impulse)) woke = true;
                    continue;
                }
                if (hit.second >= count) continue;
                const index = world.room.sleeper_of[hit.second - moving];
                if (world.props.places[index] != .awake and world.wakes(index, hit.impulse) and world.wake(index, dt)) woke = true;
            }
            if (!woke) break;
            for (bodies[0..moving], world.room.before[0..moving]) |body, state| body.state.* = state;
        }
        world.hit_count = 0;
        world.level_hit_count = 0;
        world.prop_hit_count = 0;
        @memset(world.room.rested, false);
        for (hits) |hit| {
            // the level, a sleeping prop or a solid body asleep
            if (hit.second >= moving or world.asleepSolid(slot_of[hit.second])) world.room.rested[slot_of[hit.first]] = true;
            if (hit.second == count) {
                world.level_hits[world.level_hit_count] = .{ .slot = slot_of[hit.first], .impulse = hit.impulse, .speed = hit.speed, .point = hit.point, .normal = hit.normal };
                world.level_hit_count += 1;
                continue;
            }
            if (hit.second >= moving) {
                const prop = world.room.sleeper_of[hit.second - moving];
                world.prop_hits[world.prop_hit_count] = .{ .slot = slot_of[hit.first], .prop = prop, .impulse = hit.impulse, .speed = hit.speed, .point = hit.point, .normal = hit.normal };
                world.prop_hit_count += 1;
                continue;
            }
            var slot_hit = hit;
            slot_hit.first = slot_of[hit.first];
            slot_hit.second = slot_of[hit.second];
            world.hits[world.hit_count] = slot_hit;
            world.hit_count += 1;
        }
    }

    // the loose bodies and awake loose props against the level, each other, the solid ones and the sleeping props, in
    // one solve. The solid ones are fixed copies: no push reaches them, and nothing here can change their states. The
    // sleeping loose props any of them can reach join on copies of their poses, as many as loose places are open, by
    // index; one the solve pushed harder than its sleep speed wakes into a place, the others stay where they lie.
    // The hits are not kept
    fn collideLoose(world: *World, dt: f32) void {
        const bodies = world.room.bodies;
        const copies = world.room.copies;
        var count: usize = 0;
        for (&world.loose) |*place| if (place.*) |*free| {
            bodies[count] = free.contactBody();
            count += 1;
        };
        const free_count = count;
        for (&world.loose_props, 0..) |*place, place_index| if (place.*) |*prop| {
            const model = world.propModel(prop.index);
            bodies[count] = .of(model.body.rigid(), model.body.hull, &prop.state, .prop);
            world.room.loose_place_of[count - free_count] = @intCast(place_index);
            count += 1;
        };
        const loose_count = count;
        for (world.slots) |*slot| {
            var solid = world.pairBody(slot) orelse continue;
            const copy = &copies[count - loose_count];
            copy.* = solid.state.*;
            solid.state = copy;
            bodies[count] = solid.fixed();
            count += 1;
        }
        const moving = count;
        if (moving == 0) return;
        count = world.gatherSleepers(bodies, moving, count, .all, dt);
        var open: usize = 0;
        for (world.loose_props) |place| open += @intFromBool(place == null);
        var trial_count: usize = 0;
        for (bodies[moving..count], moving..) |*body, body_index| {
            if (trial_count == open) break;
            const index = world.room.sleeper_of[body_index - moving];
            const model = world.propModel(index);
            if (!model.loose) continue;
            world.room.trials[trial_count] = body.state.*;
            body.* = .of(model.body.rigid(), model.body.hull, &world.room.trials[trial_count], .prop);
            trial_count += 1;
        }
        if (loose_count == 0 and trial_count == 0) return;
        bodies[count] = world.level.body();
        const pairs = collideAll(&world.level, world.meets, bodies[0 .. count + 1], @intCast(count), world.room.found, dt);
        const hits = solver.solve(bodies[0 .. count + 1], pairs, dt, world.room.scratch, world.room.hits);
        @memset(&world.room.loose_rested, false);
        for (hits) |hit| {
            // a loose prop resting on the level or a sleeping prop
            if (hit.first >= free_count and hit.first < loose_count and hit.second >= moving) world.room.loose_rested[world.room.loose_place_of[hit.first - free_count]] = true;
            for ([2]u32{ hit.first, hit.second }) |side| {
                if (side < moving or side >= count) continue;
                const index = world.room.sleeper_of[side - moving];
                if (world.props.places[index] == .loose or !world.propModel(index).loose) continue;
                if (world.wakes(index, hit.impulse)) _ = world.wakeLoose(index, bodies[side].state.*);
            }
        }
    }

    pub fn snapshotSize(world: *const World) u32 {
        var size: u32 = 0;
        for (world.slots) |slot| size += 1 + stateSize(slot);
        return size + 4 + world.movedCount() * moved_size + 4 + world.lostCount() * lost_size;
    }

    // per slot its kind, a byte, then its state; then the props asleep where they were moved to, a count and each
    // one's index and pose, by index; then the lost props, a count and each one's index, by index. The props asleep
    // where placed are not in it. out.len: snapshotSize
    pub fn snapshot(world: *const World, out: []u8) void {
        var cursor = out.ptr;
        for (world.slots) |*slot| save(slot, &cursor);
        var count = world.movedCount();
        pack.move(&count, &cursor, .save);
        for (world.props.places, 0..) |*place, index| if (world.inRollback(@intCast(index))) switch (place.*) {
            .placed, .awake, .loose, .lost, .held => {},
            .asleep => |*pose| saveMoved(@intCast(index), pose, &cursor),
        };
        count = world.lostCount();
        pack.move(&count, &cursor, .save);
        for (world.props.places, 0..) |place, index| if (place == .lost and world.inRollback(@intCast(index))) saveLost(@intCast(index), &cursor);
    }

    // a solid prop's place is in the snapshot; a loose one's never
    fn inRollback(world: *const World, index: u32) bool {
        return !world.propModel(index).loose;
    }

    fn movedCount(world: *const World) u32 {
        var count: u32 = 0;
        for (world.props.places, 0..) |place, index| count += @intFromBool(place == .asleep and world.inRollback(@intCast(index)));
        return count;
    }

    fn lostCount(world: *const World) u32 {
        var count: u32 = 0;
        for (world.props.places, 0..) |place, index| count += @intFromBool(place == .lost and world.inRollback(@intCast(index)));
        return count;
    }

    fn save(slot: *const Slot, cursor: *[*]u8) void {
        cursor.*[0] = @backingInt(std.meta.activeTag(slot.*));
        cursor.* += 1;
        switch (slot.*) {
            .open => {},
            .d3 => |*d3| pack.move(&d3.state, cursor, .save),
            .dr1 => |*dr1| pack.move(&dr1.game.state, cursor, .save),
            .free => |*free| {
                pack.move(&free.state, cursor, .save);
                pack.move(&free.rest, cursor, .save);
            },
            .hosted => |*hosted| pack.move(&hosted.state, cursor, .save),
            .prop => |*prop| pack.move(prop, cursor, .save),
        }
    }

    fn saveMoved(index: u32, pose: *const body_model.State, cursor: *[*]u8) void {
        var named = index;
        pack.move(&named, cursor, .save);
        pack.move(pose, cursor, .save);
    }

    fn saveLost(index: u32, cursor: *[*]u8) void {
        var named = index;
        pack.move(&named, cursor, .save);
    }

    // false, and nothing changed: the bytes not one whole snapshot, a car or solid body's slot taken or open
    // otherwise than in it, or a prop past the props or named twice. A slot may be open in one and hold a prop in
    // the other: the sim fills and empties those, so a rollback crosses wakes and sleeps
    pub fn restore(world: *World, source: []const u8) bool {
        if (!world.restorable(source)) return false;
        var cursor = source.ptr;
        for (world.props.places, 0..) |*place, index| if (world.inRollback(@intCast(index))) {
            place.* = world.startPlace(index);
        };
        for (world.slots, 0..) |*slot, slot_index| {
            const kind = std.enums.fromInt(Kind, cursor[0]).?; // restorable checked it
            cursor += 1;
            switch (kind) {
                .open => slot.* = .open,
                .d3 => pack.move(&slot.d3.state, &cursor, .load),
                .dr1 => pack.move(&slot.dr1.game.state, &cursor, .load),
                .free => {
                    pack.move(&slot.free.state, &cursor, .load);
                    pack.move(&slot.free.rest, &cursor, .load);
                },
                .hosted => pack.move(&slot.hosted.state, &cursor, .load),
                .prop => {
                    var prop: PropSlot = undefined;
                    pack.move(&prop, &cursor, .load);
                    slot.* = .{ .prop = prop };
                    world.props.places[prop.index] = .{ .awake = @intCast(slot_index) };
                },
            }
        }
        var count: u32 = undefined;
        pack.move(&count, &cursor, .load);
        for (0..count) |_| {
            var index: u32 = undefined;
            var pose: body_model.State = undefined;
            pack.move(&index, &cursor, .load);
            pack.move(&pose, &cursor, .load);
            world.props.places[index] = .{ .asleep = pose };
        }
        pack.move(&count, &cursor, .load);
        for (0..count) |_| {
            var index: u32 = undefined;
            pack.move(&index, &cursor, .load);
            world.props.places[index] = .lost;
        }
        world.boxAllSleepers();
        return true;
    }

    fn restorable(world: *World, source: []const u8) bool {
        @memset(world.room.claimed, false);
        var cursor = source.ptr;
        const end = source.ptr + source.len;
        for (world.slots) |slot| {
            if (cursor == end) return false;
            const kind = std.enums.fromInt(Kind, cursor[0]) orelse return false;
            const own = std.meta.activeTag(slot);
            const swaps = (kind == .open or kind == .prop) and (own == .open or own == .prop);
            if (kind != own and !swaps) return false;
            cursor += 1;
            const size = switch (kind) {
                .open => 0,
                .d3 => d3_size,
                .dr1 => dr1_size,
                .free => solid_size,
                .hosted => free_size,
                .prop => prop_size,
            };
            if (end - cursor < size) return false;
            const state_start = cursor;
            const fits = switch (kind) {
                .open => true,
                .d3 => pack.fits(force.State, &cursor),
                .dr1 => pack.fits(dr1_car.State, &cursor),
                .free => pack.fits(body_model.State, &cursor) and pack.fits(Rest, &cursor),
                .hosted => pack.fits(body_model.State, &cursor),
                .prop => pack.fits(PropSlot, &cursor) and world.claim(std.mem.readInt(u32, state_start[0..4], .little)),
            };
            if (!fits) return false; // an enum's bytes name no tag
        }
        if (end - cursor < 4) return false;
        const moved = std.mem.readInt(u32, cursor[0..4], .little);
        cursor += 4;
        if (moved > world.props.places.len or end - cursor < moved * moved_size) return false;
        if (!world.claimRun(&cursor, moved, moved_size)) return false;
        if (end - cursor < 4) return false;
        const lost = std.mem.readInt(u32, cursor[0..4], .little);
        cursor += 4;
        if (lost > world.props.places.len or end - cursor != lost * lost_size) return false;
        return world.claimRun(&cursor, lost, lost_size);
    }

    // count props named at the cursor, each record size bytes after its index: false when not by index, once each
    fn claimRun(world: *World, cursor: *[*]const u8, count: u32, size: u32) bool {
        var last: ?u32 = null;
        for (0..count) |_| {
            const index = std.mem.readInt(u32, cursor.*[0..4], .little);
            if (last != null and index <= last.?) return false;
            if (!world.claim(index)) return false;
            last = index;
            cursor.* += size;
        }
        return true;
    }

    // a prop a snapshot names: false when past the props, loose or named before
    fn claim(world: *World, index: u32) bool {
        if (index >= world.props.places.len or world.room.claimed[index] or !world.inRollback(index)) return false;
        world.room.claimed[index] = true;
        return true;
    }

    // over the snapshot's bytes, a slot and then a moved prop at a time
    pub fn hash(world: *const World) u64 {
        var hasher: std.hash.Wyhash = .init(0);
        var bytes: [max_slot_size]u8 = undefined;
        for (world.slots) |*slot| {
            var cursor: [*]u8 = &bytes;
            save(slot, &cursor);
            hasher.update(bytes[0 .. 1 + stateSize(slot.*)]);
        }
        var count = world.movedCount();
        var cursor: [*]u8 = &bytes;
        pack.move(&count, &cursor, .save);
        hasher.update(bytes[0..4]);
        for (world.props.places, 0..) |*place, index| if (world.inRollback(@intCast(index))) switch (place.*) {
            .placed, .awake, .loose, .lost, .held => {},
            .asleep => |*pose| {
                cursor = &bytes;
                saveMoved(@intCast(index), pose, &cursor);
                hasher.update(bytes[0..moved_size]);
            },
        };
        count = world.lostCount();
        cursor = &bytes;
        pack.move(&count, &cursor, .save);
        hasher.update(bytes[0..4]);
        for (world.props.places, 0..) |place, index| if (place == .lost and world.inRollback(@intCast(index))) {
            cursor = &bytes;
            saveLost(@intCast(index), &cursor);
            hasher.update(bytes[0..lost_size]);
        };
        return hasher.final();
    }
};

comptime {
    std.debug.assert(@backingInt(Kind.open) == 0 and @backingInt(Kind.d3) == 1 and @backingInt(Kind.dr1) == 2 and @backingInt(Kind.free) == 3 and @backingInt(Kind.prop) == 4 and @backingInt(Kind.hosted) == 5); // the snapshot's kind bytes
}
