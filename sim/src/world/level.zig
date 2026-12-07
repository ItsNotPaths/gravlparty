// The world's level: triangles nothing moves, each with the surface a hull meets on it (ws.md, workstream S)
const body_model = @import("../shared/body.zig");
const mesh_model = @import("../shared/mesh.zig");
const Mesh = mesh_model.Mesh;
const contact = @import("contact.zig");
const allocator = @import("../sim.zig").allocator;

pub const Level = struct {
    mesh: ?Mesh = null, // a triangle's material indexes surfaces; null: no level, nothing to meet
    surfaces: []contact.Surface = &.{},
    pose: body_model.State = contact.still, // of the level as a body: the world frame; nothing moves it

    // the level as a body in a solve: no mass, still
    pub fn body(level: *Level) contact.Body {
        return contact.levelBody(&level.pose);
    }

    // copies of triangles and surfaces
    pub fn setTriangles(level: *Level, triangles: []const mesh_model.Triangle, surfaces: []const contact.Surface) !void {
        var mesh = try Mesh.init(allocator, triangles, &.{});
        errdefer mesh.deinit();
        const own = try allocator.dupe(contact.Surface, surfaces);
        level.deinit();
        level.mesh = mesh;
        level.surfaces = own;
    }

    pub fn deinit(level: *Level) void {
        if (level.mesh) |*mesh| mesh.deinit();
        allocator.free(level.surfaces);
        level.mesh = null;
        level.surfaces = &.{};
    }
};
