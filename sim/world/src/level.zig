// The world's level: triangles nothing moves, each with the surface a hull meets on it (ws.md, workstream S)
const body_model = @import("body.zig");
const mesh_model = @import("mesh.zig");
const Mesh = mesh_model.Mesh;
const contact = @import("contact.zig");
const allocator = @import("abi.zig").allocator;

// a level's triangles and surfaces built apart from any world, so on any thread: the mesh is the long part
pub const Build = struct {
    mesh: Mesh,
    surfaces: []contact.Surface,

    // copies of triangles and surfaces
    pub fn init(triangles: []const mesh_model.Triangle, surfaces: []const contact.Surface) !Build {
        var mesh = try Mesh.init(allocator, triangles);
        errdefer mesh.deinit();
        return .{ .mesh = mesh, .surfaces = try allocator.dupe(contact.Surface, surfaces) };
    }

    pub fn deinit(build: *Build) void {
        build.mesh.deinit();
        allocator.free(build.surfaces);
    }
};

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
        level.install(try Build.init(triangles, surfaces));
    }

    // a built level in place of the last, which is freed; the build is the level's after
    pub fn install(level: *Level, build: Build) void {
        level.deinit();
        level.mesh = build.mesh;
        level.surfaces = build.surfaces;
    }

    pub fn deinit(level: *Level) void {
        if (level.mesh) |*mesh| mesh.deinit();
        allocator.free(level.surfaces);
        level.mesh = null;
        level.surfaces = &.{};
    }
};
