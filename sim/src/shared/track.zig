// A game's track: the world's mesh of its triangles and the materials they name, as the cars' steps read them
// (sim.zig Sim.fitLevel)
const std = @import("std");
const world = @import("world");
const Material = @import("../material.zig").Material;

const V3 = world.vec.V3;
const Mesh = world.mesh.Mesh;
pub const Triangle = world.mesh.Triangle;
pub const Edge = world.mesh.Edge;

pub const Hit = struct { fraction: f32, normal: V3, material: *const Material }; // t along from -> to

pub const Track = struct {
    mesh: Mesh,
    materials: []Material, // by a triangle's material index
    allocator: std.mem.Allocator, // holds materials

    pub fn init(allocator: std.mem.Allocator, triangles: []const Triangle, materials: []const Material) !Track {
        var mesh: Mesh = try .init(allocator, triangles);
        errdefer mesh.deinit();
        return .{ .mesh = mesh, .materials = try allocator.dupe(Material, materials), .allocator = allocator };
    }

    pub fn deinit(track: *Track) void {
        track.mesh.deinit();
        track.allocator.free(track.materials);
    }

    // 0x7e9340 without the quadtree: the nearest hit over the whole ray; the lower triangle index wins a tie
    pub fn raycast(track: Track, from: V3, to: V3) ?Hit {
        const chosen = track.mesh.nearestFace(from, to) orelse return null;
        const triangle = track.mesh.triangles[chosen.triangle];
        return .{ .fraction = chosen.fraction, .normal = triangle.normal, .material = &track.materials[triangle.material] };
    }

    // a flat 100 m TSD* square around the origin, for tests
    pub fn testQuad(allocator: std.mem.Allocator) !Track {
        const materials = [_]Material{@import("ground.zig").plain};
        const quad = [2]Triangle{
            .fromCorners(.{ .{ -50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, 50, 0 } }, 0),
            .fromCorners(.{ .{ 50, 50, 0 }, .{ -50, -50, 0 }, .{ 50, -50, 0 } }, 0),
        };
        return init(allocator, &quad, &materials);
    }
};
