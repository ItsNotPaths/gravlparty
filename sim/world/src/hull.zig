// A body's shape as the world and the games' hull paths meet it: convex pieces with a margin
const vec = @import("vec.zig");
const V3 = vec.V3;
const Real = vec.Real;

pub const Piece = []const V3; // the corners of a convex shape, body frame

// (hole crush-speed :tags world :sev tune) one value for every game's hulls, tuned on RBR's Xsara at 50 mph and 45 degrees
pub const default_crush_speed = 5.0; // m/s

pub const Hull = struct {
    pieces: []const Piece,
    margin: Real, // m the shapes reach past their corners
    friction: Real, // the body material; the track's joins it in a geometric mean
    softness: Real, // N s/m: the normal impulse per m of depth that a contact may give [stub]
    impact_softness: ?[]const Real = null, // the softness divides by this, by impact speed in steps of 10 mph; null: 1
    crush_speed: Real = default_crush_speed, // m/s closing past which the body gives way and slides; infinite: rigid
};

pub const Contact = struct { point: V3, normal: V3, depth: Real, piece: u16 = 0 }; // normal: the way out for the car

pub const track_margin = 0.02; // shape+0xd8 of a track triangle, 0xfb49e8
