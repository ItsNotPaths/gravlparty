// The parts that tests/seats.zig checks: D3 and DR1 cars in a Sim's seats, sharing its world
pub const sim = @import("sim.zig");
pub const world = @import("world");
pub const exports = world.exports;
pub const pack = world.pack;
pub const contact = world.contact;
pub const body = world.body;
pub const track = @import("shared/track.zig");
pub const material = @import("material.zig");
pub const zon = @import("zon.zig");
