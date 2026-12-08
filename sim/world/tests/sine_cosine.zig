// The world's sin and cos give musl 1.2.5's own bits: "function input input output" in hex, the second input unused.
// sim/libm's Odin port tests against the same file.
const std = @import("std");
const sine_cosine = @import("world").sine_cosine;

test "sin and cos give musl's bits" {
    var lines = std.mem.tokenizeScalar(u8, @embedFile("musl_sine_cosine.txt"), '\n');
    var count: usize = 0;
    while (lines.next()) |line| {
        var fields = std.mem.tokenizeScalar(u8, line, ' ');
        const name = fields.next() orelse return error.MalformedVector;
        const input = try std.fmt.parseInt(u64, fields.next() orelse return error.MalformedVector, 16);
        _ = fields.next() orelse return error.MalformedVector;
        const want = try std.fmt.parseInt(u64, fields.next() orelse return error.MalformedVector, 16);
        const wide = std.mem.endsWith(u8, name, "_f64");
        const got = try run(name, input);
        if (!same(got, want, wide)) {
            std.debug.print("{s} {x}: got {x}, musl {x}\n", .{ name, input, got, want });
            return error.NotMuslsBits;
        }
        count += 1;
    }
    try std.testing.expectEqual(2152, count);
}

fn run(name: []const u8, input: u64) !u64 {
    const narrow: f32 = @bitCast(@as(u32, @truncate(input)));
    const wide: f64 = @bitCast(input);
    if (std.mem.eql(u8, name, "sin_f32")) return @as(u32, @bitCast(sine_cosine.sin(narrow)));
    if (std.mem.eql(u8, name, "cos_f32")) return @as(u32, @bitCast(sine_cosine.cos(narrow)));
    if (std.mem.eql(u8, name, "sin_f64")) return @bitCast(sine_cosine.sin(wide));
    if (std.mem.eql(u8, name, "cos_f64")) return @bitCast(sine_cosine.cos(wide));
    return error.UnknownFunction;
}

// NaN payloads follow the platform, so any NaN matches any NaN
fn same(got: u64, want: u64, wide: bool) bool {
    if (got == want) return true;
    if (wide) return got & 0x7fffffffffffffff > 0x7ff0000000000000 and want & 0x7fffffffffffffff > 0x7ff0000000000000;
    return got & 0x7fffffff > 0x7f800000 and want & 0x7fffffff > 0x7f800000;
}
