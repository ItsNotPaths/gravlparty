// sin and cos of f32 and f64: musl 1.2.5's, ported operation for operation as sim/libm's are, so every machine gives
// the same bits. Built from + - * / and integer bit work only; NaN payloads follow the platform. Notices:
// sim/libm/COPYRIGHT.
const std = @import("std");

pub fn sin(value: anytype) @TypeOf(value) {
    return switch (@TypeOf(value)) {
        f32 => sinF32(value),
        f64 => sinF64(value),
        else => @compileError("sin takes f32 or f64"),
    };
}

pub fn cos(value: anytype) @TypeOf(value) {
    return switch (@TypeOf(value)) {
        f32 => cosF32(value),
        f64 => cosF64(value),
        else => @compileError("cos takes f32 or f64"),
    };
}

fn fromBits(bits: u64) f64 {
    return @bitCast(bits);
}

fn highWord(value: f64) u32 {
    return @truncate(@as(u64, @bitCast(value)) >> 32);
}

// multiples of pi/2 in f64
const half_pi = fromBits(0x3FF921FB54442D18);
const pi = fromBits(0x400921FB54442D18);
const three_halves_pi = fromBits(0x4012D97C7F3321D2);
const two_pi = fromBits(0x401921FB54442D18);

fn sinF32(value: f32) f32 {
    const bits: u32 = @bitCast(value);
    const negative = bits >> 31 != 0;
    const magnitude = bits & 0x7fffffff;
    const wide: f64 = value;

    if (magnitude <= 0x3f490fda) { // |value| <= pi/4
        if (magnitude < 0x39800000) return value; // |value| < 2^-12
        return sineKernelF32(wide);
    }
    if (magnitude <= 0x407b53d1) { // 5 pi/4
        if (magnitude <= 0x4016cbe3) return if (negative) -cosineKernelF32(wide + half_pi) else cosineKernelF32(wide - half_pi); // 3 pi/4
        return sineKernelF32(if (negative) -(wide + pi) else -(wide - pi));
    }
    if (magnitude <= 0x40e231d5) { // 9 pi/4
        if (magnitude <= 0x40afeddf) return if (negative) cosineKernelF32(wide + three_halves_pi) else -cosineKernelF32(wide - three_halves_pi); // 7 pi/4
        return sineKernelF32(if (negative) wide + two_pi else wide - two_pi);
    }
    if (magnitude >= 0x7f800000) return value - value;

    const quadrant, const remainder = reduceQuadrantF32(value);
    return switch (quadrant & 3) {
        0 => sineKernelF32(remainder),
        1 => cosineKernelF32(remainder),
        2 => sineKernelF32(-remainder),
        else => -cosineKernelF32(remainder),
    };
}

fn cosF32(value: f32) f32 {
    const bits: u32 = @bitCast(value);
    const negative = bits >> 31 != 0;
    const magnitude = bits & 0x7fffffff;
    const wide: f64 = value;

    if (magnitude <= 0x3f490fda) { // |value| <= pi/4
        if (magnitude < 0x39800000) return 1; // |value| < 2^-12
        return cosineKernelF32(wide);
    }
    if (magnitude <= 0x407b53d1) { // 5 pi/4
        if (magnitude > 0x4016cbe3) return -cosineKernelF32(if (negative) wide + pi else wide - pi); // 3 pi/4
        return if (negative) sineKernelF32(wide + half_pi) else sineKernelF32(half_pi - wide);
    }
    if (magnitude <= 0x40e231d5) { // 9 pi/4
        if (magnitude > 0x40afeddf) return cosineKernelF32(if (negative) wide + two_pi else wide - two_pi); // 7 pi/4
        return if (negative) sineKernelF32(-wide - three_halves_pi) else sineKernelF32(wide - three_halves_pi);
    }
    if (magnitude >= 0x7f800000) return value - value;

    const quadrant, const remainder = reduceQuadrantF32(value);
    return switch (quadrant & 3) {
        0 => cosineKernelF32(remainder),
        1 => sineKernelF32(-remainder),
        2 => -cosineKernelF32(remainder),
        else => sineKernelF32(remainder),
    };
}

fn sinF64(value: f64) f64 {
    const magnitude = highWord(value) & 0x7fffffff;
    if (magnitude <= 0x3fe921fb) { // |value| <= pi/4
        if (magnitude < 0x3e500000) return value; // |value| < 2^-26
        return sineKernelF64(value);
    }
    if (magnitude >= 0x7ff00000) return value - value;

    const quadrant, const head, const tail = reduceQuadrantF64(value);
    return switch (quadrant & 3) {
        0 => sineKernelWithTailF64(head, tail),
        1 => cosineKernelF64(head, tail),
        2 => -sineKernelWithTailF64(head, tail),
        else => -cosineKernelF64(head, tail),
    };
}

fn cosF64(value: f64) f64 {
    const magnitude = highWord(value) & 0x7fffffff;
    if (magnitude <= 0x3fe921fb) { // |value| <= pi/4
        if (magnitude < 0x3e46a09e) return 1; // |value| < 2^-27 sqrt(2)
        return cosineKernelF64(value, 0);
    }
    if (magnitude >= 0x7ff00000) return value - value;

    const quadrant, const head, const tail = reduceQuadrantF64(value);
    return switch (quadrant & 3) {
        0 => cosineKernelF64(head, tail),
        1 => -sineKernelWithTailF64(head, tail),
        2 => -cosineKernelF64(head, tail),
        else => sineKernelWithTailF64(head, tail),
    };
}

// sin on [-pi/4, pi/4], rounded once to f32
fn sineKernelF32(angle: f64) f32 {
    const s1 = fromBits(0xBFC5555554CBAC77);
    const s2 = fromBits(0x3F811110896EFBB2);
    const s3 = fromBits(0xBF2A00F9E2CAE774);
    const s4 = fromBits(0x3EC6CD878C3B46A7);
    const square = angle * angle;
    const fourth = square * square;
    const high_terms = s3 + square * s4;
    const cube = square * angle;
    return @floatCast((angle + cube * (s1 + square * s2)) + cube * fourth * high_terms);
}

fn cosineKernelF32(angle: f64) f32 {
    const c0 = fromBits(0xBFDFFFFFFD0C5E81);
    const c1 = fromBits(0x3FA55553E1053A42);
    const c2 = fromBits(0xBF56C087E80F1E27);
    const c3 = fromBits(0x3EF99342E0EE5069);
    const square = angle * angle;
    const fourth = square * square;
    const high_terms = c2 + square * c3;
    return @floatCast(((1.0 + square * c0) + fourth * c1) + (fourth * square) * high_terms);
}

const s1_f64 = fromBits(0xBFC5555555555549);
const s2_f64 = fromBits(0x3F8111111110F8A6);
const s3_f64 = fromBits(0xBF2A01A019C161D5);
const s4_f64 = fromBits(0x3EC71DE357B1FE7D);
const s5_f64 = fromBits(0xBE5AE5E68A2B9CEB);
const s6_f64 = fromBits(0x3DE5D93A5ACFD57C);

// sin on [-pi/4, pi/4]
fn sineKernelF64(angle: f64) f64 {
    const square = angle * angle;
    const fourth = square * square;
    const high_terms = s2_f64 + square * (s3_f64 + square * s4_f64) + square * fourth * (s5_f64 + square * s6_f64);
    const cube = square * angle;
    return angle + cube * (s1_f64 + square * high_terms);
}

// sin(head + tail), the tail what the reduction could not hold in head
fn sineKernelWithTailF64(head: f64, tail: f64) f64 {
    const square = head * head;
    const fourth = square * square;
    const high_terms = s2_f64 + square * (s3_f64 + square * s4_f64) + square * fourth * (s5_f64 + square * s6_f64);
    const cube = square * head;
    return head - ((square * (0.5 * tail - cube * high_terms) - tail) - cube * s1_f64);
}

fn cosineKernelF64(head: f64, tail: f64) f64 {
    const c1 = fromBits(0x3FA555555555554C);
    const c2 = fromBits(0xBF56C16C16C15177);
    const c3 = fromBits(0x3EFA01A019CB1590);
    const c4 = fromBits(0xBE927E4F809C52AD);
    const c5 = fromBits(0x3E21EE9EBDB4B1C4);
    const c6 = fromBits(0xBDA8FAE9BE8838D4);
    const square = head * head;
    const fourth = square * square;
    const terms = square * (c1 + square * (c2 + square * c3)) + fourth * fourth * (c4 + square * (c5 + square * c6));
    const half_square = 0.5 * square;
    const near_one = 1.0 - half_square;
    return near_one + (((1.0 - near_one) - half_square) + (square * terms - head * tail));
}

// Angle reduction: angle = quadrant pi/2 + remainder, remainder in [-pi/4, pi/4]. The callers take inf and NaN first.

const to_integer = fromBits(0x4338000000000000); // 1.5 / epsilon: adding and taking it away rounds to an integer
const inverse_half_pi = fromBits(0x3FE45F306DC9C883);
const two_to_24 = fromBits(0x4170000000000000);
const two_to_minus_24 = fromBits(0x3E70000000000000);

fn reduceQuadrantF32(value: f32) struct { i32, f64 } {
    const quarter_pi = fromBits(0x3FE921FB60000000);
    const half_pi_head = fromBits(0x3FF921FB50000000); // 25 bits of pi/2
    const half_pi_tail = fromBits(0x3E5110B4611A6263);

    const bits: u32 = @bitCast(value);
    const magnitude = bits & 0x7fffffff;
    if (magnitude < 0x4dc90fdb) { // |value| < 2^28 pi/2
        const wide: f64 = value;
        var count = wide * inverse_half_pi + to_integer - to_integer;
        var quadrant: i32 = @intFromFloat(count);
        var remainder = wide - count * half_pi_head - count * half_pi_tail;
        if (remainder < -quarter_pi) {
            quadrant -= 1;
            count -= 1;
            remainder = wide - count * half_pi_head - count * half_pi_tail;
        } else if (remainder > quarter_pi) {
            quadrant += 1;
            count += 1;
            remainder = wide - count * half_pi_head - count * half_pi_tail;
        }
        return .{ quadrant, remainder };
    }

    const exponent = @as(i32, @intCast(magnitude >> 23)) - (0x7f + 23);
    const digits = [3]f64{ @as(f32, @bitCast(magnitude - (@as(u32, @intCast(exponent)) << 23))), 0, 0 };
    const reduction = reduceLarge(digits, 1, exponent, 3);
    var remainder: f64 = 0;
    for (0..reduction.top + 1) |step| remainder += reduction.products[reduction.top - step];
    if (reduction.above_half) remainder = -remainder;
    if (bits >> 31 != 0) return .{ -reduction.quadrant, -remainder };
    return .{ reduction.quadrant, remainder };
}

// pi/2 in three 33 bit pieces, each with the rest of pi/2 past it
const half_pi_first = fromBits(0x3FF921FB54400000);
const half_pi_first_tail = fromBits(0x3DD0B4611A626331);
const half_pi_second = fromBits(0x3DD0B4611A600000);
const half_pi_second_tail = fromBits(0x3BA3198A2E037073);
const half_pi_third = fromBits(0x3BA3198A2E000000);
const half_pi_third_tail = fromBits(0x397B839A252049C1);

// remainder = head + tail
fn reduceQuadrantF64(value: f64) struct { i32, f64, f64 } {
    const bits: u64 = @bitCast(value);
    const negative = bits >> 63 != 0;
    const magnitude = highWord(value) & 0x7fffffff;

    // near pi/2, pi, 3pi/2 and 2pi the short form cancels too much
    if (magnitude <= 0x400f6a7a) { // 5 pi/4
        if ((magnitude & 0xfffff) == 0x921fb) return reduceMedium(value, magnitude);
        return reduceNear(value, negative, if (magnitude <= 0x4002d97c) 1 else 2); // 3 pi/4
    }
    if (magnitude <= 0x401c463b) { // 9 pi/4
        if (magnitude <= 0x4015fdbc) { // 7 pi/4
            if (magnitude == 0x4012d97c) return reduceMedium(value, magnitude);
            return reduceNear(value, negative, 3);
        }
        if (magnitude == 0x401921fb) return reduceMedium(value, magnitude);
        return reduceNear(value, negative, 4);
    }
    if (magnitude < 0x413921fb) return reduceMedium(value, magnitude); // 2^20 pi/2

    // |value| scaled into [2^23, 2^24), cut into 24 bit digits
    var scaled: f64 = @bitCast((bits & (std.math.maxInt(u64) >> 12)) | (@as(u64, 0x3ff + 23) << 52));
    var digits: [3]f64 = @splat(0);
    for (0..2) |index| {
        digits[index] = @floatFromInt(@as(i32, @intFromFloat(scaled)));
        scaled = (scaled - digits[index]) * two_to_24;
    }
    digits[2] = scaled;
    var digit_count: usize = 3;
    while (digits[digit_count - 1] == 0) digit_count -= 1;

    const reduction = reduceLarge(digits, digit_count, @as(i32, @intCast(magnitude >> 20)) - (0x3ff + 23), 4);
    var sum: f64 = 0;
    for (0..reduction.top + 1) |step| sum += reduction.products[reduction.top - step];
    var rest = reduction.products[0] - sum;
    for (1..reduction.top + 1) |index| rest += reduction.products[index];
    var head = sum;
    var tail = rest;
    if (reduction.above_half) {
        head = -head;
        tail = -tail;
    }
    if (negative) return .{ -reduction.quadrant, -head, -tail };
    return .{ reduction.quadrant, head, tail };
}

const NearMultiple = struct { head: f64, tail: f64 };

// multiple times half_pi_first and half_pi_first_tail, each rounded once
const near_multiples = [5]NearMultiple{
    .{ .head = 0, .tail = 0 },
    .{ .head = fromBits(0x3FF921FB54400000), .tail = fromBits(0x3DD0B4611A626331) },
    .{ .head = fromBits(0x400921FB54400000), .tail = fromBits(0x3DE0B4611A626331) },
    .{ .head = fromBits(0x4012D97C7F300000), .tail = fromBits(0x3DE90E91A79394CA) },
    .{ .head = fromBits(0x401921FB54400000), .tail = fromBits(0x3DF0B4611A626331) },
};

fn reduceNear(value: f64, negative: bool, multiple: i32) struct { i32, f64, f64 } {
    const near = near_multiples[@intCast(multiple)];
    if (negative) {
        const rest = value + near.head;
        const head = rest + near.tail;
        return .{ -multiple, head, (rest - head) + near.tail };
    }
    const rest = value - near.head;
    const head = rest - near.tail;
    return .{ multiple, head, (rest - head) - near.tail };
}

fn reduceMedium(value: f64, magnitude: u32) struct { i32, f64, f64 } {
    const quarter_pi = fromBits(0x3FE921FB54442D18);

    var count = value * inverse_half_pi + to_integer - to_integer;
    var quadrant: i32 = @intFromFloat(count);
    var rest = value - count * half_pi_first;
    var correction = count * half_pi_first_tail;
    if (rest - correction < -quarter_pi) {
        quadrant -= 1;
        count -= 1;
        rest = value - count * half_pi_first;
        correction = count * half_pi_first_tail;
    } else if (rest - correction > quarter_pi) {
        quadrant += 1;
        count += 1;
        rest = value - count * half_pi_first;
        correction = count * half_pi_first_tail;
    }
    var head = rest - correction;

    // a second and third piece when the first cancelled more than 16, then 49 bits
    const value_exponent: i32 = @intCast(magnitude >> 20);
    if (value_exponent - exponentOf(head) > 16) {
        var previous = rest;
        correction = count * half_pi_second;
        rest = previous - correction;
        correction = count * half_pi_second_tail - ((previous - rest) - correction);
        head = rest - correction;
        if (value_exponent - exponentOf(head) > 49) {
            previous = rest;
            correction = count * half_pi_third;
            rest = previous - correction;
            correction = count * half_pi_third_tail - ((previous - rest) - correction);
            head = rest - correction;
        }
    }
    return .{ quadrant, head, (rest - head) - correction };
}

fn exponentOf(value: f64) i32 {
    return @intCast((@as(u64, @bitCast(value)) >> 52) & 0x7ff);
}

// 2/pi in 24 bit chunks: chunk i is bits 24 i to 24 i + 23 past the point
const two_over_pi_chunks = [66]i32{
    0xA2F983, 0x6E4E44, 0x1529FC, 0x2757D1, 0xF534DD, 0xC0DB62,
    0x95993C, 0x439041, 0xFE5163, 0xABDEBB, 0xC561B7, 0x246E3A,
    0x424DD2, 0xE00649, 0x2EEA09, 0xD1921C, 0xFE1DEB, 0x1CB129,
    0xA73EE8, 0x8235F5, 0x2EBB44, 0x84E99C, 0x7026B4, 0x5F7E41,
    0x3991D6, 0x398353, 0x39F49C, 0x845F8B, 0xBDF928, 0x3B1FF8,
    0x97FFDE, 0x05980F, 0xEF2F11, 0x8B5A0A, 0x6D1F6D, 0x367ECF,
    0x27CB09, 0xB74F46, 0x3F669E, 0x5FEA2D, 0x7527BA, 0xC7EBE5,
    0xF17B3D, 0x0739F7, 0x8A5292, 0xEA6BFB, 0x5FB11F, 0x8D5D08,
    0x560330, 0x46FC7B, 0x6BABF0, 0xCFBC20, 0x9AF436, 0x1DA9E3,
    0x91615E, 0xE61B08, 0x659985, 0x5F14A0, 0x68408D, 0xFFD880,
    0x4D7327, 0x310606, 0x1556CA, 0x73A8C9, 0x60E27B, 0xC08C6B,
};

// pi/2 in 24 bit pieces
const half_pi_pieces = [8]f64{
    fromBits(0x3FF921FB40000000), fromBits(0x3E74442D00000000), fromBits(0x3CF8469880000000), fromBits(0x3B78CC5160000000),
    fromBits(0x39F01B8380000000), fromBits(0x387A252040000000), fromBits(0x36E3822280000000), fromBits(0x3569F31D00000000),
};

const LargeReduction = struct {
    quadrant: i32,
    above_half: bool, // the products hold pi/2 less the remainder
    products: [20]f64, // the remainder, largest first
    top: usize,
};

// sum over the digits of digit times its 2/pi chunk, for one place of the product
fn partialSum(digits: [3]f64, last_digit: usize, chunk_values: *const [20]f64, index: usize) f64 {
    var sum: f64 = 0;
    for (0..last_digit + 1) |digit| sum += digits[digit] * chunk_values[last_digit + index - digit];
    return sum;
}

// Payne and Hanek's reduction (fdlibm's k_rem_pio2): digits times 2/pi, only the bits that reach the result.
// digits are 24 bit wide, the angle = sum digits[i] 2^(exponent - 24 i); terms sets the precision.
fn reduceLarge(digits: [3]f64, digit_count: usize, exponent: i32, terms: usize) LargeReduction {
    const last_digit = digit_count - 1;
    const table_start: usize = @intCast(@max(@divTrunc(exponent - 3, 24), 0));
    var scale_exponent: i32 = exponent - 24 * (@as(i32, @intCast(table_start)) + 1);

    var chunk_values: [20]f64 = @splat(0);
    for (0..last_digit + terms + 1) |index| {
        chunk_values[index] = if (table_start + index < last_digit) 0 else @floatFromInt(two_over_pi_chunks[table_start + index - last_digit]);
    }
    var partial: [20]f64 = @splat(0);
    for (0..terms + 1) |index| partial[index] = partialSum(digits, last_digit, &chunk_values, index);

    var top = terms;
    var chunks: [20]i32 = @splat(0);
    var quadrant: i32 = 0;
    var fraction: f64 = 0;
    var above_half = false;
    while (true) {
        // partial sums into 24 bit chunks, lowest first
        fraction = partial[top];
        var source = top;
        while (source > 0) : (source -= 1) {
            const high: f64 = @floatFromInt(@as(i32, @intFromFloat(two_to_minus_24 * fraction)));
            chunks[top - source] = @intFromFloat(fraction - two_to_24 * high);
            fraction = partial[source - 1] + high;
        }

        fraction = scaleByPowerOfTwo(fraction, scale_exponent);
        fraction -= 8 * @floor(fraction * 0.125);
        quadrant = @intFromFloat(fraction);
        fraction -= @floatFromInt(quadrant);

        above_half = false;
        var half_from_fraction = false; // the fraction alone sits below the chunks
        if (scale_exponent > 0) {
            const shift: u5 = @intCast(24 - scale_exponent);
            const carried = chunks[top - 1] >> shift;
            quadrant += carried;
            chunks[top - 1] -= carried << shift;
            above_half = (chunks[top - 1] >> @intCast(23 - scale_exponent)) > 0;
        } else if (scale_exponent == 0) {
            above_half = (chunks[top - 1] >> 23) > 0;
        } else if (fraction >= 0.5) {
            above_half = true;
            half_from_fraction = true;
        }

        if (above_half) {
            // one less the chunks
            quadrant += 1;
            var borrowed = false;
            for (chunks[0..top]) |*chunk| {
                if (borrowed) {
                    chunk.* = 0xffffff - chunk.*;
                } else if (chunk.* != 0) {
                    borrowed = true;
                    chunk.* = 0x1000000 - chunk.*;
                }
            }
            switch (scale_exponent) {
                1 => chunks[top - 1] &= 0x7fffff,
                2 => chunks[top - 1] &= 0x3fffff,
                else => {},
            }
            if (half_from_fraction) {
                fraction = 1 - fraction;
                if (borrowed) fraction -= scaleByPowerOfTwo(1, scale_exponent);
            }
        }

        if (fraction != 0) break;
        var gathered: i32 = 0;
        for (chunks[terms..top]) |chunk| gathered |= chunk;
        if (gathered != 0) break;

        // every chunk past the first terms cancelled: take more of 2/pi and distil again
        var extra: usize = 1;
        while (chunks[terms - extra] == 0) extra += 1;
        for (top + 1..top + extra + 1) |index| {
            chunk_values[last_digit + index] = @floatFromInt(two_over_pi_chunks[table_start + index]);
            partial[index] = partialSum(digits, last_digit, &chunk_values, index);
        }
        top += extra;
    }

    // drop zero chunks, or cut the fraction into the last ones
    if (fraction == 0) {
        top -= 1;
        scale_exponent -= 24;
        while (chunks[top] == 0) {
            top -= 1;
            scale_exponent -= 24;
        }
    } else {
        fraction = scaleByPowerOfTwo(fraction, -scale_exponent);
        if (fraction >= two_to_24) {
            const high: f64 = @floatFromInt(@as(i32, @intFromFloat(two_to_minus_24 * fraction)));
            chunks[top] = @intFromFloat(fraction - two_to_24 * high);
            top += 1;
            scale_exponent += 24;
            chunks[top] = @intFromFloat(high);
        } else {
            chunks[top] = @intFromFloat(fraction);
        }
    }

    var weight = scaleByPowerOfTwo(1, scale_exponent);
    for (0..top + 1) |step| {
        partial[top - step] = weight * @as(f64, @floatFromInt(chunks[top - step]));
        weight *= two_to_minus_24;
    }
    var result: LargeReduction = .{ .quadrant = quadrant & 7, .above_half = above_half, .products = @splat(0), .top = top };
    for (0..top + 1) |step| {
        var sum: f64 = 0;
        var piece: usize = 0;
        while (piece <= terms and piece <= step) : (piece += 1) sum += half_pi_pieces[piece] * partial[top - step + piece];
        result.products[step] = sum;
    }
    return result;
}

// scalbn: value * 2^exponent, exact until the result leaves the normal range
fn scaleByPowerOfTwo(value: f64, exponent: i32) f64 {
    var result = value;
    var power = exponent;
    if (power > 1023) {
        result *= fromBits(0x7FE0000000000000);
        power -= 1023;
        if (power > 1023) {
            result *= fromBits(0x7FE0000000000000);
            power -= 1023;
            if (power > 1023) power = 1023;
        }
    } else if (power < -1022) {
        // 2^-1022 * 2^53: the final step stays below -53, so no double rounding among subnormals
        result *= fromBits(0x0360000000000000);
        power += 1022 - 53;
        if (power < -1022) {
            result *= fromBits(0x0360000000000000);
            power += 1022 - 53;
            if (power < -1022) power = -1022;
        }
    }
    return result * fromBits(@as(u64, @intCast(0x3ff + power)) << 52);
}
