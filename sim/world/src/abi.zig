// The world's C ABI types and the checks every export makes on what C hands it
const std = @import("std");
const body_model = @import("body.zig");
// (hole world-abi-real :tags (world base) :sev missing-system) the C types are written f32, not vec.Real, and no export tells a binding the width the world was built with, so a binding of the other width reads garbage

pub const allocator = std.heap.page_allocator;

pub const State = extern struct {
    position: [3]f32,
    axes: [3][3]f32, // body axes in world: left, back, up (z up, right handed)
    velocity: [3]f32,
    angular_velocity: [3]f32, // world frame
};

pub fn fromAbi(abi_state: State) body_model.State {
    return .{ .position = abi_state.position, .axes = .{ abi_state.axes[0], abi_state.axes[1], abi_state.axes[2] }, .velocity = abi_state.velocity, .angular_velocity = abi_state.angular_velocity };
}

pub fn toAbi(state: body_model.State) State {
    return .{ .position = state.position, .axes = .{ state.axes[0], state.axes[1], state.axes[2] }, .velocity = state.velocity, .angular_velocity = state.angular_velocity };
}

pub const max_dt: f32 = 1; // s

// past it the steps' integer counts overflow
pub fn validDt(dt: f32) bool {
    return dt > 0 and dt <= max_dt;
}

pub fn validState(state: State) bool {
    for (state.position ++ state.axes[0] ++ state.axes[1] ++ state.axes[2] ++ state.velocity ++ state.angular_velocity) |value| if (!std.math.isFinite(value)) return false;
    return true;
}
