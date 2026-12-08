// The world's C ABI types and the checks every export makes on what C hands it
const std = @import("std");
const body_model = @import("body.zig");
const vec = @import("vec.zig");
const Real = vec.Real;

pub const allocator = std.heap.page_allocator;

pub const State = extern struct {
    position: [3]Real,
    axes: [3][3]Real, // body axes in world: left, back, up (z up, right handed)
    velocity: [3]Real,
    angular_velocity: [3]Real, // world frame
};

pub fn fromAbi(abi_state: State) body_model.State {
    return .{ .position = abi_state.position, .axes = .{ abi_state.axes[0], abi_state.axes[1], abi_state.axes[2] }, .velocity = abi_state.velocity, .angular_velocity = abi_state.angular_velocity };
}

pub fn toAbi(state: body_model.State) State {
    return .{ .position = state.position, .axes = .{ state.axes[0], state.axes[1], state.axes[2] }, .velocity = state.velocity, .angular_velocity = state.angular_velocity };
}

pub const max_dt: Real = 1; // s

// past it the steps' integer counts overflow
pub fn validDt(dt: Real) bool {
    return dt > 0 and dt <= max_dt;
}

pub fn validState(state: State) bool {
    for (state.position ++ state.axes[0] ++ state.axes[1] ++ state.axes[2] ++ state.velocity ++ state.angular_velocity) |value| if (!std.math.isFinite(value)) return false;
    return true;
}
