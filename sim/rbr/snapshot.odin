package sim

import "base:runtime"
import "core:hash/xxhash"
import "core:mem"
import "gravlparty"

// The whole sim as bytes to roll back to: the tick count; per seat whether a car sits in it, then its state; then the
// world's bodies. Not in it: each seat's report, which the next step makes again, and what a join set beside the
// state (car, tyre, assists). A state goes field by field with no padding, little endian, so one sim is the same bytes
// on every machine.
snapshot :: proc(sim: ^Sim, allocator := context.allocator) -> []u8 {
	own := pack_seats(sim)
	world_size: u32
	sized := gravlparty.world_snapshot_size(sim.world.world, &world_size)
	assert(sized)
	bytes := make([]u8, len(own) + int(world_size), allocator)
	copy(bytes, own)
	saved := gravlparty.world_snapshot(sim.world.world, raw_data(bytes[len(own):]), world_size)
	assert(saved)
	return bytes
}

// The sim as its snapshot was. false, and nothing changed: not one whole snapshot of this sim's seats, a byte that
// names no value of its type (an enum's, a bool's, a bit_set's, a union's tag), or the world refuses its part. Floats
// are not checked: rollback takes back what a sim made, from a server it trusts.
restore :: proc(sim: ^Sim, source: []u8) -> bool {
	cursor := 0
	ticks: u64
	states: [MOST_CARS]Car_State
	if !pack(&ticks, source, &cursor, .Load) do return false
	for held, seat in sim.seats {
		joined: bool
		if !pack(&joined, source, &cursor, .Load) || joined != (held != nil) do return false
		if joined && !pack(&states[seat], source, &cursor, .Load) do return false
	}
	world := source[cursor:]
	if len(world) == 0 || len(world) > int(max(u32)) do return false
	if !gravlparty.world_restore(sim.world.world, raw_data(world), u32(len(world))) do return false
	sim.ticks = ticks
	for &held, seat in sim.seats {
		if entry, joined := &held.?; joined do entry.state = states[seat]
	}
	return true
}

// Over what the snapshot holds: two sims with one hash step the same.
hash :: proc(sim: ^Sim) -> u64 {
	world_hash: u64
	hashed := gravlparty.world_hash(sim.world.world, &world_hash)
	assert(hashed)
	return xxhash.XXH3_64_with_seed(pack_seats(sim), world_hash)
}

// The tick count and the seats, in the temp allocator.
@(private = "file")
pack_seats :: proc(sim: ^Sim) -> []u8 {
	bytes := make([]u8, size_of(u64) + MOST_CARS * (1 + size_of(Car_State)), context.temp_allocator) // packed is never larger
	cursor := 0
	saved := pack(&sim.ticks, bytes, &cursor, .Save)
	for &held in sim.seats {
		entry, joined := &held.?
		saved &&= pack(&joined, bytes, &cursor, .Save)
		if joined do saved &&= pack(&entry.state, bytes, &cursor, .Save)
	}
	assert(saved)
	return bytes[:cursor]
}

@(private = "file")
Pack_Way :: enum {
	Save,
	Load,
}

@(private = "file")
pack :: proc(value: ^$T, bytes: []u8, cursor: ^int, way: Pack_Way) -> bool {
	return pack_value(value, type_info_of(T), bytes, cursor, way)
}

// One value at the cursor, its fields in order with no padding; a union is a tag byte, then its variant. false: the
// bytes ran out, or loaded ones name no value of their type.
@(private = "file")
pack_value :: proc(value: rawptr, info: ^runtime.Type_Info, bytes: []u8, cursor: ^int, way: Pack_Way) -> bool {
	#partial switch kind in runtime.type_info_base(info).variant {
	case runtime.Type_Info_Integer, runtime.Type_Info_Float, runtime.Type_Info_Quaternion:
		return move(value, info.size, bytes, cursor, way)
	case runtime.Type_Info_Boolean:
		return move(value, info.size, bytes, cursor, way) && read_integer(value, info.size, false) <= 1
	case runtime.Type_Info_Enum:
		if !move(value, info.size, bytes, cursor, way) do return false
		named := read_integer(value, info.size, runtime.type_info_base(kind.base).variant.(runtime.Type_Info_Integer).signed)
		for enum_value in kind.values do if i64(enum_value) == named do return true
		return false
	case runtime.Type_Info_Bit_Set:
		if !move(value, info.size, bytes, cursor, way) do return false
		width := kind.upper - kind.lower + 1
		return width >= 64 || u64(read_integer(value, info.size, false)) >> u64(width) == 0
	case runtime.Type_Info_Array:
		for index in 0 ..< kind.count {
			if !pack_value(rawptr(uintptr(value) + uintptr(index * kind.elem_size)), kind.elem, bytes, cursor, way) do return false
		}
		return true
	case runtime.Type_Info_Enumerated_Array:
		for index in 0 ..< kind.count {
			if !pack_value(rawptr(uintptr(value) + uintptr(index * kind.elem_size)), kind.elem, bytes, cursor, way) do return false
		}
		return true
	case runtime.Type_Info_Struct:
		assert(.raw_union not_in kind.flags, "pack: a raw union has no one way to read it")
		for field in 0 ..< int(kind.field_count) {
			if !pack_value(rawptr(uintptr(value) + kind.offsets[field]), kind.types[field], bytes, cursor, way) do return false
		}
		return true
	case runtime.Type_Info_Union:
		assert(kind.tag_type != nil && len(kind.variants) < 255, "pack: a union with no tag of its own")
		return pack_union(value, kind, bytes, cursor, way)
	}
	panic("pack: a kind with no fixed bytes, as a pointer, a slice or a string")
}

// tag: 0 none, else the variant's index plus one; a union that is never none counts from 0
@(private = "file")
pack_union :: proc(value: rawptr, kind: runtime.Type_Info_Union, bytes: []u8, cursor: ^int, way: Pack_Way) -> bool {
	tag_at := rawptr(uintptr(value) + kind.tag_offset)
	tag_size := kind.tag_type.size
	tag := u8(read_integer(tag_at, tag_size, false))
	if !move(&tag, 1, bytes, cursor, way) do return false
	first := 0 if kind.no_nil else 1
	if int(tag) >= first + len(kind.variants) do return false
	write_integer(tag_at, tag_size, i64(tag))
	if int(tag) < first do return true
	return pack_value(value, kind.variants[int(tag) - first], bytes, cursor, way)
}

@(private = "file")
move :: proc(value: rawptr, size: int, bytes: []u8, cursor: ^int, way: Pack_Way) -> bool {
	if len(bytes) - cursor^ < size do return false
	switch way {
	case .Save:
		mem.copy(&bytes[cursor^], value, size)
	case .Load:
		mem.copy(value, &bytes[cursor^], size)
	}
	cursor^ += size
	return true
}

@(private = "file")
read_integer :: proc(at: rawptr, size: int, signed: bool) -> i64 {
	switch size {
	case 1:
		return i64((^i8)(at)^) if signed else i64((^u8)(at)^)
	case 2:
		return i64((^i16)(at)^) if signed else i64((^u16)(at)^)
	case 4:
		return i64((^i32)(at)^) if signed else i64((^u32)(at)^)
	case 8:
		return (^i64)(at)^
	}
	panic("pack: an integer of no machine size")
}

@(private = "file")
write_integer :: proc(at: rawptr, size: int, value: i64) {
	switch size {
	case 1:
		(^u8)(at)^ = u8(value)
	case 2:
		(^u16)(at)^ = u16(value)
	case 4:
		(^u32)(at)^ = u32(value)
	case 8:
		(^i64)(at)^ = value
	case:
		panic("pack: an integer of no machine size")
	}
}
