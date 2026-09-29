#ifndef ANYANGLE_SCAN_INTERVAL_H
#define ANYANGLE_SCAN_INTERVAL_H

//
// interval.h
//
// TBD
//
// @author: Ryan Hechenberger
// @created: 2026-02-19
//

#include <anyangle/forward.h>
#include <warthog/domain/gridmap.h>

namespace anyangle::scan
{

struct CrossValue
{
	int64_t i;

	constexpr bool is_cw() const noexcept
	{
		return i > 0;
	}
	constexpr bool is_aw() const noexcept
	{
		return i < 0;
	}
	constexpr bool is_co() const noexcept
	{
		return i == 0;
	}
};

constexpr CrossValue cross(grid::spoint a, grid::spoint b) noexcept
{
	return CrossValue{ static_cast<int64_t>(a.x) * static_cast<int64_t>(b.y) - static_cast<int64_t>(b.x) * static_cast<int64_t>(a.y) };
}
constexpr CrossValue cross(grid::point r, grid::point a, grid::point b) noexcept
{
	auto sa = point_signed_diff(a, r);
	auto sb = point_signed_diff(b, r);
	return CrossValue{ static_cast<int64_t>(sa.first) * static_cast<int64_t>(sb.second) - static_cast<int64_t>(sb.first) * static_cast<int64_t>(sa.second) };
}

struct IntervalSector
{
	grid::point root;
	grid::spoint left;
	grid::spoint right;

	constexpr bool is_root() const noexcept
	{
		return std::bit_cast<uint32_t>(left) == 0;
	}
};

struct Interval
{
	IntervalSector sector; ///< the sector of the interval
	int16_t delta_y; ///< how far interval is from root

	constexpr bool is_rooted() const noexcept
	{
		return delta_y == 0;
	}
};

struct IntervalScanner
{
	warthog::domain::gridmap::bittable grid;
	IntervalRegion region;
	
	template <bool South>
	IntervalScannerIterate start_scan(IntervalRegion interval)
	{
		IntervalScannerIterate it;
		auto idloc = grid.id_split(grid.xy_to_id(interval.root.x, interval.root.y - (South:0:1)));
		assert(id.second == 0);
		it.loc.setup(grid.data() + idloc.first);
		it.low_x = it.high_x = it.root_x = interval.root.x;
		it.delta_y = 0;
		it.angleLeft = angleLeft;
		it.angleRight = angleRight;

		// fix the angleLeft/Right when horizontal to be offset by vert 1
		assert(angleLeft != grid::spoint{0,0});
		assert((South && angleLeft.y >= 0) || (!South && angleLeft.y <= 0));
		if (it.angleLeft.y == 0)
			it.angleLeft = grid::point{0,(South:1:-1)};
		assert(angleRight != grid::spoint{0,0});
		assert((South && angleRight.y >= 0) || (!South && angleRight.y <= 0));
		if (it.angleRight.y == 0)
			it.angleRight = grid::point{static_cast<int16_t>(grid.width()),(South:1:-1)};

		return it;
	}
};

struct IntervalScannerIterate
{
	warthog::domain::gridmap::bitarray loc; ///< row
	uint16_t low_x; ///< lower-bound x of interval
	uint16_t high_x; ///< upper-bound x of interval
	uint16_t root_x; ///< x point of root
	uint16_t delta_y; ///< distance from root on y
	grid::spoint angleLeft;
	grid::spoint angleRight;
};

} // namespace anyangle::scan

#endif // ANYANGLE_SCAN_INTERVAL_H
