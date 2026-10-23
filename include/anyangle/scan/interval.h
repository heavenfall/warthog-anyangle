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

enum class ray_result : uint8_t
{
	turn_north,
	turn_south,
	blocked_north,
	blocked_south,
};
constexpr bool is_blocked(ray_result r) noexcept
{
	return (static_cast<uint8_t>(r) & 0b10) != 0;
}

template <bool East>
struct ray_hori_adv
{
	std::array<uint64_t, 2> cells;
	::warhtog::domain::gridma_slider neis;

	/// @return the bit shifted based on East by pos (true=right,false=left)
	static constexpr uint64_t cell_bit(uint32_t pos) noexcept
	{
		return East ? (1ull << pos) : (~(~0ull >> 1) >> pos);
	}
	/// @return the bit shifted in East on East by pos (true=right,false=left)
	constexpr uint64_t cell_bit() const noexcept
	{
		return cell_bit(nei_slider.width8_bits);
	}
	/// @return the bit mask of pos size on East (true=zeros lsb,false=zeros msb)
	static constexpr uint64_t cell_mask_neg(uint32_t pos) noexcept
	{
		return East ? (~0ull << nei_slider.width8_bits) : (~0ull >> nei_slider.width8_bits);
	}
	/// @return the bit mask of pos size on East (true=zeros lsb,false=zeros msb)
	constexpr uint64_t cell_mask_neg() const noexcept
	{
		return cell_mask_neg(nei_slider.width8_bits);
	}

	/// @brief init the class for ray shooting
	/// @param map
	/// @param from starting location-id
	void setup(::warthog::domain::gridmap::bittable map, ::warthog::pad_id from)
	{
		neis = ::warthog::domain::gridmap_slider::from_bittable(map, from);
		if constexpr(!East)
		{ // adjust to last byte for west
			neis.adj_bytes(-7);
			neis.width8_bits = 7u - neis.width8_bits;
		}
		assert(neis.width8_bits < 8);
		cells = neis.get_neighbours_64bit_le<2>();
	}
	/// @brief init the class for ray shooting
	/// @param slider copy slider directly, inheriting position
	void setup(::warthog::domain::gridmap_slider slider, bool invert_dir = false)
	{
		neis = slider;
		normalise_pos();
		if (invert_dir) {
			neis.adj_bytes(East ? 7 : -7);
			neis.width8_bits = 7u - neis.width8_bits;
		}
		assert(neis.width8_bits < 8);
		cells = neis.get_neighbours_64bit_le<2>();
	}

	constexpr void normalise_pos()
	{
		assert(neis.width8_bits < 64);
		// adjust to first 8-bits
		[[assume(neis.width8_bits < 64)]];
		int32_t adj = static_cast<int32_t>(neis.width8_bits >> 3); // /8
		neis.width8_bits &= 0b111;
		assert(0 <= adj && adj < 8);
		neis.adj_bytes(East ? adj : -adj);
	}

	/// @brief shoots the ray from current pos while length is traversable (above and below are both trav)
	/// @return the length that is traversable
	///
	/// Will shoot horizontal in direction specified by East: i.e. true=to the right, false=to the left.
	/// Shot will continue until reaching a blocked cell either above, below or both.
	/// Returns that length (can be 0) and update current location by that amount.
	uint16_t shoot_trav()
	{
		assert(nei_slider.width8_bits >= 0 && nei_slider.width8_bits < 64);
		[[assume(nei_slider.width8_bits >= 0 && nei_slider.width8_bits < 64)]];
		int32_t scan_len = -static_cast<int32_t>(nei_slider.width8_bits);
		{
			// mask out old cells
			const uint64_t long_mask = cell_mask_neg();
			cells[0] |= ~long_mask;
			cells[1] |= ~long_mask;
		}

		while(true)
		{
			// need to find the traversable cells clearance (first res)
			uint64_t find_trav = cells[0] & cells[1];
			
			if (~find_trav == 0) [[unlikely]] {
				clear_dist += 8*8;
				nei_slider.adj_bytes(East ? 8 : -8);
				cells = nei_slider.get_neighbours_64bit_le<2>();
				continue;
			}

			uint32_t final_len;
			if constexpr (East) {
				// going to lsb ordering
				final_len = std::countr_one(find_trav);
				scan_len += final_len;
			} else {
				// going to msb ordering
				final_len = std::countl_one(find_trav);
				scan_len += final_len;
			}
			
			// mask backward_row with blockers
			nei_slider.width8_bits = final_len;
			assert(scan_len >= 0);
			return static_cast<uint16_t>(scan_len);
		}
	}

	/// @brief shoots the ray from current pos along a wall until reaching end of wall (turn) or blocker (blocked)
	/// @tparam ScanDir hard-code direction of the scan, >0: South, <0: North, =0: determine at runtime
	/// @return the length until reaching turning point or blocker, and which in what direction
	/// @pre (ScanDir < 0 && cell below is blocked) || (ScanDir > 0 && cell above is blocked) || (ScanDir == 0 && either|both cells are blocked)
	///
	/// Will shoot horizontal in direction specified by East: i.e. true=to the right, false=to the left.
	/// Shot is expected to be following a wall, either restricted by ScanDir!=0 or determined at runtime.
	/// Shot can immidently hit a wall, thus distance will be 0.
	/// The ScanDir of North (or determined north) will follow the south wall, and vice versa.
	/// Use shoot_trav() before shoot_turn() to ensure preconditions are met.
	/// Position is updated by distance.
	template <int ScanDir = 0>
	std::pair<uint16_t,ray_result> shoot_turn()
	{
		assert(nei_slider.width8_bits >= 0 && nei_slider.width8_bits < 64);
		[[assume(nei_slider.width8_bits >= 0 && nei_slider.width8_bits < 64)]];
		const uint8_t trav_south = TurnDir > 0 ? (uint8_t)1 : TurnDir < 0 ? (uint8_t)0 :
			static_cast<uint8_t>(
				static_cast<bool>(
					cells[0] & cell_bit()
				)
			);
		assert(0 <= trav_south && trav_south <= 1);
		assert( (cells[trav_south^1] & cell_bit()) == 0 );
		int32_t trav_len = -static_cast<int32_t>(nei_slider.width8_bits);
		{
			// mask out old cells
			const uint64_t long_mask = cell_mask_neg();
			cells[trav_south] |= ~long_mask;
			cells[trav_south^1] &= long_mask;
		}

		while(true)
		{
			// need to find either the first blocker or turning point
			
			uint32_t block_len;
			uint32_t turn_len;

			if ((~cells[trav_south] | cells[trav_south^1]) == 0) [[unlikely]] {
				trav_len += 8*8;
				nei_slider.adj_bytes(East ? 8 : -8);
				cells = nei_slider.get_neighbours_64bit_le<2>();
				continue;
			}

			if constexpr (East) {
				// going to lsb ordering
				block_len = std::countr_one(cells[trav_south]);
				turn_len = std::countr_zero(cells[trav_south^1]);
			} else {
				// going to msb ordering
				block_len = std::countl_one(cells[trav_south]);
				turn_len = std::countl_zero(cells[trav_south^1]);
			}

			// determine if block or turn
			if (turn_len < block_len) {
				nei_slider.width8_bits = turn_len;
				trav_len += turn_len;
				const ray_result rr = static_cast<ray_result>(trav_south);
				assert(trav_len >= 1);
				assert(trav_south ? rr == ray_result::turn_south : rr == ray_result::turn_north);
				return {trav_len, rr};
			} else if (block_len != 64) [[likely]]
			{
				nei_slider.width8_bits = block_len;
				trav_len += block_len;
				const ray_result rr = static_cast<ray_result>(0b10 | trav_south);
				assert(trav_len >= 0);
				assert(trav_south ? rr == ray_result::blocked_south : rr == ray_result::blocked_north);
				return {trav_len, rr};
			} else {
				// full follow blocked wall
				assert(~cells[trav_south] == 0 && cells[trav_south^1] == 0);
				trav_len += 8*8;
				nei_slider.adj_bytes(East ? 8 : -8);
				cells = nei_slider.get_neighbours_64bit_le<2>();
				continue;
			}
		}
	}
};

struct IntervalScanner
{
	warthog::domain::gridmap::bittable grid;
	IntervalSector region;
	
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

	template <bool East>
	bool scan_horizontal()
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
