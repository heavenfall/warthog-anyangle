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

struct IntervalRegion
{
	grid::point root;
	grid::point angleVert;
	grid::point angleHori;
};

struct IntervalScanner
{
	warthog::domain::gridmap::bittable grid;
	
};

struct IntervalScannerSouth
{
	warthog::dbword* loc; ///< left-most location
	uint16_t row; ///< distance down south from root
	uint16_t row_len; ///< current length of row from left to right
};

} // namespace anyangle::scan

#endif // ANYANGLE_SCAN_INTERVAL_H
