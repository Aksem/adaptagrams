/*
 * vim: ts=4 sw=4 et tw=0 wm=0
 *
 * libavoid - Fast, Incremental, Object-avoiding Line Router
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 * See the file LICENSE.LGPL distributed with the library.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
*/

// Parts of orthogonal nudging. Internal to libavoid: not installed.

#ifndef AVOID_NUDGING_H
#define AVOID_NUDGING_H

#include <cstddef>
#include <list>
#include <utility>

#include "libavoid/geomtypes.h"
#include "libavoid/vpsc.h"

namespace Avoid {

// The ids of the solver variables that orthogonal nudging creates, one kind
// each: the position of a segment that may move (free) or should stay where
// it is (fixed), and the left and right sides of a segment's channel.
static const int freeSegmentID  = 0;
static const int fixedSegmentID = 1;
static const int channelLeftID  = 2;
static const int channelRightID = 3;

// The first and last index, in the solver's variables, of a range of
// variables whose constraints couldn't all be satisfied.
typedef std::pair<size_t, size_t> UnsatisfiedRange;

// Appends to ranges the ranges of unsatisfied variables in vs, the variables
// of a nudging problem after the solver has run.
//
// vs holds, for each segment, its variable, then its channel's left side if
// the channel is bounded on the left, then its right side if it is bounded
// on the right. A variable has moved if its finalPosition differs from its
// desiredPosition by more than 0.0001. Free segments that moved are ignored.
// Going through vs in order:
//  - a moved left side starts the range (i, i + 1) if the variable after it
//    is a right side and ranges is empty or its last range spans more than
//    one variable; otherwise it is ignored;
//  - a moved right side extends the last range to i if ranges isn't empty;
//    if it is, it starts the range (i - 1, i) if the variable before it is
//    a left side, and is ignored otherwise;
//  - a moved fixed segment extends the last range to i if ranges isn't
//    empty, and starts the range (i, i) if it is.
// Ranges already in ranges count as ranges recorded before vs[0].
//
// A moved side that is ignored records nothing, so if nothing else in vs
// moved, ranges stays as it was.
void recordUnsatisfiedRanges(const Variables& vs,
        std::list<UnsatisfiedRange>& ranges);

// True when the closed boxes a and b have at least one point in common:
// boxes that only touch along an edge or at a corner meet.
bool boxesOverlap(const Box& a, const Box& b);

}

#endif
