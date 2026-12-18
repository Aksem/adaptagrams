#include <list>
#include <memory>
#include <utility>
#include <vector>
#include "libavoid/nudging.h"
#include "gtest/gtest.h"
/*
 * recordUnsatisfiedRanges() (nudging.h), on variables built by hand. In each
 * list, a segment's variable is followed by its own channel's sides, as
 * nudging.h describes.
 */

using namespace Avoid;

namespace {

typedef std::list<UnsatisfiedRange> Ranges;

// A variable for the tests: its id, and whether the solver moved it.
struct Var {
    int id;
    bool moved;
};

const Var seg{freeSegmentID, false};
const Var movedSeg{freeSegmentID, true};
const Var fixedSeg{fixedSegmentID, false};
const Var movedFixedSeg{fixedSegmentID, true};
const Var left{channelLeftID, false};
const Var movedLeft{channelLeftID, true};
const Var right{channelRightID, false};
const Var movedRight{channelRightID, true};

class UnsatisfiedRanges : public testing::Test {
protected:
    // Records the ranges of vars, starting from the ranges in ranges.
    Ranges record(const std::vector<Var>& vars, Ranges ranges = Ranges()) {
        return recordWithMove(vars, 1.0, ranges);
    }

    // As record(), with the variables marked as moved moved by distance.
    Ranges recordWithMove(const std::vector<Var>& vars, double distance,
            Ranges ranges = Ranges()) {
        storage.clear();
        Variables vs;
        for (const Var& var : vars) {
            storage.push_back(std::unique_ptr<Variable>(new Variable(var.id, 100.0)));
            storage.back()->finalPosition = 100.0 + (var.moved ? distance : 0.0);
            vs.push_back(storage.back().get());
        }
        recordUnsatisfiedRanges(vs, ranges);
        return ranges;
    }

    std::vector<std::unique_ptr<Variable>> storage;
};

Ranges rangesOf(std::initializer_list<UnsatisfiedRange> ranges) {
    return Ranges(ranges);
}

} // namespace

// ---- Nothing to record ----

// A solution where nothing moved, or only free segments moved, records no
// range: free segments are meant to move.
TEST_F(UnsatisfiedRanges, NothingMovedRecordsNothing) {
    EXPECT_EQ(record({}), Ranges());
    EXPECT_EQ(record({seg, left, right, fixedSeg, seg, left, seg, right}), Ranges());
}

TEST_F(UnsatisfiedRanges, MovedFreeSegmentsRecordNothing) {
    EXPECT_EQ(record({movedSeg, left, right, movedSeg}), Ranges());
}

// A variable counts as moved only beyond 0.0001: the solver's rounding
// doesn't make a range.
TEST_F(UnsatisfiedRanges, MovesUpToToleranceRecordNothing) {
    EXPECT_EQ(recordWithMove({seg, movedLeft, movedRight}, 0.00005), Ranges());
    EXPECT_EQ(recordWithMove({seg, movedLeft, movedRight}, 0.0002),
            rangesOf({{1, 2}}));
}

// ---- Left sides ----

// A moved left side followed by its right side starts a range over the two,
// whether or not the right side moved.
TEST_F(UnsatisfiedRanges, LeftSideFollowedByRightSideStartsRange) {
    EXPECT_EQ(record({seg, movedLeft, right}), rangesOf({{1, 2}}));
    EXPECT_EQ(record({seg, left, right, seg, movedLeft, right}), rangesOf({{4, 5}}));
}

// A moved left side whose channel has no right side, followed by the next
// segment's variable, starts no range.
TEST_F(UnsatisfiedRanges, LeftSideFollowedBySegmentStartsNoRange) {
    EXPECT_EQ(record({seg, movedLeft, seg, left, right}), Ranges());
    EXPECT_EQ(record({seg, movedLeft, fixedSeg}), Ranges());
}

// A moved left side whose channel has no right side, last in the variables,
// starts no range and reads nothing past the end. This is the layout of
// https://github.com/Aksem/adaptagrams/issues/64; without the bounds check
// it fails the Debug build's bounds assertion of the standard library.
TEST_F(UnsatisfiedRanges, LeftSideLastStartsNoRange) {
    EXPECT_EQ(record({seg, movedLeft}), Ranges());
    EXPECT_EQ(record({seg, left, right, seg, movedLeft}), Ranges());
}

// A moved left side starts a range after a range of several variables,
// but not after a range of one variable (a moved fixed segment), which it
// leaves as it is.
TEST_F(UnsatisfiedRanges, LeftSideAfterRange) {
    EXPECT_EQ(record({seg, movedLeft, right, seg, movedLeft, right}),
            rangesOf({{1, 2}, {4, 5}}));
    EXPECT_EQ(record({movedFixedSeg, seg, movedLeft, right}), rangesOf({{0, 0}}));
}

// ---- Right sides ----

// A moved right side starts a range at the left side before it, when there
// is no range yet.
TEST_F(UnsatisfiedRanges, RightSideAfterLeftSideStartsRange) {
    EXPECT_EQ(record({seg, left, movedRight}), rangesOf({{1, 2}}));
}

// A moved right side whose channel has no left side starts no range: the
// variable before it is its segment's.
TEST_F(UnsatisfiedRanges, RightSideWithoutLeftSideStartsNoRange) {
    EXPECT_EQ(record({seg, movedRight}), Ranges());
    EXPECT_EQ(record({seg, left, right, seg, movedRight}), Ranges());
}

// A moved right side first in the variables has nothing before it, and
// starts no range. In the layout nudging.h describes, a segment comes first.
TEST_F(UnsatisfiedRanges, RightSideFirstStartsNoRange) {
    EXPECT_EQ(record({movedRight, seg}), Ranges());
}

// A moved right side extends the last range to itself, whatever is before
// it: its left side, or the next segment's variable when it has none.
TEST_F(UnsatisfiedRanges, RightSideExtendsRange) {
    EXPECT_EQ(record({seg, movedLeft, right, seg, left, movedRight}),
            rangesOf({{1, 5}}));
    EXPECT_EQ(record({seg, movedLeft, right, seg, movedRight}), rangesOf({{1, 4}}));
    EXPECT_EQ(record({movedFixedSeg, seg, movedRight}), rangesOf({{0, 2}}));
}

// ---- Fixed segments ----

// A moved fixed segment starts a range of itself when there is no range,
// and extends the last range to itself otherwise.
TEST_F(UnsatisfiedRanges, FixedSegment) {
    EXPECT_EQ(record({seg, movedFixedSeg}), rangesOf({{1, 1}}));
    EXPECT_EQ(record({seg, movedLeft, right, movedFixedSeg}), rangesOf({{1, 3}}));
    EXPECT_EQ(record({movedFixedSeg, seg, movedFixedSeg}), rangesOf({{0, 2}}));
}

// ---- Ranges given ----

// Ranges already in the list count as ranges recorded before the first
// variable: a moved right side or fixed segment extends the last one, and a
// moved left side starts a new range only after a range of several
// variables.
TEST_F(UnsatisfiedRanges, ContinuesRangesGiven) {
    EXPECT_EQ(record({seg, left, movedRight}, rangesOf({{7, 8}})), rangesOf({{7, 2}}));
    EXPECT_EQ(record({seg, movedFixedSeg}, rangesOf({{7, 8}})), rangesOf({{7, 1}}));
    EXPECT_EQ(record({seg, movedLeft, right}, rangesOf({{7, 8}})),
            rangesOf({{7, 8}, {1, 2}}));
    EXPECT_EQ(record({seg, movedLeft, right}, rangesOf({{7, 7}})), rangesOf({{7, 7}}));
    EXPECT_EQ(record({seg, left, right}, rangesOf({{7, 8}})), rangesOf({{7, 8}}));
}
