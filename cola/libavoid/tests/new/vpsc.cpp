#include "libavoid/vpsc.h"
#include "gtest/gtest.h"
/*
 * Test IncSolver::satisfy() (used by orthogonal nudging) on constraints that
 * cannot all be satisfied.
 *
 * When a violated constraint lies within one block and the active path
 * between its variables has no inequality to split on, the solver must mark
 * that constraint unsatisfiable and go on.
 */

using namespace Avoid;

TEST(VPSC, RelaxesConstraintWithoutSplitPoint) {
    // a == c, c == b (equalities), and b >= a + 5: unsatisfiable.
    // The active path a <-e1- c -e2-> b consists only of equalities, so
    // there is no split point between a and b.
    Variable a(0, 0.0), b(1, 0.0), c(2, 0.0);
    Variables vs{&a, &b, &c};
    Constraint e1(&c, &a, 0, true);
    Constraint e2(&c, &b, 0, true);
    Constraint v(&a, &b, 5);
    Constraints cs{&e1, &e2, &v};

    IncSolver solver(vs, cs);
    solver.satisfy();

    EXPECT_TRUE(v.unsatisfiable);
    EXPECT_FALSE(e1.unsatisfiable);
    EXPECT_FALSE(e2.unsatisfiable);
    EXPECT_DOUBLE_EQ(a.finalPosition, 0.0);
    EXPECT_DOUBLE_EQ(b.finalPosition, 0.0);
    EXPECT_DOUBLE_EQ(c.finalPosition, 0.0);
}
