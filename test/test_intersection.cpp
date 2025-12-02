#define LEDAS_GEOM_IMPLEMENTATION
#include "../ledas_geom.h"

#include <gtest/gtest.h>

using namespace ledas_geom;

TEST(SegmentIntersection, ProperIntersectionInside) {
    Segment3D s1{{0, 0, 0}, {1, 1, 1}};
    Segment3D s2{{0, 1, 1}, {1, 0, 0}};

    Vector3D p;
    bool has = intersect(s1, s2, p);
    Vector3D expected{0.5, 0.5, 0.5};

    EXPECT_TRUE(has);
    EXPECT_TRUE(p.almostEqual(expected));
}

TEST(SegmentIntersection, IntersectionAtEndpoint) {
    Segment3D s1{{0, 0, 0}, {1, 0, 0}};
    Segment3D s2{{1, 0, 0}, {1, 1, 0}};

    Vector3D p;
    bool has = intersect(s1, s2, p);
    Vector3D expected{1, 0, 0};

    EXPECT_TRUE(has);
    EXPECT_TRUE(p.almostEqual(expected));
}

TEST(SegmentIntersection, SkewNoIntersection) {
    Segment3D s1{{0, 0, 0}, {1, 0, 0}};
    Segment3D s2{{0, 1, 1}, {0, 2, 2}};

    Vector3D p;
    bool has = intersect(s1, s2, p);

    EXPECT_FALSE(has);
}

TEST(SegmentIntersection, ParallelDisjoint) {
    Segment3D s1{{0, 0, 0}, {1, 0, 0}};
    Segment3D s2{{0, 1, 0}, {1, 1, 0}};

    Vector3D p;
    bool has = intersect(s1, s2, p);

    EXPECT_FALSE(has);
}

TEST(SegmentIntersection, CollinearTouchAtEndpoint) {
    Segment3D s1{{0, 0, 0}, {1, 0, 0}};
    Segment3D s2{{1, 0, 0}, {2, 0, 0}};

    Vector3D p;
    bool has = intersect(s1, s2, p);
    Vector3D expected{1, 0, 0};

    EXPECT_TRUE(has);
    EXPECT_TRUE(p.almostEqual(expected));
}

TEST(SegmentIntersection, CollinearOverlappingManyPoints) {
    Segment3D s1{{0, 0, 0}, {2, 0, 0}};
    Segment3D s2{{1, 0, 0}, {3, 0, 0}};

    Vector3D p;
    bool has = intersect(s1, s2, p);

    EXPECT_FALSE(has);
}

TEST(SegmentIntersection, DegeneratePointOnSegment) {
    Segment3D s1{{1, 0, 0}, {1, 0, 0}}; \
    Segment3D s2{{0, 0, 0}, {2, 0, 0}};

    Vector3D p;
    bool has = intersect(s1, s2, p);
    Vector3D expected{1, 0, 0};

    EXPECT_TRUE(has);
    EXPECT_TRUE(p.almostEqual(expected));
}

TEST(SegmentIntersection, TwoDifferentPoints) {
    Segment3D s1{{0, 0, 0}, {0, 0, 0}};
    Segment3D s2{{1, 0, 0}, {1, 0, 0}};

    Vector3D p;
    bool has = intersect(s1, s2, p);

    EXPECT_FALSE(has);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
