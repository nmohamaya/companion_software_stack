// tests/test_dstar_lite_planner.cpp
// Unit tests for D* Lite Incremental Path Planner (Issue #158).
#include "planner/dstar_lite_planner.h"
#include "planner/grid_planner_base.h"
#include "planner/occupancy_grid_3d.h"
#include "planner/planner_factory.h"

#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

using namespace drone::planner;

// ═════════════════════════════════════════════════════════════
// OccupancyGrid3D basic tests (ported from test_astar_planner.cpp)
// ═════════════════════════════════════════════════════════════

TEST(OccupancyGrid3DTest, EmptyGridHasNoOccupied) {
    OccupancyGrid3D grid(0.5f, 50.0f, 1.5f);
    EXPECT_EQ(grid.occupied_count(), 0u);
    EXPECT_FALSE(grid.is_occupied({0, 0, 0}));
}

TEST(OccupancyGrid3DTest, WorldToGridRoundTrip) {
    OccupancyGrid3D grid(0.5f, 50.0f, 1.5f);

    auto cell  = grid.world_to_grid(2.5f, -1.0f, 3.0f);
    auto world = grid.grid_to_world(cell);

    EXPECT_NEAR(world[0], 2.5f, 0.5f);
    EXPECT_NEAR(world[1], -1.0f, 0.5f);
    EXPECT_NEAR(world[2], 3.0f, 0.5f);
}

TEST(OccupancyGrid3DTest, InBoundsCheck) {
    OccupancyGrid3D grid(1.0f, 10.0f, 1.0f);
    EXPECT_TRUE(grid.in_bounds({0, 0, 0}));
    EXPECT_TRUE(grid.in_bounds({10, 10, 10}));
    EXPECT_FALSE(grid.in_bounds({11, 0, 0}));
    EXPECT_FALSE(grid.in_bounds({0, -11, 0}));
}

TEST(OccupancyGrid3DTest, UpdateFromObjectsInflates) {
    OccupancyGrid3D grid(1.0f, 20.0f, 2.0f);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 5.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    grid.update_from_objects(objects, pose);

    EXPECT_TRUE(grid.is_occupied({5, 5, 5}));
    EXPECT_TRUE(grid.is_occupied({6, 5, 5}));
    EXPECT_TRUE(grid.is_occupied({5, 6, 5}));
    EXPECT_FALSE(grid.is_occupied({0, 0, 0}));
    EXPECT_GT(grid.occupied_count(), 1u);
}

TEST(OccupancyGrid3DTest, LowConfidenceSkipped) {
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 5.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.1f;  // below 0.3 threshold

    drone::ipc::Pose pose{};
    grid.update_from_objects(objects, pose);

    EXPECT_EQ(grid.occupied_count(), 0u);
}

TEST(OccupancyGrid3DTest, ClearResetsGrid) {
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 5.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    grid.update_from_objects(objects, pose);
    EXPECT_GT(grid.occupied_count(), 0u);

    grid.clear();
    EXPECT_EQ(grid.occupied_count(), 0u);
}

// ═════════════════════════════════════════════════════════════
// Known-obstacle suppression (Issue #237)
// ═════════════════════════════════════════════════════════════

TEST(OccupancyGrid3DTest, PromotedCellStillAcceptsDynamicDetections) {
    // Grid with promotion_hits=2: after 2 observations a cell promotes.
    // Subsequent detections near the promoted position create dynamic
    // cells (needed for navigation avoidance) but do NOT accumulate
    // further promotion hits (prevents runaway wall growth). Issue #237.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/2);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                 = 1;
    objects.objects[0].position_x       = 5.0f;
    objects.objects[0].position_y       = 5.0f;
    objects.objects[0].position_z       = 5.0f;
    objects.objects[0].confidence       = 0.9f;
    objects.objects[0].depth_confidence = 1.0f;
    drone::ipc::Pose pose{};

    // Two observations → cell promoted to static
    grid.update_from_objects(objects, pose);
    grid.update_from_objects(objects, pose);
    size_t static_after_promote = grid.static_count();
    EXPECT_GT(static_after_promote, 0u);

    // Clear dynamic cells, then detect at an offset position (parallax).
    // Dynamic cells are created, but no further promotion occurs.
    grid.clear_dynamic();
    EXPECT_EQ(grid.occupied_count(), 0u);

    objects.objects[0].position_x = 7.0f;  // 2 cells away — partial overlap
    // Many repeated observations — none should promote because center
    // is adjacent to existing static cells (promotion suppressed).
    for (int i = 0; i < 10; ++i) {
        grid.update_from_objects(objects, pose);
    }
    // Dynamic cells created for avoidance
    EXPECT_GT(grid.occupied_count(), 0u);
    // Static count did NOT grow — promotion was suppressed near known obstacles
    EXPECT_EQ(grid.static_count(), static_after_promote);
}

// ─── Issue #824 — per-object inflation flood-guard ───────────────────────────
// A radar-confirmed object inflates using its back-projected estimated_radius_m,
// previously clamped only to the grid half-extent (a #792 hang-guard). A
// degenerate ~46 m radius could inflate ONE object across the whole grid and seal
// it (observed: ~1686 cells → mission stall). Fix A caps the per-object footprint
// at max_obstacle_inflation_radius_m.
namespace {
// Build a grid with a given flood-guard cap; all other params are sensible
// defaults. resolution=1 m, extent=50 m → half_extent = 50 cells (legacy cap).
OccupancyGrid3D make_flood_grid(float max_obstacle_inflation_radius_m) {
    return OccupancyGrid3D(/*resolution=*/1.0f, /*extent=*/50.0f, /*inflation=*/1.5f,
                           /*cell_ttl_s=*/3.0f, /*min_confidence=*/0.3f, /*promotion_hits=*/0,
                           /*radar_promotion_hits=*/1u, /*min_promotion_depth_confidence=*/0.3f,
                           /*max_static_cells=*/0, /*prediction_enabled=*/false,
                           /*prediction_dt_s=*/2.0f, /*require_radar_for_promotion=*/false,
                           /*voxel_promotion_hits=*/3, /*static_cell_ttl_s=*/30.0f,
                           /*voxel_instance_promotion_observations=*/0,
                           /*min_obstacle_altitude_m=*/0.0f, /*dynamic_confirmation_hits=*/1,
                           /*min_promotion_altitude_m=*/0.0f, max_obstacle_inflation_radius_m);
}

// One radar-confirmed object with a degenerate 20 m back-projected radius, placed
// at (30,0) — far enough that its inflated disk does not cover the drone at the
// origin (an object whose footprint overlaps the drone cell is skipped entirely,
// which would confound the count). The real bug used ~46 m; 20 m keeps the test
// geometry clean while still exceeding any sane cap.
drone::ipc::DetectedObjectList degenerate_radar_object() {
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 30.0f;
    objects.objects[0].position_y         = 0.0f;
    objects.objects[0].position_z         = 2.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].radar_update_count = 5;      // radar-confirmed → uses estimated_radius_m
    objects.objects[0].estimated_radius_m = 20.0f;  // degenerate, floods the grid pre-fix
    return objects;
}
}  // namespace

// Total obstacle footprint across both layers. A radar-confirmed object promotes
// straight to the STATIC layer, so the flood shows up in static_count(), not
// occupied_count() (the dynamic layer). Check the sum to be layer-agnostic.
static size_t total_footprint(const OccupancyGrid3D& g) {
    return g.occupied_count() + g.static_count();
}

TEST(Issue824FloodGuard, DegenerateRadiusClampedToMax) {
    // With the guard active (5 m cap), a 20 m radar radius must NOT flood the grid.
    OccupancyGrid3D  grid    = make_flood_grid(/*max_obstacle_inflation_radius_m=*/5.0f);
    auto             objects = degenerate_radar_object();
    drone::ipc::Pose pose{};
    grid.update_from_objects(objects, pose);

    // Capped at 5 m on a 1 m grid ≈ a disk of radius ~5 cells (~80 cells), NOT the
    // ~1300-cell disk a 20 m radius would produce. Bound generously.
    EXPECT_GT(total_footprint(grid), 0u);
    EXPECT_LT(total_footprint(grid), 300u);
    // The guard must record that it bounded this object.
    EXPECT_GT(grid.total_radius_clamped(), 0u);
}

TEST(Issue824FloodGuard, DisabledPreservesLegacyAndClampShrinksFootprint) {
    auto             objects = degenerate_radar_object();
    drone::ipc::Pose pose{};

    // Guard disabled (0) → legacy half-extent cap → large flooded footprint (the bug).
    OccupancyGrid3D legacy = make_flood_grid(/*max_obstacle_inflation_radius_m=*/0.0f);
    legacy.update_from_objects(objects, pose);
    EXPECT_EQ(legacy.total_radius_clamped(), 0u);  // guard off → never counts
    EXPECT_GT(total_footprint(legacy), 1000u);     // the flood: one object → >1000 cells

    // Guard active → strictly smaller footprint than legacy (fail-safe: only shrinks).
    OccupancyGrid3D guarded = make_flood_grid(/*max_obstacle_inflation_radius_m=*/5.0f);
    guarded.update_from_objects(objects, pose);

    EXPECT_LT(total_footprint(guarded), total_footprint(legacy));
    EXPECT_GT(guarded.total_radius_clamped(), 0u);
}

TEST(OccupancyGrid3DTest, AdjacentDetectionStillInserted) {
    // Parallax causes detections 1 cell away from the promoted cell.
    // These detections are still inserted as dynamic cells — the
    // close-range position may be more accurate than the promoted one.
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/2);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                 = 1;
    objects.objects[0].position_x       = 5.0f;
    objects.objects[0].position_y       = 5.0f;
    objects.objects[0].position_z       = 5.0f;
    objects.objects[0].confidence       = 0.9f;
    objects.objects[0].depth_confidence = 1.0f;
    drone::ipc::Pose pose{};

    // Promote the cell at (5,5,5)
    grid.update_from_objects(objects, pose);
    grid.update_from_objects(objects, pose);
    EXPECT_GT(grid.static_count(), 0u);
    grid.clear_dynamic();

    // New detection 1m away (1 cell on 1m grid) — parallax offset
    objects.objects[0].position_x = 6.0f;
    grid.update_from_objects(objects, pose);
    // Adjacent to promoted cell — still inserted for better position accuracy
    EXPECT_GT(grid.occupied_count(), 0u);
}

TEST(OccupancyGrid3DTest, FarDetectionNotSuppressed) {
    // A detection far from any promoted cell should NOT be suppressed.
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/2);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                 = 1;
    objects.objects[0].position_x       = 5.0f;
    objects.objects[0].position_y       = 5.0f;
    objects.objects[0].position_z       = 5.0f;
    objects.objects[0].confidence       = 0.9f;
    objects.objects[0].depth_confidence = 1.0f;
    drone::ipc::Pose pose{};

    // Promote the cell at (5,5,5)
    grid.update_from_objects(objects, pose);
    grid.update_from_objects(objects, pose);
    grid.clear_dynamic();

    // New detection 5m away — definitely a different obstacle
    objects.objects[0].position_x = 10.0f;
    grid.update_from_objects(objects, pose);
    // Should NOT be suppressed
    EXPECT_GT(grid.occupied_count(), 0u);
}

TEST(OccupancyGrid3DTest, SuppressionDisabledWhenPromotionOff) {
    // When promotion_hits=0, suppression is disabled — all detections accepted.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/0);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 5.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;
    drone::ipc::Pose pose{};

    grid.update_from_objects(objects, pose);
    EXPECT_GT(grid.occupied_count(), 0u);
    grid.clear_dynamic();

    // Same position again — no promotion possible, so no suppression
    grid.update_from_objects(objects, pose);
    EXPECT_GT(grid.occupied_count(), 0u);
}

// ═════════════════════════════════════════════════════════════
// HD-map proximity suppression (Issue #389)
// Radar-confirmed detections near HD-map obstacles must NOT promote.
// ═════════════════════════════════════════════════════════════

TEST(OccupancyGrid3DTest, HdMapSuppressesRadarPromotion) {
    // HD-map obstacle at (5,5) r=1.0m. With resolution=1.0m and inflation=0.5m,
    // r_cells = ceil(1.0/1.0) + 1 = 2, so footprint covers (3,3)→(7,7) in XY.
    // Place radar detection at (8,5) — just OUTSIDE the footprint but adjacent
    // to hd_map_cell (7,5). This exercises near_hd_map_cell_() specifically.
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/0,
                         /*radar_promo=*/3);
    grid.add_static_obstacle(5.0f, 5.0f, 1.0f, 3.0f);
    size_t static_after_hdmap = grid.static_count();
    EXPECT_GT(grid.hd_map_cell_count(), 0u);

    // Radar-confirmed object just outside HD-map footprint (grid cell 8,5)
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 8.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 2.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].radar_update_count = 10;
    objects.objects[0].estimated_radius_m = 0.0f;
    drone::ipc::Pose pose{};

    for (int i = 0; i < 20; ++i) {
        grid.update_from_objects(objects, pose);
    }
    // Static count should NOT have grown — near_hd_map_cell_() suppressed promotion.
    EXPECT_EQ(grid.static_count(), static_after_hdmap);
}

TEST(OccupancyGrid3DTest, HdMapAllowsRadarPromotionFarAway) {
    // HD-map obstacle at (5,5), radar-confirmed detection at (15,15) — far away.
    // Promotion should proceed normally — this is a genuinely new obstacle.
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/0,
                         /*radar_promo=*/3);
    grid.add_static_obstacle(5.0f, 5.0f, 1.0f, 3.0f);
    size_t static_after_hdmap = grid.static_count();

    // Radar-confirmed object far from HD-map
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 15.0f;
    objects.objects[0].position_y         = 15.0f;
    objects.objects[0].position_z         = 2.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].radar_update_count = 10;
    objects.objects[0].estimated_radius_m = 0.0f;
    drone::ipc::Pose pose{};

    grid.update_from_objects(objects, pose);
    // Static count should grow — new obstacle promoted via radar
    EXPECT_GT(grid.static_count(), static_after_hdmap);
}

TEST(OccupancyGrid3DTest, NoHdMapRadarPromotionUnchanged) {
    // No HD-map — radar-confirmed detections should promote as before.
    // Regression test: ensure the HD-map check doesn't break normal flow.
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/0,
                         /*radar_promo=*/3);
    EXPECT_EQ(grid.hd_map_cell_count(), 0u);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 2.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].radar_update_count = 10;
    objects.objects[0].estimated_radius_m = 0.0f;
    drone::ipc::Pose pose{};

    grid.update_from_objects(objects, pose);
    // Should promote — no HD-map to suppress it
    EXPECT_GT(grid.static_count(), 0u);
}

TEST(OccupancyGrid3DTest, HdMapAdjacentCellAlsoSuppressed) {
    // HD-map obstacle at (5,5) r=0.5m. With resolution=1.0m and inflation=0.5m,
    // r_cells = ceil(0.5/1.0) + 1 = 2, so footprint covers (3,3)→(7,7) in XY.
    // Place detection at (8,6) — outside the footprint but diagonally adjacent
    // to hd_map_cell (7,5). near_hd_map_cell_() checks ±1 in x and y, so
    // (7,5) is at dx=-1,dy=-1 from (8,6) — within the 3x3 neighborhood.
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/0,
                         /*radar_promo=*/3);
    grid.add_static_obstacle(5.0f, 5.0f, 0.5f, 3.0f);
    size_t static_after_hdmap = grid.static_count();

    // Detection at (8,6) — outside footprint, diagonally adjacent to HD-map edge
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 8.0f;
    objects.objects[0].position_y         = 6.0f;
    objects.objects[0].position_z         = 2.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].radar_update_count = 10;
    objects.objects[0].estimated_radius_m = 0.0f;
    drone::ipc::Pose pose{};

    for (int i = 0; i < 10; ++i) {
        grid.update_from_objects(objects, pose);
    }
    // Promotion suppressed — near_hd_map_cell_() catches diagonal adjacency
    EXPECT_EQ(grid.static_count(), static_after_hdmap);
}

TEST(OccupancyGrid3DTest, HdMapCellCountMatchesStaticCount) {
    // hd_map_cell_count() should match hd_map_static_count() after loading.
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/0);
    grid.add_static_obstacle(5.0f, 5.0f, 1.0f, 3.0f);
    EXPECT_EQ(grid.hd_map_cell_count(), grid.hd_map_static_count());
    EXPECT_EQ(grid.hd_map_cell_count(), grid.static_count());

    // After clear_static(), both should be zero
    grid.clear_static();
    EXPECT_EQ(grid.hd_map_cell_count(), 0u);
    EXPECT_EQ(grid.hd_map_static_count(), 0u);
}

// ═════════════════════════════════════════════════════════════
// GridCellHash + factory tests (ported from test_astar_planner.cpp)
// ═════════════════════════════════════════════════════════════

TEST(GridCellHashTest, DifferentCellsDifferentHashes) {
    GridCellHash h;
    EXPECT_NE(h({0, 0, 0}), h({1, 0, 0}));
    EXPECT_NE(h({0, 0, 0}), h({0, 1, 0}));
    EXPECT_NE(h({0, 0, 0}), h({0, 0, 1}));
}

TEST(GridCellHashTest, SameCellSameHash) {
    GridCellHash h;
    EXPECT_EQ(h({3, 4, 5}), h({3, 4, 5}));
}

TEST(PathPlannerFactory, FactoryCreatesDStarLite) {
    auto result = create_path_planner("dstar_lite");
    ASSERT_TRUE(result.is_ok());
    EXPECT_NE(result.value(), nullptr);
    EXPECT_EQ(result.value()->name(), "DStarLitePlanner");
}

TEST(PathPlannerFactory, UnknownReturnsError) {
    auto result = create_path_planner("nonexistent");
    EXPECT_TRUE(result.is_err());
}

// ═════════════════════════════════════════════════════════════
// Change tracking tests (OccupancyGrid3D)
// ═════════════════════════════════════════════════════════════

TEST(ChangeTrackingTest, RecordsNewCells) {
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 5.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    grid.update_from_objects(objects, pose);

    EXPECT_GT(grid.pending_changes(), 0u);
    auto changes = grid.drain_changes();
    EXPECT_GT(changes.size(), 0u);

    // All newly inserted cells should be marked as occupied
    for (const auto& [cell, is_occupied] : changes) {
        EXPECT_TRUE(is_occupied);
        (void)cell;
    }
}

TEST(ChangeTrackingTest, RecordsExpiredCells) {
    // Use very short TTL so cells expire quickly
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, 0.001f);  // 1ms TTL

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 3.0f;
    objects.objects[0].position_y = 3.0f;
    objects.objects[0].position_z = 3.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    grid.update_from_objects(objects, pose);
    grid.drain_changes();  // clear insertion changes

    // Wait for TTL to expire
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // Trigger expiry with an empty detection
    drone::ipc::DetectedObjectList empty{};
    empty.num_objects = 0;
    grid.update_from_objects(empty, pose);

    auto changes = grid.drain_changes();
    // Should have removal changes
    bool has_removal = false;
    for (const auto& [cell, is_occupied] : changes) {
        if (!is_occupied) has_removal = true;
        (void)cell;
    }
    EXPECT_TRUE(has_removal);
}

TEST(ChangeTrackingTest, DrainChangesClears) {
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 5.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    grid.update_from_objects(objects, pose);

    auto changes = grid.drain_changes();
    EXPECT_GT(changes.size(), 0u);

    // Second drain should be empty
    auto changes2 = grid.drain_changes();
    EXPECT_EQ(changes2.size(), 0u);
}

TEST(ChangeTrackingTest, StaticObstacleChangesTracked) {
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f);

    grid.add_static_obstacle(5.0f, 5.0f, 1.0f, 3.0f);
    auto changes = grid.drain_changes();
    EXPECT_GT(changes.size(), 0u);

    // All should be insertions
    for (const auto& [cell, is_occupied] : changes) {
        EXPECT_TRUE(is_occupied);
        (void)cell;
    }
}

// ═════════════════════════════════════════════════════════════
// D* Lite search tests
// ═════════════════════════════════════════════════════════════

TEST(DStarLiteSearchTest, TrivialStartEqualsGoal) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 10.0f;
    config.inflation_radius_m = 1.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 0.0;

    Waypoint target{0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    // At goal — velocity should be near zero after smoothing
    EXPECT_NEAR(cmd.velocity_x, 0.0f, 0.5f);
    EXPECT_NEAR(cmd.velocity_y, 0.0f, 0.5f);
}

TEST(DStarLiteSearchTest, StraightLinePath) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_GT(cmd.velocity_x, 0.0f);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());
}

TEST(DStarLiteSearchTest, PathAround3DObstacle) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    DStarLitePlanner planner(config);

    // Place a wall of obstacles along x=5, y=-2..2
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int y = -2; y <= 2; ++y) {
        for (int z = 3; z <= 7; ++z) {
            if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
            objects.objects[idx].position_x = 5.0f;
            objects.objects[idx].position_y = static_cast<float>(y);
            objects.objects[idx].position_z = static_cast<float>(z);
            objects.objects[idx].confidence = 0.9f;
            ++idx;
        }
    }
    objects.num_objects = idx;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    planner.update_obstacles(objects, pose);

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    // Path should go around the obstacle
    EXPECT_GT(planner.cached_path().size(), 10u);
}

TEST(Issue824FloodGuard, DefaultRouteClearsSingleLargeRadarObstacle) {
    GridPlannerConfig config;
    config.resolution_m  = 1.0f;
    config.grid_extent_m = 40.0f;
    DStarLitePlanner planner(config);

    constexpr float obstacle_x            = 16.0f;
    constexpr float obstacle_radius       = 10.0f;
    auto            objects               = degenerate_radar_object();
    objects.objects[0].position_x         = obstacle_x;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].estimated_radius_m = obstacle_radius;
    drone::ipc::Pose pose{};
    pose.translation[2] = 5.0f;
    planner.update_obstacles(objects, pose);
    EXPECT_TRUE(planner.grid().is_occupied({16, 9, 5}));

    const Waypoint target{32.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    ASSERT_TRUE(planner.plan(pose, target).valid);
    ASSERT_FALSE(planner.using_direct_fallback());
    const auto& path = planner.cached_path();
    ASSERT_GT(path.size(), 1u);
    EXPECT_NEAR(path.back()[0], target.x, config.resolution_m);
    for (size_t i = 1; i < path.size(); ++i) {
        const auto& from      = path[i - 1];
        const auto& to        = path[i];
        const float dx        = to[0] - from[0];
        const float dy        = to[1] - from[1];
        const float length_sq = dx * dx + dy * dy;
        const float closest =
            length_sq > 0.0f
                ? std::clamp(((obstacle_x - from[0]) * dx - from[1] * dy) / length_sq, 0.0f, 1.0f)
                : 0.0f;
        EXPECT_GE(std::hypot(from[0] + closest * dx - obstacle_x, from[1] + closest * dy),
                  obstacle_radius);
    }
}

TEST(DStarLiteSearchTest, UnreachableGoalUsesDirectFallback) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 5.0f;
    config.inflation_radius_m = 2.0f;
    DStarLitePlanner planner(config);

    // Surround the goal completely with obstacles — the goal snap may find
    // a free cell laterally, so what we really test is that the planner
    // produces a valid command regardless of whether it falls back or not.
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int dy = -3; dy <= 3; ++dy) {
        for (int dx = -3; dx <= 3; ++dx) {
            if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
            objects.objects[idx].position_x = 4.0f + static_cast<float>(dx) * 0.5f;
            objects.objects[idx].position_y = static_cast<float>(dy) * 0.5f;
            objects.objects[idx].position_z = 0.0f;
            objects.objects[idx].confidence = 0.9f;
            ++idx;
        }
    }
    objects.num_objects = idx;

    drone::ipc::Pose pose{};
    planner.update_obstacles(objects, pose);

    Waypoint target{4.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    // Whether the planner finds a snapped path or falls back to direct,
    // it must produce a valid command.
    EXPECT_TRUE(cmd.valid);
}

TEST(DStarLiteSearchTest, StartBlocked_BFSEscape) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 5.0f;
    config.inflation_radius_m = 0.5f;
    DStarLitePlanner planner(config);

    // Place obstacle on the start position
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 0.0f;
    objects.objects[0].position_y = 0.0f;
    objects.objects[0].position_z = 0.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    planner.update_obstacles(objects, pose);

    // Goal is nearby and free
    Waypoint target{4.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
}

TEST(DStarLiteSearchTest, GoalOutOfBounds) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 5.0f;
    config.inflation_radius_m = 0.5f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    Waypoint         target{100.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};

    auto cmd = planner.plan(pose, target);
    // Goal snapping should try to find a nearby cell, but if all fail → direct fallback
    EXPECT_TRUE(cmd.valid);
}

// ═════════════════════════════════════════════════════════════
// Incremental replanning tests
// ═════════════════════════════════════════════════════════════

TEST(DStarLiteIncrementalTest, NewObstacleOnPath) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    config.replan_interval_s  = -1.0f;  // always replan
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};

    // First plan — clear grid, should find straight path
    auto cmd1 = planner.plan(pose, target);
    EXPECT_TRUE(cmd1.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_GT(planner.cached_path().size(), 1u);

    // Add a wall of obstacles on the path (x=5, y=-3..3, z=3..7)
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int y = -3; y <= 3; ++y) {
        for (int z = 3; z <= 7; ++z) {
            if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
            objects.objects[idx].position_x = 5.0f;
            objects.objects[idx].position_y = static_cast<float>(y);
            objects.objects[idx].position_z = static_cast<float>(z);
            objects.objects[idx].confidence = 0.9f;
            ++idx;
        }
    }
    objects.num_objects = idx;
    planner.update_obstacles(objects, pose);

    // Second plan — should find path around obstacle wall
    auto cmd2 = planner.plan(pose, target);
    EXPECT_TRUE(cmd2.valid);
    EXPECT_FALSE(planner.using_direct_fallback());

    // Verify the path does not go through occupied cells
    const auto& grid = planner.grid();
    const auto& path = planner.cached_path();
    EXPECT_GE(path.size(), 2u);
    bool avoids_occupied = true;
    for (const auto& wp : path) {
        auto cell = grid.world_to_grid(wp[0], wp[1], wp[2]);
        if (grid.is_occupied(cell)) {
            avoids_occupied = false;
        }
    }
    EXPECT_TRUE(avoids_occupied);
}

TEST(DStarLiteIncrementalTest, ObstacleRemoved) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    config.replan_interval_s  = -1.0f;
    DStarLitePlanner planner(config);

    // Start with obstacle on the path
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 0.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    planner.update_obstacles(objects, pose);

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};

    auto cmd1 = planner.plan(pose, target);
    EXPECT_TRUE(cmd1.valid);

    // Plan again with no new detections — obstacle persists due to TTL
    // but the planner should still produce a valid command
    drone::ipc::DetectedObjectList empty{};
    empty.num_objects = 0;
    planner.update_obstacles(empty, pose);

    auto cmd2 = planner.plan(pose, target);
    EXPECT_TRUE(cmd2.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
}

TEST(DStarLiteIncrementalTest, GoalChange_Reinitialises) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    config.replan_interval_s  = -1.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target1{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd1 = planner.plan(pose, target1);
    EXPECT_TRUE(cmd1.valid);

    // Change goal — should reinitialise
    Waypoint target2{0.0f, 10.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd2 = planner.plan(pose, target2);
    EXPECT_TRUE(cmd2.valid);
    // New goal direction should reflect in velocity
    EXPECT_GT(cmd2.velocity_y, 0.0f);
}

TEST(DStarLiteIncrementalTest, DroneMovement_UpdatesKm) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    config.replan_interval_s  = -1.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd1 = planner.plan(pose, target);
    EXPECT_TRUE(cmd1.valid);

    // Move drone closer to goal
    pose.translation[0] = 3.0;
    auto cmd2           = planner.plan(pose, target);
    EXPECT_TRUE(cmd2.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
}

// ═════════════════════════════════════════════════════════════
// Timeout tests
// ═════════════════════════════════════════════════════════════

TEST(DStarLiteTimeoutTest, MaxSearchTimeEnforced) {
    GridPlannerConfig config;
    config.resolution_m       = 0.5f;
    config.grid_extent_m      = 50.0f;
    config.inflation_radius_m = 0.5f;
    config.max_search_time_ms = 1.0f;    // 1ms — very tight
    config.max_iterations     = 500000;  // high iter limit so timeout triggers first
    config.replan_interval_s  = 0.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 0.0;

    // Far goal to force many iterations
    Waypoint target{40.0f, 40.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};

    auto start_time = std::chrono::steady_clock::now();
    auto cmd        = planner.plan(pose, target);
    auto elapsed_ms =
        std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start_time)
            .count();

    EXPECT_TRUE(cmd.valid);
    // Should complete relatively quickly (within ~50ms even with overhead)
    EXPECT_LT(elapsed_ms, 500.0f);
}

TEST(DStarLiteTimeoutTest, FallbackOnTimeout) {
    GridPlannerConfig config;
    config.resolution_m       = 0.1f;  // very fine grid → many cells
    config.grid_extent_m      = 50.0f;
    config.inflation_radius_m = 0.5f;
    config.max_search_time_ms = 0.001f;  // unrealistically tight timeout
    config.max_iterations     = 500000;
    config.replan_interval_s  = 0.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    Waypoint         target{40.0f, 40.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};

    auto cmd = planner.plan(pose, target);
    EXPECT_TRUE(cmd.valid);
    // With such a tight timeout, the planner likely falls back to direct
    // (though it may find a partial path — either way, cmd should be valid)
}

// ═════════════════════════════════════════════════════════════
// Integration tests
// ═════════════════════════════════════════════════════════════

TEST(DStarLiteIntegrationTest, PlanReturnsValidCmd) {
    DStarLitePlanner planner;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};

    auto cmd = planner.plan(pose, target);
    EXPECT_TRUE(cmd.valid);
    EXPECT_GT(cmd.timestamp_ns, 0u);
    EXPECT_GT(cmd.velocity_x, 0.0f);
    EXPECT_NEAR(cmd.target_x, 10.0f, 0.01f);
}

TEST(DStarLiteIntegrationTest, GoalSnappingWorks) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 10.0f;
    config.inflation_radius_m = 0.5f;
    DStarLitePlanner planner(config);

    // Block the goal with an obstacle
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 0.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    planner.update_obstacles(objects, pose);

    Waypoint target{5.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    // Goal snap should redirect — planner should NOT use direct fallback
    EXPECT_FALSE(planner.using_direct_fallback());
}

TEST(DStarLiteIntegrationTest, EMASmoothing) {
    GridPlannerConfig config;
    config.resolution_m    = 1.0f;
    config.grid_extent_m   = 20.0f;
    config.smoothing_alpha = 0.1f;  // heavy smoothing
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};

    // First call — velocity should be small due to smoothing from zero
    auto  cmd1 = planner.plan(pose, target);
    float v1   = cmd1.velocity_x;

    // Second call with same inputs — velocity should increase
    auto  cmd2 = planner.plan(pose, target);
    float v2   = cmd2.velocity_x;

    EXPECT_GT(v2, v1);
}

TEST(DStarLiteIntegrationTest, SpeedRampingNearTarget) {
    GridPlannerConfig config;
    config.resolution_m    = 1.0f;
    config.grid_extent_m   = 20.0f;
    config.smoothing_alpha = 1.0f;  // no smoothing for clearer test
    config.path_speed_mps  = 3.0f;
    DStarLitePlanner planner(config);

    // Drone close to target
    drone::ipc::Pose pose{};
    pose.translation[0] = 9.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    // Velocity should be less than cruise speed due to ramping
    float speed = std::sqrt(cmd.velocity_x * cmd.velocity_x + cmd.velocity_y * cmd.velocity_y +
                            cmd.velocity_z * cmd.velocity_z);
    EXPECT_LT(speed, config.path_speed_mps);
}

TEST(DStarLiteIntegrationTest, UpdateObstaclesIntegration) {
    DStarLitePlanner planner;

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 5.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    planner.update_obstacles(objects, pose);

    EXPECT_GT(planner.grid().occupied_count(), 0u);
}

TEST(DStarLiteIntegrationTest, FactoryRegistered) {
    auto result = create_path_planner("dstar_lite");
    ASSERT_TRUE(result.is_ok());
    EXPECT_EQ(result.value()->name(), "DStarLitePlanner");
}

// ═════════════════════════════════════════════════════════════
// Name test
// ═════════════════════════════════════════════════════════════

TEST(DStarLitePlannerTest, NameIsCorrect) {
    DStarLitePlanner planner;
    EXPECT_EQ(planner.name(), "DStarLitePlanner");
}

// ═════════════════════════════════════════════════════════════
// Config wiring tests (Issue #228)
// ═════════════════════════════════════════════════════════════

TEST(GridPlannerConfigTest, CellTTL_PassedToGrid) {
    // Custom TTL should propagate through GridPlannerConfig → GridPlannerBase → OccupancyGrid3D.
    // We verify indirectly: a cell inserted at t=0 should expire after the configured TTL.
    GridPlannerConfig cfg;
    cfg.cell_ttl_s = 0.05f;  // 50ms TTL — short to keep test fast
    DStarLitePlanner planner(cfg);

    // Insert an object into the grid
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0]            = {};
    objects.objects[0].confidence = 0.9f;
    objects.objects[0].position_x = 10.0f;
    objects.objects[0].position_y = 10.0f;
    objects.objects[0].position_z = 2.0f;
    objects.timestamp_ns =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count());

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    planner.update_obstacles(objects, pose);
    EXPECT_GT(planner.grid().occupied_count(), 0u);

    // Wait for TTL to expire (50ms + margin)
    std::this_thread::sleep_for(std::chrono::milliseconds(80));

    // Trigger another update with zero objects to run expiry
    drone::ipc::DetectedObjectList empty{};
    empty.num_objects = 0;
    planner.update_obstacles(empty, pose);
    EXPECT_EQ(planner.grid().occupied_count(), 0u);
}

TEST(OccupancyGrid3DTest, MinConfidence_Configurable) {
    // Objects below the configured min_confidence should be rejected by the grid.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, 3.0f, 0.5f);  // min_confidence = 0.5

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects = 2;
    objects.timestamp_ns =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count());

    // Object 0: confidence 0.4 — below threshold, should be rejected
    objects.objects[0]            = {};
    objects.objects[0].confidence = 0.4f;
    objects.objects[0].position_x = 10.0f;
    objects.objects[0].position_y = 10.0f;
    objects.objects[0].position_z = 2.0f;

    // Object 1: confidence 0.6 — above threshold, should be accepted
    objects.objects[1]            = {};
    objects.objects[1].confidence = 0.6f;
    objects.objects[1].position_x = -10.0f;
    objects.objects[1].position_y = -10.0f;
    objects.objects[1].position_z = 2.0f;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    grid.update_from_objects(objects, pose);

    // Only the high-confidence object should have populated cells
    auto cell_high = grid.world_to_grid(-10.0f, -10.0f, 2.0f);
    auto cell_low  = grid.world_to_grid(10.0f, 10.0f, 2.0f);
    EXPECT_TRUE(grid.is_occupied(cell_high));
    EXPECT_FALSE(grid.is_occupied(cell_low));
}

TEST(OccupancyGrid3DTest, DefaultMinConfidence_IsZeroPointThree) {
    // Default min_confidence should be 0.3 (backward compatibility)
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, 3.0f);  // no min_confidence arg

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects = 1;
    objects.timestamp_ns =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count());

    // Object at confidence 0.25 — below default 0.3
    objects.objects[0]            = {};
    objects.objects[0].confidence = 0.25f;
    objects.objects[0].position_x = 10.0f;
    objects.objects[0].position_y = 10.0f;
    objects.objects[0].position_z = 2.0f;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    grid.update_from_objects(objects, pose);

    auto cell = grid.world_to_grid(10.0f, 10.0f, 2.0f);
    EXPECT_FALSE(grid.is_occupied(cell));
}

// ═════════════════════════════════════════════════════════════
// Queue performance tests (Issue #234)
// ═════════════════════════════════════════════════════════════

TEST(DStarLiteQueueTest, LargeGridWithObstaclesCompletesWithinTimeout) {
    // With the O(log N) queue_index_ fix, a densely-occupied grid should
    // complete search within the timeout rather than falling back.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 50.0f;
    config.inflation_radius_m = 2.0f;
    config.max_search_time_ms = 200.0f;
    config.max_iterations     = 500000;
    config.replan_interval_s  = 0.0f;
    DStarLitePlanner planner(config);

    // Add obstacles to populate the grid — simulate detected objects
    drone::ipc::DetectedObjectList objects{};
    objects.timestamp_ns =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count());
    objects.num_objects = 6;
    // Scatter obstacles across the grid
    float positions[][3] = {{5, 5, 3}, {10, 8, 3}, {15, 3, 3}, {8, 12, 3}, {20, 7, 3}, {12, 15, 3}};
    for (uint32_t i = 0; i < objects.num_objects; ++i) {
        objects.objects[i]            = {};
        objects.objects[i].confidence = 0.9f;
        objects.objects[i].position_x = positions[i][0];
        objects.objects[i].position_y = positions[i][1];
        objects.objects[i].position_z = positions[i][2];
    }

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 4.0;
    planner.update_obstacles(objects, pose);

    // Plan from origin to far side — must route around obstacles
    Waypoint target{25.0f, 0.0f, 4.0f, 0.0f, 2.0f, 3.0f, false};

    auto start_time = std::chrono::steady_clock::now();
    auto cmd        = planner.plan(pose, target);
    auto elapsed_ms =
        std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start_time)
            .count();

    EXPECT_TRUE(cmd.valid);
    // Ensure the search actually completed (no direct fallback due to timeout)
    EXPECT_FALSE(planner.using_direct_fallback());
    // Should complete within a reasonable wall-clock budget (allowing overhead)
    EXPECT_LT(elapsed_ms, config.max_search_time_ms + 200.0f);
}

TEST(DStarLiteQueueTest, IncrementalReplanWithManyChanges) {
    // Verify incremental replanning stays fast when obstacles are added
    // frame-by-frame (the real-world perception scenario).
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 30.0f;
    config.inflation_radius_m = 2.0f;
    config.max_search_time_ms = 100.0f;
    config.max_iterations     = 500000;
    config.replan_interval_s  = 0.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 4.0;

    Waypoint target{20.0f, 10.0f, 4.0f, 0.0f, 2.0f, 3.0f, false};

    // Initial plan (no obstacles) — should succeed
    auto cmd = planner.plan(pose, target);
    EXPECT_TRUE(cmd.valid);

    // Add obstacles incrementally (simulating perception detections)
    for (int frame = 0; frame < 5; ++frame) {
        drone::ipc::DetectedObjectList objects{};
        objects.timestamp_ns =
            static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                      std::chrono::steady_clock::now().time_since_epoch())
                                      .count());
        objects.num_objects           = 1;
        objects.objects[0]            = {};
        objects.objects[0].confidence = 0.9f;
        objects.objects[0].position_x = 5.0f + static_cast<float>(frame) * 3.0f;
        objects.objects[0].position_y = 5.0f;
        objects.objects[0].position_z = 4.0f;
        planner.update_obstacles(objects, pose);

        auto start_time = std::chrono::steady_clock::now();
        cmd             = planner.plan(pose, target);
        auto elapsed_ms =
            std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - start_time)
                .count();

        EXPECT_TRUE(cmd.valid);
        // Each incremental replan should be fast; allow margin over configured limit
        EXPECT_LT(elapsed_ms, config.max_search_time_ms * 1.5f);
    }
}

TEST(DStarLiteQueueTest, QueueIndexConsistentAfterReinitialise) {
    // When the planner reinitialises (goal change), the queue_index_ must
    // be cleared and rebuilt correctly.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 1.0f;
    config.replan_interval_s  = 0.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 3.0;

    // Plan to first goal
    Waypoint target1{10.0f, 0.0f, 3.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd1 = planner.plan(pose, target1);
    EXPECT_TRUE(cmd1.valid);

    // Change goal — triggers reinitialise
    Waypoint target2{0.0f, 10.0f, 3.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd2 = planner.plan(pose, target2);
    EXPECT_TRUE(cmd2.valid);

    // Plan again to second goal — should still work (no stale iterators)
    auto cmd3 = planner.plan(pose, target2);
    EXPECT_TRUE(cmd3.valid);
}

// ═════════════════════════════════════════════════════════════
// Z-band constraint tests (Issue #234)
// ═════════════════════════════════════════════════════════════

TEST(DStarLiteZBandTest, ZBandConstraintReducesSearchSpace) {
    // With Z-band=3, a 3D search with start/goal at z=5 only expands
    // cells in z=[2,8] instead of z=[-50,50].  Should find path quickly.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 50.0f;
    config.inflation_radius_m = 2.0f;
    config.max_search_time_ms = 100.0f;
    config.replan_interval_s  = 0.0f;
    config.z_band_cells       = 3;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{10.0f, 10.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);
    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
}

TEST(DStarLiteZBandTest, ZBandDisabledSearchesFull3D) {
    // Without Z-band (default=0), the full 3D grid is searched.
    // With a large grid and tight timeout, this may time out.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 50.0f;
    config.inflation_radius_m = 2.0f;
    config.max_search_time_ms = 50.0f;  // tight timeout
    config.replan_interval_s  = 0.0f;
    config.z_band_cells       = 0;  // no Z-band
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    // Far goal — likely times out without Z-band
    Waypoint target{15.0f, 15.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);
    // We expect fallback (timeout) — the key check is that it doesn't crash
    EXPECT_TRUE(cmd.valid);
}

TEST(DStarLiteZBandTest, ZBandWithDifferentStartGoalAltitudes) {
    // Start at z=3, goal at z=7 with z_band=2 → band=[1,9].
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 1.0f;
    config.replan_interval_s  = 0.0f;
    config.z_band_cells       = 2;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 3.0;

    Waypoint target{5.0f, 5.0f, 7.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);
    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
}

TEST(DStarLiteZBandTest, KmReinitPreventsKeyChurn) {
    // Simulate drone moving far → km_ should trigger reinit
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 50.0f;
    config.inflation_radius_m = 1.0f;
    config.replan_interval_s  = 0.0f;
    config.z_band_cells       = 3;
    DStarLitePlanner planner(config);

    Waypoint target{15.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};

    // Plan from origin
    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    planner.plan(pose, target);

    // Simulate drone moving 12m — should trigger km_ reinit
    for (int i = 1; i <= 12; ++i) {
        pose.translation[0] = static_cast<double>(i);
        planner.plan(pose, target);
    }

    // Should still find valid paths (not crash or produce stale results)
    auto cmd = planner.plan(pose, target);
    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
}

// ═════════════════════════════════════════════════════════════
// Pure-pursuit / carrot following tests (Issue #237)
// ═════════════════════════════════════════════════════════════

TEST(PurePursuitTest, CarrotSteersTowardGoal) {
    // With look-ahead enabled, the velocity should point toward the goal
    // (not just the next cell).
    GridPlannerConfig config;
    config.resolution_m      = 2.0f;
    config.grid_extent_m     = 50.0f;
    config.smoothing_alpha   = 1.0f;  // no smoothing for clearer test
    config.look_ahead_m      = 6.0f;  // 3 cells ahead
    config.replan_interval_s = 0.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{20.0f, 20.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    // Velocity should have positive X and Y components toward NE goal
    EXPECT_GT(cmd.velocity_x, 0.0f);
    EXPECT_GT(cmd.velocity_y, 0.0f);
}

TEST(PurePursuitTest, CarrotProducesSmootherTurnThanCellByCell) {
    // Compare velocity direction change at a path bend:
    // pure-pursuit should have a smaller angle change than cell-by-cell.
    GridPlannerConfig config_cell;
    config_cell.resolution_m      = 2.0f;
    config_cell.grid_extent_m     = 50.0f;
    config_cell.smoothing_alpha   = 1.0f;
    config_cell.look_ahead_m      = 0.0f;  // cell-by-cell
    config_cell.replan_interval_s = 0.0f;

    GridPlannerConfig config_carrot = config_cell;
    config_carrot.look_ahead_m      = 6.0f;  // pure-pursuit

    DStarLitePlanner planner_cell(config_cell);
    DStarLitePlanner planner_carrot(config_carrot);

    // Place an obstacle that forces a path bend
    drone::ipc::DetectedObjectList objects{};
    objects.timestamp_ns =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count());
    objects.num_objects           = 1;
    objects.objects[0]            = {};
    objects.objects[0].confidence = 0.9f;
    objects.objects[0].position_x = 10.0f;
    objects.objects[0].position_y = 0.0f;
    objects.objects[0].position_z = 5.0f;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    planner_cell.update_obstacles(objects, pose);
    planner_carrot.update_obstacles(objects, pose);

    Waypoint target{20.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};

    // Both should find a valid path
    auto cmd_cell   = planner_cell.plan(pose, target);
    auto cmd_carrot = planner_carrot.plan(pose, target);
    EXPECT_TRUE(cmd_cell.valid);
    EXPECT_TRUE(cmd_carrot.valid);

    // Both should have positive X velocity (heading toward goal)
    EXPECT_GT(cmd_cell.velocity_x, 0.0f);
    EXPECT_GT(cmd_carrot.velocity_x, 0.0f);

    // Smoothness: pure-pursuit should deviate less from a straight line to goal.
    // Measure |vy/vx| — smaller means more aligned with the forward direction.
    const float deviation_cell = std::abs(cmd_cell.velocity_y) /
                                 std::max(0.01f, std::abs(cmd_cell.velocity_x));
    const float deviation_carrot = std::abs(cmd_carrot.velocity_y) /
                                   std::max(0.01f, std::abs(cmd_carrot.velocity_x));
    EXPECT_LE(deviation_carrot, deviation_cell + 0.5f)
        << "Pure-pursuit (look_ahead=6m) should not deviate more than cell-by-cell";
}

TEST(PurePursuitTest, LookAheadZeroFallsBackToCellByCell) {
    // With look_ahead_m=0, behavior should match legacy cell-by-cell.
    GridPlannerConfig config;
    config.resolution_m      = 2.0f;
    config.grid_extent_m     = 50.0f;
    config.smoothing_alpha   = 1.0f;
    config.look_ahead_m      = 0.0f;
    config.replan_interval_s = 0.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_GT(cmd.velocity_x, 0.0f);
}

TEST(PurePursuitTest, CarrotReachesEndOfShortPath) {
    // When look-ahead exceeds path length, carrot should settle at last waypoint.
    GridPlannerConfig config;
    config.resolution_m      = 2.0f;
    config.grid_extent_m     = 50.0f;
    config.smoothing_alpha   = 1.0f;
    config.look_ahead_m      = 50.0f;  // much longer than any path
    config.replan_interval_s = 0.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    Waypoint target{6.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_GT(cmd.velocity_x, 0.0f);
}

TEST(PurePursuitTest, ConfigDefaultDisabled) {
    // Default config has look_ahead_m=0 (disabled)
    GridPlannerConfig config;
    EXPECT_FLOAT_EQ(config.look_ahead_m, 0.0f);
}

// ═════════════════════════════════════════════════════════════
// Fallback behaviour tests (Issue #237)
// ═════════════════════════════════════════════════════════════

namespace {

class PrescribedPathPlanner final : public GridPlannerBase {
public:
    using GridPlannerBase::GridPlannerBase;

    std::string name() const override { return "PrescribedPathPlanner"; }

    std::vector<std::array<float, 3>> next_path;
    int                               search_calls = 0;

private:
    bool do_search(const GridCell&, const GridCell&,
                   std::vector<std::array<float, 3>>& path) override {
        ++search_calls;
        path = next_path;
        return !path.empty();
    }
};

GridPlannerConfig cached_path_test_config() {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 14.0f;
    config.inflation_radius_m = 0.5f;
    config.smoothing_alpha    = 1.0f;
    config.look_ahead_m       = 0.0f;
    config.replan_interval_s  = 0.0f;
    return config;
}

class CachedPathValidationTest : public testing::TestWithParam<std::tuple<bool, bool>> {
protected:
    void SetUp() override {
        blocked               = std::get<0>(GetParam());
        const float initial_z = std::get<1>(GetParam()) ? 3.0f : 2.0f;
        pose.translation[2]   = initial_z;
        for (int x = 0; x <= 8; ++x) {
            straight_path.push_back({static_cast<float>(x), 0.0f, initial_z});
        }
        planner.next_path = straight_path;
        ASSERT_TRUE(planner.plan(pose, target).valid);
        ASSERT_EQ(planner.cached_path(), straight_path);

        pose.translation[2] = 2.0;
        if (blocked) {
            planner.add_static_obstacle(4.0f, 0.0f, 0.1f, 1.0f);
            const auto& grid = planner.grid();
            ASSERT_TRUE(grid.is_occupied(grid.world_to_grid(4.0f, 0.0f, 2.0f)));
            ASSERT_FALSE(grid.is_occupied(grid.world_to_grid(0.0f, 0.0f, 2.0f)));
            ASSERT_FALSE(grid.is_occupied(grid.world_to_grid(8.0f, 0.0f, 2.0f)));
            if (initial_z > 2.0f) {
                ASSERT_FALSE(grid.is_occupied(grid.world_to_grid(4.0f, 0.0f, initial_z)));
            }
        }
    }

    PrescribedPathPlanner             planner{cached_path_test_config()};
    drone::ipc::Pose                  pose{};
    Waypoint                          target{8.0f, 0.0f, 2.0f, 0.0f, 2.0f, 3.0f, false};
    bool                              blocked = false;
    std::vector<std::array<float, 3>> straight_path;
};

TEST_P(CachedPathValidationTest, BackwardDetourReplacesOnlyBlockedCache) {
    planner.next_path = {{0, 0, 2}, {-1, 0, 2}, {-1, 1, 2}, {-1, 2, 2}, {0, 3, 2},
                         {1, 4, 2}, {2, 4, 2},  {3, 4, 2},  {4, 4, 2},  {5, 4, 2},
                         {6, 4, 2}, {7, 3, 2},  {8, 2, 2},  {8, 1, 2},  {8, 0, 2}};
    const auto& grid  = planner.grid();
    for (const auto& wp : planner.next_path) {
        ASSERT_FALSE(grid.is_occupied(grid.world_to_grid(wp[0], wp[1], wp[2])));
    }
    ASSERT_TRUE(planner.plan(pose, target).valid);
    ASSERT_EQ(planner.search_calls, 2);
    EXPECT_EQ(planner.cached_path(), blocked ? planner.next_path : straight_path);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_EQ(planner.hover_fallback_count(), 0u);
}

TEST_P(CachedPathValidationTest, FailedSearchHoversOnlyWithBlockedCache) {
    planner.next_path.clear();
    const auto command = planner.plan(pose, target);
    ASSERT_TRUE(command.valid);
    ASSERT_EQ(planner.search_calls, 2);
    EXPECT_EQ(planner.using_direct_fallback(), blocked);
    if (blocked) {
        EXPECT_TRUE(planner.cached_path().empty());
        EXPECT_EQ(planner.hover_fallback_count(), 1u);
        EXPECT_FLOAT_EQ(command.velocity_x, 0.0f);
        EXPECT_FLOAT_EQ(command.velocity_y, 0.0f);
    } else {
        EXPECT_EQ(planner.cached_path(), straight_path);
        EXPECT_EQ(planner.hover_fallback_count(), 0u);
    }
}

INSTANTIATE_TEST_SUITE_P(Occupancy, CachedPathValidationTest,
                         testing::Combine(testing::Bool(), testing::Bool()),
                         [](const testing::TestParamInfo<std::tuple<bool, bool>>& param) {
                             return std::string(std::get<0>(param.param) ? "Blocked" : "Clear") +
                                    (std::get<1>(param.param) ? "AfterDescent" : "OnSamePlane");
                         });

class ConsumedSnapPathTest : public testing::TestWithParam<bool> {};

TEST_P(ConsumedSnapPathTest, ReplanUsesNewSnapAfterReachingOldEndpoint) {
    PrescribedPathPlanner planner(cached_path_test_config());
    planner.add_static_obstacle(8.0f, 0.0f, 0.1f, 1.0f);
    drone::ipc::Pose           pose{};
    const Waypoint             target{8.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    const std::array<float, 3> old_snap{8.0f, 3.0f, 0.0f};
    const std::array<float, 3> new_snap{11.0f, 0.0f, 0.0f};

    const std::vector<std::array<float, 3>> old_path{{0, 0, 0}, old_snap};
    planner.next_path = old_path;
    ASSERT_TRUE(planner.plan(pose, target).valid);
    ASSERT_EQ(planner.snapped_goal_xyz(), old_snap);
    ASSERT_EQ(planner.cached_path(), old_path);

    pose.translation[0] = old_snap[0];
    pose.translation[1] = old_snap[1];
    planner.next_path.clear();
    const auto arrived = planner.plan(pose, target);
    ASSERT_TRUE(arrived.valid);
    ASSERT_EQ(planner.cached_path(), old_path);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FLOAT_EQ(arrived.velocity_x, 0.0f);
    EXPECT_FLOAT_EQ(arrived.velocity_y, 0.0f);

    // Updating the map invalidates the snap without blocking the old endpoint.
    planner.add_static_obstacle(-8.0f, 0.0f, 0.1f, 1.0f);
    const auto& grid = planner.grid();
    ASSERT_FALSE(grid.is_occupied(grid.world_to_grid(old_snap[0], old_snap[1], old_snap[2])));
    const bool detour_found = GetParam();
    if (detour_found) {
        planner.next_path = {old_snap,   {8, 4, 0},  {9, 4, 0},  {10, 4, 0}, {11, 4, 0},
                             {11, 3, 0}, {11, 2, 0}, {11, 1, 0}, new_snap};
    }

    ASSERT_TRUE(planner.plan(pose, target).valid);
    ASSERT_EQ(planner.search_calls, 3);
    ASSERT_EQ(planner.snapped_goal_xyz(), new_snap);
    EXPECT_EQ(planner.cached_path(), planner.next_path);
    EXPECT_EQ(planner.using_direct_fallback(), !detour_found);
}

INSTANTIATE_TEST_SUITE_P(SearchOutcome, ConsumedSnapPathTest, testing::Bool(),
                         [](const testing::TestParamInfo<bool>& param) {
                             return param.param ? "BackwardDetour" : "SearchFailed";
                         });

}  // namespace

TEST(FallbackBehaviourTest, SearchFailureKeepsLastGoodPath) {
    // First plan succeeds and caches a path along y=0.
    // Then we add an obstacle OFF the cached path (y=2..4 only) so the
    // cached path validation finds no occupied cells on the remaining
    // waypoints.  Per the Issue #237 contract, the planner keeps the
    // cached path rather than falling back to direct.
    //
    // Issue #698 / PR #704 made this safer: search failure now drops
    // the cache only if the remaining cached cells are blocked.  Off-
    // path obstacles still allow cache reuse.  See
    // SearchFailureWithBlockedCachedPathHovers below for the inverse
    // (on-path block → hover).
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 4.0f;
    config.inflation_radius_m = 0.5f;
    config.smoothing_alpha    = 1.0f;
    config.replan_interval_s  = 0.0f;
    config.snap_search_radius = 0;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    Waypoint         target{3.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};

    // First plan — clear grid, should find a path
    auto cmd1 = planner.plan(pose, target);
    EXPECT_TRUE(cmd1.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());
    size_t first_path_size = planner.cached_path().size();

    // Wall off — barrier at x=1..2 but only y=2..4 (off the cached path
    // which runs along y=0).  Cached path validation finds no occupied
    // cells on the remaining waypoints.
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int y = 2; y <= 4; ++y) {
        for (int x = 1; x <= 2; ++x) {
            if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
            objects.objects[idx].position_x = static_cast<float>(x);
            objects.objects[idx].position_y = static_cast<float>(y);
            objects.objects[idx].position_z = 0.0f;
            objects.objects[idx].confidence = 0.9f;
            ++idx;
        }
    }
    objects.num_objects = idx;
    planner.update_obstacles(objects, pose);

    // Second plan — cached path remains valid (off-path obstacle)
    auto cmd2 = planner.plan(pose, target);
    EXPECT_TRUE(cmd2.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());
    EXPECT_EQ(planner.cached_path().size(), first_path_size);
}

TEST(FallbackBehaviourTest, SearchFailureWithBlockedCachedPathHovers) {
    // Issue #698 / PR #704 — when D*Lite fails AND the cached path has
    // been blocked by newly-promoted obstacles, the planner must drop
    // the cache and hover, NOT follow the now-unsafe cached path.
    // Scenario 33 run 2026-05-03_140302_ABORTED logged 82 stale-cached-
    // path reuses; the drone collided with pillar_01 and a TemplateCube
    // because the planner was following an old path through cells that
    // were now occupied.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 4.0f;
    config.inflation_radius_m = 0.5f;
    config.smoothing_alpha    = 1.0f;
    config.replan_interval_s  = 0.0f;
    config.snap_search_radius = 0;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    Waypoint         target{3.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};

    // First plan — clear grid, populates the cache along y=0
    auto cmd1 = planner.plan(pose, target);
    EXPECT_TRUE(cmd1.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());

    // Now wall off the whole grid at x=1..2 (covers y=-4..4) — both
    // blocks D*Lite from reaching the goal AND occupies cells on the
    // cached path (idx 1=(1,0,0), idx 2=(2,0,0)).
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int y = -4; y <= 4; ++y) {
        for (int x = 1; x <= 2; ++x) {
            if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
            objects.objects[idx].position_x = static_cast<float>(x);
            objects.objects[idx].position_y = static_cast<float>(y);
            objects.objects[idx].position_z = 0.0f;
            objects.objects[idx].confidence = 0.9f;
            ++idx;
        }
    }
    objects.num_objects = idx;
    planner.update_obstacles(objects, pose);

    // Second plan — D*Lite fails, cached path is now occupied → hover
    auto cmd2 = planner.plan(pose, target);
    EXPECT_TRUE(cmd2.valid);
    EXPECT_TRUE(planner.using_direct_fallback());
    EXPECT_TRUE(planner.cached_path().empty());

    // Velocity should be near-zero hover (XY only — z may drive
    // toward target altitude per the hover fallback path).
    float xy_speed =
        std::sqrt(cmd2.velocity_x * cmd2.velocity_x + cmd2.velocity_y * cmd2.velocity_y);
    EXPECT_LT(xy_speed, 0.1f) << "Expected near-zero XY velocity (hover), got speed=" << xy_speed;
}

TEST(FallbackBehaviourTest, NoCachedPathHoversInPlace) {
    // If the very first search fails (no cached path exists),
    // the planner should output near-zero velocity (hover) instead
    // of flying a direct line through obstacles.
    // Use a tiny grid and fill nearly everything with obstacles so
    // goal snapping cannot find a route around.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 4.0f;  // small grid: cells -4..+4
    config.inflation_radius_m = 0.5f;
    config.smoothing_alpha    = 1.0f;
    config.replan_interval_s  = 0.0f;
    config.snap_search_radius = 0;  // disable goal snapping
    DStarLitePlanner planner(config);

    // Fill a complete wall across the grid at x=2, all y values
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int y = -4; y <= 4; ++y) {
        for (int x = 1; x <= 3; ++x) {
            if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
            objects.objects[idx].position_x = static_cast<float>(x);
            objects.objects[idx].position_y = static_cast<float>(y);
            objects.objects[idx].position_z = 0.0f;
            objects.objects[idx].confidence = 0.9f;
            ++idx;
        }
    }
    objects.num_objects = idx;

    drone::ipc::Pose pose{};
    planner.update_obstacles(objects, pose);

    Waypoint target{4.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    // Velocity should be zero or near-zero (hovering)
    float speed = std::sqrt(cmd.velocity_x * cmd.velocity_x + cmd.velocity_y * cmd.velocity_y +
                            cmd.velocity_z * cmd.velocity_z);
    EXPECT_LT(speed, 0.1f) << "Expected hover (near-zero velocity), got speed=" << speed;
    EXPECT_TRUE(planner.using_direct_fallback());
}

// Plan A — Issue #645 follow-up.  Verify the new `hover_fallback_count()`
// counter increments when the planner can't find a path AND has nothing
// cached, but stays at zero on healthy planning cycles.
TEST(FallbackBehaviourTest, HoverFallbackCounterIncrementsOnNoPath) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 4.0f;
    config.inflation_radius_m = 0.5f;
    config.smoothing_alpha    = 1.0f;
    config.replan_interval_s  = 0.0f;
    config.snap_search_radius = 0;
    DStarLitePlanner planner(config);

    // Fresh planner — counter starts at 0.
    EXPECT_EQ(planner.hover_fallback_count(), 0u);

    // Wall off the grid so search fails on every plan() call.
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int y = -4; y <= 4; ++y) {
        for (int x = 1; x <= 3; ++x) {
            if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
            objects.objects[idx].position_x = static_cast<float>(x);
            objects.objects[idx].position_y = static_cast<float>(y);
            objects.objects[idx].position_z = 0.0f;
            objects.objects[idx].confidence = 0.9f;
            ++idx;
        }
    }
    objects.num_objects = idx;
    drone::ipc::Pose pose{};
    planner.update_obstacles(objects, pose);

    Waypoint target{4.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    (void)planner.plan(pose, target);
    EXPECT_GE(planner.hover_fallback_count(), 1u)
        << "Counter must tick when search fails with no cached path";
    EXPECT_TRUE(planner.using_direct_fallback());
}

TEST(FallbackBehaviourTest, HoverFallbackCounterStaysZeroOnHealthyPath) {
    // Open grid, healthy planning — the diagnostic counter must NOT fire.
    // Guards against false positives that would make persistent non-zero
    // values an unreliable signal in run-report telemetry.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 10.0f;
    config.inflation_radius_m = 0.5f;
    config.smoothing_alpha    = 1.0f;
    config.replan_interval_s  = 0.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    Waypoint         target{4.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};

    for (int i = 0; i < 5; ++i) {
        (void)planner.plan(pose, target);
    }

    EXPECT_EQ(planner.hover_fallback_count(), 0u)
        << "Healthy planning cycles must not increment the hover-fallback counter";
    EXPECT_FALSE(planner.using_direct_fallback());
}

TEST(FallbackBehaviourTest, HoverRecoversToCachedPath) {
    // After hovering (no path), if the grid clears and search succeeds,
    // the planner should resume normal path following.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 4.0f;
    config.inflation_radius_m = 0.5f;
    config.smoothing_alpha    = 1.0f;
    config.replan_interval_s  = 0.0f;
    config.snap_search_radius = 0;
    DStarLitePlanner planner(config);

    // Wall off — first search fails → hover
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int y = -4; y <= 4; ++y) {
        for (int x = 1; x <= 3; ++x) {
            if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
            objects.objects[idx].position_x = static_cast<float>(x);
            objects.objects[idx].position_y = static_cast<float>(y);
            objects.objects[idx].position_z = 0.0f;
            objects.objects[idx].confidence = 0.9f;
            ++idx;
        }
    }
    objects.num_objects = idx;

    drone::ipc::Pose pose{};
    planner.update_obstacles(objects, pose);

    Waypoint target{4.0f, 0.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    (void)planner.plan(pose, target);
    EXPECT_TRUE(planner.using_direct_fallback());

    // Clear all obstacles (TTL-based: insert empty update, then wait for expiry)
    // For test: grid uses short TTL, just re-create planner with clean grid
    DStarLitePlanner planner2(config);

    auto cmd2 = planner2.plan(pose, target);
    EXPECT_TRUE(cmd2.valid);
    EXPECT_FALSE(planner2.using_direct_fallback());
    EXPECT_FALSE(planner2.cached_path().empty());
    EXPECT_GT(cmd2.velocity_x, 0.0f);  // moving toward goal again
}

// ═══════════════════════════════════════════════════════════
// Depth Confidence Gating Tests (#340)
// ═══════════════════════════════════════════════════════════

TEST(DepthConfidenceTest, PromotionBlockedByLowDepthConfidence) {
    // Object with low depth_confidence (ground feature) should NOT be promoted
    // even after many observations.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/2,
                         /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.5f);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 0.1f;  // low — ground feature
    objects.objects[0].radar_update_count = 0;
    drone::ipc::Pose pose{};

    // Many observations — none should promote due to low depth confidence
    for (int i = 0; i < 10; ++i) {
        grid.update_from_objects(objects, pose);
    }
    EXPECT_EQ(grid.static_count(), 0u);
    EXPECT_GT(grid.occupied_count(), 0u);  // still exists as dynamic cell
}

TEST(DepthConfidenceTest, PromotionAllowedByHighDepthConfidence) {
    // Object with high depth_confidence should promote normally.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/2,
                         /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.5f);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 0.8f;  // high — real obstacle
    objects.objects[0].radar_update_count = 0;
    drone::ipc::Pose pose{};

    // Two observations → should promote
    grid.update_from_objects(objects, pose);
    grid.update_from_objects(objects, pose);
    EXPECT_GT(grid.static_count(), 0u);
}

TEST(DepthConfidenceTest, RadarConfirmedBlockedByLowDepthConfidence) {
    // Even radar-confirmed objects should not promote if depth_confidence is low.
    // This catches the case where radar ground returns associate with ghost
    // camera detections via UKF fusion.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/2,
                         /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.5f);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 0.0f;  // tier 4 fallback
    objects.objects[0].radar_update_count = 5;     // radar-confirmed
    drone::ipc::Pose pose{};

    grid.update_from_objects(objects, pose);
    EXPECT_EQ(grid.static_count(), 0u);    // blocked by low depth confidence
    EXPECT_GT(grid.occupied_count(), 0u);  // still a dynamic cell
}

TEST(DepthConfidenceTest, LowConfidenceStillCreatesDynamicCell) {
    // Low depth_confidence detections should still create temporary dynamic
    // cells for reactive avoidance — they just can't promote.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/2,
                         /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.5f);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 8.0f;
    objects.objects[0].position_y         = 8.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 0.0f;  // near-horizon fallback
    objects.objects[0].radar_update_count = 0;
    drone::ipc::Pose pose{};

    grid.update_from_objects(objects, pose);
    // Dynamic cell exists for reactive avoidance
    EXPECT_GT(grid.occupied_count(), 0u);
    // But no promotion
    EXPECT_EQ(grid.static_count(), 0u);
    // Cell is occupied at the expected position
    auto gc = grid.world_to_grid(8.0f, 8.0f, 5.0f);
    EXPECT_TRUE(grid.is_occupied(gc));
}

// ═════════════════════════════════════════════════════════════
// Issue #339: Static cell cap tests
// ═════════════════════════════════════════════════════════════

TEST(OccupancyGrid3DTest, StaticCellCapEnforced) {
    // max_static_cells=10: promotion should stop after 10 promoted cells
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, 3.0f, 0.3f, /*promotion_hits=*/1,
                         /*radar_promotion_hits=*/3, /*min_promo_depth_conf=*/0.5f,
                         /*max_static_cells=*/10);

    drone::ipc::Pose pose{};
    pose.translation[2] = 10.0;  // keep drone away from detections

    // Insert many objects at different positions — each should promote after 1 hit
    for (int i = 0; i < 30; ++i) {
        drone::ipc::DetectedObjectList objects{};
        objects.num_objects                 = 1;
        objects.objects[0].position_x       = static_cast<float>(i);
        objects.objects[0].position_y       = 0.0f;
        objects.objects[0].position_z       = 0.0f;
        objects.objects[0].confidence       = 0.9f;
        objects.objects[0].depth_confidence = 1.0f;
        grid.update_from_objects(objects, pose);
    }

    // Promoted cells (excluding HD-map) should not exceed 10
    EXPECT_LE(static_cast<int>(grid.static_count() - grid.hd_map_static_count()), 10);
}

TEST(OccupancyGrid3DTest, StaticCellCapZeroMeansUnlimited) {
    // max_static_cells=0 (default): no cap
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, 3.0f, 0.3f, /*promotion_hits=*/1,
                         /*radar_promotion_hits=*/3, /*min_promo_depth_conf=*/0.5f,
                         /*max_static_cells=*/0);

    drone::ipc::Pose pose{};
    pose.translation[2] = 10.0;

    for (int i = 0; i < 20; ++i) {
        drone::ipc::DetectedObjectList objects{};
        objects.num_objects                 = 1;
        objects.objects[0].position_x       = static_cast<float>(i);
        objects.objects[0].position_y       = 0.0f;
        objects.objects[0].position_z       = 0.0f;
        objects.objects[0].confidence       = 0.9f;
        objects.objects[0].depth_confidence = 1.0f;
        grid.update_from_objects(objects, pose);
    }

    // All should have promoted (each is far enough apart)
    EXPECT_GT(grid.static_count(), 10u);
}

TEST(OccupancyGrid3DTest, HDMapCellsExcludedFromCap) {
    // max_static_cells=5, but HD-map cells should not count toward cap
    OccupancyGrid3D grid(1.0f, 20.0f, 0.5f, 3.0f, 0.3f, /*promotion_hits=*/1,
                         /*radar_promotion_hits=*/3, /*min_promo_depth_conf=*/0.5f,
                         /*max_static_cells=*/5);

    // Add HD-map obstacle — creates many static cells
    grid.add_static_obstacle(5.0f, 5.0f, 1.0f, 2.0f);
    const size_t hd_count = grid.hd_map_static_count();
    EXPECT_GT(hd_count, 0u);

    // Now promote perception cells — should still allow up to 5 on top of HD-map
    drone::ipc::Pose pose{};
    pose.translation[2] = 10.0;

    for (int i = 0; i < 10; ++i) {
        drone::ipc::DetectedObjectList objects{};
        objects.num_objects                 = 1;
        objects.objects[0].position_x       = static_cast<float>(-5 - i);  // away from HD-map
        objects.objects[0].position_y       = 0.0f;
        objects.objects[0].position_z       = 0.0f;
        objects.objects[0].confidence       = 0.9f;
        objects.objects[0].depth_confidence = 1.0f;
        grid.update_from_objects(objects, pose);
    }

    const int promoted = static_cast<int>(grid.static_count() - grid.hd_map_static_count());
    EXPECT_LE(promoted, 5);
    EXPECT_GT(promoted, 0);  // some did promote
}

// ═════════════════════════════════════════════════════════════
// Issue #340: Promotion pausing (RTL/LAND)
// ═════════════════════════════════════════════════════════════

TEST(OccupancyGrid3DTest, PromotionPausedBlocksPromotion) {
    // When promotion is paused, objects should create dynamic cells but NOT promote.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/1,
                         /*radar_promotion_hits=*/3,
                         /*min_promo_depth_conf=*/0.5f, /*max_static_cells=*/0);

    grid.set_promotion_paused(true);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;  // would normally promote
    objects.objects[0].radar_update_count = 5;     // radar-confirmed too
    drone::ipc::Pose pose{};

    // Many observations — none should promote while paused
    for (int i = 0; i < 5; ++i) {
        grid.update_from_objects(objects, pose);
    }
    EXPECT_EQ(grid.static_count(), 0u);    // no promotion
    EXPECT_GT(grid.occupied_count(), 0u);  // dynamic cells exist

    // Unpause — next observation should promote
    grid.set_promotion_paused(false);
    grid.update_from_objects(objects, pose);
    EXPECT_GT(grid.static_count(), 0u);
}

// ═════════════════════════════════════════════════════════════
// Issue #645 — Radar-confirmed bypass for promotion_paused_
// ═════════════════════════════════════════════════════════════

TEST(OccupancyGrid3DTest, AllowRadarPromotionWhenPaused_BypassesForRadarTracks) {
    // When promotion is paused AND allow_radar_promotion_when_paused is
    // enabled, a radar-confirmed track should still promote.  This is the
    // mechanism that lets the strategic path planner see radar-detected
    // obstacles even while PATH A voxels are the primary static-cell source.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/1,
                         /*radar_promotion_hits=*/3,
                         /*min_promo_depth_conf=*/0.5f, /*max_static_cells=*/0);

    grid.set_promotion_paused(true);
    grid.set_allow_radar_promotion_when_paused(true);
    EXPECT_TRUE(grid.allow_radar_promotion_when_paused());

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].has_radar          = true;  // radar-confirmed
    objects.objects[0].radar_update_count = 5;
    drone::ipc::Pose pose{};

    grid.update_from_objects(objects, pose);
    EXPECT_GT(grid.static_count(), 0u)
        << "Radar-confirmed track must promote even with promotion_paused_=true "
           "when allow_radar_promotion_when_paused=true";
}

TEST(OccupancyGrid3DTest, AllowRadarPromotionWhenPaused_StillBlocksCameraOnly) {
    // Bypass must apply ONLY to radar-confirmed tracks.  Camera-only tracks
    // (has_radar=false) must remain blocked by the pause — those are the
    // ghost-prone detections the original pause was guarding against.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/1,
                         /*radar_promotion_hits=*/3,
                         /*min_promo_depth_conf=*/0.5f, /*max_static_cells=*/0);

    grid.set_promotion_paused(true);
    grid.set_allow_radar_promotion_when_paused(true);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].has_radar          = false;  // camera-only
    objects.objects[0].radar_update_count = 0;
    drone::ipc::Pose pose{};

    for (int i = 0; i < 5; ++i) {
        grid.update_from_objects(objects, pose);
    }
    EXPECT_EQ(grid.static_count(), 0u)
        << "Camera-only track must STAY blocked by pause; bypass is radar-only";
}

TEST(OccupancyGrid3DTest, AllowRadarPromotionWhenPaused_DefaultDisabled) {
    // Backward-compat regression guard: the new flag defaults to false.
    // Without explicit opt-in, existing scenarios behave identically to
    // before — a radar-confirmed track during pause does NOT promote.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/1,
                         /*radar_promotion_hits=*/3,
                         /*min_promo_depth_conf=*/0.5f, /*max_static_cells=*/0);

    grid.set_promotion_paused(true);
    EXPECT_FALSE(grid.allow_radar_promotion_when_paused());

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].has_radar          = true;
    objects.objects[0].radar_update_count = 5;
    drone::ipc::Pose pose{};

    grid.update_from_objects(objects, pose);
    EXPECT_EQ(grid.static_count(), 0u)
        << "Default (allow_radar_promotion_when_paused=false) must preserve "
           "legacy behaviour of blocking ALL promotion during pause";
}

// ═════════════════════════════════════════════════════════════
// Issue #645 review fix (#661 P1, SAFETY-CRITICAL):
// Landing-approach protection MUST take precedence over radar bypass.
// Even with allow_radar_promotion_when_paused=true (the voxel_input
// scenario's strategic-routing fix), radar tracks must NOT promote
// during RTL/LAND because they could block the descent path.
// Issue #340 guarantee: landing approach is protected from new
// promotion regardless of any other configuration.
// ═════════════════════════════════════════════════════════════

TEST(OccupancyGrid3DTest, LandingPauseBlocksRadarBypass_SafetyCritical) {
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/1,
                         /*radar_promotion_hits=*/3,
                         /*min_promo_depth_conf=*/0.5f, /*max_static_cells=*/0);

    // Voxel-input scenario configuration: pause + radar bypass enabled.
    grid.set_promotion_paused(true);
    grid.set_allow_radar_promotion_when_paused(true);

    // RTL/LAND triggers landing pause.
    grid.set_landing_pause(true);
    EXPECT_TRUE(grid.landing_pause());

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].has_radar          = true;  // radar-confirmed — would normally bypass
    objects.objects[0].radar_update_count = 5;
    drone::ipc::Pose pose{};

    for (int i = 0; i < 5; ++i) {
        grid.update_from_objects(objects, pose);
    }
    EXPECT_EQ(grid.static_count(), 0u)
        << "SAFETY-CRITICAL: landing_pause must unconditionally block ALL promotion, "
           "including radar-confirmed tracks that would otherwise bypass via "
           "allow_radar_promotion_when_paused.  Radar promoting into the descent "
           "path during RTL would void Issue #340 landing protection.";
}

TEST(OccupancyGrid3DTest, LandingPauseClearedAllowsRadarBypassAgain) {
    // Backward-compat regression guard: clearing landing_pause must restore
    // the radar bypass behaviour.  Verifies the flags are independent.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/1,
                         /*radar_promotion_hits=*/3,
                         /*min_promo_depth_conf=*/0.5f, /*max_static_cells=*/0);

    grid.set_promotion_paused(true);
    grid.set_allow_radar_promotion_when_paused(true);
    grid.set_landing_pause(true);  // landing engaged

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 1.0f;
    objects.objects[0].has_radar          = true;
    objects.objects[0].radar_update_count = 5;
    drone::ipc::Pose pose{};

    grid.update_from_objects(objects, pose);
    EXPECT_EQ(grid.static_count(), 0u);

    // Landing complete — clear the landing pause.
    grid.set_landing_pause(false);
    EXPECT_FALSE(grid.landing_pause());

    grid.update_from_objects(objects, pose);
    EXPECT_GT(grid.static_count(), 0u)
        << "After landing_pause cleared, radar bypass must re-enable promotion";
}

// ═════════════════════════════════════════════════════════════
// Issue #428: False grid promotion — radar gate + inflation cap
// ═════════════════════════════════════════════════════════════

TEST(OccupancyGrid3DTest, RequireRadarBlocksCameraOnlyPromotion) {
    // Camera-only objects must NOT promote via hit-count when
    // require_radar_for_promotion is enabled.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/2,
                         /*radar_promotion_hits=*/3,
                         /*min_promo_depth_conf=*/0.5f, /*max_static_cells=*/0,
                         /*prediction_enabled=*/false, /*prediction_dt_s=*/2.0f,
                         /*require_radar_for_promotion=*/true);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 0.9f;
    objects.objects[0].radar_update_count = 0;  // camera-only
    drone::ipc::Pose pose{};

    // Many observations — should never promote
    for (int i = 0; i < 10; ++i) {
        grid.update_from_objects(objects, pose);
    }
    EXPECT_EQ(grid.static_count(), 0u);    // no promotion
    EXPECT_GT(grid.occupied_count(), 0u);  // dynamic cells exist
}

TEST(OccupancyGrid3DTest, RequireRadarAllowsRadarTouchedPromotion) {
    // Objects with ≥1 radar update should still promote via hit-count
    // even when require_radar_for_promotion is enabled.
    OccupancyGrid3D grid(1.0f, 20.0f, 1.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/2,
                         /*radar_promotion_hits=*/3,
                         /*min_promo_depth_conf=*/0.5f, /*max_static_cells=*/0,
                         /*prediction_enabled=*/false, /*prediction_dt_s=*/2.0f,
                         /*require_radar_for_promotion=*/true);

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 5.0f;
    objects.objects[0].position_y         = 5.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].depth_confidence   = 0.9f;
    objects.objects[0].radar_update_count = 1;  // has radar
    drone::ipc::Pose pose{};

    for (int i = 0; i < 5; ++i) {
        grid.update_from_objects(objects, pose);
    }
    EXPECT_GT(grid.static_count(), 0u);  // promoted via hit-count
}

TEST(OccupancyGrid3DTest, CameraOnlyInflationCapped) {
    // Camera-only objects with large estimated_radius_m must be capped
    // to the configured inflation radius, not use the back-projected size.
    // A 2.0m inflation on 1.0m grid = 2 cells.  A bogus 20m radius would
    // be 20 cells — we must NOT see that many occupied cells.
    OccupancyGrid3D grid(1.0f, 40.0f, 2.0f);  // 2m inflation

    drone::ipc::DetectedObjectList objects{};
    objects.num_objects                   = 1;
    objects.objects[0].position_x         = 10.0f;
    objects.objects[0].position_y         = 10.0f;
    objects.objects[0].position_z         = 5.0f;
    objects.objects[0].confidence         = 0.9f;
    objects.objects[0].estimated_radius_m = 20.0f;  // bogus large radius
    objects.objects[0].radar_update_count = 0;      // camera-only
    drone::ipc::Pose pose{};

    grid.update_from_objects(objects, pose);

    // With 2m inflation on 1m grid → inflation_cells_ = 2.
    // A 2D disk of radius 2 cells ≈ at most 13 cells (π×2²).
    // If uncapped, 20m radius → 20 cells → π×20² ≈ 1257 cells.
    EXPECT_LT(grid.occupied_count(), 20u);
}

TEST(OccupancyGrid3DTest, StaleHitCountClearedWhenRadarGateBlocks) {
    // When the radar gate blocks camera-only promotion, any accumulated
    // hit_count for that cell must be cleared so a future radar-confirmed
    // object doesn't inherit stale hits.
    OccupancyGrid3D grid(1.0f, 20.0f, 0.0f, /*ttl=*/3.0f,
                         /*min_conf=*/0.3f, /*promotion_hits=*/3,
                         /*radar_promotion_hits=*/3,
                         /*min_promo_depth_conf=*/0.5f, /*max_static_cells=*/0,
                         /*prediction_enabled=*/false, /*prediction_dt_s=*/2.0f,
                         /*require_radar_for_promotion=*/true);

    // Phase 1: Camera-only object observes the cell many times.
    // Hits should be cleared each time (not accumulated).
    drone::ipc::DetectedObjectList cam_objects{};
    cam_objects.num_objects                   = 1;
    cam_objects.objects[0].position_x         = 5.0f;
    cam_objects.objects[0].position_y         = 5.0f;
    cam_objects.objects[0].position_z         = 5.0f;
    cam_objects.objects[0].confidence         = 0.9f;
    cam_objects.objects[0].depth_confidence   = 0.9f;
    cam_objects.objects[0].radar_update_count = 0;
    drone::ipc::Pose pose{};

    for (int i = 0; i < 10; ++i) {
        grid.update_from_objects(cam_objects, pose);
    }
    EXPECT_EQ(grid.static_count(), 0u);  // nothing promoted

    // Phase 2: Now a radar-confirmed object appears at the same cell.
    // It should need the full promotion_hits (3), not benefit from stale hits.
    drone::ipc::DetectedObjectList radar_objects{};
    radar_objects.num_objects                   = 1;
    radar_objects.objects[0].position_x         = 5.0f;
    radar_objects.objects[0].position_y         = 5.0f;
    radar_objects.objects[0].position_z         = 5.0f;
    radar_objects.objects[0].confidence         = 0.9f;
    radar_objects.objects[0].depth_confidence   = 0.9f;
    radar_objects.objects[0].radar_update_count = 1;

    // 2 observations — NOT enough for promotion_hits=3
    grid.update_from_objects(radar_objects, pose);
    grid.update_from_objects(radar_objects, pose);
    EXPECT_EQ(grid.static_count(), 0u);  // should NOT have promoted yet

    // 3rd observation — now it should promote
    grid.update_from_objects(radar_objects, pose);
    EXPECT_GT(grid.static_count(), 0u);
}

// ═════════════════════════════════════════════════════════════
// Issue #338: Snap goal approach bias tests
// ═════════════════════════════════════════════════════════════

TEST(DStarLiteIntegrationTest, SnapGoalFallbackPrefersApproachSide) {
    // Block a wide area around the goal to force the BFS fallback (not lateral snap).
    // With strong approach bias, the BFS should prefer cells between the drone and
    // the goal (approach side) over equidistant cells on the far side.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    config.snap_approach_bias = 10.0f;  // strong bias toward approach side
    DStarLitePlanner planner(config);

    // Wall of obstacles at x=5, from y=-4 to y=4, at z=5.
    // Blocks goal (5,0,5) AND all lateral snap candidates (perpendicular = Y axis).
    // Free cells: (4,0,5) on approach side, (6,0,5) on far side.
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int dy = -10; dy <= 10; ++dy) {
        if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
        objects.objects[idx].position_x = 5.0f;
        objects.objects[idx].position_y = static_cast<float>(dy);
        objects.objects[idx].position_z = 5.0f;
        objects.objects[idx].confidence = 0.9f;
        ++idx;
    }
    objects.num_objects = idx;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    planner.update_obstacles(objects, pose);

    Waypoint target{5.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    // The path should head toward the goal (positive X from origin).
    // Snap should have picked approach side (x < 5), so the path endpoint
    // should be before the wall, not past it.
    const auto& path = planner.cached_path();
    ASSERT_FALSE(path.empty());
    // Last cell in path is the snapped goal — should be on approach side
    EXPECT_LT(path.back()[0], 5);
}

TEST(DStarLiteIntegrationTest, SnapGoalPureNearestWhenBiasZero) {
    // Compare bias=0 vs bias>0 on the same obstacle layout.
    // With bias=0, both approach and far-side cells are scored equally (pure distance).
    // With strong bias, the approach-side cell should be preferred.
    GridPlannerConfig zero_bias_config;
    zero_bias_config.resolution_m       = 1.0f;
    zero_bias_config.grid_extent_m      = 20.0f;
    zero_bias_config.inflation_radius_m = 0.5f;
    zero_bias_config.snap_approach_bias = 0.0f;  // disable bias — pure nearest
    DStarLitePlanner zero_bias_planner(zero_bias_config);

    GridPlannerConfig biased_config  = zero_bias_config;
    biased_config.snap_approach_bias = 10.0f;  // strong preference for approach side
    DStarLitePlanner biased_planner(biased_config);

    // Wall of obstacles at x=5, from y=-10 to y=10.
    // Forces BFS fallback. Free cells at (4,0,5) and (6,0,5) are equidistant.
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (int dy = -10; dy <= 10; ++dy) {
        if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
        objects.objects[idx].position_x = 5.0f;
        objects.objects[idx].position_y = static_cast<float>(dy);
        objects.objects[idx].position_z = 5.0f;
        objects.objects[idx].confidence = 0.9f;
        ++idx;
    }
    objects.num_objects = idx;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[2] = 5.0;
    zero_bias_planner.update_obstacles(objects, pose);
    biased_planner.update_obstacles(objects, pose);

    Waypoint target{5.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     zero_bias_cmd = zero_bias_planner.plan(pose, target);
    auto     biased_cmd    = biased_planner.plan(pose, target);

    EXPECT_TRUE(zero_bias_cmd.valid);
    EXPECT_FALSE(zero_bias_planner.using_direct_fallback());
    EXPECT_TRUE(biased_cmd.valid);
    EXPECT_FALSE(biased_planner.using_direct_fallback());

    // With strong bias, the snapped goal path endpoint must be on approach side (x < 5)
    const auto& biased_path = biased_planner.cached_path();
    ASSERT_FALSE(biased_path.empty());
    EXPECT_LT(biased_path.back()[0], 5);

    // With zero bias, (4,0) and (6,0) are equidistant — pure nearest may pick
    // either. The key assertion is that the biased planner picks approach-side.
}

// ═════════════════════════════════════════════════════════════
// Issue #398: Snap accessor integration tests
// ═════════════════════════════════════════════════════════════

TEST(DStarLiteIntegrationTest, SnapAccessorIntegration) {
    // Place obstacle on goal, verify has_snapped_goal()==true and
    // snapped_goal_xyz() returns a valid position near the original goal.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 10.0f;
    config.inflation_radius_m = 0.5f;
    DStarLitePlanner planner(config);

    // Block the goal with an obstacle
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 0.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    planner.update_obstacles(objects, pose);

    // Before planning, no snap exists
    EXPECT_FALSE(planner.has_snapped_goal());
    EXPECT_FALSE(planner.snapped_goal_xyz().has_value());

    Waypoint target{5.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_TRUE(planner.has_snapped_goal());
    auto snap = planner.snapped_goal_xyz();
    ASSERT_TRUE(snap.has_value());

    // Snapped position should be near original goal (within snap_search_radius cells)
    float dx   = snap.value()[0] - 5.0f;
    float dy   = snap.value()[1] - 0.0f;
    float dist = std::sqrt(dx * dx + dy * dy);
    EXPECT_LT(dist, static_cast<float>(config.snap_search_radius) * config.resolution_m + 1.0f);

    // Snapped position coordinates must be finite
    EXPECT_TRUE(std::isfinite(snap.value()[0]));
    EXPECT_TRUE(std::isfinite(snap.value()[1]));
    EXPECT_TRUE(std::isfinite(snap.value()[2]));
}

TEST(DStarLiteIntegrationTest, SnapInvalidatedAfterGoalChange) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 10.0f;
    config.inflation_radius_m = 0.5f;
    DStarLitePlanner planner(config);

    // Block a goal with an obstacle to force snap
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects           = 1;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 0.0f;
    objects.objects[0].position_z = 5.0f;
    objects.objects[0].confidence = 0.9f;

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    planner.update_obstacles(objects, pose);

    Waypoint target1{5.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    planner.plan(pose, target1);
    EXPECT_TRUE(planner.has_snapped_goal());

    // Plan to a different, unoccupied goal — snap should be invalidated
    // because target changed, and the new goal is free (no snap needed).
    Waypoint target2{-3.0f, -3.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    planner.plan(pose, target2);
    EXPECT_FALSE(planner.has_snapped_goal());
    EXPECT_FALSE(planner.snapped_goal_xyz().has_value());
}

TEST(DStarLiteIntegrationTest, SnapNulloptReturnedViaIGridPlannerInterface) {
    // Verify the IGridPlanner interface returns std::nullopt when no snap.
    GridPlannerConfig config;
    config.resolution_m  = 1.0f;
    config.grid_extent_m = 10.0f;
    DStarLitePlanner planner(config);

    // Access through IGridPlanner pointer — no downcast needed
    IGridPlanner* iface = &planner;
    EXPECT_FALSE(iface->has_snapped_goal());
    EXPECT_FALSE(iface->snapped_goal_xyz().has_value());

    // Plan to an unoccupied goal — no snap needed
    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;
    Waypoint target{3.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    iface->plan(pose, target);

    EXPECT_FALSE(iface->has_snapped_goal());
    EXPECT_FALSE(iface->snapped_goal_xyz().has_value());
}

// ═════════════════════════════════════════════════════════════
// Issue #337: Yaw-towards-travel tests
// ═════════════════════════════════════════════════════════════

TEST(DStarLiteIntegrationTest, YawTowardsTravelOverridesWaypointYaw) {
    GridPlannerConfig config;
    config.yaw_towards_travel = true;
    config.yaw_smoothing_rate = 1.0f;  // instant — no smoothing lag in test
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    // Waypoint is due east (x=10), but waypoint yaw is set to PI (facing west)
    constexpr float kPi = 3.14159265358979323846f;
    Waypoint        target{10.0f, 0.0f, 5.0f, kPi, 2.0f, 3.0f, false};
    auto            cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    // Yaw should face east (~0 rad), not the waypoint's PI (west)
    EXPECT_NEAR(cmd.target_yaw, 0.0f, 0.5f);
}

TEST(DStarLiteIntegrationTest, YawTowardsTravelDisabledWhenConfigFalse) {
    GridPlannerConfig config;
    config.yaw_towards_travel = false;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 5.0;

    constexpr float kPi = 3.14159265358979323846f;
    Waypoint        target{10.0f, 0.0f, 5.0f, kPi, 2.0f, 3.0f, false};
    auto            cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    // Yaw should be the waypoint yaw (PI), not overridden
    EXPECT_NEAR(cmd.target_yaw, kPi, 0.01f);
}

// ═════════════════════════════════════════════════════════════
// Corner-cutting guard tests (Issue #258)
// ═════════════════════════════════════════════════════════════

// Helper: check that no consecutive waypoints in the world-coordinate path
// represent a diagonal grid move through a blocked cardinal intermediary.
// Uses the grid's own world_to_grid() to avoid duplicating the conversion logic.
static bool path_has_corner_cut(const std::vector<std::array<float, 3>>& path,
                                const OccupancyGrid3D&                   grid) {
    for (size_t i = 0; i + 1 < path.size(); ++i) {
        GridCell g0 = grid.world_to_grid(path[i][0], path[i][1], path[i][2]);
        GridCell g1 = grid.world_to_grid(path[i + 1][0], path[i + 1][1], path[i + 1][2]);

        int dx = g1.x - g0.x;
        int dy = g1.y - g0.y;
        int dz = g1.z - g0.z;

        // Only check diagonal moves (Manhattan distance > 1)
        if (std::abs(dx) + std::abs(dy) + std::abs(dz) <= 1) continue;

        // Check XY intermediaries
        if (dx != 0 && dy != 0) {
            GridCell cx{g0.x + dx, g0.y, g0.z};
            GridCell cy{g0.x, g0.y + dy, g0.z};
            if (grid.is_occupied(cx) || grid.is_occupied(cy)) return true;
        }
        // Check XZ intermediaries
        if (dx != 0 && dz != 0) {
            GridCell cx{g0.x + dx, g0.y, g0.z};
            GridCell cz{g0.x, g0.y, g0.z + dz};
            if (grid.is_occupied(cx) || grid.is_occupied(cz)) return true;
        }
        // Check YZ intermediaries
        if (dy != 0 && dz != 0) {
            GridCell cy{g0.x, g0.y + dy, g0.z};
            GridCell cz{g0.x, g0.y, g0.z + dz};
            if (grid.is_occupied(cy) || grid.is_occupied(cz)) return true;
        }
    }
    return false;
}

TEST(DStarLiteCornerCutTest, LShapeInflatedBlocksDiagonal) {
    // Two point obstacles placed so their 1-cell inflation (the OccupancyGrid3D
    // minimum) forms an L-shaped barrier with a diagonal gap.
    //
    // Obstacle centres at (5,4) and (7,2).  With 1-cell cross inflation each
    // centre expands into a plus/cross of 5 cells:
    //   (5,4) -> {(5,4),(4,4),(6,4),(5,3),(5,5)}
    //   (7,2) -> {(7,2),(6,2),(8,2),(7,1),(7,3)}
    //
    // The diagonal from (6,3) to (7,4) has cardinal intermediates:
    //   (7,3) — occupied (inflation of (7,2))
    //   (6,4) — occupied (inflation of (5,4))
    // But (6,3) and (7,4) themselves are FREE — the corner-cutting guard must
    // prevent a diagonal move through that gap.
    //
    //   y=5: . . . . . X . . . .     X = inflated from (5,4)
    //   y=4: . . . . X O X . . G     O = obstacle centre
    //   y=3: . . . . . X . x . .     x = inflated from (7,2)
    //   y=2: . . . . . . x O x .
    //   y=1: . . . . . . . x . .
    //   y=0: S . . . . . . . . .
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.0f;  // OccupancyGrid3D clamps to at least 1 cell
    config.replan_interval_s  = 0.0f;
    config.smoothing_alpha    = 1.0f;
    DStarLitePlanner planner(config);

    planner.add_static_obstacle(5.0f, 4.0f, 0.0f, 0.0f);
    planner.add_static_obstacle(7.0f, 2.0f, 0.0f, 0.0f);

    // Assert key cells: diagonal endpoints free, cardinal intermediates occupied
    const auto& grid = planner.grid();
    EXPECT_FALSE(grid.is_occupied({6, 3, 0})) << "Diagonal endpoint (6,3) must be free";
    EXPECT_FALSE(grid.is_occupied({7, 4, 0})) << "Diagonal endpoint (7,4) must be free";
    EXPECT_TRUE(grid.is_occupied({7, 3, 0})) << "Cardinal intermediate (7,3) must be occupied";
    EXPECT_TRUE(grid.is_occupied({6, 4, 0})) << "Cardinal intermediate (6,4) must be occupied";

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 0.0;

    Waypoint target{9.0f, 4.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());

    // The path must NOT cut through the diagonal gap
    EXPECT_FALSE(path_has_corner_cut(planner.cached_path(), planner.grid()))
        << "Path should not cut diagonally through L-shaped obstacle gap";
}

TEST(DStarLiteCornerCutTest, LShapeInflatedBlocksDiagonalReversed) {
    // Mirror of the first test with a different axis orientation.
    // Obstacles at (4,7) and (2,5) with 1-cell cross inflation:
    //   (4,7) -> {(4,7),(3,7),(5,7),(4,6),(4,8)}
    //   (2,5) -> {(2,5),(1,5),(3,5),(2,4),(2,6)}
    //
    // Diagonal from (3,6) to (4,5) has cardinal intermediates:
    //   (4,6) — occupied (inflation of (4,7))
    //   (3,5) — occupied (inflation of (2,5))
    // Endpoints (3,6) and (4,5) are both free.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.0f;  // OccupancyGrid3D clamps to at least 1 cell
    config.replan_interval_s  = 0.0f;
    config.smoothing_alpha    = 1.0f;
    DStarLitePlanner planner(config);

    planner.add_static_obstacle(4.0f, 7.0f, 0.0f, 0.0f);
    planner.add_static_obstacle(2.0f, 5.0f, 0.0f, 0.0f);

    // Assert key cells: diagonal endpoints free, cardinal intermediates occupied
    const auto& grid = planner.grid();
    EXPECT_FALSE(grid.is_occupied({3, 6, 0})) << "Diagonal endpoint (3,6) must be free";
    EXPECT_FALSE(grid.is_occupied({4, 5, 0})) << "Diagonal endpoint (4,5) must be free";
    EXPECT_TRUE(grid.is_occupied({4, 6, 0})) << "Cardinal intermediate (4,6) must be occupied";
    EXPECT_TRUE(grid.is_occupied({3, 5, 0})) << "Cardinal intermediate (3,5) must be occupied";

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 0.0;

    Waypoint target{5.0f, 8.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());

    EXPECT_FALSE(path_has_corner_cut(planner.cached_path(), planner.grid()))
        << "Path should not cut diagonally through reversed L-shaped obstacle gap";
}

TEST(DStarLiteCornerCutTest, WallCornerInflatedNoCut) {
    // Wall with a 90-degree corner.  Each obstacle centre gets 1-cell cross
    // inflation (OccupancyGrid3D minimum), so the wall is wider than the raw
    // centres.  The path must not cut the inside corner of the inflated wall.
    //
    // Obstacle centres (O) and their inflation zones (x) overlap to form a
    // solid L-shaped barrier:
    //   y=4: . x x x x x .
    //   y=3: . x O O O x .    wall at y=3, x=2..4
    //   y=2: x x O x x x .    wall at x=2, y=1..2 + inflation overlap
    //   y=1: . x O x . . .
    //   y=0: . x x x . . .
    //   S at (0,0), G at (6,5)
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.0f;  // OccupancyGrid3D clamps to at least 1 cell
    config.replan_interval_s  = 0.0f;
    config.smoothing_alpha    = 1.0f;
    DStarLitePlanner planner(config);

    // Vertical wall segment x=2, y=1..2
    planner.add_static_obstacle(2.0f, 1.0f, 0.0f, 0.0f);
    planner.add_static_obstacle(2.0f, 2.0f, 0.0f, 0.0f);
    // Horizontal wall segment y=3, x=2..4
    planner.add_static_obstacle(2.0f, 3.0f, 0.0f, 0.0f);
    planner.add_static_obstacle(3.0f, 3.0f, 0.0f, 0.0f);
    planner.add_static_obstacle(4.0f, 3.0f, 0.0f, 0.0f);

    // Verify the inside-corner inflation — the cell just inside the corner
    // and the two adjacent cardinal cells must be occupied.
    const auto& grid = planner.grid();
    EXPECT_TRUE(grid.is_occupied({3, 2, 0})) << "Inside corner cell (3,2) must be occupied";
    EXPECT_TRUE(grid.is_occupied({3, 3, 0})) << "Wall centre (3,3) must be occupied";
    EXPECT_TRUE(grid.is_occupied({2, 2, 0})) << "Wall centre (2,2) must be occupied";

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 0.0;

    Waypoint target{6.0f, 5.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());

    EXPECT_FALSE(path_has_corner_cut(planner.cached_path(), planner.grid()))
        << "Path should not cut through the inside corner of an L-shaped wall";
}

TEST(DStarLiteCornerCutTest, ValidDiagonalStillAllowed) {
    // When both cardinal intermediaries are free, diagonal moves must still work.
    // Place a single obstacle far from the path so its 1-cell inflation does
    // not block any diagonal along the route from (0,0) to (4,4).
    //
    //   y=4: . . . . G
    //   y=0: S . . . . . . O    O at (7,0) — well away from the path
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.0f;  // OccupancyGrid3D clamps to at least 1 cell
    config.replan_interval_s  = 0.0f;
    config.smoothing_alpha    = 1.0f;
    DStarLitePlanner planner(config);

    planner.add_static_obstacle(7.0f, 0.0f, 0.0f, 0.0f);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 0.0;

    Waypoint target{4.0f, 4.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());

    // Path should use diagonal moves (should be short — ~5 waypoints, not 8+).
    // A path without diagonals from (0,0) to (4,4) would need at least 8 cardinal steps.
    // With diagonals available it can be as short as 5 waypoints (start + 4 diagonal steps).
    EXPECT_LE(planner.cached_path().size(), 6u)
        << "Valid diagonals should still be used, keeping the path short";
}

TEST(DStarLiteCornerCutTest, OpenFieldDiagonalsWork) {
    // In an empty grid, diagonal paths should still be generated normally.
    // No obstacles, so inflation does not matter.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.0f;  // OccupancyGrid3D clamps to at least 1 cell
    config.replan_interval_s  = 0.0f;
    config.smoothing_alpha    = 1.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 0.0;

    Waypoint target{5.0f, 5.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());

    // Diagonal path from (0,0) to (5,5): optimal is 5 diagonal steps = 6 waypoints
    // (start + 5 steps). Allow some tolerance.
    EXPECT_LE(planner.cached_path().size(), 7u)
        << "Open field should use diagonal moves for an efficient path";
}

TEST(DStarLiteCornerCutTest, BothCardinalsBlockedForcesDetour) {
    // Both cardinal intermediaries of a diagonal are blocked, forcing a detour.
    //
    // Obstacles at (3,4) and (5,2) with 1-cell cross inflation:
    //   (3,4) -> {(3,4),(2,4),(4,4),(3,3),(3,5)}
    //   (5,2) -> {(5,2),(4,2),(6,2),(5,1),(5,3)}
    //
    // Diagonal from (4,3) to (5,4): cardinal intermediates
    //   (5,3) — occupied (inflation of (5,2))
    //   (4,4) — occupied (inflation of (3,4))
    // Both blocked, so the planner must route around.
    // Endpoints (4,3) and (5,4) are both free.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.0f;  // OccupancyGrid3D clamps to at least 1 cell
    config.replan_interval_s  = 0.0f;
    config.smoothing_alpha    = 1.0f;
    DStarLitePlanner planner(config);

    planner.add_static_obstacle(3.0f, 4.0f, 0.0f, 0.0f);
    planner.add_static_obstacle(5.0f, 2.0f, 0.0f, 0.0f);

    // Assert the diagonal's cardinal intermediates are blocked and endpoints free
    const auto& grid = planner.grid();
    EXPECT_FALSE(grid.is_occupied({4, 3, 0})) << "Diagonal endpoint (4,3) must be free";
    EXPECT_FALSE(grid.is_occupied({5, 4, 0})) << "Diagonal endpoint (5,4) must be free";
    EXPECT_TRUE(grid.is_occupied({5, 3, 0})) << "Cardinal intermediate (5,3) must be occupied";
    EXPECT_TRUE(grid.is_occupied({4, 4, 0})) << "Cardinal intermediate (4,4) must be occupied";

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 0.0;

    Waypoint target{7.0f, 6.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());

    EXPECT_FALSE(path_has_corner_cut(planner.cached_path(), planner.grid()))
        << "Path must not cut through when both cardinal intermediaries are blocked";

    // Verify the specific guarded diagonal edge (4,3)->(5,4) is not taken
    for (size_t i = 0; i + 1 < planner.cached_path().size(); ++i) {
        GridCell a = grid.world_to_grid(planner.cached_path()[i][0], planner.cached_path()[i][1],
                                        planner.cached_path()[i][2]);
        GridCell b = grid.world_to_grid(planner.cached_path()[i + 1][0],
                                        planner.cached_path()[i + 1][1],
                                        planner.cached_path()[i + 1][2]);
        bool     is_guarded_edge = (a.x == 4 && a.y == 3 && b.x == 5 && b.y == 4) ||
                               (a.x == 5 && a.y == 4 && b.x == 4 && b.y == 3);
        EXPECT_FALSE(is_guarded_edge)
            << "Path must not use the guarded diagonal edge (4,3)<->(5,4)";
    }
}

TEST(DStarLiteCornerCutTest, IncrementalUpdateRespectsCornerGuard) {
    // After an incremental obstacle update creates an L-shape, the replanned
    // path must still respect the corner-cutting guard.
    // Obstacles are spaced 2 cells apart diagonally so that 1-cell inflation
    // creates cardinal intermediates without occupying the diagonal endpoints.
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.0f;  // OccupancyGrid3D clamps to at least 1 cell
    config.replan_interval_s  = 0.0f;
    config.smoothing_alpha    = 1.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 0.0;

    Waypoint target{9.0f, 6.0f, 0.0f, 0.0f, 2.0f, 3.0f, false};

    // First plan: no obstacles, path uses diagonals freely
    auto cmd1 = planner.plan(pose, target);
    EXPECT_TRUE(cmd1.valid);
    EXPECT_FALSE(planner.using_direct_fallback());

    // Add L-shaped obstacles via dynamic update (simulates runtime detection).
    // Objects at (5,4) and (7,2) — same geometry as LShapeInflatedBlocksDiagonal.
    // update_from_objects() uses steady_clock internally; timestamp_ns is unused.
    drone::ipc::DetectedObjectList objects{};
    objects.num_objects = 2;
    // Object 1 at (5,4)
    objects.objects[0]            = {};
    objects.objects[0].confidence = 0.9f;
    objects.objects[0].position_x = 5.0f;
    objects.objects[0].position_y = 4.0f;
    objects.objects[0].position_z = 0.0f;
    // Object 2 at (7,2)
    objects.objects[1]            = {};
    objects.objects[1].confidence = 0.9f;
    objects.objects[1].position_x = 7.0f;
    objects.objects[1].position_y = 2.0f;
    objects.objects[1].position_z = 0.0f;

    planner.update_obstacles(objects, pose);

    // Replan with new obstacles
    auto cmd2 = planner.plan(pose, target);
    EXPECT_TRUE(cmd2.valid);
    EXPECT_FALSE(planner.using_direct_fallback());
    EXPECT_FALSE(planner.cached_path().empty());

    EXPECT_FALSE(path_has_corner_cut(planner.cached_path(), planner.grid()))
        << "Incremental replan must respect corner-cutting guard";
}

// ═════════════════════════════════════════════════════════════
// Issue #635 — PATH A voxel TTL + promotion
// ═════════════════════════════════════════════════════════════
//
// PATH A voxels used to be inserted directly into `static_occupied_`
// (permanent cells), which meant every viewpoint during flight
// deposited voxels that never decayed.  On scenario 33 the drone's
// outbound wake walled off its return corridor.
//
// After #635, voxels flow through the dynamic-TTL bucket first and
// only promote to static after `voxel_promotion_hits` observations.

namespace {
drone::ipc::SemanticVoxel make_voxel(float x, float y, float z) {
    drone::ipc::SemanticVoxel v{};
    v.position_x     = x;
    v.position_y     = y;
    v.position_z     = z;
    v.confidence     = 0.9f;
    v.occupancy      = 1.0f;
    v.semantic_label = drone::ipc::ObjectClass::GEOMETRIC_OBSTACLE;
    v.timestamp_ns   = 0;
    return v;
}
}  // namespace

TEST(OccupancyGrid3DTest, Issue635_VoxelDecaysAfterTTLWhenNotReobserved) {
    // Short TTL so the test doesn't wait seconds.  Promotion threshold
    // set very high to isolate the decay path (no interference from
    // auto-promotion).
    const float     ttl_s = 0.2f;
    OccupancyGrid3D grid(/*resolution=*/1.0f, /*extent=*/10.0f, /*inflation=*/1.0f,
                         /*cell_ttl_s=*/ttl_s, /*min_confidence=*/0.3f,
                         /*promotion_hits=*/0, /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.3f,
                         /*max_static_cells=*/0, /*prediction_enabled=*/false,
                         /*prediction_dt_s=*/0.0f,
                         /*require_radar_for_promotion=*/false,
                         /*voxel_promotion_hits=*/99);

    auto v     = make_voxel(3.0f, 3.0f, 3.0f);
    auto stats = grid.insert_voxels(&v, 1, /*clamp_m=*/100.0f, /*min_conf=*/0.3f);
    EXPECT_GT(stats.inserted, 0u) << "first insertion should populate the dynamic bucket";
    EXPECT_TRUE(grid.is_occupied(grid.world_to_grid(3.0f, 3.0f, 3.0f)))
        << "cell must be occupied immediately after insert";

    // Wait past the TTL.  update_from_objects() triggers the dynamic
    // sweep even with an empty DetectedObjectList.
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(ttl_s * 1000 + 100)));
    drone::ipc::DetectedObjectList empty{};
    drone::ipc::Pose               pose{};
    pose.translation[2] = 3.0f;
    grid.update_from_objects(empty, pose);

    EXPECT_FALSE(grid.is_occupied(grid.world_to_grid(3.0f, 3.0f, 3.0f)))
        << "cell must decay after TTL when not re-observed — "
           "this was the scenario-33 bug (voxels cemented forever)";
}

TEST(OccupancyGrid3DTest, Issue635_VoxelPromotesToStaticAfterRepeatedObservation) {
    // Real walls / pillars get re-observed every frame — they must
    // still cement as permanent static cells, just not on the first
    // observation.
    OccupancyGrid3D grid(/*resolution=*/1.0f, /*extent=*/10.0f, /*inflation=*/1.0f,
                         /*cell_ttl_s=*/10.0f, /*min_confidence=*/0.3f,
                         /*promotion_hits=*/0, /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.3f,
                         /*max_static_cells=*/0, /*prediction_enabled=*/false,
                         /*prediction_dt_s=*/0.0f,
                         /*require_radar_for_promotion=*/false,
                         /*voxel_promotion_hits=*/3);

    auto       v    = make_voxel(4.0f, 4.0f, 4.0f);
    const auto cell = grid.world_to_grid(4.0f, 4.0f, 4.0f);

    grid.insert_voxels(&v, 1, 100.0f, 0.3f);
    EXPECT_TRUE(grid.is_occupied(cell));
    EXPECT_EQ(grid.static_count(), 0u) << "one observation — not yet static";

    grid.insert_voxels(&v, 1, 100.0f, 0.3f);
    EXPECT_EQ(grid.static_count(), 0u) << "two observations — not yet static";

    grid.insert_voxels(&v, 1, 100.0f, 0.3f);
    EXPECT_GT(grid.static_count(), 0u)
        << "three observations — cell should have promoted to static";

    // Permanence check — promoted cell must survive a TTL sweep when the
    // static-cell TTL is disabled (this grid has static_cell_ttl_s=0).
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    drone::ipc::DetectedObjectList empty{};
    drone::ipc::Pose               pose{};
    pose.translation[2] = 4.0f;
    grid.update_from_objects(empty, pose);
    EXPECT_TRUE(grid.is_occupied(cell)) << "promoted cell must survive any TTL sweep when "
                                           "static_cell_ttl_s=0 — legacy permanent behaviour";
}

// ─── Issue #635 (option A: decay-on-look-away) — promoted cells expire ────
//
// The voxel-promotion path correctly cements robust observations into the
// `static_occupied_` layer, but in scenario 33 even a brief flyby observed an
// obstacle long enough to clear the promotion threshold.  Without a static-
// layer TTL, every viewpoint during the outbound flight contributed cells
// that *never decayed*, walling off the return corridor at (24.5, 26.1).
//
// Option A: give promoted cells their own TTL (refreshed on re-observation,
// never applied to HD-map cells).  Long enough for sustained observation
// (15-30 s in production) but bounded so the wake evaporates after the
// drone moves on.

TEST(OccupancyGrid3DTest, Issue635_StaticCellDecaysAfterTtlWhenNotReobserved) {
    // Promotion threshold = 1 so a single voxel insert immediately
    // promotes; static TTL = 0.2 s.  We then wait past the TTL and tick
    // update_from_objects() once to trigger the static sweep.
    const float     static_ttl_s = 0.2f;
    OccupancyGrid3D grid(/*resolution=*/1.0f, /*extent=*/10.0f, /*inflation=*/1.0f,
                         /*cell_ttl_s=*/10.0f, /*min_confidence=*/0.3f,
                         /*promotion_hits=*/0, /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.3f,
                         /*max_static_cells=*/0, /*prediction_enabled=*/false,
                         /*prediction_dt_s=*/0.0f,
                         /*require_radar_for_promotion=*/false,
                         /*voxel_promotion_hits=*/1, /*static_cell_ttl_s=*/static_ttl_s);

    auto       v    = make_voxel(2.0f, 2.0f, 2.0f);
    const auto cell = grid.world_to_grid(2.0f, 2.0f, 2.0f);

    grid.insert_voxels(&v, 1, 100.0f, 0.3f);
    EXPECT_GT(grid.static_count(), 0u)
        << "voxel_promotion_hits=1 should promote on the first observation";
    EXPECT_TRUE(grid.is_occupied(cell));

    // Wait past the static TTL without re-observing the voxel.
    std::this_thread::sleep_for(
        std::chrono::milliseconds(static_cast<int>(static_ttl_s * 1000 + 100)));
    drone::ipc::DetectedObjectList empty{};
    drone::ipc::Pose               pose{};
    pose.translation[2] = 2.0f;
    grid.update_from_objects(empty, pose);

    EXPECT_FALSE(grid.is_occupied(cell)) << "promoted cell must decay after static_cell_ttl_s "
                                            "elapses without re-observation — this is the "
                                            "fix for scenario 33's outbound voxel wake";
    EXPECT_EQ(grid.static_count(), 0u) << "promoted cell count should drop with the cell";
}

TEST(OccupancyGrid3DTest, Issue635_StaticCellPersistsWhenReobserved) {
    // Same setup as above, but we re-insert the voxel before the TTL
    // expires.  The cell timestamp must refresh and the cell must
    // survive the next sweep.
    const float     static_ttl_s = 0.4f;
    OccupancyGrid3D grid(/*resolution=*/1.0f, /*extent=*/10.0f, /*inflation=*/1.0f,
                         /*cell_ttl_s=*/10.0f, /*min_confidence=*/0.3f,
                         /*promotion_hits=*/0, /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.3f,
                         /*max_static_cells=*/0, /*prediction_enabled=*/false,
                         /*prediction_dt_s=*/0.0f,
                         /*require_radar_for_promotion=*/false,
                         /*voxel_promotion_hits=*/1, /*static_cell_ttl_s=*/static_ttl_s);

    auto       v    = make_voxel(5.0f, 5.0f, 5.0f);
    const auto cell = grid.world_to_grid(5.0f, 5.0f, 5.0f);

    grid.insert_voxels(&v, 1, 100.0f, 0.3f);
    ASSERT_TRUE(grid.is_occupied(cell));

    // Re-observe at half the TTL.  Timestamp should refresh.
    std::this_thread::sleep_for(
        std::chrono::milliseconds(static_cast<int>(static_ttl_s * 1000 / 2)));
    grid.insert_voxels(&v, 1, 100.0f, 0.3f);

    // Wait another full TTL — half from the first insert + full from the
    // refresh = 1.5×TTL elapsed since first insert, but only 1.0×TTL
    // since the refresh.  Without the refresh logic, the cell would
    // already have decayed.
    std::this_thread::sleep_for(
        std::chrono::milliseconds(static_cast<int>(static_ttl_s * 1000 / 2 + 50)));
    drone::ipc::DetectedObjectList empty{};
    drone::ipc::Pose               pose{};
    pose.translation[2] = 5.0f;
    grid.update_from_objects(empty, pose);

    EXPECT_TRUE(grid.is_occupied(cell)) << "re-observed promoted cell must NOT decay — the "
                                           "refresh path must touch static_cell_timestamps_";
}

TEST(OccupancyGrid3DTest, Issue635_VoxelPromotionRespectsMaxStaticCells) {
    // Scenario-33 run on 2026-04-27 showed the voxel-promotion path
    // ignoring `max_static_cells` entirely (5007 promoted cells with cap
    // set to 500).  This test locks in the cap by inserting voxels at
    // many distinct positions with promotion_hits=1 (immediate promotion)
    // and asserting the cap is honoured.
    constexpr int   kCap = 5;
    OccupancyGrid3D grid(/*resolution=*/1.0f, /*extent=*/50.0f, /*inflation=*/1.0f,
                         /*cell_ttl_s=*/10.0f, /*min_confidence=*/0.3f,
                         /*promotion_hits=*/0, /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.3f,
                         /*max_static_cells=*/kCap, /*prediction_enabled=*/false,
                         /*prediction_dt_s=*/0.0f,
                         /*require_radar_for_promotion=*/false,
                         /*voxel_promotion_hits=*/1, /*static_cell_ttl_s=*/0.0f);

    // Insert 100 voxels at distinct positions far enough apart that
    // inflated neighbourhoods don't overlap (>3 cells apart in xy).
    size_t total_cap_blocked = 0;
    for (int i = 0; i < 100; ++i) {
        // Stride 5 m along y to keep inflated neighbourhoods disjoint.
        auto v     = make_voxel(5.0f, static_cast<float>(5 + i * 5), 5.0f);
        auto stats = grid.insert_voxels(&v, 1, 200.0f, 0.3f);
        total_cap_blocked += stats.cap_blocked;
    }

    // Each voxel inflates to ~7 cells.  With a cap of 5, only the cells
    // promoted before the cap was reached survive — the rest stay in the
    // dynamic bucket.  Allow some headroom in the assertion because
    // inflation produces multiple cells per insert.
    EXPECT_LE(grid.static_count(), static_cast<size_t>(kCap) + 6u)
        << "voxel-promotion path must honour max_static_cells (was 5007 cells "
           "with cap=500 in the scenario-33 2026-04-27_123850 run)";
    EXPECT_GT(total_cap_blocked, 0u)
        << "with 100 inserts at unique positions and cap=5, at least some "
           "must have been blocked by the cap";
}

TEST(OccupancyGrid3DTest, Issue635_StaticSweepRunsOnInsertVoxelsCadence) {
    // The original sweep ran only inside update_from_objects(), which
    // is gated on `objects.num_objects > 0 || !occupied_.empty()`.  When
    // the detector is silent (empty DetectedObjectList, no live dynamic
    // cells), the sweep wouldn't fire and promoted cells would outlive
    // their TTL.  The fix runs the sweep from insert_voxels() too.
    const float     static_ttl_s = 0.15f;
    OccupancyGrid3D grid(/*resolution=*/1.0f, /*extent=*/10.0f, /*inflation=*/1.0f,
                         /*cell_ttl_s=*/10.0f, /*min_confidence=*/0.3f,
                         /*promotion_hits=*/0, /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.3f,
                         /*max_static_cells=*/0, /*prediction_enabled=*/false,
                         /*prediction_dt_s=*/0.0f,
                         /*require_radar_for_promotion=*/false,
                         /*voxel_promotion_hits=*/1, /*static_cell_ttl_s=*/static_ttl_s);

    // Promote a cell at one position.
    auto v_a = make_voxel(2.0f, 2.0f, 2.0f);
    grid.insert_voxels(&v_a, 1, 100.0f, 0.3f);
    const auto cell_a = grid.world_to_grid(2.0f, 2.0f, 2.0f);
    ASSERT_TRUE(grid.is_occupied(cell_a));
    ASSERT_GT(grid.static_count(), 0u);

    // Wait past the TTL, then insert a *different* voxel — never call
    // update_from_objects().  The insert_voxels() sweep must clear cell_a.
    std::this_thread::sleep_for(
        std::chrono::milliseconds(static_cast<int>(static_ttl_s * 1000 + 100)));
    auto v_b = make_voxel(7.0f, 7.0f, 7.0f);
    grid.insert_voxels(&v_b, 1, 100.0f, 0.3f);

    EXPECT_FALSE(grid.is_occupied(cell_a))
        << "cell_a should have decayed via the per-insert sweep — without it, "
           "scenario-33 wake never decays when detector path goes idle";
}

// PR #636 P2 review: clear_static() must wipe hit_count_ and instances_,
// not just static_occupied_/timestamps.  Otherwise a single voxel
// observation immediately after the wipe re-promotes a cell that had
// previously accumulated promotion-hit observations — fault-recovery
// was broken in this exact way before the fix.
TEST(OccupancyGrid3DTest, Issue636_ClearStaticAlsoWipesPromotionState) {
    OccupancyGrid3D grid(/*resolution=*/1.0f, /*extent=*/10.0f, /*inflation=*/1.0f,
                         /*cell_ttl_s=*/10.0f, /*min_confidence=*/0.3f,
                         /*promotion_hits=*/0, /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.3f,
                         /*max_static_cells=*/0, /*prediction_enabled=*/false,
                         /*prediction_dt_s=*/0.0f,
                         /*require_radar_for_promotion=*/false,
                         /*voxel_promotion_hits=*/3, /*static_cell_ttl_s=*/0.0f);

    // Observe the same voxel twice — accumulates hit_count_ but no
    // promotion yet (threshold = 3).
    auto v = make_voxel(2.0f, 2.0f, 2.0f);
    grid.insert_voxels(&v, 1, 100.0f, 0.3f);
    grid.insert_voxels(&v, 1, 100.0f, 0.3f);
    ASSERT_EQ(grid.static_count(), 0u) << "should not be promoted yet (2 hits < 3)";

    // Wipe.  After the fix this clears hit_count_ + instances_ too.
    grid.clear_static();

    // Re-observe ONCE.  Without the fix, the surviving hit_count_=2
    // would push us to 3 and immediately promote — partial state from
    // before the wipe would survive a fault-recovery clear.
    grid.insert_voxels(&v, 1, 100.0f, 0.3f);
    EXPECT_EQ(grid.static_count(), 0u)
        << "clear_static() must wipe hit_count_; otherwise a single re-observation "
           "after fault-recovery wipe falsely promotes (regression risk: phantom "
           "static cell appears in trajectory window after RTL/LAND clear).";
}

// PR #636 P2 review: voxel_promotion_hits=0 must mean "promotion
// disabled entirely", consistent with the equivalent disable on the
// detector path's promotion_hits=0.  Test pins the contract.
TEST(OccupancyGrid3DTest, Issue636_VoxelPromotionHitsZeroDisablesPromotion) {
    OccupancyGrid3D grid(/*resolution=*/1.0f, /*extent=*/10.0f, /*inflation=*/1.0f,
                         /*cell_ttl_s=*/10.0f, /*min_confidence=*/0.3f,
                         /*promotion_hits=*/0, /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.3f,
                         /*max_static_cells=*/0, /*prediction_enabled=*/false,
                         /*prediction_dt_s=*/0.0f,
                         /*require_radar_for_promotion=*/false,
                         /*voxel_promotion_hits=*/0, /*static_cell_ttl_s=*/0.0f);

    // Hammer the same voxel many times — should never promote.
    auto v = make_voxel(3.0f, 3.0f, 3.0f);
    for (int i = 0; i < 50; ++i) {
        grid.insert_voxels(&v, 1, 100.0f, 0.3f);
    }
    EXPECT_EQ(grid.static_count(), 0u)
        << "voxel_promotion_hits=0 must disable promotion entirely (no static cells "
           "ever written from the voxel path)";
}

TEST(OccupancyGrid3DTest, Issue635_HdMapCellsImmuneToStaticTtl) {
    // HD-map cells (loaded via add_static_obstacle) must NEVER decay,
    // even when static_cell_ttl_s > 0.  They represent ground-truth
    // world geometry, not perception observations.
    const float     static_ttl_s = 0.1f;
    OccupancyGrid3D grid(/*resolution=*/1.0f, /*extent=*/10.0f, /*inflation=*/1.0f,
                         /*cell_ttl_s=*/10.0f, /*min_confidence=*/0.3f,
                         /*promotion_hits=*/0, /*radar_promotion_hits=*/3,
                         /*min_promotion_depth_confidence=*/0.3f,
                         /*max_static_cells=*/0, /*prediction_enabled=*/false,
                         /*prediction_dt_s=*/0.0f,
                         /*require_radar_for_promotion=*/false,
                         /*voxel_promotion_hits=*/1, /*static_cell_ttl_s=*/static_ttl_s);

    grid.add_static_obstacle(/*wx=*/3.0f, /*wy=*/3.0f, /*radius_m=*/1.0f, /*height_m=*/2.0f);
    const auto hd_cell = grid.world_to_grid(3.0f, 3.0f, 1.0f);
    ASSERT_TRUE(grid.is_occupied(hd_cell));
    const size_t hd_count = grid.static_count();
    EXPECT_GT(hd_count, 0u);

    // Wait well past the TTL; tick the sweep.
    std::this_thread::sleep_for(
        std::chrono::milliseconds(static_cast<int>(static_ttl_s * 1000 * 5)));
    drone::ipc::DetectedObjectList empty{};
    drone::ipc::Pose               pose{};
    pose.translation[2] = 1.0f;
    grid.update_from_objects(empty, pose);

    EXPECT_TRUE(grid.is_occupied(hd_cell)) << "HD-map cell must NEVER decay — they represent "
                                              "ground-truth world geometry, not observations";
    EXPECT_EQ(grid.static_count(), hd_count)
        << "HD-map cell count must stay constant across sweeps";
}

// ─── Issue #764 mode (b) — A* fallback extraction (greedy g-descent stall) ───
// D*Lite's greedy extract_path() can stall on a lazy g-field hole (cells off
// the realized descent keep g=inf) and report a spurious no-path even on a
// near-empty grid — the dominant cause of scenario-02's ~50% mission timeout.
// extract_path_astar() is the guaranteed-correct fallback. These exercise the
// fallback algorithm directly (via the test seam) plus the end-to-end property.

TEST(AStarFallbackTest, FindsPathOnOpenGrid) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    config.max_iterations     = 50000;
    DStarLitePlanner planner(config);

    std::vector<std::array<float, 3>> path;
    const bool ok = planner.extract_astar_for_test({0, 0, 5}, {7, 0, 5}, path);

    EXPECT_TRUE(ok) << "A* fallback must find a path on an empty grid";
    ASSERT_GE(path.size(), 2u);
    EXPECT_NEAR(path.front()[0], 0.0f, 1.0f);
    EXPECT_NEAR(path.back()[0], 7.0f, 1.0f);
}

// Copilot PR #788 — A* must report the trivial start==goal case as a (valid)
// path, not failure. The size>=2 enforcement would otherwise treat the
// already-at-goal 1-point path as no-path and trigger a spurious hover.
TEST(AStarFallbackTest, StartEqualsGoalIsTrivialPathNotFailure) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    config.max_iterations     = 50000;
    DStarLitePlanner planner(config);

    std::vector<std::array<float, 3>> path;
    const bool ok = planner.extract_astar_for_test({4, 4, 5}, {4, 4, 5}, path);

    EXPECT_TRUE(ok) << "start==goal must be reported as a valid (trivial) path, not no-path";
    ASSERT_GE(path.size(), 2u) << "degenerate hold path must satisfy the >=2 contract";
    EXPECT_NEAR(path.front()[0], 4.0f, 0.01f);
    EXPECT_NEAR(path.back()[0], 4.0f, 0.01f);
}

TEST(AStarFallbackTest, NoPathWhenWallFullySeparates) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 8.0f;
    config.inflation_radius_m = 0.5f;
    config.max_iterations     = 50000;
    DStarLitePlanner planner(config);

    // Full wall at x=4 spanning the whole y-extent at z=5 — no way around.
    drone::ipc::DetectedObjectList objs{};
    uint32_t                       idx = 0;
    for (int y = -8; y <= 8; ++y) {
        objs.objects[idx].position_x = 4.0f;
        objs.objects[idx].position_y = static_cast<float>(y);
        objs.objects[idx].position_z = 5.0f;
        objs.objects[idx].confidence = 0.9f;
        ++idx;
    }
    objs.num_objects = idx;
    drone::ipc::Pose pose{};
    pose.translation[2] = 5.0;
    planner.update_obstacles(objs, pose);

    std::vector<std::array<float, 3>> path;
    const bool ok = planner.extract_astar_for_test({0, 0, 5}, {7, 0, 5}, path);
    EXPECT_FALSE(ok) << "A* fallback must report no path through a full wall — it honours "
                        "occupancy identically to D*Lite and never bypasses an obstacle";
}

TEST(AStarFallbackTest, PlanNoSpuriousHoverAcrossWaypointChurn) {
    // Regression guard for the mode-(b) bug: on an open field where a path
    // always exists, plan() must never fall back to hovering across the
    // moving-start + changing-goal churn that scenario 02 produces. If the
    // greedy descent stalls, the A* fallback recovers — so hover_fallback_count
    // stays 0.
    GridPlannerConfig config;
    config.resolution_m       = 2.0f;
    config.grid_extent_m      = 30.0f;
    config.inflation_radius_m = 2.0f;
    config.max_iterations     = 200000;
    DStarLitePlanner planner(config);

    const std::array<std::array<float, 3>, 5> wps = {
        {{-4, 22, 4}, {14, 22, 4}, {22, 14, 4}, {14, -4, 4}, {0, 0, 4}}};
    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 4.0;

    for (size_t i = 0; i < wps.size(); ++i) {
        Waypoint t{wps[i][0], wps[i][1], wps[i][2], 0.0f, 3.0f, 1.5f, false};
        for (int step = 0; step < 3; ++step) {
            auto cmd = planner.plan(pose, t);
            EXPECT_TRUE(cmd.valid) << "wp " << i << " step " << step;
            // Advance the drone partway toward the target (moves the start cell).
            pose.translation[0] += (wps[i][0] - pose.translation[0]) * 0.3;
            pose.translation[1] += (wps[i][1] - pose.translation[1]) * 0.3;
        }
    }

    EXPECT_EQ(planner.hover_fallback_count(), 0u)
        << "open field: plan() must never spuriously hover (greedy stall must be A*-recovered)";
    EXPECT_LE(planner.astar_fallback_recovered(), planner.astar_fallback_count());
}

// ─── Issue #764 mode (c) — start/goal on different z-planes (landing/descent) ───
// The 2D-horizontal search (all neighbours dz=0) must project the goal onto the
// drone's current z-plane, else a start/goal on different z (takeoff/landing/
// descent, when pose.z != target.z) is unreachable → spurious no-path → hover →
// STUCK → LOITER instead of landing. Altitude is driven independently.
TEST(AStarFallbackTest, PlanSucceedsWhenStartAndGoalOnDifferentZ) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    config.max_iterations     = 50000;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 2.0;  // drone below the waypoint altitude (descending)

    Waypoint target{10.0f, 0.0f, 5.0f, 0.0f, 3.0f, 1.5f, false};  // goal z=5 != start z=2
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid);
    EXPECT_FALSE(planner.cached_path().empty())
        << "different-z start/goal must still yield a horizontal path (mode c projection)";
    EXPECT_EQ(planner.hover_fallback_count(), 0u) << "must not spuriously hover on a z-mismatch";
    EXPECT_GT(cmd.velocity_x, 0.0f) << "should move horizontally toward the goal";
    EXPECT_GT(cmd.velocity_z, 0.0f) << "altitude driven independently toward target.z (climb)";
}

// ─── Issue #764 mode (c), residual — snap cache must not re-introduce a z-mismatch ───
// The pre-snap projection (goal.z = start.z) only fixes the *fresh* snap. snap_goal's
// cache-hit branch rebuilds the goal from a stored *world* position captured at an
// earlier altitude; when the drone changes altitude (RTL climb / landing descent) with
// the target unchanged, the cache returns a goal on a stale z-plane → the horizontal
// search is unreachable again → spurious `No path` → hover. (Observed live in run
// 2026-06-16_094045: cached home goal z=2, current start z=3, 9× `No path`, mission
// saved only by RTL takeover.) The post-snap re-projection must keep the goal co-planar
// across the altitude change.
TEST(AStarFallbackTest, PlanSnapCacheSurvivesAltitudeChange) {
    GridPlannerConfig config;
    config.resolution_m       = 1.0f;
    config.grid_extent_m      = 20.0f;
    config.inflation_radius_m = 0.5f;
    config.max_iterations     = 50000;
    config.replan_interval_s = 0.0f;  // force a fresh search each tick (as the live tick loop does)
    DStarLitePlanner planner(config);

    // Occupy the goal cell (and a small cluster around it) at z=2 so the first
    // plan() snaps the goal laterally and caches the snapped world position.
    drone::ipc::DetectedObjectList objs{};
    uint32_t                       idx = 0;
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            objs.objects[idx].position_x = 10.0f + static_cast<float>(dx);
            objs.objects[idx].position_y = 0.0f + static_cast<float>(dy);
            objs.objects[idx].position_z = 2.0f;
            objs.objects[idx].confidence = 0.9f;
            ++idx;
        }
    }
    objs.num_objects = idx;

    // Plan 1: drone at z=2, target at z=2 → goal projected to z=2, occupied → snap
    // fires and caches snapped_xyz_ at the z=2 plane.
    drone::ipc::Pose pose{};
    pose.translation[0] = 0.0;
    pose.translation[1] = 0.0;
    pose.translation[2] = 2.0;
    planner.update_obstacles(objs, pose);
    Waypoint target{10.0f, 0.0f, 2.0f, 0.0f, 3.0f, 1.5f, false};
    auto     cmd1 = planner.plan(pose, target);
    ASSERT_TRUE(cmd1.valid);
    ASSERT_FALSE(planner.cached_path().empty()) << "plan 1 should snap+path at z=2";

    // Plan 2: drone has climbed to z=4 (e.g. RTL climb), SAME target → snap cache
    // hit returns the goal on the stale z=2 plane. The fresh horizontal search must
    // run on the drone's *current* z-plane (z=4), so the produced path must be
    // co-planar with the start. Without the post-snap re-projection the path stays
    // on the stale z=2 plane — the drone chases the wrong altitude (live: surfaced
    // as `No path` + RTL rescue).
    pose.translation[2] = 4.0;
    auto cmd2           = planner.plan(pose, target);

    EXPECT_TRUE(cmd2.valid);
    ASSERT_FALSE(planner.cached_path().empty())
        << "cache-hit goal must still yield a path after an altitude change (mode c residual)";
    EXPECT_NEAR(planner.cached_path().front()[2], 4.0f, 0.5f)
        << "path must be on the drone's current z-plane (z=4), not the stale cached snap plane";
    EXPECT_NEAR(planner.cached_path().back()[2], 4.0f, 0.5f)
        << "goal must be re-projected onto the current z-plane (z=4), not the cached z=2";
    EXPECT_EQ(planner.hover_fallback_count(), 0u)
        << "stale snap-cache z must not cause a spurious hover after an altitude change";
    EXPECT_GT(cmd2.velocity_x, 0.0f) << "should still move horizontally toward the goal";
}

// ═══════════════════════════════════════════════════════════════════
// Issue #821 — planner responsiveness INSTRUMENTATION (Phase 1).
//
// These lock the two guarantees the diagnostics must hold:
//   (1) the counters actually count what we claim, and
//   (2) the shadow-A* probe is OBSERVATION ONLY — flight behaviour is
//       byte-identical whether diagnostics are on or off.
// The whole point of Phase 1 is to measure before touching flight logic, so a
// probe that changed behaviour would defeat it.
// ═══════════════════════════════════════════════════════════════════

namespace {
// Build a scenario with a full-width wall between start and goal so there is
// GENUINELY no path within the grid (D*Lite AND A* both fail) — deterministic,
// unlike a boxed goal where the snap can escape laterally.
drone::ipc::DetectedObjectList full_width_wall_at_x(float wall_x, float extent_m) {
    drone::ipc::DetectedObjectList objects{};
    uint32_t                       idx = 0;
    for (float y = -extent_m; y <= extent_m + 0.01f; y += 0.5f) {
        if (idx >= drone::ipc::MAX_DETECTED_OBJECTS) break;
        objects.objects[idx].position_x = wall_x;
        objects.objects[idx].position_y = y;
        objects.objects[idx].position_z = 5.0f;
        objects.objects[idx].confidence = 0.9f;
        ++idx;
    }
    objects.num_objects = idx;
    return objects;
}
}  // namespace

TEST(Issue821PlannerDiag, NoPathIncrementsCounter) {
    GridPlannerConfig config;
    config.resolution_m        = 1.0f;
    config.grid_extent_m       = 5.0f;
    config.inflation_radius_m  = 1.0f;
    config.diagnostics_enabled = true;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[2] = 5.0;
    planner.update_obstacles(full_width_wall_at_x(2.0f, 5.0f), pose);

    Waypoint target{4.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
    auto     cmd = planner.plan(pose, target);

    EXPECT_TRUE(cmd.valid) << "even when boxed in, the planner must emit a valid (hover) command";
    EXPECT_TRUE(planner.using_direct_fallback()) << "a full-width wall must produce a hover";
    EXPECT_GT(planner.no_path_count(), 0u) << "the no-path counter must register the hover";
    // Genuinely sealed ⇒ a complete A* also finds nothing ⇒ the false-negative
    // counter stays 0 (this is the "seal is real, keep hovering" case).
    EXPECT_EQ(planner.no_path_astar_recoverable(), 0u)
        << "a truly sealed grid is not A*-recoverable";
}

TEST(Issue821PlannerDiag, ShadowProbeDoesNotAlterBehaviour) {
    // THE guarantee: identical flight output with diagnostics on vs off.
    auto run = [](bool diag) {
        GridPlannerConfig config;
        config.resolution_m        = 1.0f;
        config.grid_extent_m       = 5.0f;
        config.inflation_radius_m  = 1.0f;
        config.diagnostics_enabled = diag;
        DStarLitePlanner planner(config);
        drone::ipc::Pose pose{};
        pose.translation[2] = 5.0;
        planner.update_obstacles(full_width_wall_at_x(2.0f, 5.0f), pose);
        Waypoint target{4.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false};
        return planner.plan(pose, target);
    };
    const auto on  = run(true);   // probe runs
    const auto off = run(false);  // probe skipped

    // Byte-identical command — the probe observes, never steers.
    EXPECT_EQ(on.valid, off.valid);
    EXPECT_FLOAT_EQ(on.velocity_x, off.velocity_x);
    EXPECT_FLOAT_EQ(on.velocity_y, off.velocity_y);
    EXPECT_FLOAT_EQ(on.velocity_z, off.velocity_z);
    EXPECT_FLOAT_EQ(on.target_yaw, off.target_yaw);
    EXPECT_FLOAT_EQ(on.yaw_rate, off.yaw_rate);
}

TEST(Issue821PlannerDiag, GoalFlipCountsAsReinit) {
    // The snap-goal churn root cause: changing the goal forces a from-scratch
    // re-init. This counter is how Phase 2 will quantify that churn.
    GridPlannerConfig config;
    config.resolution_m  = 1.0f;
    config.grid_extent_m = 20.0f;
    DStarLitePlanner planner(config);

    drone::ipc::Pose pose{};
    pose.translation[2] = 5.0;

    planner.plan(pose, Waypoint{10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, false});
    const auto flips_before = planner.reinit_goal_flip();
    // Different goal on the next tick ⇒ goal != last_goal_ ⇒ re-init.
    planner.plan(pose, Waypoint{0.0f, 10.0f, 5.0f, 0.0f, 2.0f, 3.0f, false});
    EXPECT_GT(planner.reinit_goal_flip(), flips_before)
        << "a changed goal must register as a goal-flip re-init";
    EXPECT_GT(planner.reinit_count(), 0u);
}
