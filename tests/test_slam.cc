#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "Slam.h"

using namespace slam;

static int failures = 0;
static int checks = 0;
static void check(bool ok, const char* name) {
    ++checks;
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++failures;
}
static bool near(double a, double b, double tol) { return std::abs(a - b) <= tol; }

static World room() {
    return World({
        "############",
        "#..........#",
        "#..........#",
        "#....##....#",
        "#....##....#",
        "#..........#",
        "#..........#",
        "#..........#",
        "#..........#",
        "############",
    });
}

int main() {
    World world = room();

    // Raycast: from (2.5, 5.5) facing east, the wall cell starts at x=11.
    check(near(world.raycast({2.5, 5.5, 0.0}, 0.0, 20.0), 8.5, 0.1),
          "raycast east hits wall at 8.5 m");
    check(world.raycast({2.5, 5.5, 0.0}, 0.0, 3.0) == 3.0,
          "raycast capped at maxRange (no return)");

    // Mapping: one scan marks the wall occupied and the space before it free.
    OccupancyGrid map(world.width(), world.height());
    Pose truePose{5.5, 6.5, 0.0};
    Scan scan = world.scan(truePose, 72, 12.0);
    map.update(truePose, scan);
    check(map.probability(11, 6) > 0.65, "scanned wall cell becomes occupied");
    check(map.probability(8, 6) < 0.35, "space in front of wall becomes free");
    check(mapAccuracy(map, world) > 0.9, "single-scan map is >90% accurate");

    // Localisation: scan matching pulls a drifted pose back toward truth.
    Pose drifted{truePose.x + 0.7, truePose.y - 0.6, truePose.theta + 0.10};
    Pose matched = scanMatch(map, scan, drifted);
    check(poseError(matched, truePose) < poseError(drifted, truePose),
          "scan matching reduces pose error");
    check(poseError(matched, truePose) < 0.35,
          "scan matching recovers pose to within 0.35 m");

    // A* on the estimated map routes around the central block.
    OccupancyGrid known(world.width(), world.height());
    for (int i = 0; i < 6; ++i) known.update(truePose, scan);  // firm up the map
    PathResult path = astar(known, {1, 1}, {10, 8});
    check(path.found, "A* finds a path across the room");
    bool throughWall = false;
    for (const auto& c : path.cells) {
        if (known.probability(c.first, c.second) > 0.65 &&
            c != std::pair<int, int>{1, 1} && c != std::pair<int, int>{10, 8}) {
            throughWall = true;
        }
    }
    check(!throughWall, "A* path never enters an occupied cell");

    // A* reports failure when the goal is sealed inside occupied cells.
    OccupancyGrid sealed(5, 5);
    for (int y = 0; y < 5; ++y)
        for (int x = 0; x < 5; ++x) sealed.setLogOdds(x, y, -2.0);
    sealed.setLogOdds(1, 2, 3.0);
    sealed.setLogOdds(3, 2, 3.0);
    sealed.setLogOdds(2, 1, 3.0);
    sealed.setLogOdds(2, 3, 3.0);
    check(!astar(sealed, {0, 0}, {2, 2}).found,
          "A* reports no path to a sealed goal");

    // Bad input is rejected.
    bool threw = false;
    try { World bad({"###", "##"}); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "ragged world grid throws");

    std::printf("%d/%d checks passed\n", checks - failures, checks);
    return failures == 0 ? 0 : 1;
}
