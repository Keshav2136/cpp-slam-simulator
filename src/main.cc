#include <cmath>
#include <cstdio>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include "Slam.h"

using namespace slam;

static std::vector<std::string> demoWorld() {
    return {
        "########################",
        "#......#...............#",
        "#......#.......##......#",
        "#...#..#.......##......#",
        "#......#...............#",
        "#......................#",
        "#......#..........#....#",
        "#......#....#####......#",
        "#......#...............#",
        "#...#..#.......##......#",
        "#......#.......##......#",
        "#......#..........#....#",
        "#......................#",
        "#...#..#...............#",
        "#......#...............#",
        "########################",
    };
}

int main() {
    World world(demoWorld());
    OccupancyGrid map(world.width(), world.height());

    Pose truth{2.5, 2.5, 0.0};
    Pose estimate = truth;  // odometry pose: drifts, corrected by scan matching
    const std::vector<std::pair<double, double>> waypoints = {
        {2.5, 12.5}, {20.5, 12.5}, {20.5, 2.5}, {12.5, 5.5}, {2.5, 5.5}, {2.5, 2.5}};

    const int beams = 36;
    const double maxRange = 8.0;
    int steps = 0, corrections = 0;
    double driftAngle = 0.0;

    auto sense = [&]() {
        Scan scan = world.scan(truth, beams, maxRange);
        map.update(estimate, scan);
        return scan;
    };
    sense();

    for (const auto& wp : waypoints) {
        while (std::hypot(wp.first - truth.x, wp.second - truth.y) > 0.26) {
            const double heading = std::atan2(wp.second - truth.y, wp.first - truth.x);
            const double stepLen = 0.5;
            const double dx = stepLen * std::cos(heading);
            const double dy = stepLen * std::sin(heading);
            truth.x += dx;
            truth.y += dy;
            truth.theta = heading;
            // Odometry: same motion plus a small constant bias and heading drift.
            driftAngle += 0.0008;
            estimate.x += dx + 0.004;
            estimate.y += dy - 0.003;
            estimate.theta = truth.theta + driftAngle;
            ++steps;
            Scan scan = world.scan(truth, beams, maxRange);
            if (steps % 4 == 0) {
                // Localise against the map built so far, then map with the
                // corrected pose (the standard SLAM ordering).
                estimate = scanMatch(map, scan, estimate);
                driftAngle = estimate.theta - truth.theta;
                ++corrections;
            }
            map.update(estimate, scan);
        }
    }

    std::cout << "True world (# = wall):\n";
    for (const auto& row : world.grid()) std::cout << row << '\n';

    PathResult path = astar(map, {2, 2}, {20, 2});
    std::set<std::pair<int, int>> onPath(path.cells.begin(), path.cells.end());

    std::cout << "\nEstimated map (# occupied, . free, ? unobserved, * A* path):\n";
    for (int y = 0; y < map.height(); ++y) {
        for (int x = 0; x < map.width(); ++x) {
            char c = '?';
            if (map.probability(x, y) > 0.65) c = '#';
            else if (map.probability(x, y) < 0.35) c = '.';
            if (onPath.count({x, y})) c = '*';
            std::cout << c;
        }
        std::cout << '\n';
    }

    std::printf("\nSteps driven: %d   scans: %d   scan-match corrections: %d\n",
                steps, steps + 1, corrections);
    std::printf("Final pose error (estimate vs truth): %.2f m\n", poseError(estimate, truth));
    std::printf("Map accuracy on observed cells: %.1f%%\n", 100.0 * mapAccuracy(map, world));
    if (path.found) {
        std::printf("A* path (2,2) -> (20,2) on estimated map: %zu cells, cost %.1f\n",
                    path.cells.size(), path.cost);
    } else {
        std::cout << "A* found no path on the estimated map\n";
    }
    return path.found ? 0 : 1;
}
