#pragma once
#include <string>
#include <utility>
#include <unordered_set>
#include <vector>

namespace slam {

// Pose in metres / radians. x = column direction, y = row direction
// (y grows downward in the ASCII map, matching the grid layout).
struct Pose {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

// One 360-degree range scan taken from a pose.
struct Scan {
    std::vector<double> ranges;  // metres; == maxRange means "no return"
    double angleMin = 0.0;       // bearing of ranges[0], relative to pose
    double angleStep = 0.0;      // radians between consecutive beams
    double maxRange = 0.0;
};

// The true world: '#' is a wall cell, '.' is free. One cell = 1 m.
class World {
public:
    explicit World(std::vector<std::string> grid);
    int width() const { return width_; }
    int height() const { return height_; }
    bool wallCell(int cx, int cy) const;          // out of bounds = wall
    bool wallAt(double x, double y) const;
    const std::vector<std::string>& grid() const { return grid_; }
    // Distance to the first wall along a bearing, capped at maxRange.
    double raycast(const Pose& pose, double bearing, double maxRange) const;
    Scan scan(const Pose& pose, int beams, double maxRange) const;

private:
    std::vector<std::string> grid_;
    int width_ = 0;
    int height_ = 0;
};

// Estimated map: one log-odds value per cell.
//   logOdds > 0  -> probably occupied
//   logOdds < 0  -> probably free
//   logOdds == 0 -> never observed
class OccupancyGrid {
public:
    OccupancyGrid(int width, int height);
    int width() const { return width_; }
    int height() const { return height_; }
    void update(const Pose& pose, const Scan& scan);
    double logOdds(int cx, int cy) const;
    double probability(int cx, int cy) const;  // sigmoid(logOdds)
    bool observed(int cx, int cy) const;
    void setLogOdds(int cx, int cy, double value);  // for tests / imported maps
    // World-frame beam endpoints seen so far (deduplicated to 0.25 m voxels).
    // Scan matching aligns new scans against this point cloud.
    const std::vector<std::pair<double, double>>& hitPoints() const { return hitPoints_; }

private:
    void add(int cx, int cy, double delta);
    int width_;
    int height_;
    std::vector<double> cells_;
    std::vector<std::pair<double, double>> hitPoints_;
    std::unordered_set<long long> hitVoxels_;
};

// Correlative scan matching: search small (dx, dy, dtheta) corrections
// around initialPose and keep the pose whose scan endpoints land on the
// most strongly occupied cells of the map built so far. This is the
// localisation half of SLAM: it pulls a drifted odometry pose back onto
// the map. Returns initialPose unchanged if the scan has no hits.
Pose scanMatch(const OccupancyGrid& map, const Scan& scan, const Pose& initialPose);

struct PathResult {
    bool found = false;
    std::vector<std::pair<int, int>> cells;  // start .. goal, inclusive
    double cost = 0.0;
};

// A* over the estimated map. Occupied cells (p > 0.65) are blocked,
// known-free cells cost 1 to enter, unobserved cells cost 2.5, so the
// planner prefers routes it has actually seen.
PathResult astar(const OccupancyGrid& map, std::pair<int, int> start,
                 std::pair<int, int> goal);

// Fraction of observed cells whose occupied/free classification matches
// the true world. Returns 0 if nothing has been observed.
double mapAccuracy(const OccupancyGrid& map, const World& world);

double poseError(const Pose& a, const Pose& b);  // Euclidean distance, metres

}  // namespace slam
