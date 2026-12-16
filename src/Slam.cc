#include "Slam.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace slam {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kHitLogOdds = 0.85;
constexpr double kFreeLogOdds = -0.12;
constexpr double kClamp = 4.0;
}  // namespace

World::World(std::vector<std::string> grid) : grid_(std::move(grid)) {
    if (grid_.empty() || grid_[0].empty()) {
        throw std::invalid_argument("world grid must not be empty");
    }
    width_ = static_cast<int>(grid_[0].size());
    height_ = static_cast<int>(grid_.size());
    for (const auto& row : grid_) {
        if (static_cast<int>(row.size()) != width_) {
            throw std::invalid_argument("world grid rows must all have the same width");
        }
    }
}

bool World::wallCell(int cx, int cy) const {
    if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) return true;
    return grid_[cy][cx] == '#';
}

bool World::wallAt(double x, double y) const {
    return wallCell(static_cast<int>(std::floor(x)), static_cast<int>(std::floor(y)));
}

double World::raycast(const Pose& pose, double bearing, double maxRange) const {
    const double dx = std::cos(bearing);
    const double dy = std::sin(bearing);
    const double step = 0.02;
    for (double d = step; d <= maxRange; d += step) {
        if (wallAt(pose.x + dx * d, pose.y + dy * d)) return d;
    }
    return maxRange;
}

Scan World::scan(const Pose& pose, int beams, double maxRange) const {
    if (beams <= 0) throw std::invalid_argument("beams must be positive");
    Scan s;
    s.angleMin = -kPi;
    s.angleStep = 2.0 * kPi / beams;
    s.maxRange = maxRange;
    s.ranges.reserve(beams);
    for (int i = 0; i < beams; ++i) {
        s.ranges.push_back(raycast(pose, pose.theta + s.angleMin + i * s.angleStep, maxRange));
    }
    return s;
}

OccupancyGrid::OccupancyGrid(int width, int height)
    : width_(width), height_(height), cells_(width * height, 0.0) {
    if (width <= 0 || height <= 0) throw std::invalid_argument("grid size must be positive");
}

void OccupancyGrid::add(int cx, int cy, double delta) {
    if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) return;
    double& v = cells_[cy * width_ + cx];
    v = std::clamp(v + delta, -kClamp, kClamp);
}

void OccupancyGrid::update(const Pose& pose, const Scan& scan) {
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
        const double bearing = pose.theta + scan.angleMin + i * scan.angleStep;
        const double dx = std::cos(bearing);
        const double dy = std::sin(bearing);
        const double range = scan.ranges[i];
        const bool hit = range < scan.maxRange;
        const double freeUpTo = hit ? std::max(0.0, range - 0.3) : range;
        for (double d = 0.25; d < freeUpTo; d += 0.25) {
            add(static_cast<int>(std::floor(pose.x + dx * d)),
                static_cast<int>(std::floor(pose.y + dy * d)), kFreeLogOdds);
        }
        if (hit) {
            const double ex = pose.x + dx * range;
            const double ey = pose.y + dy * range;
            add(static_cast<int>(std::floor(ex)), static_cast<int>(std::floor(ey)),
                kHitLogOdds);
            const long long key =
                (static_cast<long long>(std::floor(ex * 4.0)) << 32) |
                static_cast<unsigned int>(std::floor(ey * 4.0));
            if (hitVoxels_.insert(key).second) hitPoints_.push_back({ex, ey});
        }
    }
}

double OccupancyGrid::logOdds(int cx, int cy) const {
    if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) return kClamp;
    return cells_[cy * width_ + cx];
}

double OccupancyGrid::probability(int cx, int cy) const {
    return 1.0 / (1.0 + std::exp(-logOdds(cx, cy)));
}

void OccupancyGrid::setLogOdds(int cx, int cy, double value) {
    if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) return;
    cells_[cy * width_ + cx] = std::clamp(value, -kClamp, kClamp);
}

bool OccupancyGrid::observed(int cx, int cy) const {
    return std::abs(logOdds(cx, cy)) > 0.2;
}

Pose scanMatch(const OccupancyGrid& map, const Scan& scan, const Pose& initialPose) {
    struct Point { double x, y; };
    std::vector<Point> endpoints;  // in robot frame
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
        if (scan.ranges[i] >= scan.maxRange) continue;
        const double a = scan.angleMin + i * scan.angleStep;
        endpoints.push_back({scan.ranges[i] * std::cos(a), scan.ranges[i] * std::sin(a)});
    }
    if (endpoints.empty() || map.hitPoints().empty()) return initialPose;

    // Bucket the map's endpoint point cloud into 0.5 m cells so each
    // candidate endpoint only checks nearby map points. Scoring is a
    // Gaussian likelihood field over distance to the nearest map point:
    // endpoints that land exactly on previously seen wall points score 1.
    std::unordered_map<long long, std::vector<Point>> buckets;
    auto bucketKey = [](int bx, int by) {
        return (static_cast<long long>(bx + 1000) << 32) |
               static_cast<unsigned int>(by + 1000);
    };
    for (const auto& p : map.hitPoints()) {
        buckets[bucketKey(static_cast<int>(std::floor(p.first * 2.0)),
                          static_cast<int>(std::floor(p.second * 2.0)))]
            .push_back({p.first, p.second});
    }

    constexpr double kSigma = 0.30;
    auto scorePose = [&](const Pose& pose) {
        const double c = std::cos(pose.theta), s = std::sin(pose.theta);
        double score = 0.0;
        for (const auto& e : endpoints) {
            const double ex = pose.x + c * e.x - s * e.y;
            const double ey = pose.y + s * e.x + c * e.y;
            const int bx = static_cast<int>(std::floor(ex * 2.0));
            const int by = static_cast<int>(std::floor(ey * 2.0));
            double nearest = std::numeric_limits<double>::infinity();
            for (int i = -1; i <= 1; ++i) {
                for (int j = -1; j <= 1; ++j) {
                    auto it = buckets.find(bucketKey(bx + i, by + j));
                    if (it == buckets.end()) continue;
                    for (const auto& o : it->second) {
                        const double d2 = (ex - o.x) * (ex - o.x) +
                                          (ey - o.y) * (ey - o.y);
                        if (d2 < nearest) nearest = d2;
                    }
                }
            }
            if (std::isfinite(nearest)) {
                score += std::exp(-nearest / (2.0 * kSigma * kSigma));
            }
        }
        return score;
    };

    // Coarse-to-fine search around the initial (drifted) pose.
    Pose best = initialPose;
    double bestScore = -std::numeric_limits<double>::infinity();
    auto search = [&](double rangeXY, double stepXY, double rangeTh, double stepTh,
                      const Pose& centre) {
        for (double dth = -rangeTh; dth <= rangeTh + 1e-9; dth += stepTh) {
            for (double dx = -rangeXY; dx <= rangeXY + 1e-9; dx += stepXY) {
                for (double dy = -rangeXY; dy <= rangeXY + 1e-9; dy += stepXY) {
                    Pose candidate{centre.x + dx, centre.y + dy, centre.theta + dth};
                    // Motion prior: prefer corrections near the odometry
                    // pose, so repetitive corridors cannot alias the robot
                    // a metre away for a tiny endpoint-score gain.
                    const double priorDx = candidate.x - initialPose.x;
                    const double priorDy = candidate.y - initialPose.y;
                    const double priorDth = candidate.theta - initialPose.theta;
                    const double score = scorePose(candidate) -
                        1.5 * (priorDx * priorDx + priorDy * priorDy +
                               4.0 * priorDth * priorDth);
                    if (score > bestScore) {
                        bestScore = score;
                        best = candidate;
                    }
                }
            }
        }
    };
    search(1.5, 0.5, 0.20, 0.10, initialPose);
    search(0.5, 0.125, 0.10, 0.025, best);
    return best;
}

PathResult astar(const OccupancyGrid& map, std::pair<int, int> start,
                 std::pair<int, int> goal) {
    const int w = map.width(), h = map.height();
    auto inside = [&](int x, int y) { return x >= 0 && y >= 0 && x < w && y < h; };
    if (!inside(start.first, start.second) || !inside(goal.first, goal.second)) {
        throw std::invalid_argument("start/goal outside the map");
    }
    auto enterCost = [&](int x, int y) {
        if ((x == start.first && y == start.second) ||
            (x == goal.first && y == goal.second)) return 1.0;
        const double p = map.probability(x, y);
        if (p > 0.65) return std::numeric_limits<double>::infinity();
        return p < 0.35 ? 1.0 : 2.5;
    };
    auto heuristic = [&](int x, int y) {
        return static_cast<double>(std::abs(x - goal.first) + std::abs(y - goal.second));
    };

    std::unordered_map<int, double> gScore;
    std::unordered_map<int, int> cameFrom;
    using Node = std::pair<double, int>;  // (f, cell index)
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    const int startIdx = start.second * w + start.first;
    const int goalIdx = goal.second * w + goal.first;
    gScore[startIdx] = 0.0;
    open.push({heuristic(start.first, start.second), startIdx});

    const int dirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    while (!open.empty()) {
        const auto [f, idx] = open.top();
        open.pop();
        const int x = idx % w, y = idx / w;
        if (f > gScore[idx] + heuristic(x, y) + 1e-9) continue;  // stale entry
        if (idx == goalIdx) {
            PathResult result;
            result.found = true;
            result.cost = gScore[idx];
            for (int cur = idx; ; cur = cameFrom[cur]) {
                result.cells.push_back({cur % w, cur / w});
                if (cur == startIdx) break;
            }
            std::reverse(result.cells.begin(), result.cells.end());
            return result;
        }
        for (const auto& d : dirs) {
            const int nx = x + d[0], ny = y + d[1];
            if (!inside(nx, ny)) continue;
            const double step = enterCost(nx, ny);
            if (!std::isfinite(step)) continue;
            const int nIdx = ny * w + nx;
            const double tentative = gScore[idx] + step;
            auto it = gScore.find(nIdx);
            if (it == gScore.end() || tentative < it->second) {
                gScore[nIdx] = tentative;
                cameFrom[nIdx] = idx;
                open.push({tentative + heuristic(nx, ny), nIdx});
            }
        }
    }
    return PathResult{};
}

double mapAccuracy(const OccupancyGrid& map, const World& world) {
    int seen = 0, correct = 0;
    for (int y = 0; y < world.height(); ++y) {
        for (int x = 0; x < world.width(); ++x) {
            if (!map.observed(x, y)) continue;
            ++seen;
            if ((map.probability(x, y) > 0.5) == world.wallCell(x, y)) ++correct;
        }
    }
    return seen == 0 ? 0.0 : static_cast<double>(correct) / seen;
}

double poseError(const Pose& a, const Pose& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace slam
