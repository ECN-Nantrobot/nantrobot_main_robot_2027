#include "lidar_localization.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

LidarLocalization::LidarLocalization()
{
    // Known pole positions in world coordinates
    known_poles_[0] = Eigen::Vector2d(0.0, 0.0);
    known_poles_[1] = Eigen::Vector2d(3.0, 0.0);
    known_poles_[2] = Eigen::Vector2d(1.5, 2.0);

    // Example configuration
    pole_radius_ = 0.05;

    cluster_threshold_ = 0.10;

    radius_tolerance_ = 0.02;

    localization_threshold_ = 0.10;
}

std::vector<Localization::Point> Localization::scanToPoints(
    const sensor_msgs::msg::LaserScan &scan)
{
    std::vector<Point> points;

    for (size_t i = 0; i < scan.ranges.size(); i++)
    {
        double r = scan.ranges[i];

        // Ignore invalid measurements
        if (!std::isfinite(r))
            continue;

        if (r < scan.range_min || r > scan.range_max)
            continue;

        double angle = scan.angle_min + i * scan.angle_increment;

        Point p;

        p.x = r * std::cos(angle);
        p.y = r * std::sin(angle);

        points.push_back(p);
    }

    return points;
}
std::vector<std::vector<Localization::Point>>
Localization::extractClusters(const std::vector<Point> &points)
{
    std::vector<std::vector<Point>> clusters;

    std::vector<Point> current_cluster;

    for (size_t i = 0; i < points.size(); i++)
    {
        if (current_cluster.empty())
        {
            current_cluster.push_back(points[i]);
            continue;
        }

        Point previous = current_cluster.back();

        double dx = points[i].x - previous.x;
        double dy = points[i].y - previous.y;

        double distance = std::sqrt(dx * dx + dy * dy);

        if (distance < cluster_threshold_)
        {
            current_cluster.push_back(points[i]);
        }
        else
        {
            if (current_cluster.size() >= 4)
                clusters.push_back(current_cluster);

            current_cluster.clear();
            current_cluster.push_back(points[i]);
        }
    }

    if (current_cluster.size() >= 4)
        clusters.push_back(current_cluster);

    return clusters;
}
bool Localization::fitCircle(
    const std::vector<Point> &cluster,
    Eigen::Vector2d &center,
    double &radius)
{
    if (cluster.size() < 4)
        return false;

    Eigen::MatrixXd A(cluster.size(), 3);
    Eigen::VectorXd b(cluster.size());

    for (size_t i = 0; i < cluster.size(); i++)
    {
        double x = cluster[i].x;
        double y = cluster[i].y;

        A(i, 0) = x;
        A(i, 1) = y;
        A(i, 2) = 1.0;

        b(i) = -(x * x + y * y);
    }

    Eigen::Vector3d solution = A.colPivHouseholderQr().solve(b);

    double D = solution(0);
    double E = solution(1);
    double F = solution(2);

    center.x() = -D / 2.0;
    center.y() = -E / 2.0;

    double radius_squared =
        (D * D + E * E) / 4.0 - F;

    if (radius_squared <= 0.0)
        return false;

    radius = std::sqrt(radius_squared);

    return true;
}
std::vector<Eigen::Vector2d> Localization::detectPoles(
    const sensor_msgs::msg::LaserScan &scan)
{
    std::vector<Eigen::Vector2d> detected_poles;

    auto points = scanToPoints(scan);

    auto clusters = extractClusters(points);

    for (const auto &cluster : clusters)
    {
        Eigen::Vector2d center;
        double radius;

        if (!fitCircle(cluster, center, radius))
            continue;

        // Check whether the detected object has the expected radius
        if (std::abs(radius - pole_radius_) > radius_tolerance_)
            continue;

        detected_poles.push_back(center);
    }

    return detected_poles;
}

bool Localization::estimatePose(
    const std::vector<Eigen::Vector2d> &detected_poles,
    geometry_msgs::msg::Pose2D &robot_pose)
{
    if (detected_poles.size() < 3)
        return false;

    double best_error = std::numeric_limits<double>::max();

    Eigen::Vector2d best_translation;
    double best_theta = 0.0;

    // Six possible correspondences
    std::array<int, 3> permutation = {0, 1, 2};

    // Test every combination of three detected poles
    for (size_t i = 0; i < detected_poles.size(); i++)
    {
        for (size_t j = i + 1; j < detected_poles.size(); j++)
        {
            for (size_t k = j + 1; k < detected_poles.size(); k++)
            {
                std::array<Eigen::Vector2d, 3> P = {
                    detected_poles[i],
                    detected_poles[j],
                    detected_poles[k]
                };

                permutation = {0, 1, 2};

                do
                {
                    // Calculate centroids
                    Eigen::Vector2d centroid_P =
                        (P[0] + P[1] + P[2]) / 3.0;

                    Eigen::Vector2d centroid_Q =
                        (known_poles_[permutation[0]] +
                         known_poles_[permutation[1]] +
                         known_poles_[permutation[2]]) / 3.0;

                    // Calculate rotation
                    double numerator = 0.0;
                    double denominator = 0.0;

                    for (int n = 0; n < 3; n++)
                    {
                        Eigen::Vector2d p = P[n] - centroid_P;

                        Eigen::Vector2d q =
                            known_poles_[permutation[n]] - centroid_Q;

                        numerator += p.x() * q.y() - p.y() * q.x();

                        denominator += p.x() * q.x() + p.y() * q.y();
                    }

                    double theta = std::atan2(
                        numerator,
                        denominator
                    );

                    // Rotation matrix
                    Eigen::Matrix2d R;

                    R << std::cos(theta), -std::sin(theta),
                         std::sin(theta),  std::cos(theta);

                    // Calculate translation
                    Eigen::Vector2d translation =
                        centroid_Q - R * centroid_P;

                    // Calculate positioning error
                    double error = 0.0;

                    for (int n = 0; n < 3; n++)
                    {
                        Eigen::Vector2d estimated =
                            R * P[n] + translation;

                        Eigen::Vector2d reference =
                            known_poles_[permutation[n]];

                        error += (estimated - reference).squaredNorm();
                    }

                    error = std::sqrt(error / 3.0);

                    // Keep the best solution
                    if (error < best_error)
                    {
                        best_error = error;
                        best_translation = translation;
                        best_theta = theta;
                    }

                } while (std::next_permutation(
                    permutation.begin(),
                    permutation.end()
                ));
            }
        }
    }

    // Reject solutions with excessive error
    if (best_error > localization_threshold_)
        return false;

    robot_pose.x = best_translation.x();
    robot_pose.y = best_translation.y();
    robot_pose.theta = best_theta;

    return true;
}