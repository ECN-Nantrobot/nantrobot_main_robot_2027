#ifndef LIDAR_LOCALIZATION_HPP
#define LIDAR_LOCALIZATION_HPP



class LidarLocalization
{
public:

    LidarLocalization();

    // Main localization function
    bool calculatePose(
        const sensor_msgs::msg::LaserScan::SharedPtr scan,
        geometry_msgs::msg::Pose2D &robot_pose
    );

private:

    struct Point
    {
        double x;
        double y;
    };

    // Known positions of the three poles in world coordinates
    std::array<Eigen::Vector2d, 3> known_poles_;

    // Expected pole radius
    double pole_radius_;

    // Maximum distance between consecutive points in a cluster
    double cluster_threshold_;

    // Maximum allowed circle radius error
    double radius_tolerance_;

    // Maximum allowed localization error
    double localization_threshold_;

    // Convert LiDAR scan into Cartesian points
    std::vector<Point> scanToPoints(
        const sensor_msgs::msg::LaserScan &scan
    );

    // Extract clusters from LiDAR points
    std::vector<std::vector<Point>> extractClusters(
        const std::vector<Point> &points
    );

    // Fit a circle to a cluster
    bool fitCircle(
        const std::vector<Point> &cluster,
        Eigen::Vector2d &center,
        double &radius
    );

    // Detect the three poles
    std::vector<Eigen::Vector2d> detectPoles(
        const sensor_msgs::msg::LaserScan &scan
    );

    // Calculate robot pose using the three detected poles
    bool estimatePose(
        const std::vector<Eigen::Vector2d> &detected_poles,
        geometry_msgs::msg::Pose2D &robot_pose
    );
};

#endif