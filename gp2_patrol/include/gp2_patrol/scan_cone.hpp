/**
 * @file scan_cone.hpp
 * @brief Lidar helpers: the average range in a cone ahead, and the beam straight ahead.
 * @author Sai Aravind Chinthanippu, Anirban Bhaumik
 */

#pragma once
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "gp2_patrol/geometry.hpp"

namespace gp2_patrol {

/**
 * @brief Converts degrees to radians.
 * @param degrees An angle in degrees.
 * @return The same angle in radians.
 */
inline double convert_deg_to_rad(double degrees) {
    return degrees * std::numbers::pi / 180.0;
}

/**
 * @brief Average of the finite ranges within a half angle of straight ahead.
 *
 * Beam i points at angle_min + i * angle_increment in the scan's frame. A beam
 * counts when its angle is within half_angle_rad of forward_angle_rad, measured
 * the short way round, so a cone around +pi (the ROSbot, whose lidar frame is
 * turned by 180 degrees) takes beams from both ends of `ranges`. Ranges that are
 * not finite, or outside [range_min, range_max] when the scan sets those, are left out.
 *
 * @param scan The laser scan.
 * @param forward_angle_rad Angle of straight ahead in the scan (0 on the stand-in, pi on the ROSbot).
 * @param half_angle_rad Half angle of the cone, in radians.
 * @return The average in meters, or empty if no beam in the cone has a finite range.
 */
inline std::optional<double> average_cone_ranges(const sensor_msgs::msg::LaserScan &scan,
                                          double forward_angle_rad, double half_angle_rad) {
    double sum_m{0.0};
    std::size_t beam_count{0};
    for (std::size_t index{0}; index < scan.ranges.size(); ++index) {
        const double beam_angle_rad{static_cast<double>(scan.angle_min) +
                                    static_cast<double>(index) * scan.angle_increment};
        if (std::abs(angle_difference(beam_angle_rad, forward_angle_rad)) > half_angle_rad) {
            continue;
        }
        const float range_m{scan.ranges[index]};
        if (!std::isfinite(range_m)) {
            continue;  // inf: nothing within range in this direction
        }
        // the limits only count when the scan sets them: a scan sent by hand with
        // ros2 topic pub has range_min = range_max = 0
        if (scan.range_max > scan.range_min &&
            (range_m < scan.range_min || range_m > scan.range_max)) {
            continue;
        }
        sum_m += range_m;
        ++beam_count;
    }
    if (beam_count == 0) {
        return std::nullopt;
    }
    return sum_m / static_cast<double>(beam_count);
}

/**
 * @brief Index of the beam closest to straight ahead.
 * @param scan The laser scan.
 * @param forward_angle_rad Angle of straight ahead in the scan.
 * @return The index in `ranges`, or empty if the scan has no beams.
 */
inline std::optional<std::size_t> find_forward_beam_index(const sensor_msgs::msg::LaserScan &scan,
                                                     double forward_angle_rad) {
    if (scan.ranges.empty() || scan.angle_increment <= 0.0F) {
        return std::nullopt;
    }
    // angle from the first beam to straight ahead, in [0, 2 pi)
    double offset_rad{wrap_angle(forward_angle_rad - scan.angle_min)};
    if (offset_rad < 0.0) {
        offset_rad += 2.0 * std::numbers::pi;
    }
    const auto steps{static_cast<std::size_t>(std::lround(offset_rad / scan.angle_increment))};
    return steps % scan.ranges.size();
}

} // namespace gp2_patrol
