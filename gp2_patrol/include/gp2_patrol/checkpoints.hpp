/**
* @file checkpoints.hpp
* @brief Checkpoint table read from parameters, shared by every node that needs it.
* @author Sai Achyut Madhira
*/

#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace gp2_patrol {

/**
* @brief Value of the `kind` parameter for a room checkpoint.
*/
inline constexpr std::int64_t kKindRoom{0};
/**
* @brief Value of the `kind` parameter for a door checkpoint.
*/
inline constexpr std::int64_t kKindDoor{1};

/**
* @brief One checkpoint of the patrol, one entry of the parameter arrays.
*/
struct Checkpoint {
    std::uint32_t id;           ///< Entry of checkpoint_ids, 1 or more.
    std::int64_t kind;          ///< kKindRoom or kKindDoor.
    double x;                   ///< Position in odom, in meters.
    double y;                   ///< Position in odom, in meters.
    double heading;             ///< Heading to face on arrival, in radians (east 0, north pi/2).
    double doorway_distance_m;  ///< Lidar range of a closed door ahead, in meters (doors only).
};

/**
* @brief Declares the six checkpoint parameters on a node and builds the table.
*
* The parameters are arrays with one value per checkpoint: `checkpoint_ids` and
* `kind` (integers), `x`, `y`, `heading` and `doorway_distance_m` (doubles). They
* default to empty arrays and come from the YAML file, where they sit under the
* wildcard node key, so every node reads the same values.
*
* @param node The node that declares the parameters.
* @return The checkpoints in the order of the arrays, or an empty table if the
* arrays have different lengths or an id is not positive.
*/
inline std::vector<Checkpoint> declare_checkpoints(rclcpp::Node &node) {
    const auto ids{node.declare_parameter<std::vector<std::int64_t>>(
        "checkpoint_ids", std::vector<std::int64_t>{})};
    const auto kinds{node.declare_parameter<std::vector<std::int64_t>>(
        "kind", std::vector<std::int64_t>{})};
    const auto xs{node.declare_parameter<std::vector<double>>("x", std::vector<double>{})};
    const auto ys{node.declare_parameter<std::vector<double>>("y", std::vector<double>{})};
    const auto headings{node.declare_parameter<std::vector<double>>(
        "heading", std::vector<double>{})};
    const auto doorway_distances{node.declare_parameter<std::vector<double>>(
        "doorway_distance_m", std::vector<double>{})};

    const std::size_t count{ids.size()};
    if (kinds.size() != count || xs.size() != count || ys.size() != count ||
        headings.size() != count || doorway_distances.size() != count) {
        RCLCPP_ERROR(node.get_logger(),
                     "checkpoint arrays have different lengths: no checkpoints loaded");
        return {};
    }
    if (count == 0) {
        RCLCPP_WARN(node.get_logger(),
                    "no checkpoints: start the node with the YAML file (--params-file)");
        return {};
    }

    std::vector<Checkpoint> checkpoints{};
    checkpoints.reserve(count);
    for (std::size_t index{0}; index < count; ++index) {
        if (ids[index] <= 0) {
            RCLCPP_ERROR(node.get_logger(),
                         "checkpoint id %ld is not positive: no checkpoints loaded",
                         static_cast<long>(ids[index]));
            return {};
        }
        checkpoints.push_back(Checkpoint{static_cast<std::uint32_t>(ids[index]), kinds[index],
                                         xs[index], ys[index], headings[index],
                                         doorway_distances[index]});
    }
    return checkpoints;
}

/**
* @brief Finds a checkpoint by id.
* @param checkpoints The table from declare_checkpoints().
* @param id The id to look for.
* @return The checkpoint, or empty if no checkpoint has this id.
*/
inline std::optional<Checkpoint> find_checkpoint(const std::vector<Checkpoint> &checkpoints,
                                                 std::uint32_t id) {
    for (const auto &checkpoint : checkpoints) {
        if (checkpoint.id == id) {
            return checkpoint;
        }
    }
    return std::nullopt;
}

/**
* @brief Name of a checkpoint kind, for the logs.
* @param kind kKindRoom or kKindDoor.
* @return "door" for kKindDoor, "room" otherwise.
*/
inline std::string describe_kind(std::int64_t kind) {
    return kind == kKindDoor ? "door" : "room";
}

}
