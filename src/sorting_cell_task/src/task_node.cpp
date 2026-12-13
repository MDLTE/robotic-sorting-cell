#include <behaviortree_cpp/bt_factory.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <numeric>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <thread>

#include "sorting_cell_task/bt_nodes.hpp"
#include "sorting_cell_task/cell.hpp"

using sorting_cell_task::Cell;

namespace
{

// Run the tree until the table is clear. Returns false if it stopped earlier.
bool sort_objects(BT::Tree & tree, Cell & cell)
{
  cell.table_is_clear = false;
  // The tree only ends when there is nothing left to do or an error it cannot
  // recover from. LookAtTable tells which one.
  while (rclcpp::ok() && tree.tickOnce() == BT::NodeStatus::RUNNING) {
  }
  tree.haltTree();
  return cell.table_is_clear;
}

int count_sorted(const Cell & cell)
{
  return std::accumulate(
    cell.sorted.begin(), cell.sorted.end(), 0,
    [](int total, const auto & bin) { return total + bin.second; });
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("task_node");
  const bool keep_running = node->declare_parameter("keep_running", false);

  // The tree blocks while the robot moves, so callbacks need their own thread.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor] { executor.spin(); });

  bool success = false;
  try {
    // With simulated time, the clock reads zero until Gazebo publishes it.
    if (!node->get_clock()->wait_until_started(rclcpp::Duration::from_seconds(10.0))) {
      throw std::runtime_error("No clock received, is the simulation running?");
    }
    const auto cell = std::make_shared<Cell>(node);
    BT::BehaviorTreeFactory factory;
    sorting_cell_task::register_nodes(factory, cell);
    factory.registerBehaviorTreeFromFile(
      ament_index_cpp::get_package_share_directory("sorting_cell_task") +
      "/trees/sort_objects.xml");
    auto tree = factory.createTree("SortObjects");

    // In continuous mode, the totals add up over all the rounds.
    double elapsed = 0.0;
    do {
      const int sorted_before = count_sorted(*cell);
      const size_t skipped_before = cell->skipped.size();
      const rclcpp::Time start = node->now();
      success = sort_objects(tree, *cell);
      const int sorted = count_sorted(*cell);
      if (!keep_running || sorted > sorted_before || cell->skipped.size() > skipped_before) {
        elapsed += (node->now() - start).seconds();
        RCLCPP_INFO(
          node->get_logger(),
          "Sorted: %d, skipped: %zu, failed grasps: %d, time: %.1f s (%.1f s per object)", sorted,
          cell->skipped.size(), cell->failed_grasps, elapsed, sorted > 0 ? elapsed / sorted : 0.0);
      }
      if (keep_running && success) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
    } while (success && keep_running && rclcpp::ok());

    if (!rclcpp::ok()) {
      success = true;  // Stopped by the user.
    } else if (!success) {
      RCLCPP_ERROR(node->get_logger(), "Stopped before the table was clear");
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    success = false;
  }

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return success ? 0 : 1;
}
