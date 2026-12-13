#include "sorting_cell_task/bt_nodes.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace sorting_cell_task
{
namespace
{

using BT::NodeStatus;
using std::chrono::milliseconds;

// Tip height over the top of the object when it grasps. The cup seals at this
// distance without pushing the object.
constexpr double kGraspGap = 0.001;

double distance(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

NodeStatus to_status(bool success) { return success ? NodeStatus::SUCCESS : NodeStatus::FAILURE; }

// Base of the actions. They block until they finish, which is fine because the
// tree does one thing at a time.
class CellAction : public BT::SyncActionNode
{
public:
  CellAction(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<Cell> cell)
  : SyncActionNode(name, config), cell_(std::move(cell))
  {
  }

protected:
  DetectedObject object() const
  {
    auto value = getInput<DetectedObject>("object");
    if (!value) {
      throw BT::RuntimeError(name() + ": missing port [object]: ", value.error());
    }
    return *value;
  }

  std::shared_ptr<Cell> cell_;
};

class ObjectAction : public CellAction
{
public:
  using CellAction::CellAction;
  static BT::PortsList providedPorts() { return {BT::InputPort<DetectedObject>("object")}; }
};

class MoveToReady : public CellAction
{
public:
  using CellAction::CellAction;
  static BT::PortsList providedPorts() { return {}; }
  NodeStatus tick() override { return to_status(cell_->arm.move_to_ready()); }
};

// Remember the objects on the table. Fails if there are none.
class LookAtTable : public CellAction
{
public:
  using CellAction::CellAction;
  static BT::PortsList providedPorts() { return {}; }

  NodeStatus tick() override
  {
    if (!cell_->update_pending()) {
      return NodeStatus::FAILURE;
    }
    cell_->table_is_clear = cell_->pending.empty();
    return to_status(!cell_->pending.empty());
  }
};

// Take the next object from memory, nearest to the robot first. Fails if there
// are none left.
class TakeNextObject : public CellAction
{
public:
  using CellAction::CellAction;
  static BT::PortsList providedPorts() { return {BT::OutputPort<DetectedObject>("object")}; }

  NodeStatus tick() override
  {
    auto & pending = cell_->pending;
    if (pending.empty()) {
      return NodeStatus::FAILURE;
    }
    const auto nearest =
      std::min_element(pending.begin(), pending.end(), [](const auto & a, const auto & b) {
        return std::hypot(a.pose.position.x, a.pose.position.y) <
               std::hypot(b.pose.position.x, b.pose.position.y);
      });
    RCLCPP_INFO(
      cell_->logger, "Next: %s %s at (%.3f, %.3f), %zu on the table", nearest->color.c_str(),
      nearest->shape.c_str(), nearest->pose.position.x, nearest->pose.position.y, pending.size());
    setOutput("object", *nearest);
    pending.erase(nearest);
    return NodeStatus::SUCCESS;
  }
};

// Look at the table again after a failed grasp, which may have moved objects.
// Fails if the object is not near its previous position.
class FindObjectAgain : public CellAction
{
public:
  using CellAction::CellAction;
  static BT::PortsList providedPorts()
  {
    return {BT::BidirectionalPort<DetectedObject>("object")};
  }

  NodeStatus tick() override
  {
    const DetectedObject previous = object();
    if (!cell_->update_pending()) {
      return NodeStatus::FAILURE;
    }
    auto & pending = cell_->pending;
    auto found = pending.end();
    double nearest = 0.10;
    for (auto candidate = pending.begin(); candidate != pending.end(); ++candidate) {
      const double moved = distance(candidate->pose.position, previous.pose.position);
      if (
        candidate->color == previous.color && candidate->shape == previous.shape &&
        moved < nearest) {
        found = candidate;
        nearest = moved;
      }
    }
    if (found == pending.end()) {
      return NodeStatus::FAILURE;
    }
    setOutput("object", *found);
    pending.erase(found);
    return NodeStatus::SUCCESS;
  }
};

class MoveAboveObject : public ObjectAction
{
public:
  using ObjectAction::ObjectAction;
  NodeStatus tick() override
  {
    const auto position = object().pose.position;
    return to_status(cell_->arm.move_to(position.x, position.y, cell_->travel_height));
  }
};

class LowerToObject : public ObjectAction
{
public:
  using ObjectAction::ObjectAction;
  NodeStatus tick() override
  {
    const auto target = object();
    const auto & position = target.pose.position;
    const double top = position.z + target.size.z / 2.0;
    return to_status(cell_->arm.move_straight_to(position.x, position.y, top + kGraspGap));
  }
};

class Raise : public CellAction
{
public:
  using CellAction::CellAction;
  static BT::PortsList providedPorts() { return {}; }
  NodeStatus tick() override { return to_status(cell_->arm.raise_to(cell_->travel_height)); }
};

class SuctionOn : public CellAction
{
public:
  using CellAction::CellAction;
  static BT::PortsList providedPorts() { return {}; }
  NodeStatus tick() override
  {
    cell_->set_suction(true);
    return NodeStatus::SUCCESS;
  }
};

class SuctionOff : public CellAction
{
public:
  using CellAction::CellAction;
  static BT::PortsList providedPorts() { return {}; }
  NodeStatus tick() override
  {
    cell_->set_suction(false);
    cell_->arm.detach_object();
    return NodeStatus::SUCCESS;
  }
};

class WaitForGrip : public CellAction
{
public:
  using CellAction::CellAction;
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<int>("timeout_ms", 500, "time for the cup to seal")};
  }
  NodeStatus tick() override
  {
    const int timeout = getInput<int>("timeout_ms").value();
    if (cell_->wait_until_holding(milliseconds(timeout))) {
      return NodeStatus::SUCCESS;
    }
    ++cell_->failed_grasps;
    RCLCPP_WARN(cell_->logger, "The suction cup did not seal");
    return NodeStatus::FAILURE;
  }
};

class IsHolding : public BT::ConditionNode
{
public:
  IsHolding(const std::string & name, const BT::NodeConfig & config, std::shared_ptr<Cell> cell)
  : ConditionNode(name, config), cell_(std::move(cell))
  {
  }
  static BT::PortsList providedPorts() { return {}; }
  NodeStatus tick() override
  {
    if (cell_->is_holding()) {
      return NodeStatus::SUCCESS;
    }
    RCLCPP_WARN(cell_->logger, "The object was dropped");
    return NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<Cell> cell_;
};

// Make MoveIt consider the object held by the gripper.
class AttachToScene : public ObjectAction
{
public:
  using ObjectAction::ObjectAction;
  NodeStatus tick() override
  {
    cell_->arm.attach_object(object().size);
    return NodeStatus::SUCCESS;
  }
};

class BinAction : public ObjectAction
{
public:
  using ObjectAction::ObjectAction;

protected:
  // Spread the objects over four spots, so they do not pile up in the middle.
  std::optional<geometry_msgs::msg::Point> drop_point(const std::string & color)
  {
    auto point = cell_->find_bin(color);
    if (point) {
      const int count = cell_->sorted[color];
      point->x += count % 2 == 0 ? -kSpread : kSpread;
      point->y += count / 2 % 2 == 0 ? -kSpread : kSpread;
      // One layer higher every four objects.
      const double layer = 0.04 * (count / 4);
      point->z = std::min(cell_->release_height + layer, cell_->travel_height);
    }
    return point;
  }

  static constexpr double kSpread = 0.04;
};

class MoveAboveBin : public BinAction
{
public:
  using BinAction::BinAction;
  NodeStatus tick() override
  {
    const auto point = drop_point(object().color);
    return to_status(point && cell_->arm.move_to(point->x, point->y, cell_->travel_height));
  }
};

class LowerIntoBin : public BinAction
{
public:
  using BinAction::BinAction;
  NodeStatus tick() override
  {
    const auto point = drop_point(object().color);
    return to_status(point && cell_->arm.move_straight_to(point->x, point->y, point->z));
  }
};

class CountSorted : public ObjectAction
{
public:
  using ObjectAction::ObjectAction;
  NodeStatus tick() override
  {
    ++cell_->sorted[object().color];
    return NodeStatus::SUCCESS;
  }
};

// Leave the object where it is and do not choose it again.
class SkipObject : public ObjectAction
{
public:
  using ObjectAction::ObjectAction;
  NodeStatus tick() override
  {
    const auto target = object();
    RCLCPP_ERROR(
      cell_->logger, "Giving up on the %s %s", target.color.c_str(), target.shape.c_str());
    cell_->skipped.push_back(target.pose.position);
    // Something went wrong, so do not trust the remembered positions.
    cell_->pending.clear();
    return NodeStatus::SUCCESS;
  }
};

}  // namespace

void register_nodes(BT::BehaviorTreeFactory & factory, const std::shared_ptr<Cell> & cell)
{
  factory.registerNodeType<MoveToReady>("MoveToReady", cell);
  factory.registerNodeType<LookAtTable>("LookAtTable", cell);
  factory.registerNodeType<TakeNextObject>("TakeNextObject", cell);
  factory.registerNodeType<FindObjectAgain>("FindObjectAgain", cell);
  factory.registerNodeType<MoveAboveObject>("MoveAboveObject", cell);
  factory.registerNodeType<LowerToObject>("LowerToObject", cell);
  factory.registerNodeType<Raise>("Raise", cell);
  factory.registerNodeType<SuctionOn>("SuctionOn", cell);
  factory.registerNodeType<SuctionOff>("SuctionOff", cell);
  factory.registerNodeType<WaitForGrip>("WaitForGrip", cell);
  factory.registerNodeType<IsHolding>("IsHolding", cell);
  factory.registerNodeType<AttachToScene>("AttachToScene", cell);
  factory.registerNodeType<MoveAboveBin>("MoveAboveBin", cell);
  factory.registerNodeType<LowerIntoBin>("LowerIntoBin", cell);
  factory.registerNodeType<CountSorted>("CountSorted", cell);
  factory.registerNodeType<SkipObject>("SkipObject", cell);
}

}  // namespace sorting_cell_task
