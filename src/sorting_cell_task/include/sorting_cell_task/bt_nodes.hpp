#pragma once

#include <behaviortree_cpp/bt_factory.h>

#include <memory>

#include "sorting_cell_task/cell.hpp"

namespace sorting_cell_task
{

// Make the actions and conditions of trees/sort_objects.xml available.
void register_nodes(BT::BehaviorTreeFactory & factory, const std::shared_ptr<Cell> & cell);

}  // namespace sorting_cell_task
