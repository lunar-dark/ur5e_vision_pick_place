#include "pick_and_place/PickPlaceTask.h"
#include <rclcpp/rclcpp.hpp>
#include <thread>

int main(int argc, char** argv)
{
	rclcpp::init(argc, argv);

	rclcpp::NodeOptions options;
	options.automatically_declare_parameters_from_overrides(true); // Not having this caused my planner to give zero time to all trajectory points - so cartesian planners work but OMPL plannners do not.

	auto pick_place_node = std::make_shared<PickPlaceTask>(options);
	rclcpp::executors::MultiThreadedExecutor executor;

	// Background thread for spinning callbacks
	auto spin_thread = std::make_unique<std::thread>([&executor, &pick_place_node]() {
		executor.add_node(pick_place_node->getNodeBaseInterface());
		executor.spin();
		executor.remove_node(pick_place_node->getNodeBaseInterface());
	});

	// Wait for system to stabilize
	std::this_thread::sleep_for(std::chrono::seconds(5));
	pick_place_node->setupPlanningScene();
	pick_place_node->doTask();

	spin_thread->join();
	rclcpp::shutdown();
	return 0;
}
