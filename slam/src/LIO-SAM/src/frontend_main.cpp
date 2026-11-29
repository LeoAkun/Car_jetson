#include "frontend_factories.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    {
        rclcpp::NodeOptions options;
        options.use_intra_process_comms(true);

        rclcpp::executors::MultiThreadedExecutor executor;
        auto image_projection =
            lio_sam::frontend::create_image_projection(options);
        auto feature_extraction =
            lio_sam::frontend::create_feature_extraction(options);
        auto map_optimization =
            lio_sam::frontend::create_map_optimization(options);

        executor.add_node(image_projection.get_node_base_interface());
        executor.add_node(feature_extraction.get_node_base_interface());
        executor.add_node(map_optimization.get_node_base_interface());
        executor.spin();

        executor.remove_node(map_optimization.get_node_base_interface());
        executor.remove_node(feature_extraction.get_node_base_interface());
        executor.remove_node(image_projection.get_node_base_interface());
    }

    rclcpp::shutdown();
    return 0;
}
