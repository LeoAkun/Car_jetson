#ifndef LIO_SAM__FRONTEND_FACTORIES_HPP_
#define LIO_SAM__FRONTEND_FACTORIES_HPP_

#include <rclcpp/node_options.hpp>
#include <rclcpp_components/node_instance_wrapper.hpp>

namespace lio_sam
{
namespace frontend
{

rclcpp_components::NodeInstanceWrapper create_image_projection(
    const rclcpp::NodeOptions & options);

rclcpp_components::NodeInstanceWrapper create_feature_extraction(
    const rclcpp::NodeOptions & options);

rclcpp_components::NodeInstanceWrapper create_map_optimization(
    const rclcpp::NodeOptions & options);

}  // namespace frontend
}  // namespace lio_sam

#endif  // LIO_SAM__FRONTEND_FACTORIES_HPP_
