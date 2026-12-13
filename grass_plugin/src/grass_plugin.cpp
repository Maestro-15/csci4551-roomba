#include <iostream>
#include <memory>
#include <thread>
#include <functional>
#include <gz/sim/System.hh>
#include <gz/plugin/Register.hh>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <grass_msgs/msg/grass_cell_update_array.hpp>

// Plugin class
class GrassPlugin :
    public gz::sim::System,
    public gz::sim::ISystemConfigure
{
public:
    // Initialize plugin and communication with ROS2
    void Configure(
        const gz::sim::Entity &_entity,
        const std::shared_ptr<const sdf::Element> &_sdf,
        gz::sim::EntityComponentManager &_ecm,
        gz::sim::EventManager &_eventMgr
    ) override{
        (void)_entity;
        (void)_sdf;
        (void)_ecm;
        (void)_eventMgr;
        std::cout << "[GrassPlugin] Plugin loaded!"
                  << std::endl;

        // Create an independent ROS 2 context
        ros_context_ = std::make_shared<rclcpp::Context>();
        ros_context_->init(0, nullptr);
        // Create ROS 2 node using the independent context
        rclcpp::NodeOptions node_options;
        node_options.context(ros_context_);
        ros_node_ = std::make_shared<rclcpp::Node>(
            "grass_plugin",
            node_options
        );

        // Subscribe to grass cell updates
        cell_subscription_ =
            ros_node_->create_subscription<
                grass_msgs::msg::GrassCellUpdateArray >(
                "/grass/cell_updates",
                rclcpp::QoS(10),
                std::bind(
                    &GrassPlugin::cell_update_callback,
                    this,
                    std::placeholders::_1
                )
            );

        // Create and start ROS 2 executor
        rclcpp::ExecutorOptions executor_options;
        executor_options.context = ros_context_;
        executor_ =
            std::make_shared<
                rclcpp::executors::SingleThreadedExecutor
            >(executor_options);
        executor_->add_node(ros_node_);
        executor_thread_ = std::thread(
            [this](){
                executor_->spin();
            }
        );

        RCLCPP_INFO(
            ros_node_->get_logger(),
            "Subscribed to /grass/cell_updates"
        );
    }

    // Clean up ROS 2 resources when plugin is unloaded
    ~GrassPlugin() override {
        if (executor_) {
            executor_->cancel();
        }
        if (executor_thread_.joinable()){
            executor_thread_.join();
        }
        if (executor_ && ros_node_) {
            executor_->remove_node(ros_node_);
        }
        cell_subscription_.reset();
        ros_node_.reset();
        executor_.reset();
        if (ros_context_ && ros_context_->is_valid()) {
            ros_context_->shutdown("GrassPlugin unloaded");
        }
        std::cout << "[GrassPlugin] Plugin unloaded!"
                  << std::endl;
    }

private:
    // Receives updated grass cell information
    void cell_update_callback(const grass_msgs::msg::GrassCellUpdateArray::SharedPtr msg) {
        const auto &cells = msg->cells;

        RCLCPP_INFO(
            ros_node_->get_logger(),
            "Received update containing %zu cells",
            cells.size()
        );

        // Print the first cell as a verification example
        if (!cells.empty()) {
            const auto &cell = cells.front();
            RCLCPP_INFO(
                ros_node_->get_logger(),
                "First cell: row=%u column=%u state=%u height=%.3f",
                cell.row,
                cell.column,
                static_cast<unsigned int>(cell.state),
                static_cast<double>(cell.height)
            );
        }
    }

    // ROS 2 resources
    rclcpp::Context::SharedPtr ros_context_;
    rclcpp::Node::SharedPtr ros_node_;
    rclcpp::Subscription<
        grass_msgs::msg::GrassCellUpdateArray
    >::SharedPtr cell_subscription_;
    std::shared_ptr<
        rclcpp::executors::SingleThreadedExecutor
    > executor_;
    std::thread executor_thread_;
};

// Register plugin with Gazebo
GZ_ADD_PLUGIN(
    GrassPlugin,
    gz::sim::System,
    GrassPlugin::ISystemConfigure
)