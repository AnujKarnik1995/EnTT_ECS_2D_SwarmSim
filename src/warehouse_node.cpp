#include "rclcpp/rclcpp.hpp"
#include "ecs_warehouse_sim/components.hpp"
#include "ecs_warehouse_sim/systems.hpp"
#include "entt/entt.hpp"
#include <random>

class WarehouseSimNode : public rclcpp::Node {
public:
    WarehouseSimNode() : Node("warehouse_sim_node") {
        // 1. Initialize robots
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
        dynamic_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("warehouse_markers", qos);
        static_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("warehouse_markers", qos);
        spawn_robots(10);
        spawnPhysicalArtifacts();
        PublishStaticArtifacts(registry_, static_marker_pub_, this->now());

        // 2. Create a timer to run the simulation loop (e.g., 20Hz)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50), 
            std::bind(&WarehouseSimNode::simulation_step, this)
        );
        
    }

private:
    void spawn_robots(int count) 
    {
        for (int i = 0; i < count; ++i) {
            auto entity = registry_.create();
            // Assign components here...
            auto starting_x = rangeRandomDouble(-5.0, 5.0);
            auto starting_y = rangeRandomDouble(-5.0, 5.0);
            registry_.emplace<warehouse_sim::Position>(entity, starting_x, starting_y);
            registry_.emplace<warehouse_sim::Velocity>(entity, 0.05, 0.05);
            registry_.emplace<warehouse_sim::Battery>(entity, 100.0);
            registry_.emplace<warehouse_sim::RobotState>(entity, warehouse_sim::Activity::IDLE);
            registry_.emplace<warehouse_sim::RobotID>(entity, i);
            registry_.emplace<warehouse_sim::Goal>(entity, starting_x, starting_y);
        }
    }

    void spawnPhysicalArtifacts()
    {
        spawn_chargers(5);
        spawn_pickupStations(5, 0, -5);
        spawn_pickupStations(5, 20, 5);
        spawn_dropoffStations(5, 15, -5);
        spawn_dropoffStations(5, 35, 5);
    }

    void spawn_chargers(int count)
    {
        for (int i = 0; i < count; i++)
        {
            auto entity = registry_.create();
            auto fixed_x = 2.0;
            auto iterative_y = fixed_x * i;
            registry_.emplace<warehouse_sim::ChargerTag>(entity);
            registry_.emplace<warehouse_sim::Position>(entity, fixed_x, iterative_y);
        }
    }

    void spawn_pickupStations(int count, double starting_y, double fixed_x)
    {
        const double spacing = 2.0; // Distance between each station

        for (int i = 0; i < count; i++)
        {
            auto entity = registry_.create();
            
            // 1. Add the Tag
            registry_.emplace<warehouse_sim::PickupStationTag>(entity);

            // 2. Calculate the specific Y for this instance
            double current_y = starting_y + (i * spacing);

            // 3. Add the Position
            registry_.emplace<warehouse_sim::Position>(entity, fixed_x, current_y);
        } 
    }

    void spawn_dropoffStations(int count, double starting_y, double fixed_x)
    {
        const double spacing = 2.0; // Distance between each station

        for (int i = 0; i < count; i++)
        {
            auto entity = registry_.create();
            
            // 1. Add the Tag
            registry_.emplace<warehouse_sim::DropOffStationTag>(entity);

            // 2. Calculate the specific Y for this instance
            double current_y = starting_y + (i * spacing);

            // 3. Add the Position
            registry_.emplace<warehouse_sim::Position>(entity, fixed_x, current_y);
        } 
    }

    void simulation_step() {
        double dt = 0.05; // 50ms in seconds
        // Call your system!
        UpdateRobotState(registry_);
        UpdateMovement(registry_, dt);
        UpdateBattery(registry_, dt);
        PublishMarkers(registry_, dynamic_marker_pub_, this->now());
        
        RCLCPP_INFO(this->get_logger(), "Simulated one step.");
    }

    double rangeRandomDouble(double min, double max) 
    {
        // 1. Static generator so it stays alive between calls
        static std::random_device rd; 
        static std::mt19937 gen(rd()); 
        
        // 2. Define the distribution range
        std::uniform_real_distribution<double> dis(min, max);
        
        return dis(gen);
    }

    entt::registry registry_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr dynamic_marker_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr static_marker_pub_;
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WarehouseSimNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}