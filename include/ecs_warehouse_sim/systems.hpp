#ifndef SYSTEMS_HPP
#define SYSTEMS_HPP

#include "ecs_warehouse_sim/components.hpp"
#include <entt/entt.hpp>
#include <vector>
#include <string>
#include <visualization_msgs/msg/marker_array.hpp>
#include <iostream>

void UpdateMovement(entt::registry& registry, double dt)
{
    auto view = registry.view<warehouse_sim::Position, warehouse_sim::Velocity, warehouse_sim::RobotID, warehouse_sim::Goal>();

    view.each([dt](auto& pos, auto& vel, auto& robot_id, auto& goal){
        // Simple movement towards goal
        double direction_x = goal.x - pos.x;
        double direction_y = goal.y - pos.y;
        // normalize the vector to get the distance
        double distanceToGoal = std::sqrt(direction_x * direction_x + direction_y * direction_y);
        if (distanceToGoal > 0.1) {
            direction_x /= distanceToGoal;
            direction_y /= distanceToGoal;

            pos.x += direction_x * vel.x * dt;
            pos.y += direction_y * vel.y * dt;
        }
        else
        {
            vel.x = 0.0;
            vel.y = 0.0;
        }
        std::cout << "Robot " << robot_id.id << " is at position (" << pos.x << ", " << pos.y << ")\n";
    });
}

void UpdateBattery(entt::registry& registry, double dt)
{
    auto view = registry.view<warehouse_sim::Battery, warehouse_sim::RobotID, warehouse_sim::Velocity, warehouse_sim::Position>();

    view.each([dt](auto& battery, auto& robot_id, auto& vel, auto& pos){
        double velocity = std::sqrt(vel.x * vel.x + vel.y * vel.y);
        if (velocity > 0)
        {
            battery.level -= 0.5 * dt;
        }
        else
        {
            battery.level -= 0.1 * dt;
        }
        if(battery.level < 20.0)
        {
            std::cout << "Robot ID " << robot_id.id << " has low battery: " << battery.level << "%\n";
        }
    });}

void PublishMarkers(entt::registry& registry, rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub, rclcpp::Time current_time)
{
    visualization_msgs::msg::MarkerArray marker_array;
    registry.view<warehouse_sim::Position, warehouse_sim::RobotID>().each([&](auto& pos, auto& robot_id){
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = current_time;
        marker.ns = "robots";
        marker.id = robot_id.id;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = pos.x;
        marker.pose.position.y = pos.y;
        marker.pose.position.z = 0.5;
        marker.scale.x = 0.5;
        marker.scale.y = 0.5;
        marker.scale.z = 0.5;
        marker.color.a = 1.0;
        marker.color.r = 0.0;
        marker.color.g = 1.0;
        marker.color.b = 0.0;

        marker_array.markers.push_back(marker);
    });
    marker_pub->publish(marker_array);
}

void PublishStaticArtifacts(entt::registry& registry, rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub, rclcpp::Time current_time)
{
    visualization_msgs::msg::MarkerArray marker_array;

    registry.view<warehouse_sim::Position, warehouse_sim::ChargerTag>().each([&](auto entity, auto& pos){
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = current_time;
        marker.ns = "chargers";
        marker.id = static_cast<int32_t>(entity);
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = pos.x;
        marker.pose.position.y = pos.y;
        marker.pose.position.z = 0.5;
        marker.scale.x = 0.5;
        marker.scale.y = 0.5;
        marker.scale.z = 0.5;
        marker.color.a = 1.0;
        marker.color.r = 0.0;
        marker.color.g = 0.0;
        marker.color.b = 1.0;
        marker.lifetime = rclcpp::Duration::from_seconds(0);
        marker_array.markers.push_back(marker);
    });

    registry.view<warehouse_sim::Position, warehouse_sim::PickupStationTag>().each([&](auto entity, auto& pos){
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = current_time;
        marker.ns = "pickupStations";
        marker.id = static_cast<int32_t>(entity);
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = pos.x;
        marker.pose.position.y = pos.y;
        marker.pose.position.z = 0.5;
        marker.scale.x = 0.5;
        marker.scale.y = 0.5;
        marker.scale.z = 0.5;
        marker.color.a = 1.0;
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.lifetime = rclcpp::Duration::from_seconds(0);
        marker_array.markers.push_back(marker);
    });

    registry.view<warehouse_sim::Position, warehouse_sim::DropOffStationTag>().each([&](auto entity, auto& pos){
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = current_time;
        marker.ns = "dropOffStations";
        marker.id = static_cast<int32_t>(entity);
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = pos.x;
        marker.pose.position.y = pos.y;
        marker.pose.position.z = 0.5;
        marker.scale.x = 0.5;
        marker.scale.y = 0.5;
        marker.scale.z = 0.5;
        marker.color.a = 1.0;
        marker.color.r = 1.0;
        marker.color.g = 1.0;
        marker.color.b = 1.0;
        marker.lifetime = rclcpp::Duration::from_seconds(0);
        marker_array.markers.push_back(marker);
    });
    marker_pub->publish(marker_array);
}

void UpdateRobotState(entt::registry& registry)
{
    // Capture dt by value [dt] so it is available inside the lambda body
    auto move_view = registry.view<warehouse_sim::Position, warehouse_sim::RobotState, warehouse_sim::Goal>();
    
    // REMOVED dt from the parameter list (...)
    move_view.each([&](auto& pos, auto& robotState, auto& goal) {
        if (robotState.current_activity == warehouse_sim::Activity::CHARGING) return;

        double dx = goal.x - pos.x;
        double dy = goal.y - pos.y;
        double distanceSq = (dx * dx) + (dy * dy);

        if (distanceSq < (0.1 * 0.1)) 
        {
            if (robotState.current_activity == warehouse_sim::Activity::PICKUP) 
            {
                robotState.current_activity = warehouse_sim::Activity::DROPOFF;
            }
            else if (robotState.current_activity == warehouse_sim::Activity::DROPOFF) 
            {
                robotState.current_activity = warehouse_sim::Activity::PICKUP;
            }
        }
    });

    auto battery_view = registry.view<warehouse_sim::Battery, warehouse_sim::RobotState, warehouse_sim::Goal>();

    // REMOVED dt from the parameter list (...)
    battery_view.each([&](auto entity, auto& battery, auto& robotState, auto& goal) 
    {
        if (battery.level < 20.0 && robotState.current_activity != warehouse_sim::Activity::CHARGING)
        {
            if (!registry.all_of<warehouse_sim::TaskCache>(entity)) 
            {
                registry.emplace<warehouse_sim::TaskCache>(entity, goal, robotState.current_activity);
                robotState.current_activity = warehouse_sim::Activity::CHARGING;
                
                auto charger_view = registry.view<warehouse_sim::ChargerTag, warehouse_sim::Position>();
                if (charger_view.begin() != charger_view.end()) 
                {
                    auto charger_entity = charger_view.front();
                    auto& charger_pos = charger_view.get<warehouse_sim::Position>(charger_entity);
                    goal.x = charger_pos.x;
                    goal.y = charger_pos.y;
                }
            }
        }

        if (battery.level >= 98.0 && robotState.current_activity == warehouse_sim::Activity::CHARGING)
        {
            if (auto* cache = registry.try_get<warehouse_sim::TaskCache>(entity)) 
            {
                robotState.current_activity = cache->original_activity;
                goal = cache->original_goal;
                registry.remove<warehouse_sim::TaskCache>(entity);
            }
        }
    });
}

#endif // SYSTEMS_HPP
