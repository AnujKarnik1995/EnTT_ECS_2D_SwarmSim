#ifndef COMPONENTS_HPP
#define COMPONENTS_HPP

#include <string>

namespace warehouse_sim{

    struct Position {
        double x;
        double y;
    };

    struct Velocity {
        double x;
        double y;
    };

    struct Battery {
        double level; // percentage from 0.0 to 100.0
    };

    enum class Activity {
        IDLE,
        PICKUP,
        DROPOFF,
        CHARGING
    };

    struct RobotState {
        Activity current_activity;
    };

    struct RobotID {
        int id;
    };

    struct Goal {
        double x;
        double y;
    };

    struct TaskCache{
        Goal original_goal;
        Activity original_activity;
    };

    struct ChargerTag{};

    struct PickupStationTag{};

    struct DropOffStationTag{};
}

#endif // COMPONENTS_HPP