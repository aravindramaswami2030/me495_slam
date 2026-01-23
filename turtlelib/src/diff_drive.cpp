#include "turtlelib/diff_drive.hpp"
#include "turtlelib/geometry2d.hpp"
#include "turtlelib/se2d.hpp"
#include<cmath>
#include<stdexcept>

namespace turtlelib {
    DiffDrive::DiffDrive(double wheel_track_l, double radius_l) {
        wheel_track = wheel_track_l;
        radius = radius_l;
    }
    DiffDrive::DiffDrive(double wheel_track_l, double radius_l, WheelPosition wheel_pos_l, RobotConfiguration robot_config_l) {
        wheel_track = wheel_track_l;
        radius = radius_l;
        wheel_pos = wheel_pos_l;
        robot_config = robot_config_l;
    }

    void DiffDrive::reset_robot_configuration(const RobotConfiguration & reset_pos) {
        robot_config = reset_pos;
    }
    
    Twist2D DiffDrive::forward_kinematics(const WheelPosition & new_pos) {
        // compute twist needed to move to new position
        auto n_omega = (radius/2) * (-1/(wheel_track/2) * (new_pos.phi_l - wheel_pos.phi_l) + 1/(wheel_track/2) * (new_pos.phi_r - wheel_pos.phi_r));
        auto nv_x = (radius/2) * ((new_pos.phi_l - wheel_pos.phi_l) + (new_pos.phi_r - wheel_pos.phi_r));
        // compute new world position after integrating the twist
        auto world_pos = Transform2D(Vector2D(robot_config.x, robot_config.y),robot_config.theta)*integrate_twist(Twist2D(n_omega, nv_x, 0.0));
        // update the robot configuration and wheel position
        wheel_pos.phi_l = new_pos.phi_l;
        wheel_pos.phi_r = new_pos.phi_r;
        robot_config.x = world_pos.translation().x;
        robot_config.y = world_pos.translation().y;
        robot_config.theta = world_pos.rotation();

        return Twist2D(n_omega, nv_x, 0);
    }

    WheelVelocity DiffDrive::inverse_kinematics(const Twist2D & tw) {
        if (tw.y != 0) {
            throw std::logic_error("Cannot supply a twist with a non zero y velocity for diff drive robot");
        }
        else {
            auto nphi_l = (-wheel_track/2 * tw.omega + tw.x)/radius;
            auto nphi_r = (wheel_track/2 * tw.omega + tw.x)/radius;
            return WheelVelocity(nphi_l, nphi_r);
        }
    }

    WheelPosition DiffDrive::wheel_position() const {
        return wheel_pos;
    }

    RobotConfiguration DiffDrive::robot_configuration() const {
        return robot_config;
    }
}