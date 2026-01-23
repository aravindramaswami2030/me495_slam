#ifndef TURTLELIB_DIFF_DRIVE_HPP_INCLUDE_GUARD
#define TURTLELIB_DIFF_DRIVE_HPP_INCLUDE_GUARD

#include "turtlelib/se2d.hpp"

namespace turtlelib {
    /// \brief represent robot wheel position (angle of wheel relative to 0)
    struct WheelPosition {
        /// \brief left wheel angular position 
        double phi_r = 0.0;
        /// \brief right wheel angular position 
        double phi_l = 0.0;
    };
    /// \brief represent robot configuration q = [theta, x, y]
    struct RobotConfiguration {
        /// \brief x position of body frame of the robot relative to the fixed frame
        double x = 0.0;
        /// \brief y position of the body frame of the robot relative to the fixed frame
        double y = 0.0;
        /// \brief orientation of the body frame relative to the fixed frame
        double theta = 0.0;
    };
    /// \brief represent robot wheel velocity 
    struct WheelVelocity {
        /// \brief angular velocity of the right wheel
        double phi_r_dot = 0.0;
        /// \brief angular velocity of the left wheel
        double phi_l_dot = 0.0;
    };

    /// \brief represent generic differential drive robot
    class DiffDrive {

        private:
            WheelPosition wheel_pos; // wheel position of the robot
            RobotConfiguration robot_config; // robot configuration
            double wheel_track; // distance between center of the two wheels
            double radius; // radius of the wheel

        public:
            /// \brief create a DiffDrive robot with default robot configuration ([0,0,0]) and wheel position ([0,0])
            /// \param wheel_track distance between center of the two wheels
            /// \param radius radius of the wheel
            DiffDrive(double wheel_track, double radius);

            /// \brief create a DiffDrive robot at a given robot configuration and wheel position
            /// \param wheel_track distance between center of the two wheels
            /// \param radius radius of the wheel
            /// \param wheel_pos initial wheel position (angle of the wheel relative to zero)
            DiffDrive(double wheel_track, double radius, WheelPosition wheel_pos, RobotConfiguration robot_config);

            /// \brief compute forward kinematics of the robot; given new wheel positions, updates
            /// the robot configuration to match the robot moving to the given wheel position
            /// \param new_pos new robot wheel position
            /// \return computed twist that takes to you new wheel position
            Twist2D forward_kinematics(const WheelPosition & new_pos);

            /// \brief computes inverse kinematics; given twist, compute wheel velocity 
            /// needed to achieve the twist
            /// \param tw input twist
            /// \return wheel velocity needed to achieve the desired twist
            /// \throw std::logic_error if no wheel velocity can achieve the desired twist
            WheelVelocity inverse_kinematics(const Twist2D & tw);

            /// \brief return the current wheel position of the robot
            WheelPosition wheel_position() const;

            /// \brief return the current robot configuration
            RobotConfiguration robot_configuration() const;

            /// \brief reset the robot configuration to a new state
            /// \param reset_pos new robot configuration 
            void reset_robot_configuration(const RobotConfiguration & set_config);

    };
}
#endif