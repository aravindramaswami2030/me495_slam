#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "turtlelib/geometry2d.hpp"
#include "turtlelib/diff_drive.hpp"
#include <cmath>
#include <stdexcept>
#include <iostream>
#include <format>
#include <numbers>
   
// extra test to ensure consistency between IK and wheel velocity
TEST_CASE("IK: wheel ordering check") {
    turtlelib::WheelVelocity v{1.0, 2.0};
    REQUIRE(v.phi_l_dot == 1.0);
    REQUIRE(v.phi_r_dot == 2.0);
}

TEST_CASE("IK: straight forward motion", "[ik - forward]") {
    auto dd = turtlelib::DiffDrive(1.0, 0.5);

    auto tw = turtlelib::Twist2D{0.0, 1.0, 0.0};
    auto vel = dd.inverse_kinematics(tw);

    REQUIRE_THAT(vel.phi_l_dot, Catch::Matchers::WithinRel(2.0, 0.001));
    REQUIRE_THAT(vel.phi_r_dot, Catch::Matchers::WithinRel(2.0, 0.001));
}

TEST_CASE("FK: straight forward motion", "[fk - forward]") {
    auto dd = turtlelib::DiffDrive(1.0, 0.5);

    auto wp = turtlelib::WheelPosition{1.0, 1.0};

    auto tw = dd.forward_kinematics(wp);
    auto q = dd.robot_configuration();

    REQUIRE_THAT(tw.omega, Catch::Matchers::WithinAbs(0.0, 0.001));
    REQUIRE_THAT(tw.x, Catch::Matchers::WithinRel(0.5, 0.001));
    REQUIRE_THAT(tw.y, Catch::Matchers::WithinAbs(0.0, 0.001));

    REQUIRE_THAT(q.x, Catch::Matchers::WithinRel(0.5, 0.001));
    REQUIRE_THAT(q.y, Catch::Matchers::WithinAbs(0.0, 0.001));
    REQUIRE_THAT(q.theta, Catch::Matchers::WithinAbs(0.0, 0.001));
}

TEST_CASE("IK: pure rotation", "[ik - rotation]") {
    auto dd = turtlelib::DiffDrive(1.0, 0.5);

    auto tw = turtlelib::Twist2D{1.0, 0.0, 0.0};
    auto vel = dd.inverse_kinematics(tw);

    REQUIRE_THAT(vel.phi_l_dot, Catch::Matchers::WithinRel(-1.0, 0.001));
    REQUIRE_THAT(vel.phi_r_dot, Catch::Matchers::WithinRel(1.0, 0.001));
}

TEST_CASE("FK: pure rotation", "[fk - rotation]") {
    auto dd = turtlelib::DiffDrive(1.0, 0.5);

    auto wp = turtlelib::WheelPosition{-1.0, 1.0};

    auto tw = dd.forward_kinematics(wp);
    auto q = dd.robot_configuration();

    REQUIRE_THAT(tw.omega, Catch::Matchers::WithinRel(1.0, 0.001));
    REQUIRE_THAT(tw.x, Catch::Matchers::WithinAbs(0.0, 0.001));
    REQUIRE_THAT(tw.y, Catch::Matchers::WithinAbs(0.0, 0.001));

    REQUIRE_THAT(q.x, Catch::Matchers::WithinAbs(0.0, 0.001));
    REQUIRE_THAT(q.y, Catch::Matchers::WithinAbs(0.0, 0.001));
}

TEST_CASE("IK: circular arc motion", "[ik - arc]") {
    auto dd = turtlelib::DiffDrive(1.0, 0.5);

    auto tw = turtlelib::Twist2D{1.0, 1.0, 0.0};
    auto vel = dd.inverse_kinematics(tw);

    REQUIRE_THAT(vel.phi_l_dot, Catch::Matchers::WithinRel(1.0, 0.001));
    REQUIRE_THAT(vel.phi_r_dot, Catch::Matchers::WithinRel(3.0, 0.001));
}

TEST_CASE("FK: circular arc motion", "[fk - arc]") {
    auto dd = turtlelib::DiffDrive(1.0, 0.5);

    auto wp = turtlelib::WheelPosition{1.0, 2.0};

    auto tw = dd.forward_kinematics(wp);
    auto q = dd.robot_configuration();

    REQUIRE_THAT(tw.omega, Catch::Matchers::WithinRel(0.5, 0.001));
    REQUIRE_THAT(tw.x, Catch::Matchers::WithinRel(0.75, 0.001));
    REQUIRE_THAT(q.x, Catch::Matchers::WithinRel(0.719, 0.001));
    REQUIRE_THAT(q.y, Catch::Matchers::WithinRel(0.183626, 0.001));
    REQUIRE_THAT(q.theta, Catch::Matchers::WithinRel(0.5, 0.001));
}

TEST_CASE("IK: impossible lateral motion", "[ik - invalid]") {
    auto dd = turtlelib::DiffDrive(1.0, 0.5);

    auto tw = turtlelib::Twist2D{0.0, 0.0, 1.0};

    REQUIRE_THROWS_AS(dd.inverse_kinematics(tw), std::logic_error);
}





