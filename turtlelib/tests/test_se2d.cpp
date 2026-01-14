#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "turtlelib/geometry2d.hpp"
#include "turtlelib/se2d.hpp"
#include <cmath>
#include <stdexcept>
#include <iostream>
#include <format>




TEST_CASE("Twist2D Formatter" "[Twist2D Format]"){
    auto t = turtlelib::Twist2D (-2.913, -10.5, 13.6);
    auto a = std::format("{:.3f}", t);
    auto b = std::format("{:R.2f}", t);
    auto c = std::format("{:R.3f}", t);
    auto d = std::format("{:R.4f}", t);
    auto e = std::format("{:D.2f}", t);
    auto f = std::format("{:D.3f}", t);
    auto g = std::format("{:D.4f}", t);
    REQUIRE(a == "<-2.913, -10.500, 13.600>");
    REQUIRE(b == "<-2.91 [rad/s], -10.50, 13.60>");
    REQUIRE(c == "<-2.913 [rad/s], -10.500, 13.600>");
    REQUIRE(d == "<-2.9130 [rad/s], -10.5000, 13.6000>");
    REQUIRE(e == "<-166.90 [deg/s], -10.50, 13.60>");
    REQUIRE(f == "<-166.903 [deg/s], -10.500, 13.600>");
    REQUIRE(g == "<-166.9026 [deg/s], -10.5000, 13.6000>");
}

TEST_CASE("Transform2D Formatter" "[Transform2D Format]"){
    auto v = turtlelib::Vector2D (-10.5, 13.6);
    auto t = turtlelib::Transform2D (v, 9.65375);
    auto a = std::format("{:.3f}", t);
    auto b = std::format("{:R.2f}", t);
    auto c = std::format("{:R.3f}", t);
    auto d = std::format("{:R.4f}", t);
    auto e = std::format("{:D.2f}", t);
    auto f = std::format("{:D.3f}", t);
    auto g = std::format("{:D.4f}", t);
    REQUIRE(a == "{-2.913, -10.500 13.600}");
    REQUIRE(b == "{-2.91 [rad], -10.50 13.60}");
    REQUIRE(c == "{-2.913 [rad], -10.500 13.600}");
    REQUIRE(d == "{-2.9126 [rad], -10.5000 13.6000}");
    REQUIRE(e == "{-166.88 [deg], -10.50 13.60}");
    REQUIRE(f == "{-166.881 [deg], -10.500 13.600}");
    REQUIRE(g == "{-166.8809 [deg], -10.5000 13.6000}");
}



