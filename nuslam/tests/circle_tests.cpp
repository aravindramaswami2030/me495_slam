#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "turtlelib/circle_detection.hpp"
#include "turtlelib/geometry2d.hpp"
#include "turtlelib/diff_drive.hpp"
#include <cmath>
#include <stdexcept>
#include <iostream>
#include <format>
#include <numbers>
#include <vector>

TEST_CASE("Circle fit test 1 - known dataset") {

    std::vector<std::vector<turtlelib::Point2D>> pts = {
    {{1.0, 7.0},
      {2.0, 6.0},
      {5.0, 8.0},
      {7.0, 7.0},
      {9.0, 5.0},
      {3.0, 7.0}}
    };
    auto circle = fit_circle(pts, 4.8275);
    REQUIRE_THAT(circle.at(0).at(0), Catch::Matchers::WithinRel(4.615482, 1e-3));
    REQUIRE_THAT(circle.at(0).at(1), Catch::Matchers::WithinRel(2.807354, 1e-3));
    REQUIRE_THAT(circle.at(0).at(2), Catch::Matchers::WithinRel(4.8275, 1e-3));
}

TEST_CASE("Circle fit test 2 - second dataset") {

    std::vector<std::vector<turtlelib::Point2D>> pts = {
    {{-1.0, 0.0},
      {-0.3, -0.06},
      {0.3, 0.1},
      {1.0, 0.0}}
    };

    auto circle = fit_circle(pts, 22.17979);
    REQUIRE_THAT(circle.at(0).at(0), Catch::Matchers::WithinRel(0.4908357, 1e-3));
    REQUIRE_THAT(circle.at(0).at(1), Catch::Matchers::WithinRel(-22.15212, 1e-3));
    REQUIRE_THAT(circle.at(0).at(2), Catch::Matchers::WithinRel(22.17979, 1e-3));
}
