#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "turtlelib/geometry2d.hpp"
#include <cmath>
#include <stdexcept>
#include <iostream>
#include <format>
#include <numbers>

TEST_CASE("add operator", "[add]") {
    // test case 1 for addition
    auto v1 = turtlelib::Vector2D (1.0, 2.0);
    auto p1 = turtlelib::Point2D (2.5, -0.5);
    auto result1 = turtlelib::operator+(p1, v1);
    REQUIRE_THAT ((result1.x), Catch::Matchers::WithinRel(3.5, 0.001));
    REQUIRE_THAT ((result1.y), Catch::Matchers::WithinRel(1.5, 0.001));
    // test case 2 for addition
    auto v2 = turtlelib::Vector2D (1.0, 2.0);
    auto p2 = turtlelib::Point2D (0.0, 0.0);
    auto result2 = turtlelib::operator+(p2, v2);
    REQUIRE_THAT ((result2.x), Catch::Matchers::WithinRel(1.0, 0.001));
    REQUIRE_THAT ((result2.y), Catch::Matchers::WithinRel(2.0, 0.001));
    // test case 3 for addition
    auto v3 = turtlelib::Vector2D (-1.0, -2.0);
    auto p3 = turtlelib::Point2D (-2.5, -3.5);
    auto result3 = turtlelib::operator+(p3, v3);
    REQUIRE_THAT ((result3.x), Catch::Matchers::WithinRel(-3.5, 0.001));
    REQUIRE_THAT ((result3.y), Catch::Matchers::WithinRel(-5.5, 0.001));
}

TEST_CASE("subtraction operator", "[subtract]") {
    // test case 1 for subtraction
    auto p0 = turtlelib::Point2D (1.0, 2.0);
    auto p1 = turtlelib::Point2D (2.5, -0.5);
    auto result1 = turtlelib::operator-(p1, p0);
    REQUIRE_THAT ((result1.x), Catch::Matchers::WithinRel(1.5, 0.001));
    REQUIRE_THAT ((result1.y), Catch::Matchers::WithinRel(-2.5, 0.001));
    // test case 2 for subtraction
    auto p2 = turtlelib::Point2D (1.0, 2.0);
    auto p3 = turtlelib::Point2D (0.0, 0.0);
    auto result2 = turtlelib::operator-(p2, p3);
    REQUIRE_THAT ((result2.x), Catch::Matchers::WithinRel(1.0, 0.001));
    REQUIRE_THAT ((result2.y), Catch::Matchers::WithinRel(2.0, 0.001));
    // test case 3 for subtraction
    auto p4 = turtlelib::Point2D (-1.0, -2.0);
    auto p5 = turtlelib::Point2D (-2.5, -3.5);
    auto result3 = turtlelib::operator-(p4, p5);
    REQUIRE_THAT ((result3.x), Catch::Matchers::WithinRel(1.5, 0.001));
    REQUIRE_THAT ((result3.y), Catch::Matchers::WithinRel(1.5, 0.001));
}

TEST_CASE("normalize operator", "[normalize]") {
    // test case 1 for normalize
    auto v1 = turtlelib::Vector2D (1.0, 2.0);
    auto result1 = turtlelib::normalize(v1);
    REQUIRE_THAT ((result1.x), Catch::Matchers::WithinRel(1.0 / std::sqrt(5), 0.001));
    REQUIRE_THAT ((result1.y), Catch::Matchers::WithinRel(2.0 / std::sqrt(5), 0.001));
    // test case 2 for normalize
    auto v2 = turtlelib::Vector2D (0.0, 1.0);
    auto result2 = turtlelib::normalize(v2);
    REQUIRE_THAT ((result2.x), Catch::Matchers::WithinRel(0.0, 0.001));
    REQUIRE_THAT ((result2.y), Catch::Matchers::WithinRel(1.0, 0.001));
    // test case 3 for normalize
    auto v3 = turtlelib::Vector2D (-3.0, -4.0);
    auto result3 = turtlelib::normalize(v3);
    REQUIRE_THAT ((result3.x), Catch::Matchers::WithinRel(-0.6, 0.001));
    REQUIRE_THAT ((result3.y), Catch::Matchers::WithinRel(-0.8, 0.001));
    // test case 4 for normalize
    auto v4 = turtlelib::Vector2D (0.0, 0.0);
    REQUIRE_THROWS_AS(turtlelib::normalize(v4), std::invalid_argument);
}

TEST_CASE("output stream showing vector" "[ostream vector]") {
    //test case 1 for outputing a vector
    auto v1 = turtlelib::Vector2D (1.0, 2.0);
    std::ostringstream os;
    os << v1;
    REQUIRE(os.str() == "[1, 2]");

    auto v2 = turtlelib::Vector2D (-1.3, 2.0);
    std::ostringstream os1;
    os1 << v2;
    REQUIRE(os1.str() == "[-1.3, 2]");

    auto v3 = turtlelib::Vector2D (-1.3, 2.3);
    std::ostringstream os2;
    os2 << v3;
    REQUIRE(os2.str() == "[-1.3, 2.3]");
}

TEST_CASE("Input stream for a vector", "[istream vector]") {
    auto is = std::istringstream("[4.2, 3.6]");
    auto v1 = turtlelib::Vector2D ();
    is >> v1;
    REQUIRE_THAT(v1.x, Catch::Matchers::WithinRel(4.2, 0.001));
    REQUIRE_THAT(v1.y, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("[-3.5,3.6]");
    is >> v1;
    REQUIRE_THAT(v1.x, Catch::Matchers::WithinRel(-3.5, 0.001));
    REQUIRE_THAT(v1.y, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("-3.5 3.6");
    is >> v1;
    REQUIRE(is.fail() == false);
    REQUIRE_THAT(v1.x, Catch::Matchers::WithinRel(-3.5, 0.001));
    REQUIRE_THAT(v1.y, Catch::Matchers::WithinRel(3.6, 0.001));

    is = std::istringstream("[a,3.6]");
    is >> v1;
    REQUIRE(is.fail() == true);

    is = std::istringstream("[-3.5,b]");
    is >> v1;
    REQUIRE(is.fail() == true);

    is = std::istringstream("a b");
    is >> v1;
    REQUIRE(is.fail() == true);
}

TEST_CASE("Input stream for a point", "[istream point]") {
    auto is = std::istringstream("(4.2, 3.6)");
    auto p1 = turtlelib::Point2D ();
    is >> p1;
    REQUIRE_THAT(p1.x, Catch::Matchers::WithinRel(4.2, 0.001));
    REQUIRE_THAT(p1.y, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("(-3.5,3.6)");
    is >> p1;
    REQUIRE_THAT(p1.x, Catch::Matchers::WithinRel(-3.5, 0.001));
    REQUIRE_THAT(p1.y, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("-3.5 3.6");
    is >> p1;
    REQUIRE(is.fail() == false);
    REQUIRE_THAT(p1.x, Catch::Matchers::WithinRel(-3.5, 0.001));
    REQUIRE_THAT(p1.y, Catch::Matchers::WithinRel(3.6, 0.001));

    is = std::istringstream("(a,3.6)");
    is >> p1;
    REQUIRE(is.fail() == true);

    is = std::istringstream("(-3.5 b)");
    is >> p1;
    REQUIRE(is.fail() == true);

    is = std::istringstream("a b");
    is >> p1;
    REQUIRE(is.fail() == true);
}

TEST_CASE("Vector2D Formatter" "[vector2D Format]") {
    auto v = turtlelib::Vector2D (4.3, -3.6);
    auto v1 = turtlelib::Vector2D (-10.5, 13.6);
    auto a = std::format("{}", v);
    auto a1 = std::format("{}", v1);
    REQUIRE(a == "[4.3, -3.6]");
    REQUIRE(a1 == "[-10.5, 13.6]");

    // test format specs are passed correctly
    auto b = turtlelib::Vector2D (4.3456, -3.6546);
    auto c = std::format("{:.2f}", b);
    auto c1 = std::format("{:.3f}", b);
    auto c2 = std::format("{:.4f}", b);
    REQUIRE(c == "[4.35, -3.65]");
    REQUIRE(c1 == "[4.346, -3.655]");
    REQUIRE(c2 == "[4.3456, -3.6546]");
}

TEST_CASE("Point2D Formatter" "[Point2D Format]") {
    auto v = turtlelib::Point2D (4.3, -3.6);
    auto v1 = turtlelib::Point2D (-10.5, 13.6);
    auto a = std::format("{}", v);
    auto a1 = std::format("{}", v1);
    REQUIRE(a == "(4.3, -3.6)");
    REQUIRE(a1 == "(-10.5, 13.6)");

    // test format specs are passed correctly
    auto b = turtlelib::Point2D (4.3456, -3.6546);
    auto c = std::format("{:.2f}", b);
    auto c1 = std::format("{:.3f}", b);
    auto c2 = std::format("{:.4f}", b);
    REQUIRE(c == "(4.35, -3.65)");
    REQUIRE(c1 == "(4.346, -3.655)");
    REQUIRE(c2 == "(4.3456, -3.6546)");

}

TEST_CASE("Vector addition +=", "[Vector2D +=]") {
    auto v1 = turtlelib::Vector2D(4.0, 5.0);
    auto v2 = turtlelib::Vector2D(-2.0, -5.0);
    v1 += v2;
    REQUIRE_THAT(v1.x, Catch::Matchers::WithinRel(2.0, 0.001));
    REQUIRE_THAT(v1.y, Catch::Matchers::WithinAbs(0.0, 0.001));
    REQUIRE_THAT(v2.x, Catch::Matchers::WithinRel(-2.0, 0.001));
    REQUIRE_THAT(v2.y, Catch::Matchers::WithinRel(-5.0, 0.001));
    v1 += v2;
    REQUIRE_THAT(v1.x, Catch::Matchers::WithinAbs(0.0, 0.001));
    REQUIRE_THAT(v1.y, Catch::Matchers::WithinRel(-5.0, 0.001));
}

TEST_CASE("Vector addition -=", "[Vector2D -=]") {
    auto v1 = turtlelib::Vector2D(4.0, 5.0);
    auto v2 = turtlelib::Vector2D(-2.0, -5.0);
    v1 -= v2;
    REQUIRE_THAT(v1.x, Catch::Matchers::WithinRel(6.0, 0.001));
    REQUIRE_THAT(v1.y, Catch::Matchers::WithinRel(10.0, 0.001));
    REQUIRE_THAT(v2.x, Catch::Matchers::WithinRel(-2.0, 0.001));
    REQUIRE_THAT(v2.y, Catch::Matchers::WithinRel(-5.0, 0.001));
    v1 -= v2;
    REQUIRE_THAT(v1.x, Catch::Matchers::WithinRel(8.0, 0.001));
    REQUIRE_THAT(v1.y, Catch::Matchers::WithinRel(15.0, 0.001));
}

TEST_CASE("Vector addition *=", "[Vector2D *=]") {
    auto v1 = turtlelib::Vector2D(4.0, 5.0);
    auto s = 2.0;
    v1 *= s;
    REQUIRE_THAT(v1.x, Catch::Matchers::WithinRel(8.0, 0.001));
    REQUIRE_THAT(v1.y, Catch::Matchers::WithinRel(10.0, 0.001));
    auto v2 = turtlelib::Vector2D(4.0, 5.0);
    auto s2 = -2.0;
    v2 *= s2;
    REQUIRE_THAT(v2.x, Catch::Matchers::WithinRel(-8.0, 0.001));
    REQUIRE_THAT(v2.y, Catch::Matchers::WithinRel(-10.0, 0.001));
}

TEST_CASE("Vector addition +", "[Vector2D +]") {
    auto v1 = turtlelib::Vector2D(4.0, 5.0);
    auto v2 = turtlelib::Vector2D(-2.0, -5.0);
    auto v3 = v1 + v2;
    REQUIRE_THAT(v3.x, Catch::Matchers::WithinRel(2.0, 0.001));
    REQUIRE_THAT(v3.y, Catch::Matchers::WithinAbs(0.0, 0.001));
}

TEST_CASE("Vector subtraction -", "[Vector2D -]") {
    auto v1 = turtlelib::Vector2D(4.0, 5.0);
    auto v2 = turtlelib::Vector2D(-2.0, -5.0);
    auto v3 = v1 - v2;
    auto v4 = v2 - v1;
    REQUIRE_THAT(v3.x, Catch::Matchers::WithinRel(6.0, 0.001));
    REQUIRE_THAT(v3.y, Catch::Matchers::WithinRel(10.0, 0.001));
    REQUIRE_THAT(v4.x, Catch::Matchers::WithinRel(-6.0, 0.001));
    REQUIRE_THAT(v4.y, Catch::Matchers::WithinRel(-10.0, 0.001));
}

TEST_CASE("Vector addition *", "[Vector2D *]") {
    auto v1 = turtlelib::Vector2D(4.0, 5.0);
    auto s = 2.0;
    auto v2 = v1 * s;
    REQUIRE_THAT(v2.x, Catch::Matchers::WithinRel(8.0, 0.001));
    REQUIRE_THAT(v2.y, Catch::Matchers::WithinRel(10.0, 0.001));
}

TEST_CASE("Vector dot product", "[dot product]") {
    auto v1 = turtlelib::Vector2D(4.0, 5.0);
    auto v2 = turtlelib::Vector2D(-2.0, -5.0);
    auto d1 = turtlelib::dot(v1, v2);
    auto d2 = turtlelib::dot(v2, v1);
    REQUIRE_THAT(d1, Catch::Matchers::WithinRel(-33.0, 0.001));
    REQUIRE_THAT(d2, Catch::Matchers::WithinRel(-33.0, 0.001));
}

TEST_CASE("Vector magnitude", "[vector magnitude]") {
    auto v1 = turtlelib::Vector2D(4.0, 5.0);
    auto v2 = turtlelib::Vector2D(-4.0, -5.0);
    auto v3 = turtlelib::Vector2D(1.0, 0.0);
    auto m1 = turtlelib::magnitude(v1);
    auto m2 = turtlelib::magnitude(v2);
    auto m3 = turtlelib::magnitude(v3);
    REQUIRE_THAT(m1, Catch::Matchers::WithinRel(std::sqrt(41), 0.001));
    REQUIRE_THAT(m2, Catch::Matchers::WithinRel(std::sqrt(41), 0.001));
    REQUIRE_THAT(m3, Catch::Matchers::WithinRel(1.0, 0.001));
}

TEST_CASE("Vector angle", "[vector angle]") {
    auto v1 = turtlelib::Vector2D(1.0, 0.0);
    auto v2 = turtlelib::Vector2D(0.0, 1.0);
    auto v3 = turtlelib::Vector2D(1.0, 1.0);
    auto a1 = turtlelib::angle(v1, v1);
    auto a2 = turtlelib::angle(v1, v2);
    auto a22 = turtlelib::angle(v2, v1);
    auto a3 = turtlelib::angle(v1, v3);
    REQUIRE_THAT(a1, Catch::Matchers::WithinAbs(0.0, 0.001));
    REQUIRE_THAT(a2, Catch::Matchers::WithinRel(std::numbers::pi / 2, 0.001));
    REQUIRE_THAT(a22, Catch::Matchers::WithinRel(std::numbers::pi / 2, 0.001));
    REQUIRE_THAT(a3, Catch::Matchers::WithinRel(std::numbers::pi / 4, 0.001));
}
