#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "turtlelib/geometry2d.hpp"
#include "turtlelib/se2d.hpp"
#include <cmath>
#include <stdexcept>
#include <iostream>
#include <format>
#include<numbers>

TEST_CASE("Transform2D operator() Vector2D", "[Transform2D operator() Vector2D]") {
    auto tol = 0.001;
    auto T_id = turtlelib::Transform2D (turtlelib::Vector2D(0,0), 0.0);
    auto v1 = turtlelib::Vector2D (3, 4);
    auto r1 = T_id(v1);
    REQUIRE_THAT(r1.x, Catch::Matchers::WithinRel(3.0, tol));
    REQUIRE_THAT(r1.y, Catch::Matchers::WithinRel(4.0, tol));

    auto T_rot = turtlelib::Transform2D (turtlelib::Vector2D(0.0,0.0), std::numbers::pi/2);
    auto r2 = T_rot(turtlelib::Vector2D(1.0,0.0));
    REQUIRE_THAT(r2.x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(r2.y, Catch::Matchers::WithinRel(1.0, tol));

    auto Tr = turtlelib::Transform2D (turtlelib::Vector2D(1,2), std::numbers::pi/2);
    auto r3 = Tr(turtlelib::Vector2D(1,0));
    REQUIRE_THAT(r3.x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(r3.y, Catch::Matchers::WithinRel(1.0, tol));

    turtlelib::Transform2D T_rand(turtlelib::Vector2D(5.0, -3.0), 0.3);
    turtlelib::Vector2D v_rand(2.0, 1.0);
    auto r_rand = T_rand(v_rand);
    REQUIRE_THAT(r_rand.x, Catch::Matchers::WithinRel(1.61515, tol));
    REQUIRE_THAT(r_rand.y, Catch::Matchers::WithinRel(1.54638, tol));
}

TEST_CASE("Transform2D inverse", "[Transform2D inverse]") {
    auto tol = 0.001;

    auto T_id = turtlelib::Transform2D (turtlelib::Vector2D(0.0,0.0), 0.0);
    auto T_id_inv = T_id.inv();
    REQUIRE_THAT(T_id_inv.rotation(), Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T_id_inv.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T_id_inv.translation().y, Catch::Matchers::WithinAbs(0.0, tol));

    auto T = turtlelib::Transform2D (turtlelib::Vector2D(2.0,3.0), std::numbers::pi/4);
    auto T_inv = T.inv();
    auto T_comb = T * T_inv;
    REQUIRE_THAT(T_comb.rotation(), Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T_comb.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T_comb.translation().y, Catch::Matchers::WithinAbs(0.0, tol));

    auto T_rand = turtlelib::Transform2D (turtlelib::Vector2D(-1.0, 4.0), -0.7);
    auto T_iden = T_rand * T_rand.inv();
    REQUIRE_THAT(T_iden.rotation(), Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T_iden.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T_iden.translation().y, Catch::Matchers::WithinAbs(0.0, tol));
}

TEST_CASE("Transform2D operator*=", "[Transform2D operator*=]") {
    auto tol = 0.001;

    auto T1 = turtlelib::Transform2D (turtlelib::Vector2D(0.0,0.0), 0.0);
    auto T2 = turtlelib::Transform2D (turtlelib::Vector2D(0.0,0.0), 0.0);
    T1 *= T2;
    REQUIRE_THAT(T1.rotation(), Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T1.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T1.translation().y, Catch::Matchers::WithinAbs(0.0, tol));

    auto Tr = turtlelib::Transform2D (turtlelib::Vector2D(1.0,0.0), std::numbers::pi/2); 
    auto Ts = turtlelib::Transform2D (turtlelib::Vector2D(0.0,2.0), 0.0);   
    Tr *= Ts;

    REQUIRE_THAT(Tr.translation().x, Catch::Matchers::WithinRel(-1.0, tol));
    REQUIRE_THAT(Tr.translation().y, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(Tr.rotation(), Catch::Matchers::WithinRel(std::numbers::pi/2, tol));

    auto Tr2 = turtlelib::Transform2D (turtlelib::Vector2D(3.0,-2.0), 0.5);
    auto Ts2 = turtlelib::Transform2D (turtlelib::Vector2D(-1.0,4.0), -0.2);
    Tr2 *= Ts2;
    REQUIRE_THAT(Tr2.rotation(), Catch::Matchers::WithinRel(0.3, tol)); 
    REQUIRE_THAT(Tr2.translation().x, Catch::Matchers::WithinRel(0.204715, tol));
    REQUIRE_THAT(Tr2.translation().y, Catch::Matchers::WithinRel(1.0309, tol));
}

TEST_CASE("Operator *", "[Operator *]") {
    auto tol = 0.001;

    auto T1 = turtlelib::Transform2D (turtlelib::Vector2D(0.0,0.0), 0.0);
    auto T2 = turtlelib::Transform2D (turtlelib::Vector2D(0.0,0.0), 0.0);
    auto T3 = T1 * T2;
    REQUIRE_THAT(T3.rotation(), Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T3.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T3.translation().y, Catch::Matchers::WithinAbs(0.0, tol));

    auto Tr = turtlelib::Transform2D (turtlelib::Vector2D(1.0,0.0), std::numbers::pi/2); 
    auto Ts = turtlelib::Transform2D (turtlelib::Vector2D(0.0,2.0), 0.0);
    auto T4 = Tr * Ts;
    REQUIRE_THAT(T4.translation().x, Catch::Matchers::WithinRel(-1.0, tol));
    REQUIRE_THAT(T4.translation().y, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T4.rotation(), Catch::Matchers::WithinRel(std::numbers::pi/2, tol));

    auto Tr2 = turtlelib::Transform2D (turtlelib::Vector2D(-2.0,1.0), 0.3);
    auto Ts2 = turtlelib::Transform2D (turtlelib::Vector2D(1.5,-0.5), -0.1);
    auto T_rand = Tr2 * Ts2;
    REQUIRE_THAT(T_rand.rotation(), Catch::Matchers::WithinRel(0.2, tol));
    REQUIRE_THAT(T_rand.translation().x, Catch::Matchers::WithinRel(-0.419235, tol));
    REQUIRE_THAT(T_rand.translation().y, Catch::Matchers::WithinRel(0.965612, tol));

}

TEST_CASE("Getter for translation", "[getter for translation]"){
    auto tol = 0.001;
    auto T1 = turtlelib::Transform2D();
    auto T2 = turtlelib::Transform2D(turtlelib::Vector2D(1.0,2.0),0.0);
    auto T3 = turtlelib::Transform2D(turtlelib::Vector2D(-1.5,2.5));

    REQUIRE_THAT(T1.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T1.translation().y, Catch::Matchers::WithinAbs(0.0, tol));

    REQUIRE_THAT(T2.translation().x, Catch::Matchers::WithinRel(1.0, tol));
    REQUIRE_THAT(T2.translation().y, Catch::Matchers::WithinRel(2.0, tol));

    REQUIRE_THAT(T3.translation().x, Catch::Matchers::WithinRel(-1.5, tol));
    REQUIRE_THAT(T3.translation().y, Catch::Matchers::WithinRel(2.5, tol));

}


TEST_CASE("Transform2D Operator >>", "[Transform2D Operator >>]"){
    auto is = std::istringstream("0.2 3.6 -5.8");
    auto v1 = turtlelib::Transform2D ();
    auto v2 = turtlelib::Transform2D ();
    is >> v1;
    REQUIRE_THAT(v1.rotation(), Catch::Matchers::WithinRel(0.2, 0.001));
    REQUIRE_THAT(v1.translation().x, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE_THAT(v1.translation().y, Catch::Matchers::WithinRel(-5.8, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("0.2 [rad] 3.6 -5.8");
    is >> v1;
    REQUIRE_THAT(v1.rotation(), Catch::Matchers::WithinRel(0.2, 0.001));
    REQUIRE_THAT(v1.translation().x, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE_THAT(v1.translation().y, Catch::Matchers::WithinRel(-5.8, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("0.2 [radians] 3.6 -5.8");
    is >> v1;
    REQUIRE_THAT(v1.rotation(), Catch::Matchers::WithinRel(0.2, 0.001));
    REQUIRE_THAT(v1.translation().x, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE_THAT(v1.translation().y, Catch::Matchers::WithinRel(-5.8, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("{0.2, 3.6, -5.8}");
    is >> v1;
    REQUIRE_THAT(v1.rotation(), Catch::Matchers::WithinRel(0.2, 0.001));
    REQUIRE_THAT(v1.translation().x, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE_THAT(v1.translation().y, Catch::Matchers::WithinRel(-5.8, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("{0.2 [rad], 3.6, -5.8}");
    is >> v1;
    REQUIRE_THAT(v1.rotation(), Catch::Matchers::WithinRel(0.2, 0.001));
    REQUIRE_THAT(v1.translation().x, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE_THAT(v1.translation().y, Catch::Matchers::WithinRel(-5.8, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("{0.2 [radians], 3.6, -5.8}");
    is >> v1;
    REQUIRE_THAT(v1.rotation(), Catch::Matchers::WithinRel(0.2, 0.001));
    REQUIRE_THAT(v1.translation().x, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE_THAT(v1.translation().y, Catch::Matchers::WithinRel(-5.8, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("{0.2 [degrees], 3.6, -5.8}");
    is >> v1;
    REQUIRE_THAT(v1.rotation(), Catch::Matchers::WithinRel(0.0034906, 0.001));
    REQUIRE_THAT(v1.translation().x, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE_THAT(v1.translation().y, Catch::Matchers::WithinRel(-5.8, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("{0.2 [deg], 3.6, -5.8}");
    is >> v1;
    REQUIRE_THAT(v1.rotation(), Catch::Matchers::WithinRel(0.0034906, 0.001));
    REQUIRE_THAT(v1.translation().x, Catch::Matchers::WithinRel(3.6, 0.001));
    REQUIRE_THAT(v1.translation().y, Catch::Matchers::WithinRel(-5.8, 0.001));
    REQUIRE(is.fail() == false);

    is = std::istringstream("{a [radians], 3.6, b}");
    is >> v2;
    REQUIRE(is.fail() == true);
    REQUIRE_THAT(v2.rotation(), Catch::Matchers::WithinRel(0.0, 0.001));
    REQUIRE_THAT(v2.translation().x, Catch::Matchers::WithinRel(0.0, 0.001));
    REQUIRE_THAT(v2.translation().y, Catch::Matchers::WithinRel(0.0, 0.001));

    is = std::istringstream("-0.2 3.6 b");
    is >> v2;
    REQUIRE(is.fail() == true);
    REQUIRE_THAT(v2.rotation(), Catch::Matchers::WithinRel(0.0, 0.001));
    REQUIRE_THAT(v2.translation().x, Catch::Matchers::WithinRel(0.0, 0.001));
    REQUIRE_THAT(v2.translation().y, Catch::Matchers::WithinRel(0.0, 0.001));

    is = std::istringstream("-0.2, 3.6, b");
    is >> v2;
    REQUIRE(is.fail() == true);
    REQUIRE_THAT(v2.rotation(), Catch::Matchers::WithinRel(0.0, 0.001));
    REQUIRE_THAT(v2.translation().x, Catch::Matchers::WithinRel(0.0, 0.001));
    REQUIRE_THAT(v2.translation().y, Catch::Matchers::WithinRel(0.0, 0.001));
}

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



