#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "turtlelib/geometry2d.hpp"
#include "turtlelib/se2d.hpp"
#include <cmath>
#include <stdexcept>
#include <iostream>
#include <format>
#include <numbers>

TEST_CASE("Transform2D operator() Vector2D", "[Transform2D operator() Vector2D]") {
    auto tol = 0.001;
    auto T_id = turtlelib::Transform2D (turtlelib::Vector2D(0, 0), 0.0);
    auto v1 = turtlelib::Vector2D (3, 4);
    auto r1 = T_id(v1);
    REQUIRE_THAT(r1.x, Catch::Matchers::WithinRel(3.0, tol));
    REQUIRE_THAT(r1.y, Catch::Matchers::WithinRel(4.0, tol));

    auto T_rot = turtlelib::Transform2D (turtlelib::Vector2D(0.0, 0.0), std::numbers::pi / 2);
    auto r2 = T_rot(turtlelib::Vector2D(1.0, 0.0));
    REQUIRE_THAT(r2.x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(r2.y, Catch::Matchers::WithinRel(1.0, tol));

    auto Tr = turtlelib::Transform2D (turtlelib::Vector2D(1, 2), std::numbers::pi / 2);
    auto r3 = Tr(turtlelib::Vector2D(1, 0));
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

    auto T_id = turtlelib::Transform2D (turtlelib::Vector2D(0.0, 0.0), 0.0);
    auto T_id_inv = T_id.inv();
    REQUIRE_THAT(T_id_inv.rotation(), Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T_id_inv.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T_id_inv.translation().y, Catch::Matchers::WithinAbs(0.0, tol));

    auto T = turtlelib::Transform2D (turtlelib::Vector2D(2.0, 3.0), std::numbers::pi / 4);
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

    auto T1 = turtlelib::Transform2D (turtlelib::Vector2D(0.0, 0.0), 0.0);
    auto T2 = turtlelib::Transform2D (turtlelib::Vector2D(0.0, 0.0), 0.0);
    T1 *= T2;
    REQUIRE_THAT(T1.rotation(), Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T1.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T1.translation().y, Catch::Matchers::WithinAbs(0.0, tol));

    auto Tr = turtlelib::Transform2D (turtlelib::Vector2D(1.0, 0.0), std::numbers::pi / 2);
    auto Ts = turtlelib::Transform2D (turtlelib::Vector2D(0.0, 2.0), 0.0);
    Tr *= Ts;

    REQUIRE_THAT(Tr.translation().x, Catch::Matchers::WithinRel(-1.0, tol));
    REQUIRE_THAT(Tr.translation().y, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(Tr.rotation(), Catch::Matchers::WithinRel(std::numbers::pi / 2, tol));

    auto Tr2 = turtlelib::Transform2D (turtlelib::Vector2D(3.0, -2.0), 0.5);
    auto Ts2 = turtlelib::Transform2D (turtlelib::Vector2D(-1.0, 4.0), -0.2);
    Tr2 *= Ts2;
    REQUIRE_THAT(Tr2.rotation(), Catch::Matchers::WithinRel(0.3, tol));
    REQUIRE_THAT(Tr2.translation().x, Catch::Matchers::WithinRel(0.204715, tol));
    REQUIRE_THAT(Tr2.translation().y, Catch::Matchers::WithinRel(1.0309, tol));
}

TEST_CASE("Operator *", "[Operator *]") {
    auto tol = 0.001;

    auto T1 = turtlelib::Transform2D (turtlelib::Vector2D(0.0, 0.0), 0.0);
    auto T2 = turtlelib::Transform2D (turtlelib::Vector2D(0.0, 0.0), 0.0);
    auto T3 = T1 * T2;
    REQUIRE_THAT(T3.rotation(), Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T3.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T3.translation().y, Catch::Matchers::WithinAbs(0.0, tol));

    auto Tr = turtlelib::Transform2D (turtlelib::Vector2D(1.0, 0.0), std::numbers::pi / 2);
    auto Ts = turtlelib::Transform2D (turtlelib::Vector2D(0.0, 2.0), 0.0);
    auto T4 = Tr * Ts;
    REQUIRE_THAT(T4.translation().x, Catch::Matchers::WithinRel(-1.0, tol));
    REQUIRE_THAT(T4.translation().y, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T4.rotation(), Catch::Matchers::WithinRel(std::numbers::pi / 2, tol));

    auto Tr2 = turtlelib::Transform2D (turtlelib::Vector2D(-2.0, 1.0), 0.3);
    auto Ts2 = turtlelib::Transform2D (turtlelib::Vector2D(1.5, -0.5), -0.1);
    auto T_rand = Tr2 * Ts2;
    REQUIRE_THAT(T_rand.rotation(), Catch::Matchers::WithinRel(0.2, tol));
    REQUIRE_THAT(T_rand.translation().x, Catch::Matchers::WithinRel(-0.419235, tol));
    REQUIRE_THAT(T_rand.translation().y, Catch::Matchers::WithinRel(0.965612, tol));

}

TEST_CASE("Getter for translation", "[getter for translation]") {
    auto tol = 0.001;
    auto T1 = turtlelib::Transform2D();
    auto T2 = turtlelib::Transform2D(turtlelib::Vector2D(1.0, 2.0), 0.0);
    auto T3 = turtlelib::Transform2D(turtlelib::Vector2D(-1.5, 2.5));

    REQUIRE_THAT(T1.translation().x, Catch::Matchers::WithinAbs(0.0, tol));
    REQUIRE_THAT(T1.translation().y, Catch::Matchers::WithinAbs(0.0, tol));

    REQUIRE_THAT(T2.translation().x, Catch::Matchers::WithinRel(1.0, tol));
    REQUIRE_THAT(T2.translation().y, Catch::Matchers::WithinRel(2.0, tol));

    REQUIRE_THAT(T3.translation().x, Catch::Matchers::WithinRel(-1.5, tol));
    REQUIRE_THAT(T3.translation().y, Catch::Matchers::WithinRel(2.5, tol));

}


TEST_CASE("Transform2D Operator >>", "[Transform2D Operator >>]") {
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

TEST_CASE("Twist2D Formatter" "[Twist2D Format]") {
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

TEST_CASE("Transform2D Formatter" "[Transform2D Format]") {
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

// tests that other people wrote

TEST_CASE ("Twist2D are corectly inputed via istream.", "[Operator>>]") { // Anunth, Ramaswami
 std::stringstream ss {"<4.2 [rad/s], 3.6, 2.4>"};
 turtlelib::Twist2D t;
 ss >> t;
 REQUIRE_FALSE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.6, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(2.4, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(4.2, 0.000001));
 ss.clear();

 ss.str("<4.2 [ra], 3.6, 2.4>");
 ss >> t;
 REQUIRE_FALSE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.6, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(2.4, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(4.2, 0.000001));
 ss.clear();

 ss.str("<1.2, 3.2, 4.2>");
 ss >> t;
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.2, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(4.2, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(1.2, 0.000001));
 ss.clear();

 ss.str("<4.2 [deg/s], 3.6, 2.4>");
 ss >> t;
 REQUIRE_FALSE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.6, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(2.4, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(0.07330, 0.001));
 ss.clear();

 ss.str("<4.2 [de], 3.6, 2.4>");
 ss >> t;
 REQUIRE_FALSE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.6, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(2.4, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(0.07330, 0.001));
 ss.clear();

 ss.str("4.2 [rad/s] 3.6 2.4");
 ss >> t;
 REQUIRE_FALSE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.6, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(2.4, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(4.2, 0.000001));
 ss.clear();

 ss.str("4.2 [ra] 3.6 2.4");
 ss >> t;
 REQUIRE_FALSE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.6, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(2.4, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(4.2, 0.000001));
 ss.clear();

 ss.str("4.2 3.6 2.4");
 ss >> t;
 REQUIRE_FALSE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.6, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(2.4, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(4.2, 0.000001));
 ss.clear();

 ss.str("4.2 [deg/s] 3.6 2.4");
 ss >> t;
 REQUIRE_FALSE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.6, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(2.4, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(0.07330, 0.001));
 ss.clear();

 ss.str("4.2 [de] 3.6 2.4");
 ss >> t;
 REQUIRE_FALSE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinRel(3.6, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinRel(2.4, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinRel(0.07330, 0.001));
 ss.clear();

 t = turtlelib::Twist2D();
 ss.str("asda<4.2, 3.6, 2.4>");
 ss >> t;
 REQUIRE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinAbs(0.0, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinAbs(0.0, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinAbs(0.0, 0.000001));
 ss.clear();

 t = turtlelib::Twist2D();
 ss.str("4.2 f 2.4");
 ss >> t;
 REQUIRE(ss.fail());
 REQUIRE_THAT(t.x, Catch::Matchers::WithinAbs(0.0, 0.000001));
 REQUIRE_THAT(t.y, Catch::Matchers::WithinAbs(0.0, 0.000001));
 REQUIRE_THAT(t.omega, Catch::Matchers::WithinAbs(0.0, 0.000001));
 ss.clear();

}

TEST_CASE ("Test the Transform2D constructors.", "[Constructor]") { // Anunth, Ramaswami
 turtlelib::Transform2D t_1;
 REQUIRE_THAT(t_1.translation().x, Catch::Matchers::WithinAbs(0, 0.000001));
 REQUIRE_THAT(t_1.translation().y, Catch::Matchers::WithinAbs(0, 0.000001));
 REQUIRE_THAT(t_1.rotation(), Catch::Matchers::WithinAbs(0, 0.000001));

 turtlelib::Transform2D t_2 {0.5};
 REQUIRE_THAT(t_2.translation().x, Catch::Matchers::WithinAbs(0, 0.000001));
 REQUIRE_THAT(t_2.translation().y, Catch::Matchers::WithinAbs(0, 0.000001));
 REQUIRE_THAT(t_2.rotation(), Catch::Matchers::WithinRel(0.5, 0.000001));

 turtlelib::Transform2D t_3 {{0.1, 0.2}, 0.5};
 REQUIRE_THAT(t_3.translation().x, Catch::Matchers::WithinRel(0.1, 0.000001));
 REQUIRE_THAT(t_3.translation().y, Catch::Matchers::WithinRel(0.2, 0.000001));
 REQUIRE_THAT(t_3.rotation(), Catch::Matchers::WithinRel(0.5, 0.000001));

 turtlelib::Transform2D t_4 {{0.1, 0.2}, 10.3};
 REQUIRE_THAT(t_4.translation().x, Catch::Matchers::WithinRel(0.1, 0.000001));
 REQUIRE_THAT(t_4.translation().y, Catch::Matchers::WithinRel(0.2, 0.000001));
 REQUIRE_THAT(t_4.rotation(), Catch::Matchers::WithinRel(-2.2663706, 0.001));

 turtlelib::Transform2D t_5 {10.3};
 REQUIRE_THAT(t_5.translation().x, Catch::Matchers::WithinAbs(0, 0.000001));
 REQUIRE_THAT(t_5.translation().y, Catch::Matchers::WithinAbs(0, 0.000001));
 REQUIRE_THAT(t_5.rotation(), Catch::Matchers::WithinRel(-2.2663706, 0.000001));

}

TEST_CASE ("Test the operator on Point2D.", "[Point2D Transform]") { // Anunth, Ramaswami
 turtlelib::Transform2D T1;
 turtlelib::Point2D p1{1.2, -3.4};
 turtlelib::Point2D p2 = T1(p1);
 REQUIRE_THAT(p2.x, Catch::Matchers::WithinRel(1.2, 1e-6));
 REQUIRE_THAT(p2.y, Catch::Matchers::WithinRel(-3.4, 1e-6));

 turtlelib::Transform2D T2{{0.1, 0.2}};
 turtlelib::Point2D p3{1.2, -3.4};
 turtlelib::Point2D p4 = T2(p3);

 REQUIRE_THAT(p4.x, Catch::Matchers::WithinRel(1.3, 1e-6));
 REQUIRE_THAT(p4.y, Catch::Matchers::WithinRel(-3.2, 1e-6));

 turtlelib::Transform2D T3{std::numbers::pi / 2.0};
 turtlelib::Point2D p5{1.0, 2.0};
 turtlelib::Point2D p6 = T3(p5);

 REQUIRE_THAT(p6.x, Catch::Matchers::WithinRel(-2.0, 1e-6));
 REQUIRE_THAT(p6.y, Catch::Matchers::WithinRel(1.0, 1e-6));

 turtlelib::Transform2D T4{{0.1, 0.2}, std::numbers::pi / 2.0};
 turtlelib::Point2D p7{1.0, 2.0};
 turtlelib::Point2D p8 = T4(p7);

 REQUIRE_THAT(p8.x, Catch::Matchers::WithinRel(-1.9, 1e-6));
 REQUIRE_THAT(p8.y, Catch::Matchers::WithinRel(1.2, 1e-6));

 turtlelib::Transform2D T5{-std::numbers::pi / 2.0};
 turtlelib::Point2D p9{1.0, 2.0};
 turtlelib::Point2D p10 = T5(p9);

 REQUIRE_THAT(p10.x, Catch::Matchers::WithinRel(2.0, 1e-6));
 REQUIRE_THAT(p10.y, Catch::Matchers::WithinRel(-1.0, 1e-6));

 turtlelib::Transform2D T6{10.3};
 turtlelib::Point2D p11{1.0, 0.0};
 turtlelib::Point2D p12 = T6(p11);

 REQUIRE_THAT(p12.x, Catch::Matchers::WithinRel(std::cos(-2.2663706), 1e-6));
 REQUIRE_THAT(p12.y, Catch::Matchers::WithinRel(std::sin(-2.2663706), 1e-6));

 turtlelib::Transform2D T7{{-0.3, 4.2}, 1.234};
 turtlelib::Point2D p13{0.0, 0.0};
 turtlelib::Point2D p14 = T7(p13);

 REQUIRE_THAT(p14.x, Catch::Matchers::WithinRel(-0.3, 1e-6));
 REQUIRE_THAT(p14.y, Catch::Matchers::WithinRel(4.2, 1e-6));

 turtlelib::Transform2D T8{{0.5, -0.5}, 0.25};
 turtlelib::Point2D p15{1.0, 2.0};
 turtlelib::Point2D p16 = T8(p15);

 REQUIRE_THAT(p15.x, Catch::Matchers::WithinRel(1.0, 1e-6));
 REQUIRE_THAT(p15.y, Catch::Matchers::WithinRel(2.0, 1e-6));
 REQUIRE_THAT(p16.x, Catch::Matchers::WithinRel(
 std::cos(0.25) * 1.0 - std::sin(0.25) * 2.0 + 0.5, 1e-6));
 REQUIRE_THAT(p16.y, Catch::Matchers::WithinRel(
 std::sin(0.25) * 1.0 + std::cos(0.25) * 2.0 - 0.5, 1e-6));


}


TEST_CASE ("Test the operator on Twist2D.", "[Twist2D Transform]") { // Anunth, Ramaswami
 turtlelib::Transform2D T1;
 turtlelib::Twist2D v1;
 v1.omega = 1.2;
 v1.x = 3.4;
 v1.y = -2.1;

 turtlelib::Twist2D v2 = T1(v1);

 REQUIRE_THAT(v2.omega, Catch::Matchers::WithinRel(1.2, 1e-6));
 REQUIRE_THAT(v2.x, Catch::Matchers::WithinRel(3.4, 1e-6));
 REQUIRE_THAT(v2.y, Catch::Matchers::WithinRel(-2.1, 1e-6));

 turtlelib::Transform2D T2{{1.0, 2.0}};
 turtlelib::Twist2D v3;
 v3.omega = 2.0;
 v3.x = 1.0;
 v3.y = 1.0;

 turtlelib::Twist2D v4 = T2(v3);

 REQUIRE_THAT(v4.omega, Catch::Matchers::WithinRel(2.0, 1e-6));
 REQUIRE_THAT(v4.x, Catch::Matchers::WithinRel(5.0, 1e-6));
 REQUIRE_THAT(v4.y, Catch::Matchers::WithinRel(-1.0, 1e-6));

 turtlelib::Transform2D T3{std::numbers::pi / 2.0};
 turtlelib::Twist2D v5;
 v5.omega = 1.5;
 v5.x = 2.0;
 v5.y = 3.0;

 turtlelib::Twist2D v6 = T3(v5);

 REQUIRE_THAT(v6.omega, Catch::Matchers::WithinRel(1.5, 1e-6));
 REQUIRE_THAT(v6.x, Catch::Matchers::WithinRel(-3.0, 1e-6));
 REQUIRE_THAT(v6.y, Catch::Matchers::WithinRel(2.0, 1e-6));

 turtlelib::Transform2D T4{{1.0, 2.0}, std::numbers::pi / 2.0};
 turtlelib::Twist2D v7;
 v7.omega = 1.0;
 v7.x = 2.0;
 v7.y = 3.0;

 turtlelib::Twist2D v8 = T4(v7);

 REQUIRE_THAT(v8.omega, Catch::Matchers::WithinRel(1.0, 1e-6));
 REQUIRE_THAT(v8.x, Catch::Matchers::WithinRel(-1.0, 1e-6));
 REQUIRE_THAT(v8.y, Catch::Matchers::WithinRel(1.0, 1e-6));

 turtlelib::Transform2D T5{{3.0, -4.0}, 0.7};
 turtlelib::Twist2D v9;
 v9.omega = 0.0;
 v9.x = 1.0;
 v9.y = 2.0;

 turtlelib::Twist2D v10 = T5(v9);

 REQUIRE_THAT(v10.omega, Catch::Matchers::WithinRel(0.0, 1e-6));
 REQUIRE_THAT(v10.x, Catch::Matchers::WithinRel(
 std::cos(0.7) * 1.0 - std::sin(0.7) * 2.0, 1e-6));
 REQUIRE_THAT(v10.y, Catch::Matchers::WithinRel(
 std::sin(0.7) * 1.0 + std::cos(0.7) * 2.0, 1e-6));

 turtlelib::Transform2D T6{10.3};
 turtlelib::Twist2D v11;
 v11.omega = 2.5;
 v11.x = 1.0;
 v11.y = 0.0;

 turtlelib::Twist2D v12 = T6(v11);

 REQUIRE_THAT(v12.omega, Catch::Matchers::WithinRel(2.5, 1e-6));
 REQUIRE_THAT(v12.x, Catch::Matchers::WithinRel(std::cos(-2.2663706), 1e-6));
 REQUIRE_THAT(v12.y, Catch::Matchers::WithinRel(std::sin(-2.2663706), 1e-6));

 turtlelib::Transform2D T7{{0.5, 0.5}, 0.3};
 turtlelib::Twist2D v13;
 v13.omega = 1.0;
 v13.x = 2.0;
 v13.y = 3.0;

 turtlelib::Twist2D v14 = T7(v13);

 REQUIRE_THAT(v13.omega, Catch::Matchers::WithinRel(1.0, 1e-6));
 REQUIRE_THAT(v13.x, Catch::Matchers::WithinRel(2.0, 1e-6));
 REQUIRE_THAT(v13.y, Catch::Matchers::WithinRel(3.0, 1e-6));
 REQUIRE_THAT(v14.omega, Catch::Matchers::WithinRel(1.0, 1e-6));
 REQUIRE_THAT(v14.x, Catch::Matchers::WithinRel(
 std::cos(0.3) * 2.0 - std::sin(0.3) * 3.0 + 1.0 * 0.5, 1e-6));
 REQUIRE_THAT(v14.y, Catch::Matchers::WithinRel(
 std::sin(0.3) * 2.0 + std::cos(0.3) * 3.0 - 1.0 * 0.5, 1e-6));
}

TEST_CASE ("Test Getter for Rotation", "[Rotation Getter]") { // Anunth, Ramaswami
 turtlelib::Transform2D t_1;
 REQUIRE_THAT(t_1.rotation(), Catch::Matchers::WithinAbs(0, 0.000001));

 turtlelib::Transform2D t_2 {0.5};
 REQUIRE_THAT(t_2.rotation(), Catch::Matchers::WithinRel(0.5, 0.000001));

 turtlelib::Transform2D t_3 {{0.1, 0.2}, 0.5};
 REQUIRE_THAT(t_3.rotation(), Catch::Matchers::WithinRel(0.5, 0.000001));
}

TEST_CASE("Test integrate twist function", "[integrate twist]") {
    // pure trans
    auto twist_trans = turtlelib::Twist2D(0, 1, 2);
    auto new_frame_t = turtlelib::integrate_twist(twist_trans);
    // pure rotation
    auto twist_rot = turtlelib::Twist2D(1, 0, 0);
    auto new_frame_r = turtlelib::integrate_twist(twist_rot);
    // combined
    auto twist_comb = turtlelib::Twist2D(1, 1, 1);
    auto new_frame_c = turtlelib::integrate_twist(twist_comb);

    auto twist_comb1 = turtlelib::Twist2D(1, 3, 2);
    auto new_frame_c1 = turtlelib::integrate_twist(twist_comb1);

    REQUIRE_THAT(new_frame_t.translation().x, Catch::Matchers::WithinRel(1.0, 0.000001));
    REQUIRE_THAT(new_frame_t.translation().y, Catch::Matchers::WithinRel(2.0, 0.000001));
    REQUIRE_THAT(new_frame_t.rotation(), Catch::Matchers::WithinAbs(0.0, 0.000001));

    REQUIRE_THAT(new_frame_r.translation().x, Catch::Matchers::WithinAbs(0.0, 0.000001));
    REQUIRE_THAT(new_frame_r.translation().y, Catch::Matchers::WithinAbs(0.0, 0.000001));
    REQUIRE_THAT(new_frame_r.rotation(), Catch::Matchers::WithinRel(1.0, 0.000001));

    REQUIRE_THAT(new_frame_c.translation().x, Catch::Matchers::WithinRel(0.38177, 0.1));
    REQUIRE_THAT(new_frame_c.translation().y, Catch::Matchers::WithinRel(1.30117, 0.1));
    REQUIRE_THAT(new_frame_c.rotation(), Catch::Matchers::WithinAbs(1.0, 0.000001));

    REQUIRE_THAT(new_frame_c1.translation().x, Catch::Matchers::WithinRel(1.65017566, 0.1));
    REQUIRE_THAT(new_frame_c1.translation().y, Catch::Matchers::WithinRel(3.06203502, 0.1));
    REQUIRE_THAT(new_frame_c1.rotation(), Catch::Matchers::WithinAbs(1.0, 0.000001));

}
