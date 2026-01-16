#include "turtlelib/angle.hpp"
#include "turtlelib/geometry2d.hpp"
#include "turtlelib/se2d.hpp"
#include "turtlelib/svg.hpp"
#include <print>
#include <iostream>
#include <string>

int main() {
    auto svg_output = turtlelib::SVG();
    // enter transforms
    turtlelib::Transform2D T_ab;
    turtlelib::Transform2D T_bc;
    std::cerr << "Enter transform T_ab: ";
    std::cin >> T_ab;
    std::cerr << "Enter transform T_bc: ";
    std::cin >> T_bc;
    // compute required transforms
    auto T_ba = T_ab.inv();
    auto T_cb = T_bc.inv();
    auto T_ac = T_ab * T_bc;
    auto T_ca = T_ac.inv();
    //output required transforms
    std::println("T_ab = {}",T_ab);
    std::println("T_ba = {}",T_ba);
    std::println("T_bc = {}",T_bc);
    std::println("T_cb = {}",T_cb);
    std::println("T_ac = {}",T_ac);
    std::println("T_ca = {}",T_ca);
    // draw frames in svg 
    auto T_aa = turtlelib::Transform2D();
    svg_output.draw_frame(T_aa, "a");
    svg_output.draw_frame(T_ab, "b");
    svg_output.draw_frame(T_ac, "c");
    // user input for p_a
    turtlelib::Point2D p_a;
    std::cerr << "Enter point p_a in frame {a}: ";
    std::cin >> p_a;
    //compute p_a location in frames b,c
    auto p_b = T_ba(p_a);
    auto p_c = T_ca(p_a);
    // output the results
    std::println("p_a = {}", p_a);
    std::println("p_b = {}", p_b);
    std::println("p_c = {}", p_c);
    // add points to svg
    svg_output.draw_point(p_a, "purple", "purple");
    svg_output.draw_point(p_b, "brown", "brown");
    svg_output.draw_point(p_c, "orange", "orange");
    // user input for v_b
    turtlelib::Vector2D v_b;
    std::cerr << "Enter vector v_b in frame {b}: ";
    std::cin >> v_b;
    auto v_b_norm = turtlelib::normalize(v_b);
    auto v_b_tail = turtlelib::Point2D(T_ab.translation().x, T_ab.translation().y);
    auto v_b_head = v_b_tail + v_b;
    auto v_norm_head = v_b_tail + v_b_norm;
    svg_output.draw_vector(v_norm_head, v_b_tail, "brown");
    svg_output.draw_vector(v_b_head, v_b_tail,"black");
    auto v_a = T_ab(v_b);
    auto v_c = T_cb(v_b);
    std::println("v_a = {}", v_a);
    std::println("v_c = {}", v_c);
    auto v_a_head = turtlelib::Point2D(v_a.x, v_a.y);
    auto v_c_tail = turtlelib::Point2D(T_ac.translation().x, T_ac.translation().y);
    auto v_c_head = v_c_tail + v_c;
    svg_output.draw_vector(v_a_head, turtlelib::Point2D(), "purple");
    svg_output.draw_vector(v_c_head, v_c_tail, "orange");
    svg_output.finalize();
    svg_output.write_to_file("frames.svg");
    return 0;
}