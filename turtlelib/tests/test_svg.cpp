#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "turtlelib/svg.hpp"
#include "turtlelib/se2d.hpp"
#include "turtlelib/geometry2d.hpp"
#include <numbers>
#include <print>

TEST_CASE("writing to file", "[input/output]") {
    // Create SVG
    auto svg_file = turtlelib::SVG();

    // Draw points, vectors, frames
    svg_file.draw_point(turtlelib::Point2D(2, 2), "purple", "purple");
    svg_file.draw_vector(turtlelib::Point2D(1, 1), turtlelib::Point2D(-1, -1), "red");
    svg_file.draw_frame(turtlelib::Transform2D(turtlelib::Vector2D(-2, -2), 0), "a");
    svg_file.draw_point(turtlelib::Point2D(3, -4), "purple", "purple");
    svg_file.draw_vector(turtlelib::Point2D(2, 1), turtlelib::Point2D(-1, -1), "blue");
    svg_file.draw_frame(turtlelib::Transform2D(turtlelib::Vector2D(-2, -2), std::numbers::pi / 4),
    "b");
    svg_file.draw_frame(turtlelib::Transform2D(turtlelib::Vector2D(0, 0), std::numbers::pi / 2),
    "c");

    svg_file.finalize();

    auto svg_str = svg_file.get_svg_string();

    auto test_string =
    R"SVG(<svg width="8.500000in" height="11.000000in" viewBox="0 0 816.000000 1056.000000" xmlns="http://www.w3.org/2000/svg">
<defs>
  <marker
     style="overflow:visible"
     id="Arrow1Sstart"
     refX="0.0"
     refY="0.0"
     orient="auto">
       <path
         transform="scale(0.2) translate(6,0)"
         style="fill-rule:evenodd;fill:context-stroke;stroke:context-stroke;stroke-width:1.0pt"
         d="M 0.0,0.0 L 5.0,-5.0 L -12.5,0.0 L 5.0,5.0 L 0.0,0.0 z "
         />
    </marker>
</defs>            
            
<circle cx="600" cy="336" r="3" stroke="purple" fill="purple" stroke-width="1" />
<line x1="504" x2="312" y1="432" y2="624" stroke="red" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />

<g>
<line x1="312" x2="216" y1="720" y2="720" stroke="red" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />
<line x1="216" x2="216" y1="624" y2="720" stroke="green" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />
<text x="216" y="720">a</text>
</g>

<circle cx="696" cy="912" r="3" stroke="purple" fill="purple" stroke-width="1" />
<line x1="600" x2="312" y1="432" y2="624" stroke="blue" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />

<g>
<line x1="283.88225099390854" x2="216" y1="652.1177490060915" y2="720" stroke="red" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />
<line x1="148.11774900609146" x2="216" y1="652.1177490060915" y2="720" stroke="green" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />
<text x="216" y="720">b</text>
</g>


<g>
<line x1="408" x2="408" y1="432" y2="528" stroke="red" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />
<line x1="312" x2="408" y1="528" y2="528" stroke="green" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />
<text x="408" y="528">c</text>
</g>

</svg>)SVG";

    REQUIRE(svg_str == test_string);

}
