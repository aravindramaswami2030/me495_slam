#ifndef TURTLELIB_SVG_INCLUDE_GUARD_HPP
#define TURTLELIB_SVG_INCLUDE_GUARD_HPP
#include <iosfwd>
#include <string>
#include <string_view>
#include <filesystem>
#include "turtlelib/se2d.hpp"

namespace turtlelib {

    class SVG
    {
        private:
            bool finalize_svg = false; // svg file is finalized
            std::string svg_string =
            R"SVG(<svg width="8.500000in" height="11.000000in" viewBox="0 0 816.000000 1056.000000" xmlns="http://www.w3.org/2000/svg">)SVG"
            R"SVG(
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
            )SVG";

            Point2D fixed_to_view(const Point2D & pt);

        public:
            SVG();

            void draw_point(const Point2D & pt, std::string_view stroke, std::string_view fill);
            
            void draw_vector(const Point2D & pt1, const Point2D & pt2, std::string_view stroke);

            void draw_frame(const Transform2D & T, std::string_view text);

            void finalize();

            void write_to_file(const std::filesystem::path & filename) const;
            
            std::string get_svg_string();

    };


}
#endif