#include "turtlelib/svg.hpp"
#include "turtlelib/geometry2d.hpp"
#include <string>
#include <format>
#include <fstream>
#include <filesystem>
#include <stdexcept>

namespace turtlelib {
    SVG::SVG() {
        svg_string += '\n';
        finalize_svg = false;
    }

    Point2D SVG::fixed_to_view(const Point2D & pt) {
        // center coordinates of view box in view box coordinates
        auto x_c = 4.25 * 96;
        auto y_c = 5.5 * 96;
        // convert fixed frame to view box
        auto y_vb = - pt.y * 96 + y_c;
        auto x_vb = pt.x * 96 + x_c;
        // return the new Point in view_box coordinates
        return Point2D {x_vb, y_vb};
    }

    void SVG::draw_point(const Point2D & pt, std::string_view stroke, std::string_view fill) {
        if (finalize_svg){
            throw std::runtime_error("Cannot add point after calling SVG::finalize()");
        }
        auto pt_vb = fixed_to_view(pt);
        auto circ_str = std::format(R"(<circle cx="{}" cy="{}" r="{}" stroke="{}" fill="{}" stroke-width="{}" />)",
        pt_vb.x, pt_vb.y, 3.0, stroke, fill, 1.0);
        // add this onto the existing string
        svg_string += circ_str;
        svg_string += '\n';
    }

    void SVG::draw_vector(const Point2D & pt1, const Point2D & pt2, std::string_view stroke) {
        if (finalize_svg){
            throw std::runtime_error("Cannot add vector after calling SVG::finalize()");
        }
        auto pt1_vb = fixed_to_view(pt1);
        auto pt2_vb = fixed_to_view(pt2);
        auto vec_str = std::format(R"SVG(<line x1="{}" x2="{}" y1="{}" y2="{}" stroke="{}" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />)SVG",
        pt1_vb.x, pt2_vb.x, pt1_vb.y, pt2_vb.y, stroke);
        // add this into the existing string
        svg_string += vec_str;
        svg_string += '\n';
    }

    void SVG::draw_frame(const Transform2D & T, std::string_view text) {
        if (finalize_svg){
            throw std::runtime_error("Cannot add frame after calling SVG::finalize()");
        }
        // determine where origin of the new frame is
        auto frame_origin = T(Point2D(0,0));
        auto frame_x = T(Point2D(1,0));
        auto frame_y = T(Point2D(0,1));
        // convert this point into view box coordinates
        auto frame_start_vb = fixed_to_view(frame_origin);
        auto frame_x_vb = fixed_to_view(frame_x);
        auto frame_y_vb = fixed_to_view(frame_y);
        //draw the frame 
        auto frame_str = std::format(
        R"SVG(
<g>
<line x1="{}" x2="{}" y1="{}" y2="{}" stroke="red" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />
<line x1="{}" x2="{}" y1="{}" y2="{}" stroke="green" stroke-width="5" marker-start="url(#Arrow1Sstart)" /> />
<text x="{}" y="{}">{}</text>
</g>
)SVG",
        frame_x_vb.x,frame_start_vb.x,frame_x_vb.y,frame_start_vb.y,
        frame_y_vb.x,frame_start_vb.x,frame_y_vb.y,frame_start_vb.y,
        frame_start_vb.x,frame_start_vb.y,text);
        // add frame to the string
        svg_string += frame_str;
        svg_string += '\n';
    }

    std::string SVG::get_svg_string() {
        return svg_string;
    }

    void SVG::finalize() {
        if (finalize_svg){
            throw std::runtime_error("Cannot call SVG::finalize() twice on same SVG file. Only call it once");
        }
        svg_string += "</svg>";
        finalize_svg = true;
    }

    void SVG::write_to_file(const std::filesystem::path & filename) const {
         if (!finalize_svg){
            throw std::runtime_error("Must call SVG::finalize() before writing text to file");
        }
        auto os = std::ofstream(filename);
        // cannot open file 
        if (!os) {
            throw std::runtime_error("Failed to open file: " + filename.string());
        }
        // write data to file
        os << svg_string;
    }

}
