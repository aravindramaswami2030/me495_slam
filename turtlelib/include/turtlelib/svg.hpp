#ifndef TURTLELIB_SVG_INCLUDE_GUARD_HPP
#define TURTLELIB_SVG_INCLUDE_GUARD_HPP
/// \file 
/// \brief Class for generating an SVG file


#include <iosfwd>
#include <string>
#include <string_view>
#include <filesystem>
#include "turtlelib/se2d.hpp"

namespace turtlelib {
    /// \brief Helper class for visualizing rigid body transformations
    ///
    /// The SVG class provides utilities for drawing points, vectors, and coordinate
    /// frames in a and exporting the result as an SVG file so it can be visualized.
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
            )SVG"; // boilerplate svg_string

            Point2D fixed_to_view(const Point2D & pt);

        public:
            /// \brief Construct a new SVG object
            SVG();
            /// \brief Draw a point as a circle in the SVG
            /// \param pt The point location in the fixed frame
            /// \param stroke The stroke color of the point
            /// \param fill The fill color of the point
            /// \throws std::runtime_error if called after SVG::finalize()
            void draw_point(const Point2D & pt, std::string_view stroke, std::string_view fill);
            /// \brief Draw a vector as an arrow between two points
            /// \param pt1 The start point of the vector in the fixed frame
            /// \param pt2 The end point of the vector in the fixed frame
            /// \param stroke The stroke color of the vector
            /// \throws std::runtime_error if called after SVG::finalize()
            void draw_vector(const Point2D & pt1, const Point2D & pt2, std::string_view stroke);
            /// \brief Draw a coordinate frame
            ///
            /// Draws the x-axes and y-axes of a 2D coordinate frame 
            /// and labels the frame with text at the origin.
            /// \param T The transform defining the pose of the frame relative to the fixed frame's origin
            /// \param text Name of the frame
            /// \throws std::runtime_error if called after SVG::finalize()
            void draw_frame(const Transform2D & T, std::string_view text);
            /// \brief Finalize the SVG
            ///
            /// Appends the closing SVG tag and prevents further drawing.
            /// Must be called before writing the SVG to a file.
            /// \throws std::runtime_error if called more than once
            void finalize();
            /// \brief Write the SVG to a file
            /// \param filename The output file path
            /// \throws std::runtime_error if SVG::finalize() has not been called
            /// \throws std::runtime_error if the file cannot be opened
            void write_to_file(const std::filesystem::path & filename) const;
            /// \brief Get the current SVG string
            /// \return The SVG content as a string
            std::string get_svg_string();

    };


}
#endif