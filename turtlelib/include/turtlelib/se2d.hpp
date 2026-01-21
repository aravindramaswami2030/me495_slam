#ifndef TURTLELIB_SE2_INCLUDE_GUARD_HPP
#define TURTLELIB_SE2_INCLUDE_GUARD_HPP
/// \file
/// \brief Two-dimensional rigid body transformations.


#include<iosfwd>
/// NOTE: Include other needed headers here
#include<format>
#include "turtlelib/geometry2d.hpp"
#include "turtlelib/angle.hpp"

namespace turtlelib
{

    /// \brief represent a 2-Dimensional twist
    struct Twist2D
    {
        /// \brief the angular velocity
        double omega = 0.0;

        /// \brief the linear x velocity
        double x = 0.0;

        /// \brief the linear y velocity
        double y = 0.0;
    };


    /// \brief read the Twist2D in the format "<w [<unit>], x, y>" or as "w [<unit>] x y"
    /// The "" are not part of the input.
    /// The [<unit>] is optional and can be any string without spaces that starts with an r
    /// (for rad/s) and any string without spaces that starts with a d for deg/s)
    /// If the unit is omitted, assume rad/s.
    /// \param is [in/out] the istream to read from
    /// \param tw [out] the twist read from the stream
    /// \returns the istream is with the twist characters removed
    std::istream & operator>>(std::istream & is, Twist2D & tw);


    /// \brief a rigid body transformation in 2 dimensions
    class Transform2D
    {
    private:
        Vector2D v_trans; // linear translation in x and y
        double v_rot; // rotation about z axis
    public:
        /// \brief Create an identity transformation
        Transform2D();

        /// \brief create a transformation that is a pure translation
        /// \param trans - the vector by which to translate
        explicit Transform2D(Vector2D trans);

        /// \brief create a pure rotation
        /// \param radians - angle of the rotation, in radians
        explicit Transform2D(double radians);

        /// \brief Create a transformation with a translational and rotational
        /// component
        /// \param trans - the translation
        /// \param radians - the rotation, in radians
        Transform2D(Vector2D trans, double radians); 

        /// \brief apply a transformation to a 2D Point
        /// \param p the point to transform
        /// \return a point in the new coordinate system
        Point2D operator()(Point2D p) const; 

        /// \brief apply a transformation to a 2D Vector
        /// \param v - the vector to transform
        /// \return a vector in the new coordinate system
        Vector2D operator()(Vector2D v) const; 

        /// \brief apply a transformation to a Twist2D (e.g. using the adjoint)
        /// \param v - the twist to transform
        /// \return a twist in the new coordinate system
        Twist2D operator()(Twist2D v) const; 

        /// \brief invert the transformation
        /// \return the inverse transformation.
        Transform2D inv() const; 

        /// \brief compose this transform with another and store the result
        /// in this object
        /// \param rhs - the first transform to apply
        /// \return a reference to the newly transformed operator
        Transform2D & operator*=(const Transform2D & rhs); 

        /// \brief the translational component of the transform
        /// \return the x,y translation
        Vector2D translation() const; 

        /// \brief get the angular displacement of the transform
        /// \return the angular displacement, in radians
        double rotation() const; 
        /// \brief see std::formatter for the Transform2D
        template<class CharT>
        friend struct std::formatter;

    };


    /// \brief Read a transformation from stdin
    /// Should be able to read input either as:
    ///  "theta [<unit>] dx dy" (i.e., three numbers separated by whitespace, angle assumed to be radians)
    //   "{<angle> [<unit>], <x>, <y>}" (as output by std::format)
    ///  "{<angle> [<unit>], <x>, <y>}" (as output by std::format)
    ///  [<unit>] is optional and can be any string without spaces that starts with a d for deg or r for rad
    ///  If [<unit>] is omitted, assume the unit is radians
    std::istream & operator>>(std::istream & is, Transform2D & tf);

    /// \brief multiply two transforms together, returning their composition
    /// \param lhs - the left hand operand
    /// \param rhs - the right hand operand
    /// \return the composition of the two transforms
    /// HINT: This function should be implemented in terms of *=
    Transform2D operator*(Transform2D lhs, const Transform2D & rhs);

    /// \brief Integrate a twist for one time second
    /// \param tw - Twist to integrate
    /// \return New transform after following tw for one second
    /// HINT: This function should be implemented in terms of *=
    Transform2D integrate_twist(Twist2D tw);

}

/// \brief A formatter for Transform2D
/// Creates a string representation of a Transform2D
/// as "{<angle> [<unit>], <x> <y>}"
/// An R at the beginning of the format-spec makes [<unit>] rad
/// A D  at the beginning of the format-spec makes [<unit>] deg
/// No R or D means no unit is printed but the angle is in radians.
///
/// After the optional "unit specifier" all double
/// format-spec values are accepted and apply to all numbers that
/// are put into the string
template<class CharT>
struct std::formatter<turtlelib::Transform2D, CharT>
{
    private:
        std::formatter<double, CharT> double_fmt; // double formatter
        bool use_rad = true; // are the units in radians or degrees
        bool print_unit = false; // should the units be specified
    public:
        /// \brief Parse the format-spec, storing the results in *this so that
        ///   they can be used for controlling how MyType is formatted
        /// \param parse_ctx An std::basic_format_parse_Context<CharT>
        ///   This contains .begin() and .end() iterators for all characters after
        ///   the : in the format-spec (including the "}").  If the
        ///   format-spec is empty (e.g., "{}") then .begin() == .end()
        /// \returns std::basic_format_parse_context<CharT>::iterator
        /// The iterator points to the character that is past the end of the
        /// last character parsed by the parse function
        /// If re-using a parser via inheritance, do not include this function here.
         constexpr auto parse(auto & ctx) { 
            use_rad = true;
            print_unit = false;
            auto itr = ctx.begin();
            // check if unit is degrees
            if (itr != ctx.end() && (*itr == 'D' || *itr == 'R')){
                use_rad = (*itr == 'R');
                print_unit = true;
                itr++;
            }
            ctx.advance_to(itr);
            // parse rest of the string normally
            return double_fmt.parse(ctx); 
        }
        /// \brief Writes a string representation of t to the fmt_ctx range
        /// \param tf turtlelib::Transform2d.
        ///    (Note: this can also be taken by value instead of const &, if desired).
        /// \param ctx An std::basic_format_context<LegacyOutputIterator, CharT>
        ///    Contains an iterator to output characters to. There is no guarantee
        ///    of what type LegacyOutputIterator is, so your code should not
        ///    depend it being a particular iterator type
        /// \returns std::basic_format_context<>::iterator. The iterator should
        ///   point to one past the last output character (e.g., where the next
        ///   character from whatever else is being added to the string should be inserted)
        auto format(const turtlelib::Transform2D & tf, auto & ctx) const {
            ctx.advance_to(format_to(ctx.out(), "{{"));
            if (print_unit) {
                if (use_rad){
                    ctx.advance_to(double_fmt.format(tf.rotation(), ctx));
                    ctx.advance_to(format_to(ctx.out(), " [rad], "));
                }
                else {
                    ctx.advance_to(double_fmt.format(turtlelib::rad2deg(tf.rotation()), ctx));
                    ctx.advance_to(format_to(ctx.out(), " [deg], "));
                }
            }
            else {
                ctx.advance_to(double_fmt.format(tf.rotation(), ctx));
                ctx.advance_to(format_to(ctx.out(), ", "));
            }
            ctx.advance_to(double_fmt.format(tf.translation().x, ctx));
            ctx.advance_to(format_to(ctx.out(), " "));
            ctx.advance_to(double_fmt.format(tf.translation().y, ctx));
            ctx.advance_to(format_to(ctx.out(), "}}"));
            return ctx.out();
        }
};

/// \brief print the Twist2D as "<w [<unit>], x, y>"
/// An R at the beginning of the format-spec makes [<unit>] rad/s
/// A  D at the beginning of the format-spec makes [<unit>] deg/s
/// No R or D means no unit is printed but the w is taken to be in rad/s
///
/// After the optional "unit specifier" all double
/// format-spec values are accepted and apply to all numbers inserted
/// into the string.
template<class CharT>
struct std::formatter<turtlelib::Twist2D, CharT>
{   
    private:
        std::formatter<double, CharT> double_fmt; // doouble formatter
        bool use_rad = true; // are the units in radians or degrees
        bool print_unit = false; // should the units be printed
    public:
        /// \brief Parse the format-spec, storing the results in *this so that
        ///   they can be used for controlling how MyType is formatted
        /// \param parse_ctx An std::basic_format_parse_Context<CharT>
        ///   This contains .begin() and .end() iterators for all characters after
        ///   the : in the format-spec (including the "}").  If the
        ///   format-spec is empty (e.g., "{}") then .begin() == .end()
        /// \returns std::basic_format_parse_context<CharT>::iterator
        /// The iterator points to the character that is past the end of the
        /// last character parsed by the parse function
        /// If re-using a parser via inheritance, do not include this function here.
        constexpr auto parse(auto & ctx) { 
            use_rad = true;
            print_unit = false;
            auto itr = ctx.begin();
            // check if unit is degrees
            if (itr != ctx.end() && (*itr == 'D' || *itr == 'R')){
                use_rad = (*itr == 'R');
                print_unit = true;
                itr++;
            }
            ctx.advance_to(itr);
            // parse rest of the string normally
            return double_fmt.parse(ctx); 
        }
        /// \brief Writes a string representation of t to the fmt_ctx range
        /// \param tw turtlelib::Twist2D.
        ///    (Note: this can also be taken by value instead of const &, if desired).
        /// \param ctx An std::basic_format_context<LegacyOutputIterator, CharT>
        ///    Contains an iterator to output characters to. There is no guarantee
        ///    of what type LegacyOutputIterator is, so your code should not
        ///    depend it being a particular iterator type
        /// \returns std::basic_format_context<>::iterator. The iterator should
        ///   point to one past the last output character (e.g., where the next
        ///   character from whatever else is being added to the string should be inserted)
        auto format(const turtlelib::Twist2D & tw, auto & ctx) const {
            ctx.advance_to(format_to(ctx.out(), "<"));
            if (print_unit) {
                if (use_rad){
                    ctx.advance_to(double_fmt.format(tw.omega, ctx));
                    ctx.advance_to(format_to(ctx.out(), " [rad/s], "));
                }
                else {
                    ctx.advance_to(double_fmt.format(turtlelib::rad2deg(tw.omega), ctx));
                    ctx.advance_to(format_to(ctx.out(), " [deg/s], "));
                }
            }
            else {
                ctx.advance_to(double_fmt.format(tw.omega, ctx));
                ctx.advance_to(format_to(ctx.out(), ", "));
            }
            ctx.advance_to(double_fmt.format(tw.x, ctx));
            ctx.advance_to(format_to(ctx.out(), ", "));
            ctx.advance_to(double_fmt.format(tw.y, ctx));
            ctx.advance_to(format_to(ctx.out(), ">"));
            return ctx.out();
        }
};
#endif
