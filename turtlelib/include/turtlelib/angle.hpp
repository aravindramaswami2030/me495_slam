#ifndef TURTLELIB_ANGLE_HPP_INCLUDE_GUARD
#define TURTLELIB_ANGLE_HPP_INCLUDE_GUARD

/// \brief Functions for handling angles
/// NOTE: Include any needed header files here
#include<numbers>
#include<cstdlib>
#include<cmath>
namespace turtlelib
{
    /// \brief Approximately compare two floating-point numbers using
    ///        an absolute comparison
    /// \param d1 A number to compare
    /// \param d2 A second number to compare
    /// \param epsilon Absolute threshold required for equality
    /// \return true if abs(d1 - d2) < epsilon
    constexpr bool almost_equal(double d1, double d2, double epsilon=1.0e-12)
    {
        // HINT: This function must be implemented in the header file in order to be
        // used by other modules, because it is constexpr.
        // constexpr means that the function can be computed at compile time
        // if given compile-time constants as input, and therefore
        // it's definition must be visible in any compilation unit that uses it.
        return std::abs(d1 - d2) < epsilon;
    }

    /// \brief Convert degrees to radians
    /// \param deg Angle in degrees
    /// \returns The equivalent angle in radians
    constexpr double deg2rad(double deg)
    {
        // HINT: C++20 #include<numbers> defines standard values
        // for many mathematical constants. Prior to C++20 you
        // would need to define your own constant for pi.
        // You should use the standardized value now
        using std::numbers::pi;
        return deg*pi/180;
    }

    /// \brief Convert radians to degrees
    /// \param rad  Angle in radians
    /// \returns The equivalent angle in degrees
    constexpr double rad2deg(double rad)
    {
        using std::numbers::pi;
        return rad*180/pi;
    }

    /// \brief Wrap an angle to (-PI, PI]
    /// \param rad Angle in radians
    /// \return An equivalent angle the range (-PI, PI]
    constexpr double normalize_angle(double rad)
    {
        // NOTE: You will receive partial credit only if this function uses loops.
        using std::numbers::pi;
        auto n = static_cast<long>((rad + pi)/(2*pi));
        // correct when rad + pi is negative
        if ((rad < -pi)){
            n--;
        }
        auto norm_angle = rad - n * 2*pi;
        // wrap angle back to (-pi, pi]
        if (norm_angle <= -pi){
            norm_angle += 2*pi;
        }
        return norm_angle;
    }

    /// static_assertions test compile time assumptions.
    /// These tests can provide assurance that your code is correct at compile time!
    static_assert(almost_equal(0, 0), "is_zero failed");
    /// TASK: Write (at least) the following tests:
    /// 1. Compare two numbers where almost_equal is true or false depending on the epsilon argument
    ///    almost_equal(x, y, e1) == true
    ///    almost_equal(x, y, e2) == false
    static_assert(almost_equal(6.5, 7.3, 1), "large epsilon check failed");
    static_assert(!almost_equal(6.5, 7.3, 0.5), "small epsilon check failed");
    /// 2. Compare negative and positive numbers that should not be equal
    static_assert(!almost_equal(-5,5,1e-5), "correct for negative and positive numbers");
    /// 3. Compare negative and positive numbers that should be equal
    static_assert(almost_equal(-0.1,0.1,0.3), "negative and positive numbers that are equal");

    static_assert(almost_equal(deg2rad(0.0), 0.0), "deg2rad failed");
    /// TASK: Write at least 4 additional tests for deg2rad. Include at least one negative angle
    static_assert(almost_equal(deg2rad(180), std::numbers::pi), "deg2rad failed for 180");
    static_assert(almost_equal(deg2rad(-150), -5*std::numbers::pi/6), "deg2rad failed for -150");
    static_assert(almost_equal(deg2rad(30), std::numbers::pi/6), "deg2rad failed for 30");
    static_assert(almost_equal(deg2rad(-30), -std::numbers::pi/6), "deg2rad failed for -30");
    static_assert(almost_equal(deg2rad(60), std::numbers::pi/3), "deg2rad failed for 60");
    /// HINT: It helps to use angles where there is a simple known formula (e.g., 30 degrees)

    static_assert(almost_equal(rad2deg(0.0), 0.0), "rad2deg) failed");
    /// TASK: Write at least 4 additional tests for rad2deg. Include at least one negative angle
    static_assert(almost_equal(180, rad2deg(std::numbers::pi)), "rad2deg failed for pi");
    static_assert(almost_equal(-150, rad2deg(-5*std::numbers::pi/6)), "rad2deg failed for -5pi/6");
    static_assert(almost_equal(30, rad2deg(std::numbers::pi/6)), "red2deg failed for pi/6");
    static_assert(almost_equal(-30, rad2deg(-std::numbers::pi/6)), "rad2deg failed for -pi/6");
    static_assert(almost_equal(60, rad2deg(std::numbers::pi/3)), "rad2deg failed for pi/3");
    /// HINT: It helps to use angles where there is a simple known formula (e.g., 30 degrees)


    static_assert(almost_equal(normalize_angle(0.0), 0.0), "norm_angle failed");
    static_assert(almost_equal(normalize_angle(std::numbers::pi), std::numbers::pi), "norm_angle failed");
    static_assert(almost_equal(normalize_angle(-std::numbers::pi), std::numbers::pi), "norm_angle failed");
    /// Task: Write at least 8 additional tests for normalize_angle. This function is absolutely critical, so you want to get it right!
    /// Include at least once case  where the angle > 5.0*pi and one where the angle < -5.0*pi
    static_assert(almost_equal(normalize_angle(7 * std::numbers::pi),std::numbers::pi),"norm_angle failed with 7pi");
    static_assert(almost_equal(normalize_angle(-7 * std::numbers::pi),std::numbers::pi),"norm_angle failed with -7pi");
    static_assert(almost_equal(normalize_angle(11 * std::numbers::pi / 2),-std::numbers::pi / 2), "norm_angle failed with 11pi/2");
    static_assert(almost_equal(normalize_angle(-11 * std::numbers::pi / 2),std::numbers::pi / 2),"norm_angle failed with -11pi/2");

    /// Also include: pi, -pi, -pi/4.0, 3*pi/2, and -5*pi/2.
    static_assert(almost_equal(normalize_angle(-std::numbers::pi / 4.0),-std::numbers::pi / 4.0), "norm_angle failed with -pi/4");
    static_assert(almost_equal(normalize_angle(3 * std::numbers::pi / 2),-std::numbers::pi / 2),"norm_angle failed with 3pi/2");
    static_assert(almost_equal(normalize_angle(-5 * std::numbers::pi / 2),-std::numbers::pi / 2),"norm_angle failed with -5pi/2");

    /// Additional test cases to convince me my function is correct
    static_assert(almost_equal(normalize_angle(2 * std::numbers::pi),0.0),"norm_angle failed with 2pi");
    static_assert(almost_equal(normalize_angle(-2 * std::numbers::pi),0.0),"norm_angle failed with -2pi");
    static_assert(almost_equal(normalize_angle(5 * std::numbers::pi / 2),std::numbers::pi / 2),"norm_angle failed with 5pi/2");
    static_assert(almost_equal(normalize_angle(-3 * std::numbers::pi / 2),std::numbers::pi / 2),"norm_angle failed with -3pi/2");
    static_assert(almost_equal(normalize_angle(-std::numbers::pi / 4),-std::numbers::pi / 4),"norm_angle failed with -pi/4");
    static_assert(almost_equal(normalize_angle(std::numbers::pi - 1e-12),std::numbers::pi - 1e-12),"norm_angle failed near +pi");
    static_assert(almost_equal(normalize_angle(-std::numbers::pi + 1e-12),-std::numbers::pi + 1e-12),"norm_angle failed near -pi");
    static_assert(almost_equal(normalize_angle(1000 * std::numbers::pi),0.0),"norm_angle failed for 1000pi");
    static_assert(almost_equal(normalize_angle(-1001 * std::numbers::pi),std::numbers::pi),"norm_angle failed for -1000pi");
    static_assert(almost_equal(normalize_angle(1.0),1.0),"norm_angle failed with 1.0 rad");
    static_assert(almost_equal(normalize_angle(-1.0),-1.0),"norm_angle failed with -1.0 rad");
    static_assert(almost_equal(normalize_angle(1.0 + 2 * std::numbers::pi),1.0),"norm_angle failed with 1.0 + 2pi");
    static_assert(almost_equal(normalize_angle(-1.0 - 4 * std::numbers::pi),-1.0),"norm_angle failed with -1.0 - 4pi");
}
#endif
