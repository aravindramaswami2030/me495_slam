#include "turtlelib/geometry2d.hpp"
#include "turtlelib/se2d.hpp"
#include "turtlelib/angle.hpp"
#include<cmath>
#include<iostream>
#include<stdexcept>
#include<string>

namespace turtlelib {

    Vector2D & Vector2D::operator+=(const Vector2D & rhs){
        x += rhs.x;
        y += rhs.y;
        return *this;
    }

    Vector2D & Vector2D::operator-=(const Vector2D & rhs){
        x -= rhs.x;
        y -= rhs.y;
        return *this;
    }

    Vector2D & Vector2D::operator*=(const double scalar){
        x *= scalar;
        y *= scalar;
        return *this;
    }

    double dot(const Vector2D & v1, const Vector2D & v2) {
        return (v1.x * v2.x + v1.y * v2.y);
    }

    double magnitude(const Vector2D & v) {
        return std::sqrt((v.x * v.x) + (v.y * v.y));
    }

    double angle(const Vector2D & v1, const Vector2D & v2) {
        auto cos_angle = dot(v1,v2)/(magnitude(v1)*magnitude(v2));
        auto angle = std::acos(cos_angle);
        return angle;
    }

    Vector2D operator+(Vector2D lhs, const Vector2D & rhs) {
        return lhs += rhs;
    }

    Vector2D operator-(Vector2D lhs, const Vector2D & rhs) {
        return lhs -= rhs;
    }

    Vector2D operator*(Vector2D lhs, const double scalar) {
        return lhs *= scalar;
    }

    // implementing Trans2D Class
    Transform2D::Transform2D() { 
        v_trans = Vector2D(0,0);
        v_rot = 0.0;
    }

    Transform2D::Transform2D(Vector2D trans) { 
        v_trans = trans;
        v_rot = 0.0;
    }

    Transform2D::Transform2D(double radians) {
        v_trans = Vector2D(0,0);
        v_rot = normalize_angle(radians);
    }

    Transform2D::Transform2D(Vector2D trans, double radians){ 
        v_trans = trans;
        v_rot = normalize_angle(radians);
    }

    Point2D Transform2D::operator()(Point2D p) const {
        auto new_p_x = p.x * std::cos(v_rot) - p.y * std::sin(v_rot) + v_trans.x;
        auto new_p_y = p.x * std::sin(v_rot) + p.y * std::cos(v_rot) + v_trans.y;
        auto new_point = Point2D (new_p_x, new_p_y);
        return new_point;
    }

    Vector2D Transform2D::operator()(Vector2D v) const { 
        auto new_v_x = v.x * std::cos(v_rot) - v.y * std::sin(v_rot);
        auto new_v_y = v.x * std::sin(v_rot) + v.y * std::cos(v_rot);
        auto new_vector = Vector2D (new_v_x, new_v_y);
        return new_vector;

    }
 
    Twist2D Transform2D::operator()(Twist2D v) const {
        auto new_w = v.omega;
        auto new_vel_x = v_trans.y * v.omega + v.x * std::cos(v_rot) - v.y * std::sin(v_rot);
        auto new_vel_y = -v_trans.x * v.omega + v.x * std::sin(v_rot) + v.y * std::cos(v_rot);
        auto new_twist = Twist2D (new_w, new_vel_x, new_vel_y);
        return new_twist;
    }

    Transform2D Transform2D::inv() const {
        auto new_rot = -v_rot;
        auto new_trans_x = -v_trans.x * std::cos(v_rot) - v_trans.y * std::sin(v_rot);
        auto new_trans_y = -v_trans.y * std::cos(v_rot) + v_trans.x * std::sin(v_rot);
        auto new_vec2d = Vector2D (new_trans_x, new_trans_y);
        auto new_transform = Transform2D (new_vec2d, new_rot);
        return new_transform;
    }

    Transform2D & Transform2D::operator*=(const Transform2D & rhs) { 
        auto o_rot = v_rot; // store old value of the rotation
        v_rot = normalize_angle(rhs.rotation() + v_rot);
        v_trans.x =  rhs.v_trans.x * std::cos(o_rot) - rhs.v_trans.y * std::sin(o_rot) + v_trans.x;
        v_trans.y = rhs.v_trans.x * std::sin(o_rot) +  rhs.v_trans.y * std::cos(o_rot) + v_trans.y;
        return *this;
    }

    Vector2D Transform2D::translation() const { 
        return v_trans;
    }

    double Transform2D::rotation() const { 
        return v_rot;
    }

    // implementing *= between two frames
    Transform2D operator*(Transform2D lhs, const Transform2D & rhs) { 
        lhs *= rhs;
        return lhs;
    }

    Transform2D integrate_twist(Twist2D tw) {
        // zero rotation case
        if (tw.omega == 0) {
            return Transform2D(Vector2D(tw.x, tw.y));
        }
        // non zero rotation
        else {
            auto y_s = - tw.x/tw.omega;
            auto x_s = tw.y/tw.omega;
            auto T_sb = Transform2D(Vector2D(x_s, y_s));
            auto T_ssp = Transform2D(Vector2D(tw.omega));
            return T_sb.inv() * T_ssp * T_sb;
        }
     }

    // implementing istream functions
    std::istream & operator>>(std::istream & is, Twist2D & tw) {
        is >> std::ws;
        std::string unit;
        auto has_unit = false;
        auto temp_w = 0.0;
        auto temp_x = 0.0;
        auto temp_y = 0.0;
        if ((is.peek() == '<')){
            is.get();
            if (!(is >> temp_w)) {
                return is;
            }
            is >> std::ws; 
            // units were specified
            if ((is.peek() == '[')){
                char comma1,bracket1,bracket2;
                is >> bracket1 >> unit >> temp_x >> comma1 >> temp_y >> bracket2;
                if (!is || (bracket1 != '[') || (bracket2 != '>') || (comma1 != ',')){
                    is.setstate(std::ios::failbit);
                    return is;
                }
                has_unit = true;
            }
            // no unit specified
            else{
                char comma1,comma2,bracket1;
                is >> comma1 >> temp_x >> comma2 >> temp_y >> bracket1;
                if (!is || (comma1 != ',') || (comma2 != ',') || (bracket1 != '>')){
                    is.setstate(std::ios::failbit);
                    return is;
                }
            }

        }
        else {
            if (!(is >> temp_w)) {
                is.setstate(std::ios::failbit);
                return is;
            }
            is >> std::ws;
            //unit specified
            if ((is.peek() == '[')){
                char bracket1;
                is >> bracket1 >> unit >> temp_x >> temp_y;
                if (!is || (bracket1 != '[')){
                    is.setstate(std::ios::failbit);
                    return is;
                }
                has_unit = true;
            }
            // no unit specified
            else{
                if (!(is >> temp_x >> temp_y)){
                    is.setstate(std::ios::failbit);
                    return is;
                }
            }
        }
        // change degrees to radians if valid unit was inputted
        if (has_unit && (unit[0] != 'r') && (unit[0] != 'd')){
            is.setstate(std::ios::failbit);
            return is;
        }
        if (has_unit && unit[0] == 'd'){
            temp_w = deg2rad(temp_w);
        }
        if (!is.fail()){
            tw.omega = temp_w;
            tw.x = temp_x;
            tw.y = temp_y;
        }
        return is;
    }

    std::istream & operator>>(std::istream & is, Transform2D & tf){
        is >> std::ws;
        std::string unit;
        auto has_unit = false;
        auto temp_w = 0.0;
        auto temp_x = 0.0;
        auto temp_y = 0.0;
        if ((is.peek() == '{')){
            is.get();
            if (!(is >> temp_w)) {
                return is;
            }
            is >> std::ws; 
            // units were specified
            if ((is.peek() == '[')){
                char comma1,bracket1,bracket2;
                is >> bracket1 >> unit >> temp_x >> comma1 >> temp_y >> bracket2;
                if (!is || (bracket1 != '[') || (bracket2 != '}') || (comma1 != ',')){
                    is.setstate(std::ios::failbit);
                    return is;
                }
                has_unit = true;
            }
            // no unit specified
            else{
                char comma1,comma2,bracket1;
                is >> comma1 >> temp_x >> comma2 >> temp_y >> bracket1;
                if (!is || (comma1 != ',') || (comma2 != ',') || (bracket1 != '}')){
                    is.setstate(std::ios::failbit);
                    return is;
                }
            }

        }
        else {
            if (!(is >> temp_w)) {
                is.setstate(std::ios::failbit);
                return is;
            }
            is >> std::ws;
            //unit specified
            if ((is.peek() == '[')){
                char bracket1;
                is >> bracket1 >> unit >> temp_x >> temp_y;
                if (!is || (bracket1 != '[')){
                    is.setstate(std::ios::failbit);
                    return is;
                }
                has_unit = true;
            }
            // no unit specified
            else{
                if (!(is >> temp_x >> temp_y)){
                    is.setstate(std::ios::failbit);
                    return is;
                }
            }
        }
        // change degrees to radians if valid unit was inputted
        if (has_unit && (unit[0] != 'r') && (unit[0] != 'd')){
            is.setstate(std::ios::failbit);
            return is;
        }
        if (has_unit && unit[0] == 'd'){
            temp_w = deg2rad(temp_w);
        }
        if (!is.fail()){
            auto vec_trans = Vector2D(temp_x, temp_y);
            tf = Transform2D (vec_trans, temp_w);
        }
        return is;
    }
}