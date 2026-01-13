#include "turtlelib/geometry2d.hpp"
#include<cmath>
#include<iostream>
#include<stdexcept>
namespace turtlelib {
    Vector2D operator-(const Point2D & head, const Point2D & tail){
        return {head.x - tail.x, head.y - tail.y};
    }

    Point2D operator+(const Point2D & tail, const Vector2D & disp) {
        return {tail.x + disp.x, tail.y + disp.y};
    }

    Vector2D normalize(Vector2D in) {
        auto mag = std::sqrt(in.x * in.x + in.y * in.y);
        if (in.x == 0.0 && in.y == 0.0){
            throw std::invalid_argument("Cannot input zero vecto for normalization");
        }
        return {in.x/mag, in.y/mag};
    }

    std::ostream & operator<<(std::ostream & os, const Vector2D & v) {
        return os << "[" << v.x << ", " << v.y << "]";
    }

    std::istream & operator>>(std::istream & is, Point2D & p) {
        is >> std::ws; // remove all whitespace before input
        if (is.peek() == '('){
            is.get(); // remove ( from the stream
            if(!(is >> p.x)){
                return is;
            }
            is >> std::ws; // remove whitespace before ,
            if (!(is.peek() == ',')){
                // ############################ Begin_Citation [2] ############################
                is.setstate(std::ios::failbit);
                // ############################ End_Citation [2]  #############################
                return is;
            }
            is.get(); // remove , from the stream
            if(!(is >> p.y)){
                return is;
            }
            is >> std::ws;
            if (!(is.get() == ')')){
                // ############################ Begin_Citation [2] ############################
                is.setstate(std::ios::failbit);
                // ############################ End_Citation [2]  #############################
                return is;
            }
        }
        else {
            auto comma = ',';
            is >> p.x >> comma >> p.y;
        }
        return is;
    }

    std::istream & operator>>(std::istream & is, Vector2D & v) {
        is >> std::ws; // remove all whitespace before input
        if (is.peek() == '['){
            is.get(); // remove [ from the stream
            if(!(is >> v.x)){
                return is;
            }
            is >> std::ws; // remove whitespace before ,
            if (!(is.peek() == ',')){
                // ############################ Begin_Citation [2] ############################
                is.setstate(std::ios::failbit);
                // ############################ End_Citation [2]  #############################
                return is;
            }
            is.get(); // remove , from the stream
            if(!(is >> v.y)){
                return is;
            }
            is >> std::ws;
            if (!(is.get() == ']')){
                // ############################ Begin_Citation [2] ############################
                is.setstate(std::ios::failbit);
                // ############################ End_Citation [2]  #############################
                return is;
            }
        }
        else {
            auto comma = ',';
            is >> v.x >> comma >> v.y;
        }
        return is;
    }
}