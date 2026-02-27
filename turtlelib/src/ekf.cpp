#include "turtlelib/ekf.hpp"
#include "vector"
#include "turtlelib/se2d.hpp"
#include "armadillo"
#include "cmath"
#include "turtlelib/angle.hpp"

namespace turtlelib {

    EKFSLAM::EKFSLAM(const arma::vec & x_init, const arma::Mat<double> & Q_init, const arma::Mat<double> & R_init, int num_landmarks) {
        N = num_landmarks;
    };

    void EKFSLAM::predict(const turtlelib::Twist2D & twist) {
        auto A = A_t(twist);
        g(twist);
        sigma = A * sigma * arma::trans(A) + Q;
    };

    void EKFSLAM::update (double range, double bearing, int j) {
        
    };

    void EKFSLAM::iterate(const turtlelib::Twist2D & twist, double range, double bearing, int j) {

    };

    arma::Mat<double> EKFSLAM::A_t (const turtlelib::Twist2D & twist) {
        // slam.pdf eq 9 - 10
        if (std::abs(twist.omega) <= 1e-7){
            A_rhs(0,1) = -twist.x*std::sin(x(0));
            A_rhs(0,2) = twist.x*std::cos(x(1));
        }
        else {
            A_rhs(0,1) = (-twist.x/twist.omega) * std::cos(x(0)) + (twist.x/twist.omega) * std::cos(x(0) + twist.omega);
            A_rhs(0,2) = (-twist.x/twist.omega) * std::sin(x(0)) + (twist.x/twist.omega) * std::sin(x(0) + twist.omega);
        }
        return I + A_rhs;
    };

    arma::Mat<double> EKFSLAM::H_j (int j) {
        // zero out H matrix
        H.zeros();
        // compute dx, dy, d for given landmark slam.pdf eq 16 - 18
        auto landmark = get_landmark(j);
        auto dx = landmark(0) - x(1);
        auto dy = landmark(1) - x(2);
        auto d = dx * dx + dy * dy;
        double sqrt_d = std::sqrt(d);

        // Robot block (cols 0,1,2)
        H(0,0) = 0.0;
        H(0,1) = -dx / sqrt_d;
        H(0,2) = -dy / sqrt_d;

        H(1,0) = -1.0;
        H(1,1) =  dy / d;
        H(1,2) = -dx / d;

        // Landmark j block
        int lm_index = 2*j + 1;
        H(0, lm_index)     =  dx / sqrt_d;
        H(0, lm_index + 1) =  dy / sqrt_d;
        H(1, lm_index)     = -dy / d;
        H(1, lm_index + 1) =  dx / d;

        return H;
    };

    arma::vec EKFSLAM::get_landmark(int j) const {
        return x.subvec(2*j + 1, 2*j + 2);
    }

    void EKFSLAM::g(const turtlelib::Twist2D & twist) {
        auto dx = arma::vec {2.0*N + 3};
        // slam.pdf eq 4 - 7
        // zero rotational velocity 
        if (std::abs(twist.omega) <= 1e-7) {
            dx(1) = twist.x*std::cos(x(0));
            dx(2) = twist.x*std::sin(x(0));
        }
        // non zero rotational velocity
        else {
            dx(0) = twist.omega;
            dx(1) = (-twist.x/twist.omega) * std::sin(x(0)) + (twist.x/twist.omega) * std::sin(x(0) + twist.omega);
            dx(2) = (twist.x/twist.omega) * std::cos(x(0)) - (twist.x/twist.omega) * std::cos(x(0) + twist.omega);
        }
        this -> x =  this -> x + dx;
        turtlelib::normalize_angle(x(0));
    };


    arma::vec EKFSLAM::h(int j) const {
        // slam.pdf eq 14
        // get the landmark coordinates
        auto landmark = get_landmark(j);
        // compute range and bearing measurements
        auto z_rb = arma::vec {2};
        auto dx = landmark(0) - x(1);
        auto dy = landmark(1) - x(2);
        z_rb(0) = std::sqrt(dx * dx + dy * dy);
        z_rb(1) = turtlelib::normalize_angle(std::atan2(dy, dx) - x(0));
        return z_rb;
    };


}