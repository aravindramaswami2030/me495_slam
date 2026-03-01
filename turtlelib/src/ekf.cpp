#include "turtlelib/ekf.hpp"
#include "vector"
#include "turtlelib/se2d.hpp"
#include "armadillo"
#include "cmath"
#include "turtlelib/angle.hpp"
#include "print"

namespace turtlelib {
    EKFSLAM::EKFSLAM(int num_landmarks, const arma::mat & Q_init,const arma::mat & R_init): 
    N(num_landmarks),
    new_landmark_index(3),
    x(2*N + 3, arma::fill::zeros),
    sigma(2*N + 3, 2*N + 3, arma::fill::zeros),
    Q(2*N + 3, 2*N + 3, arma::fill::zeros),
    R(R_init),
    A_rhs(2*N + 3, 2*N + 3, arma::fill::zeros),
    I(2*N + 3, 2*N + 3, arma::fill::eye),
    H(2, 2*N + 3, arma::fill::zeros)
    {
        sigma.submat(3,3, 2*N+2, 2*N+2) = arma::eye<arma::mat>(2*N, 2*N) * 1e6;
        Q.submat(0,0,2,2) = Q_init;
        landmark_ids.clear();
    };

    EKFSLAM::EKFSLAM(int num_landmarks, const arma::vec & x_init, const arma::mat & sigma_init,  const arma::mat & Q_init, const arma::mat & R_init):
    N(num_landmarks),
    new_landmark_index(3),
    x(x_init),
    sigma(sigma_init),
    Q(Q_init),
    R(R_init),
    A_rhs(2*N + 3, 2*N + 3, arma::fill::zeros),
    I(2*N + 3, 2*N + 3, arma::fill::eye),
    H(2, 2*N + 3, arma::fill::zeros)
    {
        landmark_ids.clear();
    }

    void EKFSLAM::predict(const turtlelib::Twist2D & twist) {
        auto A = A_t(twist);
        g(twist);
        sigma = A * sigma * arma::trans(A) + Q;
    };

    void EKFSLAM::update (double range, double bearing, int landmark_id) {
        // this is based on slam.pdf eq 23 - 28
        // check for new landmark
        auto j = find_landmark(landmark_id);
        // found a new landmark, must initialize it into the state vector
        if (j == -1) {
            initialize_landmark(landmark_id, range, bearing);
        }
        // find index of landmark (starting from 1), so 1st landmark, 2nd,  ... 
        j = find_landmark(landmark_id);
        // update H 
        H_j(j);
        // compute theoretical measurement to this landmark
        auto z_th = h(j);
        // compute kalman gain 
        arma::Mat<double> K = sigma * arma::trans(H) * arma::inv(H * sigma * arma::trans(H) + R);
        // compute state update by comparing actual and theoretical landmark measurements
        auto z_meas = arma::vec{range, bearing};
        arma::vec inn = z_meas - z_th;
        inn(1) = turtlelib::normalize_angle(inn(1));
        x = x + K*(inn);
        // update covariance
        sigma = (I - K * H) * sigma;
    };

    arma::vec EKFSLAM::state_estimate() const {
        return x;
    };

    arma::Mat<double> EKFSLAM::covariance() const {
        return sigma;
    }

    arma::vec EKFSLAM::landmarks() const {
        if (new_landmark_index <= 4){
            return {-1};
        } 
        return x.subvec(3, new_landmark_index-1);
    };

    arma::Mat<double> EKFSLAM::A_t (const turtlelib::Twist2D & twist) {
        // slam.pdf eq 9 - 10
        A_rhs.zeros();
        if (std::abs(twist.omega) <= 1e-7){
            A_rhs(1,0) = -twist.x*std::sin(x(0));
            A_rhs(2,0) = twist.x*std::cos(x(0));
        }
        else {
            A_rhs(1,0) = (-twist.x/twist.omega) * std::cos(x(0)) + (twist.x/twist.omega) * std::cos(x(0) + twist.omega);
            A_rhs(2,0) = (-twist.x/twist.omega) * std::sin(x(0)) + (twist.x/twist.omega) * std::sin(x(0) + twist.omega);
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

    double EKFSLAM::landmark_index() const {
        return new_landmark_index;
    }

    arma::vec EKFSLAM::get_landmark(int j) const {
        return x.subvec(2*j + 1, 2*j + 2);
    }

    void EKFSLAM::g(const turtlelib::Twist2D & twist) {
        arma::vec dx = arma::zeros<arma::vec>(2*N + 3);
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
        x =  x + dx;
        x(0) = turtlelib::normalize_angle(x(0));
    };


    arma::vec EKFSLAM::h(int j) const {
        // slam.pdf eq 14
        // get the landmark coordinates
        auto landmark = get_landmark(j);
        // compute range and bearing measurements
        auto z_rb = arma::vec(2);
        auto dx = landmark(0) - x(1);
        auto dy = landmark(1) - x(2);
        z_rb(0) = std::sqrt(dx * dx + dy * dy);
        z_rb(1) = turtlelib::normalize_angle(std::atan2(dy, dx) - x(0));
        return z_rb;
    };

    int EKFSLAM::find_landmark(int landmark_id) const {
        for (unsigned int i = 0; i < landmark_ids.size(); i++) {
            if (landmark_ids.at(i) == landmark_id) {
                return i + 1;
            }
        }
        return -1;
    }

    void EKFSLAM::initialize_landmark(int landmark_id, double range, double bearing) {
        auto mx = x(1) + range * std::cos(bearing + x(0));
        auto my = x(2) + range * std::sin(bearing + x(0));
        landmark_ids.push_back(landmark_id);
        x(new_landmark_index) = mx;
        x(new_landmark_index + 1) = my;
        new_landmark_index += 2;
    }

}