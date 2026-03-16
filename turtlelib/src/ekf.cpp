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
        sigma.submat(0,0,2,2) = arma::eye<arma::mat>(3, 3) * 1e-3;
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
        int j;
        // perform data association (if landmark_id is -1, assumed for all random measurements)
        if (landmark_id == -1) {
            j = associate_measurement(range, bearing);
            // this is only a candidate, so don't incorporate it into the update step
            if (j == -2) {
                return;
            }
            if (j == -1){
                if (static_cast<int>(landmark_ids.size()) >= N) {
                    return;
                }
                int new_id = landmark_ids.size() + 1;
                initialize_landmark(new_id, range, bearing);
                j = landmark_ids.size();
                return;
            }
        }
        // rest of the code performs normally (since data association just updates this)
        else {
            // check for new landmark
            j = find_landmark(landmark_id);
            // found a new landmark, must initialize it into the state vector
            if (j == -1) {
                initialize_landmark(landmark_id, range, bearing);
                // find index of landmark (starting from 1), so 1st landmark, 2nd,  ... 
                j = find_landmark(landmark_id);
            }
        }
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
        // find landmark index (j) given a landmark id (which can be anything)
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
        int j = landmark_ids.size();
        // initialize new landmark covariance
        auto Gx = arma::Mat<double>(2,3, arma::fill::zeros);
        Gx(0,0) = -range*std::sin(x(0) + bearing);
        Gx(1,0) = range*std::cos(x(0) + bearing);
        Gx(0,1) = 1;
        Gx(1,2) = 1;
        auto Gz = arma::Mat<double>{{std::cos(x(0) + bearing), -range*std::sin(x(0) + bearing)},
                                    {std::sin(x(0) + bearing), range*std::cos(x(0) + bearing)}};

        arma::mat P_xl = sigma.cols(0,2) * Gx.t();
        arma::mat P_rr = sigma.submat(0,0,2,2);
        arma::mat P_ll = Gx * P_rr * Gx.t() + Gz * R * Gz.t();
        int idx = 2*j + 1;
        sigma.submat(0, idx, sigma.n_rows-1, idx+1) = P_xl;
        sigma.submat(idx, 0, idx+1, sigma.n_cols-1) = P_xl.t();
        sigma.submat(idx, idx, idx+1, idx+1) = P_ll;
        
        x(new_landmark_index) = mx;
        x(new_landmark_index + 1) = my;
        new_landmark_index += 2;
    }

    int EKFSLAM::associate_measurement(double range, double bearing) {
        auto z_i = arma::vec (2);
        z_i(0) = range;
        z_i(1) = bearing;
        auto d_min = std::numeric_limits<double>::infinity();
        auto l_min = -1;
        for (size_t i = 1; i <= landmark_ids.size(); i++) {
            auto H_k = H_j(i);
            auto psi_k = H_k * sigma * arma::trans(H_k) + R;
            if (!psi_k.is_finite()) {
                continue;
            }
            auto z_hat_k = h(i);
            arma::vec diff = z_i - z_hat_k;
            diff(1) = normalize_angle(diff(1));
            arma::vec solved;
            if (!arma::solve(solved, psi_k, diff)) {
                continue;
            }
            auto d_k = arma::as_scalar(diff.t() * solved);
            if (d_k < d_min) {
                d_min = d_k;
                l_min = static_cast<int>(i);
            }
        }
        // return index to existing landmark if it is close enough
        if (d_min < assoc_threshold){
            return l_min;
        }
        // check if this measurement corresponds to one of our proposed candidates
        for (auto it = candidates.begin(); it != candidates.end(); ++it) {
            double dr = it->range - range;
            double db = normalize_angle(it->bearing - bearing);
            if (std::sqrt(dr*dr + db*db) < candidate_merge_dist) {
                it->range = 0.5*(it->range + range);
                it->bearing = normalize_angle(0.5*(it->bearing + bearing));
                it->count++;
                // erase the candidate since we are going to add it into the ekf state vector
                if (it->count >= confirm_threshold) {
                    candidates.erase(it);
                    return -1;
                }
                return -2;
            }
        }

        // create a new candidate measurement
        candidates.push_back({range, bearing, 1});
        return -2;
    }

}