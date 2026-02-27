#ifndef TURTLELIB_EKF_INCLUDE_GUARD_HPP
#define TURTLELIB_EKF_INCLUDE_GUARD_HPP
/// \file
/// \brief Class for ekf slam implementation

#include "armadillo"
#include "turtlelib/se2d.hpp"
#include "vector"

namespace turtlelib {
    class EKFSLAM {

        public:
            EKFSLAM(const arma::vec & x_init, const arma::Mat<double> & Q_init, const arma::Mat<double> & R_init, int num_landmarks);

            void predict (const turtlelib::Twist2D & twist);

            void update (double range, double bearing, int j);

            void iterate(const turtlelib::Twist2D & twist, double range, double bearing, int j);
        
        private:

            int N;
            
            arma::vec x;
            
            arma::Mat<double> sigma;

            const arma::Mat<double> Q;

            const arma::Mat<double> R;

            arma::Mat<double> A_rhs = arma::mat {2.0*N + 3, 2.0*N + 3, arma::fill::zeros};

            arma::Mat<double> I = arma::mat {2.0*N + 3, 2.0*N + 3, arma::fill::eye};

            arma::Mat<double> H = arma::mat {2.0, 2.0*N + 3, arma::fill::zeros};

            std::vector<int> landmark_ids;

            arma::Mat<double> A_t (const turtlelib::Twist2D & twist);

            arma::Mat<double> H_j (int j);

            arma::vec get_landmark(int j) const;

            void g(const turtlelib::Twist2D & twist);

            arma::vec h(int j) const;

    };
}

#endif