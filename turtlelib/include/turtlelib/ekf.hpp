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

            EKFSLAM(int num_landmarks, const arma::Mat<double> & Q_init, const arma::Mat<double> & R_init);

            EKFSLAM(int num_landmarks, const arma::vec & x_init, const arma::Mat<double> & sigma_init, const arma::Mat<double> & Q_init, const arma::Mat<double> & R_init);

            void predict (const turtlelib::Twist2D & twist);

            void update (double range, double bearing, int landmark_id);

            arma::vec state_estimate() const;

            arma::Mat<double> covariance() const;

            arma::vec landmarks() const;

            double landmark_index() const;
        
        private:

            const int N;

            int new_landmark_index;
            
            arma::vec x;
            
            arma::Mat<double> sigma;

            arma::Mat<double> Q;

            arma::Mat<double> R;

            arma::Mat<double> A_rhs;

            const arma::Mat<double> I;

            arma::Mat<double> H;

            std::vector<int> landmark_ids;

            arma::Mat<double> A_t (const turtlelib::Twist2D & twist);

            arma::Mat<double> H_j (int j);

            arma::vec get_landmark(int j) const;

            void g(const turtlelib::Twist2D & twist);

            arma::vec h(int j) const;

            void initialize_landmark(int landmark_id, double range, double bearing);

            int find_landmark(int j) const;
    
    };
}

#endif