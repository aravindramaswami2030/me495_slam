#ifndef TURTLELIB_EKF_INCLUDE_GUARD_HPP
#define TURTLELIB_EKF_INCLUDE_GUARD_HPP
/// \file
/// \brief Class for ekf slam implementation

#include "armadillo"
#include "turtlelib/se2d.hpp"
#include "vector"

namespace turtlelib {

    struct Candidate {
        double range;
        double bearing;
        int count;
    };

    class EKFSLAM {

        public:
            /// \brief Initialize 2d EKF SLAM filer with zero initial state.
            /// Initializes the state vector and covariance matrix for a SLAM problem
            /// with a specified maximum number of landmarks. The robot pose covariance is initialized
            /// to zero and landmark covariances are set to a large value to indicate
            /// high initial uncertainty.
            ///
            /// \param num_landmarks Maximum number of landmarks in the map
            /// \param Q_init 3 x 3 Process noise covariance matrix for the robot. This will be broadened to (2*num_landmarks + 3 x 2*num_landmarks + 3) during initialization. 
            /// \param R_init 2 x 2 Measurement noise covariance matrix 
            EKFSLAM(int num_landmarks, const arma::Mat<double> & Q_init, const arma::Mat<double> & R_init);

            /// \brief Construct a 2d EKF-SLAM with user-defined initial state. This gives full control over sigma and Q, if 
            /// you want to set them to differnt values for the landmarks. For example, if you wanted to set the robot covariance to 
            /// a non zero initial value. 
            /// \param num_landmarks Maximum number of landmarks in the map 
            /// \param x_init Initial state vector (must have a length of 3)
            /// \param sigma_init Initial covariance matrix (must be 2*num_landmarks + 3 x 2*num_landmarks + 3)
            /// \param Q_init Process noise covariance matrix (must be 2*num_landmarks + 3 x 2*num_landmarks + 3)
            /// \param R_init Measurement noise covariance matrix (must be 2 x 2) for range and bearing sensor
            EKFSLAM(int num_landmarks, const arma::vec & x_init, const arma::Mat<double> & sigma_init, const arma::Mat<double> & Q_init, const arma::Mat<double> & R_init);

            /// \brief Perform the EKF prediction step.
            /// \param twist twist supplied as the control input
            void predict (const turtlelib::Twist2D & twist);

            /// \brief Perform the EKF correction step for a landmark observation.
            /// If the landmark has not been previously observed,
            /// it is initialized and added to the state vector.
            /// \param range Measured range to the landmark
            /// \param bearing Measured bearing to the landmark (radians)
            /// \param landmark_id Unique identifier for the landmark
            void update (double range, double bearing, int landmark_id);

            /// \brief Get the current state estimate.
            /// The state vector contains:
            /// Robot pose (theta, x, y)
            /// Landmark positions (mx1, my1, mx2, my2, ...)
            ///
            /// \return The full state estimate vector
            arma::vec state_estimate() const;


            /// \brief Get the current state covariance matrix.
            ///
            /// \return The full covariance matrix
            arma::Mat<double> covariance() const;

            /// \brief Get the currently initialized landmark positions.
            /// Returns a subvector of the state containing only the
            /// initialized landmark coordinates.
            ///
            /// \return Vector of landmark positions, or {-1} if none exist
            arma::vec landmarks() const;
        
        private:

            const int N; // maximum number of landmarks

            int new_landmark_index; // index of currently empty landmark spot

            const double assoc_threshold = 5.99; // chi square threshold
            
            arma::vec x; // combined state and landmark estimate
            
            arma::Mat<double> sigma; // covariance

            arma::Mat<double> Q; // process noise covariance

            arma::Mat<double> R; // sensor noise covariance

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

            int associate_measurement(double range, double bearing);

            std::vector<Candidate> candidates;
            const int confirm_threshold = 5;
            const double candidate_merge_dist = 0.1;
    };
}

#endif