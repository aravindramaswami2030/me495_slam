#include "turtlelib/circle_detection.hpp"
#include "turtlelib/geometry2d.hpp"
#include "vector"
#include "armadillo"
#include "cmath"
#include "utility"
#include "algorithm"

namespace turtlelib {
    std::vector<std::vector<Point2D>> cluster(const std::vector<float> & range, const std::vector<float> & bearing, double threshold){
        // lidar data to x and y coordinates
        auto pts = std::vector<Point2D>();
        for (size_t i = 0; i < range.size(); i++) {
            auto r = range.at(i);
            auto b = bearing.at(i);
            auto x = r * std::cos(b);
            auto y = r * std::sin(b);
            pts.push_back(Point2D(x, y));
        }
        if (pts.empty()) {
            return {};
        }
        // generate the clusters
        auto clusters = std::vector<std::vector<Point2D>>();
        auto curr_cluster = std::vector<Point2D> {Point2D{pts.at(0).x, pts.at(0).y}};
        for (size_t i = 1; i < pts.size(); i++){
            auto pt = pts.at(i);
            // compute distance to previous coordinate
            auto dist = std::sqrt((pt.x - curr_cluster.back().x)*(pt.x - curr_cluster.back().x) + (pt.y - curr_cluster.back().y)*(pt.y - curr_cluster.back().y));
            // add to cluster if difference is less than threshold 
            if (dist < threshold) {
                curr_cluster.push_back(pt);
            }
            // we have found a new cluster
            else {
                clusters.push_back(curr_cluster);
                curr_cluster.clear();
                curr_cluster.push_back(pt);
            }
        }
        clusters.push_back(curr_cluster);
        // check the last element to see if it should be added to the first cluster
        if (clusters.size() > 1) {
            // get references so we can modify the original vector
            auto & first = clusters.front();
            auto & last = clusters.back();
            auto dx = first.front().x - last.back().x;
            auto dy = first.front().y - last.back().y;
            auto dist = std::sqrt(dx*dx + dy*dy);
            if (dist < threshold) {
                // merge clusters
                first.insert(first.begin(), last.begin(), last.end());
                // remove the last cluster since it was merged
                clusters.pop_back();
            }
        }
        // prune clusters to remove any clusters with less than four elements
        std::erase_if(clusters, [](const std::vector<Point2D> & cl){ return cl.size() < 7; });

        // prune clusters to remove any non circle clusters
        std::erase_if(clusters, [&](const std::vector<Point2D> & cl){return !classify_circle(cl);});

        // return the pruned clusters
        return clusters;
    }

    std::vector<std::vector<double>> fit_circle(const std::vector<std::vector<Point2D>> & clusters) {
        // loop over each cluster (Method from this paper Ali Al-Sharadqah, Nikolai Chernov "Error analysis for circle fitting algorithms," Electronic Journal of Statistics, Electron. J. Statist. 3(none), 886-911, (2009) )
        auto circles = std::vector<std::vector<double>>();
        for (auto cl : clusters){
            // convert clusters to armadillo arrays
            auto n = cl.size();
            auto x_cluster = arma::vec(cl.size());
            auto y_cluster = arma::vec(cl.size());
            for (size_t i = 0; i < cl.size(); i++){
                x_cluster(static_cast<arma::uword>(i)) = cl.at(i).x;
                y_cluster(static_cast<arma::uword>(i)) = cl.at(i).y;
            }
            // compute the mean of each cluster 
            auto x_mean = arma::mean(x_cluster);
            auto y_mean = arma::mean(y_cluster);
            // shift the cluster 
            x_cluster = x_cluster - x_mean;
            y_cluster = y_cluster - y_mean;
            // compute z_i
            arma::vec z = x_cluster % x_cluster + y_cluster % y_cluster;
            // compute mean of z
            auto z_mean = arma::mean(z);
            // form data matrix 
            arma::Mat<double> Z = arma::join_rows(z, x_cluster, y_cluster, arma::ones(n));
            // form moment matrix
            arma::Mat<double> M = 1/n * arma::trans(Z) * Z;
            // form constraint matrix H
            arma::Mat<double> H = arma::eye(4, 4);
            H(0, 0) = 8*z_mean;
            H(0, 3) = 2;
            H(3, 0) = 2;
            H(3, 3) = 0;
            // compute H.inv()
            arma::Mat<double> H_inv = arma::eye(4, 4);
            H_inv(0, 0) = 0.0;
            H_inv(0, 3) = -0.5;
            H_inv(3, 0) = -0.5;
            H_inv(3, 3) = -2*z_mean;
            // compute SVD
            arma::mat U;
            arma::vec S; 
            arma::mat V;
            // Compute full SVD: A = U * diagmat(S) * V.t()
            bool success = arma::svd(U, S, V, Z);
            arma::vec A;
            if(success) {
                if (S(3) < 1e-12){
                    A = V.col(3);
                }
                else {
                    arma::Mat<double> Y = V * arma::diagmat(S) * arma::trans(V);
                    arma::Mat<double> Q = Y * H_inv * Y;
                    // compute eigenvalues and eigenvectors of Q
                    arma::vec eigval; // these are in ascending order
                    arma::Mat<double> eigvec;
                    arma::eig_sym(eigval, eigvec, Q);
                    // find minimum positive eigenvalue
                    for (arma::uword i = 0; i < eigval.n_elem; i++) {
                        if (eigval(i) > 0.0) {
                            A = arma::solve(Y, eigvec.col(i));
                            break;
                        }
                    }
                }
            } 
            else {
                continue;
            }
            // get circle coordinates
            auto a = -A(1)/(2*A(0)) + x_mean;
            auto b = -A(2)/(2*A(0)) + y_mean;
            auto R = std::sqrt((A(1)*A(1) + A(2)*A(2) - 4*A(0)*A(3))/(4*A(0)*A(0)));
            // reject clusters that are too big in radius (helps avoid detecting the boundaries)
            if (abs(R - 0.038) >= 0.3*0.038){
                continue;
            }
            // append it to the list of circles
            std::vector<double> circle = {a, b, R};
            circles.push_back(circle);
        }
        return circles;
    }


    bool classify_circle(const std::vector<Point2D> & cluster) {
        auto p1 = cluster.front();
        auto p2 = cluster.back();
        auto width = turtlelib::magnitude(p2 - p1);
        // reject clusters that are too small or too big (helps avoid detecting the walls)
        if (width < min_cluster_width || width > max_cluster_width){
            return false;
        }
        auto angles = arma::vec(cluster.size()-2);
        // skip 1st and last points
        for (size_t i = 1; i + 1 < cluster.size(); i++){
            auto v1 = p1 - cluster.at(i);
            auto v2 = p2 - cluster.at(i);
            auto angle = turtlelib::angle(v1,v2);
            angles(i-1) = angle;
        }
        // compute mean and standard deviation
        auto mean = arma::mean(angles);
        auto std = arma::stddev(angles);
        // reject if mean and std are off
        return (std < 0.25) && (mean >= 1.0 && mean <= 2.8);

    }
}