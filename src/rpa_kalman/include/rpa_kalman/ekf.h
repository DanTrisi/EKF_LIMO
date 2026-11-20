#pragma once
#include <Eigen/Dense>

//   _______  _______ _____ _   _ ____  _____ ____  
//  | ____\ \/ /_   _| ____| \ | |  _ \| ____|  _ \ 
//  |  _|  \  /  | | |  _| |  \| | | | |  _| | | | |
//  | |___ /  \  | | | |___| |\  | |_| | |___| |_| |
//  |_____/_/\_\ |_| |_____|_| \_|____/|_____|____/ 
                                                 
//   _  __    _    _     __  __    _    
//  | |/ /   / \  | |   |  \/  |  / \   
//  | ' /   / _ \ | |   | |\/| | / _ \  
//  | . \  / ___ \| |___| |  | |/ ___ \ 
//  |_|\_\/_/   \_\_____|_|  |_/_/   \_\
                                     
//   _____ ___ _   _____ _____ ____  
//  |  ___|_ _| | |_   _| ____|  _ \ 
//  | |_   | || |   | | |  _| | |_) |
//  |  _|  | || |___| | | |___|  _ < 
//  |_|   |___|_____|_| |_____|_| \_\
                                  
//    ____ _        _    ____ ____  
//   / ___| |      / \  / ___/ ___| 
//  | |   | |     / _ \ \___ \___ \ 
//  | |___| |___ / ___ \ ___) |__) |
//   \____|_____/_/   \_\____/____/ 
                                 

class EKF{
    public:
        //CONSTRUCTOR
        EKF() : mu_(Eigen::Vector3d::Zero()),
                Sigma_(Eigen::Matrix3d::Identity()),
                prev_pose_(Eigen::Vector3d::Zero()),
                initialized_(false) {}
        //INITIALIZER
        void init(const Eigen::Vector3d &mu0, const Eigen::Matrix3d &Sigma0){
            mu_ = mu0;
            Sigma_ = Sigma0;
            prev_pose_ = mu0;
            initialized_ = true;
        }
        //PREDICTION STEP
        void predict(double v, double omega, double dt, const Eigen::Matrix2d &M){
            //jacobian of the motion WRT the state
            Eigen::Matrix3d G;
            G << 1, 0, -dt * v * std::sin(mu_(2)),
                0, 1, dt * v * std::cos(mu_(2)),
                0, 0, 1;
            //jacobian of the motion WRT the control
            Eigen::Matrix<double, 3, 2> V;
            V << dt * std::cos(mu_(2)), 0,
                dt * std::sin(mu_(2)), 0,
                0, dt;
            // prediction
            mu_(0) = mu_(0) + dt * v * std::cos(mu_(2));
            mu_(1) = mu_(1) + dt * v * std::sin(mu_(2));
            mu_(2) = wrapAngle(mu_(2) + dt * omega);

            Sigma_ = G * Sigma_ * G.transpose() + V * M * V.transpose();
        }
        //UPDATE STEP
        void update(const Eigen::Vector3d &z, const Eigen::Matrix3d &Q){
            //measurement jacobian WRT the state
            Eigen::Matrix3d H;
            H << std::cos(prev_pose_(2)), std::sin(prev_pose_(2)), 0, 
                -std::sin((prev_pose_(2))), std::cos((prev_pose_(2))), 0, 
                0, 0, 1;
            //kalman gain
            Eigen::Matrix3d K = Sigma_ * H.transpose() * ((H * Sigma_ * H.transpose() + Q).inverse());

            double hx = (mu_(0) - prev_pose_(0)) * std::cos(prev_pose_(2)) + (mu_(1) - prev_pose_(1)) * std::sin(prev_pose_(2));
            double hy = -(mu_(0) - prev_pose_(0)) * std::sin(prev_pose_(2)) + (mu_(1) - prev_pose_(1)) * std::cos(prev_pose_(2));
            double hphi = mu_(2) - prev_pose_(2);
            Eigen::Vector3d h(hx, hy, hphi);
            //innovation
            Eigen::Vector3d innovation = z - h;
            innovation(2) = wrapAngle(innovation(2));
            // update
            mu_ = mu_ + K * innovation;
            mu_(2) = wrapAngle(mu_(2));
            Sigma_ = (Eigen::Matrix3d::Identity() - K * H) * Sigma_;
            prev_pose_ = mu_;
        }

        // scan received but no update (first scan, ICP failed): next increment starts from here
        void resetReference() { prev_pose_ = mu_; }

        const Eigen::Vector3d &mu() const { return mu_; }
        const Eigen::Matrix3d &Sigma() const { return Sigma_; }
        const Eigen::Vector3d &prevPose() const { return prev_pose_; }
        bool initialized() const { return initialized_; }

    private:
        static double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

        Eigen::Vector3d mu_;
        Eigen::Matrix3d Sigma_;
        Eigen::Vector3d prev_pose_;
        bool initialized_;
};
