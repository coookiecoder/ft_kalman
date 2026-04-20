#pragma once

#include <Eigen/Dense>

class KalmanFilter3D {
public:
    // State: [x, xvel, xacc, y, yvel, yacc, z, zvel, zacc]
    Eigen::Matrix<double, 9, 1> x;
    Eigen::Matrix<double, 9, 9> P; // Covariance

    // Noise matrices
    Eigen::Matrix<double, 3, 3> R_acceleration;
    Eigen::Matrix<double, 3, 3> R_position;
    Eigen::Matrix<double, 3, 3> R_velocity;

    // Measurement Map matrices
    Eigen::Matrix<double, 3, 9> H_acceleration;
    Eigen::Matrix<double, 3, 9> H_position;
    Eigen::Matrix<double, 3, 9> H_velocity;

    Eigen::Matrix<double, 9, 9> I;

    KalmanFilter3D() {
        x.setZero();

        constexpr double Ppos = 0.01;
        constexpr double Pvel = 0.001;
        constexpr double Pacl = 0.00001;
        constexpr double Pmul = Pvel * Pacl;

        P.setZero();
        for (int i = 0; i < 3; ++i) {
            P(i * 3, i * 3) = Ppos;
            P(i * 3 + 1, i * 3 + 1) = Pvel;
            P(i * 3 + 1, i * 3 + 2) = Pmul;
            P(i * 3 + 2, i * 3 + 1) = Pmul;
            P(i * 3 + 2, i * 3 + 2) = Pacl;
        }

        R_acceleration = Eigen::Matrix3d::Identity() * 1e-6;
        R_position = Eigen::Matrix3d::Identity() * 1e-2;
        R_velocity = Eigen::Matrix3d::Identity() * 1.0;

        H_position.setZero();
        H_position(0, 0) = 1; H_position(1, 3) = 1; H_position(2, 6) = 1;

        H_velocity.setZero();
        H_velocity(0, 1) = 1; H_velocity(1, 4) = 1; H_velocity(2, 7) = 1;

        H_acceleration.setZero();
        H_acceleration(0, 2) = 1; H_acceleration(1, 5) = 1; H_acceleration(2, 8) = 1;

        I = Eigen::Matrix<double, 9, 9>::Identity();
    }

    static Eigen::Matrix<double, 9, 9> makeFMatrix(const double timedelta) {
        Eigen::Matrix<double, 9, 9> F = Eigen::Matrix<double, 9, 9>::Identity();
        const double half_dt2 = timedelta * timedelta * 0.5;
        for (int i = 0; i < 3; i++) {
            F(i * 3, i * 3 + 1) = timedelta;
            F(i * 3, i * 3 + 2) = half_dt2;
            F(i * 3 + 1, i * 3 + 2) = timedelta;
        }
        return F;
    }

    static Eigen::Matrix<double, 9, 9> makeQMatrix(const Eigen::Matrix<double, 9, 9>& F) {
        Eigen::Matrix<double, 9, 9> q;
        q.setZero();
        for (int i = 0; i < 3; i++) {
            q(i * 3 + 2, i * 3 + 2) = 1.0;
        }
        return (F * q * F.transpose()) * 0.1;
    }

    void predict(const double timedelta) {
        const auto F = makeFMatrix(timedelta);
        const auto q = makeQMatrix(F);

        x = F * x;
        P = (F * P * F.transpose()) + q;
    }

    void update(const Eigen::Matrix<double, 3, 9>& H, const Eigen::Matrix3d& R, const Eigen::Vector3d& z) {
        Eigen::Matrix<double, 9, 3> K = P * H.transpose() * (H * P * H.transpose() + R).inverse();

        x = x + K * (z - H * x);

        // Joseph Form for numerical stability instead of P = (I − K * H) * P
        Eigen::Matrix<double, 9, 9> temp = I - K * H;
        P = temp * P * temp.transpose() + K * R * K.transpose();
    }
};

inline Eigen::Vector3d eulerToForwardVector(const Eigen::Vector3d& e) {
    const double roll  = e.x();
    const double pitch = e.y();
    const double yaw   = e.z();

    Eigen::AngleAxisd Rz(yaw,   Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd Ry(pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rx(roll,  Eigen::Vector3d::UnitX());
    Eigen::Matrix3d R = (Rz * Ry * Rx).toRotationMatrix();
    return R * Eigen::Vector3d::UnitX();
}