#ifndef ARUCO_KALMAN_WRAPPER_HPP
#define ARUCO_KALMAN_WRAPPER_HPP  

#include <opencv2/opencv.hpp>
#include <cmath>
#include <stdexcept>

class ArucoPoseKalmanQuat
{
public:
    struct Config
    {
        // Process noise: how much the pose is allowed to naturally change.
        // For a stationary marker, keep these small.
        double process_position_noise = 1e-8;
        double process_orientation_noise = 1e-8;

        // Measurement noise: how noisy the ArUco measurements are.
        // Increase these to get stronger smoothing.
        double measurement_position_noise = 1e-4;
        double measurement_orientation_noise = 1e-3;

        // Initial uncertainty.
        double initial_position_covariance = 1.0;
        double initial_orientation_covariance = 1.0;
    };

    ArucoPoseKalmanQuat()
        : ArucoPoseKalmanQuat(Config{})
    {
    }

    explicit ArucoPoseKalmanQuat(const Config& config)
        : config_(config),
          initialized_(false)
    {
        // State:
        // [0] x
        // [1] y
        // [2] z
        // [3] qx
        // [4] qy
        // [5] qz
        // [6] qw
        //
        // Measurement:
        // [0] x
        // [1] y
        // [2] z
        // [3] qx
        // [4] qy
        // [5] qz
        // [6] qw

        kf_.init(7, 7, 0, CV_64F);

        measurement_ = cv::Mat::zeros(7, 1, CV_64F);

        cv::setIdentity(kf_.transitionMatrix);
        cv::setIdentity(kf_.measurementMatrix);

        kf_.processNoiseCov = cv::Mat::zeros(7, 7, CV_64F);
        kf_.measurementNoiseCov = cv::Mat::zeros(7, 7, CV_64F);
        kf_.errorCovPost = cv::Mat::zeros(7, 7, CV_64F);

        setDiagonalNoise(
            kf_.processNoiseCov,
            config_.process_position_noise,
            config_.process_orientation_noise
        );

        setDiagonalNoise(
            kf_.measurementNoiseCov,
            config_.measurement_position_noise,
            config_.measurement_orientation_noise
        );

        setDiagonalNoise(
            kf_.errorCovPost,
            config_.initial_position_covariance,
            config_.initial_orientation_covariance
        );
    }

    bool initialized() const
    {
        return initialized_;
    }

    void reset()
    {
        initialized_ = false;
    }

    void initializeFromRvecTvec(
        const cv::Vec3d& rvec,
        const cv::Vec3d& tvec)
    {
        const cv::Vec4d q = rvecToQuaternion(rvec);
        initializeFromQuaternionTvec(q, tvec);
    }

    void initializeFromQuaternionTvec(
        const cv::Vec4d& quaternion_xyzw,
        const cv::Vec3d& tvec)
    {
        cv::Vec4d q = normalizeQuaternion(quaternion_xyzw);

        kf_.statePost = cv::Mat::zeros(7, 1, CV_64F);

        kf_.statePost.at<double>(0, 0) = tvec[0];
        kf_.statePost.at<double>(1, 0) = tvec[1];
        kf_.statePost.at<double>(2, 0) = tvec[2];

        kf_.statePost.at<double>(3, 0) = q[0];
        kf_.statePost.at<double>(4, 0) = q[1];
        kf_.statePost.at<double>(5, 0) = q[2];
        kf_.statePost.at<double>(6, 0) = q[3];

        initialized_ = true;
    }

    void filterRvecTvec(
        const cv::Vec3d& rvec_raw,
        const cv::Vec3d& tvec_raw,
        cv::Vec3d& rvec_filtered,
        cv::Vec3d& tvec_filtered)
    {
        cv::Vec4d q_raw = rvecToQuaternion(rvec_raw);
        cv::Vec4d q_filtered;

        filterQuaternionTvec(
            q_raw,
            tvec_raw,
            q_filtered,
            tvec_filtered
        );

        rvec_filtered = quaternionToRvec(q_filtered);
    }

    void filterQuaternionTvec(
        const cv::Vec4d& quaternion_raw_xyzw,
        const cv::Vec3d& tvec_raw,
        cv::Vec4d& quaternion_filtered_xyzw,
        cv::Vec3d& tvec_filtered)
    {
        cv::Vec4d q_measured = normalizeQuaternion(quaternion_raw_xyzw);

        if (!initialized_)
        {
            initializeFromQuaternionTvec(q_measured, tvec_raw);

            quaternion_filtered_xyzw = q_measured;
            tvec_filtered = tvec_raw;
            return;
        }

        cv::Mat prediction = kf_.predict();

        normalizeStateQuaternion(kf_.statePre);

        cv::Vec4d q_predicted(
            kf_.statePre.at<double>(3, 0),
            kf_.statePre.at<double>(4, 0),
            kf_.statePre.at<double>(5, 0),
            kf_.statePre.at<double>(6, 0)
        );

        // q and -q represent the same rotation.
        // Keep the measurement in the same quaternion hemisphere as the prediction.
        if (quaternionDot(q_measured, q_predicted) < 0.0)
        {
            q_measured = -q_measured;
        }

        measurement_.at<double>(0, 0) = tvec_raw[0];
        measurement_.at<double>(1, 0) = tvec_raw[1];
        measurement_.at<double>(2, 0) = tvec_raw[2];

        measurement_.at<double>(3, 0) = q_measured[0];
        measurement_.at<double>(4, 0) = q_measured[1];
        measurement_.at<double>(5, 0) = q_measured[2];
        measurement_.at<double>(6, 0) = q_measured[3];

        kf_.correct(measurement_);

        normalizeStateQuaternion(kf_.statePost);

        tvec_filtered = cv::Vec3d(
            kf_.statePost.at<double>(0, 0),
            kf_.statePost.at<double>(1, 0),
            kf_.statePost.at<double>(2, 0)
        );

        quaternion_filtered_xyzw = cv::Vec4d(
            kf_.statePost.at<double>(3, 0),
            kf_.statePost.at<double>(4, 0),
            kf_.statePost.at<double>(5, 0),
            kf_.statePost.at<double>(6, 0)
        );
    }

    void predictOnly(
        cv::Vec4d& quaternion_predicted_xyzw,
        cv::Vec3d& tvec_predicted)
    {
        if (!initialized_)
        {
            quaternion_predicted_xyzw = cv::Vec4d(0.0, 0.0, 0.0, 1.0);
            tvec_predicted = cv::Vec3d(0.0, 0.0, 0.0);
            return;
        }

        kf_.predict();
        normalizeStateQuaternion(kf_.statePost);

        tvec_predicted = cv::Vec3d(
            kf_.statePost.at<double>(0, 0),
            kf_.statePost.at<double>(1, 0),
            kf_.statePost.at<double>(2, 0)
        );

        quaternion_predicted_xyzw = cv::Vec4d(
            kf_.statePost.at<double>(3, 0),
            kf_.statePost.at<double>(4, 0),
            kf_.statePost.at<double>(5, 0),
            kf_.statePost.at<double>(6, 0)
        );
    }

    void setMeasurementNoise(
        double position_noise,
        double orientation_noise)
    {
        config_.measurement_position_noise = position_noise;
        config_.measurement_orientation_noise = orientation_noise;

        setDiagonalNoise(
            kf_.measurementNoiseCov,
            position_noise,
            orientation_noise
        );
    }

    void setProcessNoise(
        double position_noise,
        double orientation_noise)
    {
        config_.process_position_noise = position_noise;
        config_.process_orientation_noise = orientation_noise;

        setDiagonalNoise(
            kf_.processNoiseCov,
            position_noise,
            orientation_noise
        );
    }

    cv::Vec3d getFilteredTvec() const
    {
        if (!initialized_)
        {
            return cv::Vec3d(0.0, 0.0, 0.0);
        }

        return cv::Vec3d(
            kf_.statePost.at<double>(0, 0),
            kf_.statePost.at<double>(1, 0),
            kf_.statePost.at<double>(2, 0)
        );
    }

    cv::Vec4d getFilteredQuaternion() const
    {
        if (!initialized_)
        {
            return cv::Vec4d(0.0, 0.0, 0.0, 1.0);
        }

        return cv::Vec4d(
            kf_.statePost.at<double>(3, 0),
            kf_.statePost.at<double>(4, 0),
            kf_.statePost.at<double>(5, 0),
            kf_.statePost.at<double>(6, 0)
        );
    }

public:
    static void setDiagonalNoise(
        cv::Mat& matrix,
        double position_noise,
        double orientation_noise)
    {
        matrix.setTo(cv::Scalar::all(0.0));

        matrix.at<double>(0, 0) = position_noise;
        matrix.at<double>(1, 1) = position_noise;
        matrix.at<double>(2, 2) = position_noise;

        matrix.at<double>(3, 3) = orientation_noise;
        matrix.at<double>(4, 4) = orientation_noise;
        matrix.at<double>(5, 5) = orientation_noise;
        matrix.at<double>(6, 6) = orientation_noise;
    }

    static double quaternionDot(
        const cv::Vec4d& a,
        const cv::Vec4d& b)
    {
        return a[0] * b[0] +
               a[1] * b[1] +
               a[2] * b[2] +
               a[3] * b[3];
    }

    static cv::Vec4d normalizeQuaternion(const cv::Vec4d& q)
    {
        const double norm = std::sqrt(
            q[0] * q[0] +
            q[1] * q[1] +
            q[2] * q[2] +
            q[3] * q[3]
        );

        if (norm < 1e-12)
        {
            return cv::Vec4d(0.0, 0.0, 0.0, 1.0);
        }

        return cv::Vec4d(
            q[0] / norm,
            q[1] / norm,
            q[2] / norm,
            q[3] / norm
        );
    }

    static void normalizeStateQuaternion(cv::Mat& state)
    {
        cv::Vec4d q(
            state.at<double>(3, 0),
            state.at<double>(4, 0),
            state.at<double>(5, 0),
            state.at<double>(6, 0)
        );

        q = normalizeQuaternion(q);

        state.at<double>(3, 0) = q[0];
        state.at<double>(4, 0) = q[1];
        state.at<double>(5, 0) = q[2];
        state.at<double>(6, 0) = q[3];
    }

    static cv::Vec4d rvecToQuaternion(const cv::Vec3d& rvec)
    {
        const double angle = cv::norm(rvec);

        if (angle < 1e-12)
        {
            return cv::Vec4d(0.0, 0.0, 0.0, 1.0);
        }

        const double half_angle = 0.5 * angle;
        const double sin_half = std::sin(half_angle);

        const double ax = rvec[0] / angle;
        const double ay = rvec[1] / angle;
        const double az = rvec[2] / angle;

        cv::Vec4d q(
            ax * sin_half,
            ay * sin_half,
            az * sin_half,
            std::cos(half_angle)
        );

        return normalizeQuaternion(q);
    }

    static cv::Vec3d quaternionToRvec(const cv::Vec4d& quaternion_xyzw)
    {
        cv::Vec4d q = normalizeQuaternion(quaternion_xyzw);

        // Prefer the shortest equivalent rotation.
        if (q[3] < 0.0)
        {
            q = -q;
        }

        const double sin_half = std::sqrt(
            q[0] * q[0] +
            q[1] * q[1] +
            q[2] * q[2]
        );

        if (sin_half < 1e-12)
        {
            return cv::Vec3d(0.0, 0.0, 0.0);
        }

        const double angle = 2.0 * std::atan2(sin_half, q[3]);

        const double ax = q[0] / sin_half;
        const double ay = q[1] / sin_half;
        const double az = q[2] / sin_half;

        return cv::Vec3d(
            ax * angle,
            ay * angle,
            az * angle
        );
    }

private:
    cv::KalmanFilter kf_;
    cv::Mat measurement_;
    Config config_;
    bool initialized_;
};

#endif