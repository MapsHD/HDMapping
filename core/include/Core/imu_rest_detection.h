#pragma once

#include <Eigen/Dense>

#include <deque>
#include <memory>
#include <utility>
#include <vector>

class VQF;

//! Finds the stretches in which the IMU is at rest from the accelerometer alone, with VQF's rest detection (the
//! gyroscope is left out: a gyro bias over VQF's bias clip would rule out rest). It misses rotation at a steady rate
//! about the vertical axis. Feed it every sample in time order with update(), then call finish() for the segments.
//! It also runs VQF's 6D orientation, with the gyroscope, on the same input.
class ImuRestDetector
{
public:
    //! VQF settings; the defaults are VQF's own.
    struct Params
    {
        double tau_acc = 3.0; //!< accelerometer time constant [s]
        double rest_min_t = 1.5; //!< time the IMU must be still before rest is detected [s]
        double rest_filter_tau = 0.5; //!< low-pass time constant of the rest detection [s]
        double rest_th_acc_m_s2 = 0.5; //!< accelerometer threshold [m/s^2]
        //! VQF resets rest detection on any single sample over a threshold, so the noise of an IMU much faster than
        //! 200 Hz would never let it detect rest. Its input is averaged over this period [s].
        double averaging_period = 1.0 / 200.0;
    };

    //! avg_dt is the IMU sample period [s].
    ImuRestDetector(const Params& params, double avg_dt);
    ~ImuRestDetector();

    //! Number of samples averaged into each VQF input.
    size_t window() const
    {
        return window_;
    }

    //! Feeds one sample: timestamp [s], gyroscope [rad/s], accelerometer [g].
    void update(double timestamp, const Eigen::Vector3d& gyr_rad_s, const Eigen::Vector3d& acc_g);

    //! VQF's 6D orientation after the last update().
    Eigen::Quaterniond orientation() const;

    //! The [start, end] times [s] at rest. VQF flags rest only after rest_min_t of stillness, so each segment starts
    //! that much before the first flagged sample (never before the previous segment's end).
    const std::vector<std::pair<double, double>>& finish();

private:
    Params params_;
    size_t window_ = 1;
    std::unique_ptr<VQF> vqf_; //!< orientation
    std::unique_ptr<VQF> rest_vqf_; //!< rest detection, fed a zero gyroscope
    std::deque<std::pair<Eigen::Vector3d, Eigen::Vector3d>> recent_; //!< last window_ (gyr, acc) samples
    bool resting_ = false;
    double rest_start_ = 0.0;
    double previous_t_ = 0.0;
    std::vector<std::pair<double, double>> segments_;
};
