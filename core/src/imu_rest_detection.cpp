#include <Core/imu_rest_detection.h>

#include <vqf.hpp>

#include <algorithm>
#include <cmath>

ImuRestDetector::ImuRestDetector(const Params& params, double avg_dt)
    : params_(params)
{
    VQFParams vqf_params;
    vqf_params.tauAcc = params.tau_acc;
    vqf_params.restMinT = params.rest_min_t;
    vqf_params.restFilterTau = params.rest_filter_tau;
    vqf_params.restThAcc = params.rest_th_acc_m_s2;
    vqf_ = std::make_unique<VQF>(vqf_params, avg_dt);
    rest_vqf_ = std::make_unique<VQF>(vqf_params, avg_dt);
    window_ = std::max<size_t>(1, static_cast<size_t>(std::lround(params.averaging_period / avg_dt)));
}

ImuRestDetector::~ImuRestDetector() = default;

void ImuRestDetector::update(double timestamp, const Eigen::Vector3d& gyr_rad_s, const Eigen::Vector3d& acc_g)
{
    recent_.emplace_back(gyr_rad_s, acc_g);
    if (recent_.size() > window_)
        recent_.pop_front();

    Eigen::Vector3d gyr_avg = Eigen::Vector3d::Zero();
    Eigen::Vector3d acc_avg = Eigen::Vector3d::Zero();
    for (const auto& [gyr, acc] : recent_)
    {
        gyr_avg += gyr;
        acc_avg += acc;
    }
    gyr_avg /= static_cast<double>(recent_.size());
    acc_avg /= static_cast<double>(recent_.size());

    const double g = 9.81;
    vqf_real_t gyr_vqf[3] = { gyr_avg.x(), gyr_avg.y(), gyr_avg.z() };
    vqf_real_t acc_vqf[3] = { acc_avg.x() * g, acc_avg.y() * g, acc_avg.z() * g };
    vqf_->update(gyr_vqf, acc_vqf);
    vqf_real_t no_gyr[3] = { 0.0, 0.0, 0.0 };
    rest_vqf_->update(no_gyr, acc_vqf);

    const bool rest = rest_vqf_->getRestDetected();
    if (rest && !resting_)
    {
        rest_start_ = timestamp - params_.rest_min_t;
        if (!segments_.empty())
            rest_start_ = std::max(rest_start_, segments_.back().second);
    }
    else if (!rest && resting_)
        segments_.emplace_back(rest_start_, previous_t_);
    resting_ = rest;
    previous_t_ = timestamp;
}

Eigen::Quaterniond ImuRestDetector::orientation() const
{
    vqf_real_t quat[4];
    vqf_->getQuat6D(quat);
    return Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]);
}

const std::vector<std::pair<double, double>>& ImuRestDetector::finish()
{
    if (resting_)
        segments_.emplace_back(rest_start_, previous_t_);
    resting_ = false;
    return segments_;
}
