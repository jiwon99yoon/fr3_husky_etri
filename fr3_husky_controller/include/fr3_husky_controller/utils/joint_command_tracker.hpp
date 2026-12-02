#pragma once

// 1 kHz joint position command tracker for FR3 position mode.
//
// The policy sends a joint target every 50 ms.  The FR3 position interface needs a
// 1 kHz command whose velocity and acceleration stay continuous and within the
// FR3 limits (else a discontinuity reflex), so the tracker turns the 20 Hz targets
// into a smooth command q_r in two stages:
//   * reference: every new target starts a straight segment from the current
//     reference point to that target, traversed in interpolation_period (one
//     policy step, first-order hold).  The segment slope is fed forward as a
//     velocity, so a steady 20 Hz target stream is followed at nearly constant
//     speed instead of a start-stop every 50 ms (the position-mode jitter seen on
//     11-17).  interpolate = false holds each target (zero-order hold, the
//     original behaviour).
//   * follower: v* = v_ff + sqrt_controller(reference - q_r) (wp e near zero,
//     sqrt braking curve further out), a* = 4 wp (v* - v) (critically damped).
//     |v| (incl. the position-dependent limit), |a| and |jerk| are clamped to
//     limit_fraction of the FR3 limits on the 1 kHz command sequence.
//   * sync: rebase() / syncToRobot() re-base q_r, v, a on the command the robot
//     reports it executed (libfranka q_d, dq_d, ddq_d), the same base libfranka
//     limitRate uses.  If the robot stops accepting commands (q_d frozen for 0.38 s
//     before the 11-17 B3 reflex), the next command stays one limited step away
//     from q_d instead of drifting with the policy and jumping when the robot
//     resumes.  The caller decides when: q_d is compared with the command written
//     command_lag_ticks cycles earlier (command_lag_monitor.hpp), because the
//     dual-arm hardware shows a command one cycle later than the single-arm one.
//   * output filter (12-02, default off): an equal-weight causal FIR on the
//     follower output, ``post W`` (W-tick moving average) and/or ``comb`` stages
//     (x[n] + x[n - T]) / 2 (dual_fr3_lab docs/dual_fr3_joint_dynamics.md 5.6:
//     the 50 ms segment kinks put 20 Hz lines into q_d that Franka's inertia
//     feed-forward passes to the joints; post 50 / comb 0/25 + 0/13 remove them for
//     +24 / +19 ms).  An average of limited trajectories keeps the v/a/jerk limits.
//     position() / velocity() return the filtered command (what is written to the
//     robot and what q_d shows); followerPosition() is the unfiltered state.
//     reset() and rebase() fill the filter with a constant-velocity history whose
//     filtered value is the given state, so the command stays continuous.
//
// Reference implementation (must stay identical):
//   dual_fr3_lab/scripts/tools/analyze_position_tracker.py  (tracker_update, LinearTargetPath)
//   dual_fr3_lab .../reach/mdp/fr3_position_tracker.py         (FR3JointCommandTracker, incl. the output filter)

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace fr3_husky_controller::utils
{

struct JointCommandTrackerParams
{
    double wp{20.0};                    // position gain [1/s]; velocity gain = 4 wp (critically damped)
    double limit_fraction{0.8};         // fraction of the FR3 v/a/j limits used
    double brake_fraction{0.7};         // braking deceleration as a fraction of the acceleration limit
    double dt{0.001};                   // command period [s] (the robot differentiates with 1 ms)
    bool interpolate{true};             // linear segment to each new target (else hold the target)
    double interpolation_period{0.05};  // segment duration [s] = policy step
    int output_ma_ticks{0};             // output moving average [ticks] (0 or 1 = off; 50 = post 50)
    std::vector<int> output_comb_ticks; // comb stages (x[n] + x[n-T]) / 2 after the average ({} = off; {25, 13})
};

// "off" | "post<W>" | "comb<T1>_<T2>..." (the names of dual_fr3_lab parse_position_output_filter).
// Returns false on anything else.
inline bool parseTrackerOutputFilter(const std::string& name, int& ma_ticks, std::vector<int>& comb_ticks)
{
    const auto parse_int = [](const std::string& text, int& value) {
        if (text.empty() || text.size() > 4 || text.find_first_not_of("0123456789") != std::string::npos)
        {
            return false;
        }
        value = std::atoi(text.c_str());
        return true;
    };
    ma_ticks = 0;
    comb_ticks.clear();
    if (name == "off")
    {
        return true;
    }
    if (name.rfind("post", 0) == 0)
    {
        return parse_int(name.substr(4), ma_ticks);
    }
    if (name.rfind("comb", 0) == 0)
    {
        std::size_t start = 4;
        while (true)
        {
            const std::size_t end = name.find('_', start);
            int t = 0;
            if (!parse_int(name.substr(start, end == std::string::npos ? std::string::npos : end - start), t))
            {
                comb_ticks.clear();
                return false;
            }
            comb_ticks.push_back(t);
            if (end == std::string::npos)
            {
                return true;
            }
            start = end + 1;
        }
    }
    return false;
}

class JointCommandTracker
{
public:
    static constexpr std::size_t kArmDof = 7;
    // FR3 joint limits, Franka docs "Robot and interface specifications" (FR3).
    static constexpr std::array<double, kArmDof> kMaxVelocity{2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26};
    static constexpr double kMaxAcceleration = 10.0;   // rad/s^2, all joints
    static constexpr double kMaxJerk = 5000.0;         // rad/s^3, all joints
    // Position-dependent velocity limit constants (same docs page).
    static constexpr std::array<double, kArmDof> kVelocityOffset{
        0.6599, 0.2517, 0.2000, 0.3533, 0.5757, 0.4878, 0.4628};
    static constexpr std::array<double, kArmDof> kDeceleration{6.0, 2.585, 3.5, 4.0, 17.0, 5.5, 17.0};
    // Joint position limits used in that formula: the older, tighter FR3 values
    // (also used by the Isaac box task), so the limit holds on either firmware.
    static constexpr std::array<double, kArmDof> kPositionMax{
        2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159};
    static constexpr std::array<double, kArmDof> kPositionMin{
        -2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159};

    JointCommandTracker() = default;
    explicit JointCommandTracker(const JointCommandTrackerParams& params) : params_(params) { buildFilterTaps(); }

    void setParams(const JointCommandTrackerParams& params)
    {
        params_ = params;
        buildFilterTaps();
    }
    const JointCommandTrackerParams& params() const { return params_; }

    // Output filter taps (all delays, with repeats; empty = off) and their mean delay [ticks].
    const std::vector<int>& filterTaps() const { return taps_; }
    double filterDelayTicks() const { return tap_mean_; }

    // Start at q with zero velocity and acceleration (the robot is at rest); the
    // reference holds q until the first target.
    void reset(const Eigen::VectorXd& q)
    {
        q_ = q;
        v_ = Eigen::VectorXd::Zero(q.size());
        a_ = Eigen::VectorXd::Zero(q.size());
        fillFilter(q, v_);
        reference_ = q;
        feedforward_ = Eigen::VectorXd::Zero(q.size());
        segment_start_ = q;
        segment_end_ = q;
        segment_ticks_ = 0;
        segment_length_ticks_ = 0;
        velocity_clamped_ = false;
        acceleration_clamped_ = false;
    }

    // New policy target: a straight segment from the current reference point
    // (continuous reference even if the target arrives early or late) to target,
    // or a held target when interpolation is off.
    void setTarget(const Eigen::VectorXd& target)
    {
        segment_start_ = segmentPoint();
        segment_end_ = target;
        segment_ticks_ = 0;
        segment_length_ticks_ = params_.interpolate
            ? std::max<long>(1, std::lround(params_.interpolation_period / params_.dt))
            : 0;
    }

    // Hold target without interpolation (braking to rest before a stop).
    void holdTarget(const Eigen::VectorXd& target)
    {
        segment_start_ = target;
        segment_end_ = target;
        segment_ticks_ = 0;
        segment_length_ticks_ = 0;
    }

    // Re-base the follower on the robot's last executed command (libfranka q_d,
    // dq_d, ddq_d); the reference segment is unchanged.  Sizes must match.
    // With an output filter, q_d is a filtered command: the follower is put the
    // filter delay ahead along dq_d and the filter is filled with that constant-
    // velocity history, so the next command continues from q_d at dq_d.
    void rebase(const Eigen::VectorXd& q_d, const Eigen::VectorXd& dq_d, const Eigen::VectorXd& ddq_d)
    {
        q_ = q_d + (tap_mean_ * params_.dt) * dq_d;
        v_ = dq_d;
        a_ = ddq_d;
        fillFilter(q_, v_);
    }

    // rebase() when q_d differs from the tracker's last command by more than
    // position_tol.  Only valid where q_d shows the previous command (single-arm
    // pipeline); PolicyControl compares with the lag-aware history instead.
    // Returns true when the state was moved.
    bool syncToRobot(
        const Eigen::VectorXd& q_d, const Eigen::VectorXd& dq_d, const Eigen::VectorXd& ddq_d,
        double position_tol)
    {
        if (q_d.size() != out_q_.size() || (out_q_ - q_d).cwiseAbs().maxCoeff() <= position_tol)
        {
            return false;
        }
        rebase(q_d, dq_d, ddq_d);
        return true;
    }

    // One command period along the reference.  Joint i uses the limits of FR3
    // joint (i % 7), so a 14-vector covers both arms.
    void step()
    {
        updateReference();
        const double frac = params_.limit_fraction;
        const double wp = params_.wp;
        const double wv = 4.0 * wp;
        const double dt = params_.dt;
        const double a_max = frac * kMaxAcceleration;
        const double j_step = frac * kMaxJerk * dt;
        const double a_brake = params_.brake_fraction * a_max;
        velocity_clamped_ = false;
        acceleration_clamped_ = false;

        for (Eigen::Index i = 0; i < q_.size(); ++i)
        {
            const std::size_t j = static_cast<std::size_t>(i) % kArmDof;
            const double v_star =
                feedforward_(i) + sqrtController(reference_(i) - q_(i), wp, a_brake);

            double lo = 0.0;
            double hi = 0.0;
            velocityLimits(j, q_(i), lo, hi);
            const double v_cl = std::clamp(v_star, lo, hi);

            const double a_star = wv * (v_cl - v_(i));
            const double a_cl = std::clamp(a_star, -a_max, a_max);
            a_(i) += std::clamp(a_cl - a_(i), -j_step, j_step);
            v_(i) += a_(i) * dt;
            q_(i) += v_(i) * dt;

            velocity_clamped_ = velocity_clamped_ || (v_cl != v_star);
            acceleration_clamped_ = acceleration_clamped_ || (a_cl != a_star);
        }
        ++segment_ticks_;
        pushFilter();
    }

    // Command to write (filtered when an output filter is set).
    const Eigen::VectorXd& position() const { return out_q_; }
    const Eigen::VectorXd& velocity() const { return out_v_; }
    // Unfiltered follower state.
    const Eigen::VectorXd& followerPosition() const { return q_; }
    const Eigen::VectorXd& followerVelocity() const { return v_; }
    const Eigen::VectorXd& acceleration() const { return a_; }
    // Reference point and feed-forward velocity used by the last step().
    const Eigen::VectorXd& reference() const { return reference_; }
    const Eigen::VectorXd& feedforward() const { return feedforward_; }
    bool velocityClamped() const { return velocity_clamped_; }
    bool accelerationClamped() const { return acceleration_clamped_; }

    // Position at which each joint comes to rest if it starts braking now.
    Eigen::VectorXd stoppingTarget() const
    {
        const double a_brake = params_.brake_fraction * params_.limit_fraction * kMaxAcceleration;
        Eigen::VectorXd target = q_;
        for (Eigen::Index i = 0; i < q_.size(); ++i)
        {
            target(i) += v_(i) * std::abs(v_(i)) / (2.0 * a_brake);
        }
        return target;
    }

    // The follower is at rest and the filtered command has caught up with it (the
    // filter lags a follower creeping at velocity_tol by up to its mean delay).
    bool isAtRest(double velocity_tol = 1.0e-4, double acceleration_tol = 1.0e-2) const
    {
        return v_.cwiseAbs().maxCoeff() <= velocity_tol && a_.cwiseAbs().maxCoeff() <= acceleration_tol &&
               out_v_.cwiseAbs().maxCoeff() <= velocity_tol &&
               (out_q_ - q_).cwiseAbs().maxCoeff() <= velocity_tol * params_.dt * (tap_mean_ + 1.0);
    }

    // Linear (kp e) near zero, sqrt(2 a |e|) braking curve further out; C0-continuous.
    static double sqrtController(double error, double kp, double accel)
    {
        const double linear_dist = accel / (kp * kp);
        if (std::abs(error) <= linear_dist)
        {
            return kp * error;
        }
        return std::copysign(std::sqrt(2.0 * accel * (std::abs(error) - 0.5 * linear_dist)), error);
    }

private:
    // Output filter = moving average of output_ma_ticks, then each comb stage: one
    // equal-weight FIR whose taps are every sum m + c (m < W, c a subset sum of the
    // comb delays), with repeats.  Same arithmetic as the sim tracker up to rounding.
    void buildFilterTaps()
    {
        std::vector<int> taps;
        const int w = std::max(1, params_.output_ma_ticks);
        for (int m = 0; m < w; ++m)
        {
            taps.push_back(m);
        }
        for (const int t : params_.output_comb_ticks)
        {
            const std::size_t count = taps.size();
            for (std::size_t k = 0; k < count; ++k)
            {
                taps.push_back(taps[k] + t);
            }
        }
        if (taps.size() <= 1)
        {
            taps.clear();
        }
        taps_ = taps;
        filter_length_ = taps_.empty() ? 0 : *std::max_element(taps_.begin(), taps_.end()) + 1;
        tap_mean_ = 0.0;
        for (const int t : taps_)
        {
            tap_mean_ += static_cast<double>(t) / static_cast<double>(taps_.size());
        }
    }

    // History x[n - k] = q - k dt v (k ticks ago) for the latest sample q, so the
    // filtered position is q - tap_mean dt v and the filtered velocity v.
    void fillFilter(const Eigen::VectorXd& q, const Eigen::VectorXd& v)
    {
        if (filter_length_ == 0)
        {
            out_q_ = q;
            out_v_ = v;
            return;
        }
        buf_q_.resize(q.size(), filter_length_);
        buf_v_.resize(q.size(), filter_length_);
        head_ = filter_length_ - 1;  // column of the latest sample
        for (int k = 0; k < filter_length_; ++k)
        {
            const int col = head_ - k;
            buf_q_.col(col) = q - (static_cast<double>(k) * params_.dt) * v;
            buf_v_.col(col) = v;
        }
        evalFilter();
    }

    void pushFilter()
    {
        if (filter_length_ == 0)
        {
            out_q_ = q_;
            out_v_ = v_;
            return;
        }
        head_ = (head_ + 1) % filter_length_;
        buf_q_.col(head_) = q_;
        buf_v_.col(head_) = v_;
        evalFilter();
    }

    void evalFilter()
    {
        out_q_.setZero(buf_q_.rows());
        out_v_.setZero(buf_v_.rows());
        for (const int t : taps_)
        {
            const int col = (head_ - t + filter_length_) % filter_length_;
            out_q_ += buf_q_.col(col);
            out_v_ += buf_v_.col(col);
        }
        const double inv = 1.0 / static_cast<double>(taps_.size());
        out_q_ *= inv;
        out_v_ *= inv;
    }

    // Point of the current segment at segment_ticks_ (the end once traversed).
    Eigen::VectorXd segmentPoint() const
    {
        if (segment_ticks_ >= segment_length_ticks_)
        {
            return segment_end_;
        }
        const double s = static_cast<double>(segment_ticks_) / static_cast<double>(segment_length_ticks_);
        return segment_start_ + s * (segment_end_ - segment_start_);
    }

    void updateReference()
    {
        reference_ = segmentPoint();
        if (segment_ticks_ >= segment_length_ticks_)
        {
            feedforward_.setZero();
        }
        else
        {
            feedforward_ = (segment_end_ - segment_start_) /
                (static_cast<double>(segment_length_ticks_) * params_.dt);
        }
    }

    // FR3 position-dependent velocity limits scaled by limit_fraction, capped at
    // limit_fraction * kMaxVelocity.
    void velocityLimits(std::size_t j, double q, double& lo, double& hi) const
    {
        const double frac = params_.limit_fraction;
        const double v_max = frac * kMaxVelocity[j];
        const double up = std::max(
            0.0, -kVelocityOffset[j] + std::sqrt(std::max(0.0, 2.0 * kDeceleration[j] * (kPositionMax[j] - q))));
        const double down = std::min(
            0.0, kVelocityOffset[j] - std::sqrt(std::max(0.0, 2.0 * kDeceleration[j] * (q - kPositionMin[j]))));
        hi = std::min(v_max, frac * up);
        lo = std::max(-v_max, frac * down);
    }

    JointCommandTrackerParams params_{};
    std::vector<int> taps_;
    int filter_length_{0};
    double tap_mean_{0.0};
    Eigen::MatrixXd buf_q_;
    Eigen::MatrixXd buf_v_;
    int head_{0};
    Eigen::VectorXd out_q_;
    Eigen::VectorXd out_v_;
    Eigen::VectorXd q_;
    Eigen::VectorXd v_;
    Eigen::VectorXd a_;
    Eigen::VectorXd reference_;
    Eigen::VectorXd feedforward_;
    Eigen::VectorXd segment_start_;
    Eigen::VectorXd segment_end_;
    long segment_ticks_{0};
    long segment_length_ticks_{0};
    bool velocity_clamped_{false};
    bool acceleration_clamped_{false};
};

}  // namespace fr3_husky_controller::utils
