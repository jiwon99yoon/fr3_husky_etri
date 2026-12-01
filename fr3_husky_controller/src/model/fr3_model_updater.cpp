#include "fr3_husky_controller/model/fr3_model_updater.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fr3_husky_controller
{

bool FR3ModelUpdater::initialize(size_t num_robots,
                                 size_t manipulator_dof,
                                 double dt,
                                 const std::vector<std::string>& robot_names,
                                 const std::vector<std::string>& ee_names)
{
    if (!ModelUpdaterBase::initialize(num_robots, manipulator_dof, dt, robot_names, ee_names))
    {
        return false;
    }

    // Allocate manipulator state buffers
    for (const auto& robot_name : robot_names_)
    {
        q_init_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        qdot_init_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        qddot_init_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        q_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        qdot_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        qddot_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        torque_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        q_desired_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        qdot_desired_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        qddot_desired_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        torque_desired_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        M_[robot_name] = Eigen::Matrix<double, FR3_DOF, FR3_DOF>::Zero();
        M_inv_[robot_name] = Eigen::Matrix<double, FR3_DOF, FR3_DOF>::Zero();
        c_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
        g_[robot_name] = Eigen::Matrix<double, FR3_DOF, 1>::Zero();
    }

    q_total_init_.setZero(manipulator_dof_);
    qdot_total_init_.setZero(manipulator_dof_);
    qddot_total_init_.setZero(manipulator_dof_);
    q_total_.setZero(manipulator_dof_);
    qdot_total_.setZero(manipulator_dof_);
    qddot_total_.setZero(manipulator_dof_);
    torque_total_.setZero(manipulator_dof_);
    q_desired_total_.setZero(manipulator_dof_);
    qdot_desired_total_.setZero(manipulator_dof_);
    qddot_desired_total_.setZero(manipulator_dof_);
    torque_desired_total_.setZero(manipulator_dof_);
    M_total_.setZero(manipulator_dof_, manipulator_dof_);
    M_inv_total_.setZero(manipulator_dof_, manipulator_dof_);
    c_total_.setZero(manipulator_dof_);
    g_total_.setZero(manipulator_dof_);

    for (const auto& ee_name : ee_names_)
    {
        x_init_[ee_name]     = Eigen::Affine3d::Identity();
        xdot_init_[ee_name]  = Eigen::Vector6d::Zero();
        x_[ee_name]          = Eigen::Affine3d::Identity();
        xdot_[ee_name]       = Eigen::Vector6d::Zero();
        J_[ee_name]          = Eigen::Matrix<double, 6, FR3_DOF>::Zero();
        x_desired_[ee_name]  = Eigen::Affine3d::Identity();
        xdot_desired_[ee_name] = Eigen::Vector6d::Zero();
    }

    return true;
}

void FR3ModelUpdater::updateJointStates()
{
    if (!is_configured_ || !getHandlesReady()) return;

    const Eigen::VectorXd last_qdot_total = qdot_total_;
    for (size_t i = 0; i < manipulator_dof_; ++i)
    {
        if (has_position_state_interface_) q_total_(i)      = robot_handle_.mani_joints[i].state[kPositionIndex].get().get_value();
        if (has_velocity_state_interface_) qdot_total_(i)   = robot_handle_.mani_joints[i].state[kVelocityIndex].get().get_value();
        if (has_effort_state_interface_)   torque_total_(i) = robot_handle_.mani_joints[i].state[kEffortIndex].get().get_value();
    }
    qddot_total_ = (qdot_total_ - last_qdot_total) / dt_;

    for (size_t r = 0; r < num_robots_; ++r)
    {
        const std::string& robot_name = robot_names_[r];
        q_[robot_name]      = q_total_.segment(FR3_DOF * r, FR3_DOF);
        qdot_[robot_name]   = qdot_total_.segment(FR3_DOF * r, FR3_DOF);
        qddot_[robot_name]  = qddot_total_.segment(FR3_DOF * r, FR3_DOF);
        torque_[robot_name] = torque_total_.segment(FR3_DOF * r, FR3_DOF);
    }
}

void FR3ModelUpdater::updateRobotData()
{
    if (!is_configured_)
    {
        return;
    }

    if (!robot_data_)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "DRC robot data pointer is null; skipping model update.");
        return;
    }

    robot_data_->updateState(q_total_, qdot_total_);

    if (franka_robot_model_)
    {
        M_total_.setZero(manipulator_dof_, manipulator_dof_);
        for (size_t i = 0; i < num_robots_; ++i)
        {
            const std::string& robot_name = robot_names_[i];
            std::array<double, FR3_DOF * FR3_DOF>  mass     = (*franka_robot_model_)[i]->getMassMatrix();
            std::array<double, FR3_DOF>            coriolis = (*franka_robot_model_)[i]->getCoriolisForceVector();
            std::array<double, FR3_DOF>            gravity  = (*franka_robot_model_)[i]->getGravityForceVector();
            {
                std::lock_guard<std::mutex> lock(robot_data_mutex_);
                M_[robot_name]     = Eigen::Map<const Eigen::Matrix<double, FR3_DOF, FR3_DOF, Eigen::RowMajor>>(mass.data());
                g_[robot_name]     = Eigen::Map<const Eigen::Matrix<double, FR3_DOF, 1>>(gravity.data());
                c_[robot_name]     = Eigen::Map<const Eigen::Matrix<double, FR3_DOF, 1>>(coriolis.data());
                M_inv_[robot_name] = M_[robot_name].inverse();
                M_total_.block(FR3_DOF * i, FR3_DOF * i, FR3_DOF, FR3_DOF) = M_[robot_name];
                M_inv_total_.block(FR3_DOF * i, FR3_DOF * i, FR3_DOF, FR3_DOF) = M_inv_[robot_name];
                g_total_.segment(FR3_DOF * i, FR3_DOF) = g_[robot_name];
                c_total_.segment(FR3_DOF * i, FR3_DOF) = c_[robot_name];
            }
        }

        for (const auto& ee_name : ee_names_)
        {
            for (size_t i = 0; i < num_robots_; ++i)
            {
                if (ee_name.find(robot_names_[i]) != std::string::npos)
                {
                    std::array<double, 16> pose = (*franka_robot_model_)[i]->getPoseMatrix(franka::Frame::kEndEffector);
                    std::array<double, 42> jac  = (*franka_robot_model_)[i]->getZeroJacobian(franka::Frame::kEndEffector);
                    x_[ee_name].matrix() = Eigen::Map<const Eigen::Matrix4d>(pose.data());
                    J_[ee_name] = Eigen::Map<const Eigen::Matrix<double, 6, FR3_DOF, Eigen::ColMajor>>(jac.data());
                    xdot_[ee_name] = J_[ee_name] * qdot_[robot_names_[i]];
                    break;
                }
            }
        }
    }
    else
    {
        M_total_ = robot_data_->getMassMatrix();;
        M_inv_total_ = M_total_.inverse();
        g_total_ = robot_data_->getGravity();
        c_total_ = robot_data_->getCoriolis();

        for (size_t i = 0; i < num_robots_; ++i)
        {
            const std::string& robot_name = robot_names_[i];
            M_[robot_name]     = M_total_.block(FR3_DOF * i, FR3_DOF * i, FR3_DOF, FR3_DOF);
            M_inv_[robot_name] = M_inv_total_.block(FR3_DOF * i, FR3_DOF * i, FR3_DOF, FR3_DOF);
            g_[robot_name]     = g_total_.segment(FR3_DOF * i, FR3_DOF);
            c_[robot_name]     = c_total_.segment(FR3_DOF * i, FR3_DOF);
        }

        for (const auto& ee_name : ee_names_)
        {
            if(!robot_data_->hasLinkFrame(ee_name)) continue;
            x_[ee_name] = robot_data_->getPose(ee_name);
            const Eigen::MatrixXd J_total = robot_data_->getJacobian(ee_name);
            for (size_t i = 0; i < num_robots_; ++i)
            {
                if (ee_name.find(robot_names_[i]) != std::string::npos)
                {
                    J_[ee_name] = J_total.block(0, i * FR3_DOF, 6, FR3_DOF);
                    break;
                }
            }
            xdot_[ee_name] = robot_data_->getVelocity(ee_name);
        }
    }
}

void FR3ModelUpdater::setInitFromCurrent()
{
    if (!is_configured_) return;

    q_init_ = q_;
    qdot_init_ = qdot_;
    qddot_init_ = qddot_;
    q_total_init_ = q_total_;
    qdot_total_init_ = qdot_total_;
    qddot_total_init_ = qddot_total_;
    x_init_    = x_;
    xdot_init_ = xdot_;
}

void FR3ModelUpdater::writeCommand(const Eigen::VectorXd& command)
{
    if (!is_configured_ || !getHandlesReady())
    {
        return;
    }

    if (static_cast<size_t>(command.size()) == manipulator_dof_)
    {
        halt_initialized_ = false;  // leave halt mode; next halt will re-capture pose
        for (size_t i = 0; i < robot_handle_.mani_joints.size(); ++i)
        {
            const auto& h = robot_handle_.mani_joints[i];
            const int joint_idx = jointNameToIndex(h.command.get().get_name());
            Eigen::Index cmd_idx = static_cast<Eigen::Index>(i);
            if (joint_idx >= 0)
            {
                if (num_robots_ > 1)
                {
                    // Keep arm block offset in dual-arm mode (left/right jointN must not alias).
                    const Eigen::Index arm_block = static_cast<Eigen::Index>(i / FR3_DOF);
                    cmd_idx = arm_block * static_cast<Eigen::Index>(FR3_DOF) + static_cast<Eigen::Index>(joint_idx);
                }
                else
                {
                    cmd_idx = static_cast<Eigen::Index>(joint_idx);
                }
            }
            if (cmd_idx < 0 || cmd_idx >= command.size())
            {
                if (node_) RCLCPP_ERROR(node_->get_logger(),
                                        "Computed invalid command index (%ld) for joint '%s' with command size %zu. Halting.",
                                        static_cast<long>(cmd_idx),
                                        h.command.get().get_name().c_str(),
                                        static_cast<size_t>(command.size()));
                haltCommands();
                return;
            }
            robot_handle_.mani_joints[i].command.get().set_value(command(cmd_idx));
        }
    }
    else
    {
        if (node_) RCLCPP_WARN(node_->get_logger(),
                               "Manipulator cmd size mismatch (expected %zu, got %zu). Holding/zeroing.",
                               manipulator_dof_, static_cast<size_t>(command.size()));
        haltCommands();
    }
}

bool FR3ModelUpdater::readPositionCommand(Eigen::VectorXd& out)
{
    if (!is_configured_ || !getHandlesReady() || !has_position_command_interface_)
    {
        return false;
    }

    Eigen::VectorXd command = Eigen::VectorXd::Zero(manipulator_dof_);
    for (size_t i = 0; i < robot_handle_.mani_joints.size(); ++i)
    {
        const auto& h = robot_handle_.mani_joints[i];
        const int joint_idx = jointNameToIndex(h.command.get().get_name());
        Eigen::Index cmd_idx = static_cast<Eigen::Index>(i);
        if (joint_idx >= 0)
        {
            cmd_idx = num_robots_ > 1
                ? static_cast<Eigen::Index>(i / FR3_DOF) * static_cast<Eigen::Index>(FR3_DOF) + joint_idx
                : static_cast<Eigen::Index>(joint_idx);
        }
        if (cmd_idx < 0 || cmd_idx >= command.size())
        {
            return false;
        }
        const double value = h.command.get().get_value();
        const double measured = h.state[kPositionIndex].get().get_value();
        if (!std::isfinite(value) || std::abs(value - measured) > kCommandReadTolerance)
        {
            return false;
        }
        command(cmd_idx) = value;
    }
    out = command;
    return true;
}

bool FR3ModelUpdater::haltJointIndex(const std::string& jname, size_t& robot, size_t& joint) const
{
    // Command joints are "<robot>_fr3_joint<k>", robot in robot_names_ order (= robot states).
    const size_t pos = jname.rfind("joint");
    if (pos == std::string::npos || pos + 5 >= jname.size())
    {
        return false;
    }
    const int k = jname[pos + 5] - '1';
    if (k < 0 || k >= static_cast<int>(FR3_DOF))
    {
        return false;
    }
    for (size_t r = 0; r < robot_names_.size(); ++r)
    {
        if (jname.rfind(robot_names_[r] + "_", 0) == 0)
        {
            robot = r;
            joint = static_cast<size_t>(k);
            return true;
        }
    }
    return false;
}

bool FR3ModelUpdater::haltRobotQd(const std::string& jname, double& q_d) const
{
    size_t robot = 0;
    size_t joint = 0;
    if (!haltJointIndex(jname, robot, joint))
    {
        return false;
    }
    const franka::RobotState* state = getFrankaRobotState(robot);
    if (!state)
    {
        return false;
    }
    q_d = state->q_d[joint];
    return true;
}

bool FR3ModelUpdater::haltRobotDiverged(size_t& arm, double& offset)
{
    const size_t n = franka_robot_states_.size();
    if (n == 0 || halt_hold_index_.size() != manipulator_dof_)
    {
        return false;  // MuJoCo / no robot_state interface / nothing captured yet
    }
    if (halt_resync_cycles_.size() != n)
    {
        halt_resync_cycles_.assign(n, 0);
    }
    for (size_t r = 0; r < n; ++r)
    {
        const franka::RobotState* state = franka_robot_states_[r];
        if (!state)
        {
            halt_resync_cycles_[r] = 0;
            continue;
        }
        bool still = true;
        for (size_t j = 0; j < FR3_DOF; ++j)
        {
            if (std::abs(state->dq_d[j]) > kHaltStillVelocity || std::abs(state->ddq_d[j]) > kHaltStillAcceleration)
            {
                still = false;
                break;
            }
        }
        double largest = 0.0;
        for (size_t i = 0; i < manipulator_dof_; ++i)
        {
            const int index = halt_hold_index_[i];
            if (index < 0 || static_cast<size_t>(index) / FR3_DOF != r || !std::isfinite(halt_hold_value_[i]))
            {
                continue;
            }
            const double d = std::abs(state->q_d[static_cast<size_t>(index) % FR3_DOF] - halt_hold_value_[i]);
            largest = std::max(largest, d);
        }
        if (still && largest > kHaltSyncTolerance)
        {
            if (++halt_resync_cycles_[r] >= kHaltResyncCycles)
            {
                arm = r;
                offset = largest;
                std::fill(halt_resync_cycles_.begin(), halt_resync_cycles_.end(), 0);
                return true;
            }
        }
        else
        {
            halt_resync_cycles_[r] = 0;
        }
    }
    return false;
}

void FR3ModelUpdater::haltCommands()
{
    if (!getHandlesReady())
    {
        return;
    }

    if (has_position_command_interface_ && halt_initialized_)
    {
        size_t arm = 0;
        double offset = 0.0;
        if (haltRobotDiverged(arm, offset))
        {
            // The robot stands still at a q_d that is not the held pose: it is not executing
            // the hold.  franka_hardware recovered from a reflex, restarted position control
            // and holds the restart pose (q_d); moving from there to the old hold pose is
            // what trips the next discontinuity reflex.  Hold q_d instead.
            halt_initialized_ = false;
            halt_from_robot_q_d_ = true;
            RCLCPP_WARN(node_->get_logger(),
                        "[halt] %s: robot stands still at q_d %.6f rad away from the held pose "
                        "(control restart after a reflex?); holding the robot's q_d from now on",
                        arm < robot_names_.size() ? robot_names_[arm].c_str() : "?", offset);
        }
    }

    if (!halt_initialized_)
    {
        halt_position_.clear();
        halt_hold_index_.assign(manipulator_dof_, -1);
        halt_hold_value_.assign(manipulator_dof_, std::numeric_limits<double>::quiet_NaN());
        std::fill(halt_resync_cycles_.begin(), halt_resync_cycles_.end(), 0);
        for (size_t i = 0; i < manipulator_dof_; ++i)
        {
            const std::string jname = robot_handle_.mani_joints[i].command.get().get_name();
            if(jname.find(arm_id_) != std::string::npos && jname.find("joint") != std::string::npos)
            {
                double hold = robot_handle_.mani_joints[i].state[kPositionIndex].get().get_value();
                double robot_q_d = 0.0;
                if (has_position_command_interface_ && halt_from_robot_q_d_ && haltRobotQd(jname, robot_q_d) &&
                    std::isfinite(robot_q_d) && std::abs(robot_q_d - hold) <= kCommandReadTolerance)
                {
                    // After a control restart: exactly what the restarted robot holds.
                    hold = robot_q_d;
                }
                else if (has_position_command_interface_ && !halt_from_measured_)
                {
                    // Position mode: keep the last commanded position.  Switching q_d to the
                    // measured position is a step in the command (velocity/acceleration
                    // discontinuity reflex), e.g. while an object is squeezed.
                    // Not right after (re)activation (resetHalt): the robot's position control
                    // restarts from the measured pose, so the old command would be the step.
                    const double last_command = robot_handle_.mani_joints[i].command.get().get_value();
                    if (std::isfinite(last_command) && std::abs(last_command - hold) <= kCommandReadTolerance)
                    {
                        hold = last_command;
                    }
                }
                halt_position_[jname] = hold;
                size_t robot = 0;
                size_t joint = 0;
                if (haltJointIndex(jname, robot, joint))
                {
                    halt_hold_index_[i] = static_cast<int>(robot * FR3_DOF + joint);
                    halt_hold_value_[i] = hold;
                }
            }
            else
            {
                RCLCPP_WARN(node_->get_logger(), "Joint named [%s] does not enclude [%s_joint]. Halt command for [%s] is omitted!",
                            jname.c_str(), arm_id_.c_str(), jname.c_str());
            }
        }
        halt_initialized_ = true;
        halt_from_measured_ = false;
        halt_from_robot_q_d_ = false;
    }

    if (has_position_command_interface_)
    {
        for (size_t i = 0; i < robot_handle_.mani_joints.size(); ++i)
        {
            auto it = halt_position_.find(robot_handle_.mani_joints[i].command.get().get_name());
            if (it != halt_position_.end())
            {
                robot_handle_.mani_joints[i].command.get().set_value(it->second);
            }
        }
    }
    else if (has_velocity_command_interface_)
    {
        for (auto& h : robot_handle_.mani_joints) h.command.get().set_value(0.0);
    }
    else
    {
        const Eigen::Vector<double, FR3_DOF> kp{600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0};
        const Eigen::Vector<double, FR3_DOF> kv{30.0,   30.0,  30.0,  30.0,  10.0,  10.0,  5.0};

        for (size_t i = 0; i < robot_handle_.mani_joints.size(); ++i)
        {
            auto it = halt_position_.find(robot_handle_.mani_joints[i].command.get().get_name());
            if (it != halt_position_.end())
            {
                const std::string jname = it->first;
                const double q_halted = it->second;
                
                int arm_idx = -1;
                for (int joint_idx = 1; joint_idx <= FR3_DOF; ++joint_idx)
                {
                    if (jname.find(std::to_string(joint_idx)) != std::string::npos)
                    {
                        arm_idx = joint_idx - 1;  // 0-based index
                    }
                }
                if(arm_idx < 0)
                {
                    RCLCPP_WARN(node_->get_logger(), "Joint named [%s] exceed %s joint index [0 to %zu]. Halt command for [%s] set as 0!",
                                jname.c_str(), arm_id_.c_str(), static_cast<size_t>(FR3_DOF - 1), jname.c_str());
                    robot_handle_.mani_joints[i].command.get().set_value(0.0);
                    continue;
                }

                const double q_curr = robot_handle_.mani_joints[i].state[kPositionIndex].get().get_value();
                const double qdot_curr = (has_velocity_state_interface_) ? robot_handle_.mani_joints[i].state[kVelocityIndex].get().get_value() : 0.0;

                robot_handle_.mani_joints[i].command.get().set_value(kp[arm_idx] * (q_halted - q_curr) - kv[arm_idx] * (qdot_curr));
            }
        }
    }
}

bool FR3ModelUpdater::GripperMove(const std::string robot_name, const double width, const double speed)
{
    // 1. Check whether a hand is present in the URDF
    if (!has_hand_)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperMove] No hand detected in URDF.");
        return false;
    }

    // 2. Check whether a gripper client exists for the given robot_name
    auto it = gripper_clients_.find(robot_name);
    if (it == gripper_clients_.end() || !it->second.move)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperMove] No gripper client for robot '%s'.", robot_name.c_str());
        return false;
    }

    // 3. Check whether the action server is ready
    if (!it->second.move->action_server_is_ready())
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperMove] Action server not ready for robot '%s'.", robot_name.c_str());
        return false;
    }

    // 4. Validate input arguments
    constexpr double kMaxWidth = 0.08;   // maximum gripper opening width [m]
    constexpr double kMaxSpeed = 0.3;    // [m/s]
    if (width < 0.0 || width > kMaxWidth)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperMove] width=%.4f out of range [0.0, %.2f].", width, kMaxWidth);
        return false;
    }
    if (speed <= 0.0 || speed > kMaxSpeed)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperMove] speed=%.4f out of range (0.0, %.2f].", speed, kMaxSpeed);
        return false;
    }

    // 5. Send goal
    auto goal = franka_msgs::action::Move::Goal{};
    goal.width = width;
    goal.speed = speed;
    it->second.move->async_send_goal(goal);

    if (node_) RCLCPP_INFO(node_->get_logger(), "[GripperMove] '%s' width=%.4f speed=%.4f", robot_name.c_str(), width, speed);
    return true;
}

bool FR3ModelUpdater::GripperHoming(const std::string robot_name)
{
    if (!has_hand_)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperHoming] No hand detected in URDF.");
        return false;
    }

    auto it = gripper_clients_.find(robot_name);
    if (it == gripper_clients_.end() || !it->second.homing)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperHoming] No gripper client for robot '%s'.", robot_name.c_str());
        return false;
    }

    if (!it->second.homing->action_server_is_ready())
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperHoming] Action server not ready for robot '%s'.", robot_name.c_str());
        return false;
    }

    auto goal = franka_msgs::action::Homing::Goal{};
    it->second.homing->async_send_goal(goal);

    if (node_) RCLCPP_INFO(node_->get_logger(), "[GripperHoming] '%s'", robot_name.c_str());
    return true;
}

bool FR3ModelUpdater::GripperGrasp(const std::string robot_name, const double width, const double speed, const double force, const std::pair<double, double> epsilon)
{
    // 1. Check whether a hand is present in the URDF
    if (!has_hand_)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperGrasp] No hand detected in URDF.");
        return false;
    }

    // 2. Check whether a gripper client exists for the given robot_name
    auto it = gripper_clients_.find(robot_name);
    if (it == gripper_clients_.end() || !it->second.grasp)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperGrasp] No gripper client for robot '%s'.", robot_name.c_str());
        return false;
    }

    // 3. Check whether the action server is ready
    if (!it->second.grasp->action_server_is_ready())
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperGrasp] Action server not ready for robot '%s'.", robot_name.c_str());
        return false;
    }

    // 4. Validate input arguments
    constexpr double kMaxWidth   = 0.08;   // [m]
    constexpr double kMaxSpeed   = 0.3;    // [m/s]
    constexpr double kMaxForce   = 140.0;  // [N] maximum grasping force of the Franka gripper
    constexpr double kMaxEpsilon = 0.08;   // [m]
    if (width < 0.0 || width > kMaxWidth)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperGrasp] width=%.4f out of range [0.0, %.2f].", width, kMaxWidth);
        return false;
    }
    if (speed <= 0.0 || speed > kMaxSpeed)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperGrasp] speed=%.4f out of range (0.0, %.2f].", speed, kMaxSpeed);
        return false;
    }
    if (force <= 0.0 || force > kMaxForce)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperGrasp] force=%.2f out of range (0.0, %.1f].", force, kMaxForce);
        return false;
    }
    if (epsilon.first < 0.0 || epsilon.first > kMaxEpsilon || epsilon.second < 0.0 || epsilon.second > kMaxEpsilon)
    {
        if (node_) RCLCPP_WARN(node_->get_logger(), "[GripperGrasp] epsilon (%.4f, %.4f) out of range [0.0, %.2f].", epsilon.first, epsilon.second, kMaxEpsilon);
        return false;
    }

    // 5. Send goal
    auto goal = franka_msgs::action::Grasp::Goal{};
    goal.width          = width;
    goal.speed          = speed;
    goal.force          = force;
    goal.epsilon.inner  = epsilon.first;
    goal.epsilon.outer  = epsilon.second;
    it->second.grasp->async_send_goal(goal);

    if (node_) RCLCPP_INFO(node_->get_logger(), "[GripperGrasp] '%s' width=%.4f speed=%.4f force=%.2f epsilon=(%.4f, %.4f)",
                           robot_name.c_str(), width, speed, force, epsilon.first, epsilon.second);
    return true;
}

}  // namespace fr3_husky_controller
