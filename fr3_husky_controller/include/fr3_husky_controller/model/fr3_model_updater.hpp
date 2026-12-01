#pragma once

#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Eigen>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <franka_semantic_components/franka_robot_model.hpp>

#include "fr3_husky_controller/model/model_updater_base.hpp"

#include "dyros_robot_controller/manipulator/robot_data.h"
#include "dyros_robot_controller/manipulator/robot_controller.h"


namespace fr3_husky_controller
{

class FR3ModelUpdater final : public ModelUpdaterBase
{
    public:
        FR3ModelUpdater() = default;
        bool initialize(size_t num_robots,
                        size_t manipulator_dof,
                        double dt,
                        const std::vector<std::string>& robot_names,
                        const std::vector<std::string>& ee_names) override;
        void setDRCRobotData(const std::shared_ptr<drc::Manipulator::RobotData>&& robot_data) { robot_data_ = std::move(robot_data); }
        void setDRCRobotController(const std::shared_ptr<drc::Manipulator::RobotController>&& robot_controller) { robot_controller_ = std::move(robot_controller); }
        void updateJointStates() override;
        void updateRobotData() override;
        void haltCommands() override;
        bool getHandlesReady() const override { return !robot_handle_.mani_joints.empty(); }
        void setInitFromCurrent();
        void writeCommand(const Eigen::VectorXd& command);
        // Last value written to the position command interface, in writeCommand() order.
        // False (out untouched) unless the position interface is active and every joint
        // command is finite and within kCommandReadTolerance of the measured position.
        bool readPositionCommand(Eigen::VectorXd& out);
        // A held position command farther than this from the measured position is
        // treated as stale (e.g. never written) and the measured position is used.
        static constexpr double kCommandReadTolerance = 0.2;  // rad

        bool GripperMove(const std::string robot_name, const double width, const double speed = 0.1);
        bool GripperOpen(const std::string robot_name, const double speed = 0.1)  { return GripperMove(robot_name, 0.08, speed); }
        bool GripperClose(const std::string robot_name, const double speed = 0.1) { return GripperMove(robot_name, 0.00, speed); }
        bool GripperHoming(const std::string robot_name);
        bool GripperGrasp(const std::string robot_name,
                          const double width = 0.0, 
                          const double speed = 0.1, 
                          const double force = 30.0, 
                          const std::pair<double, double> epsilon = std::make_pair<double, double>(0.08, 0.08));

    public:
        std::shared_ptr<drc::Manipulator::RobotData> robot_data_;
        std::shared_ptr<drc::Manipulator::RobotController> robot_controller_;
        
        // ========================================================================
        // ======================= Manipulator State Data =========================
        // ========================================================================
        // Initial
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> q_init_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> qdot_init_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> qddot_init_;
        Eigen::VectorXd q_total_init_;
        Eigen::VectorXd qdot_total_init_;
        Eigen::VectorXd qddot_total_init_;

        // Current
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> q_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> qdot_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> qddot_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> torque_;
        Eigen::VectorXd q_total_;
        Eigen::VectorXd qdot_total_;
        Eigen::VectorXd qddot_total_;
        Eigen::VectorXd torque_total_;

        // Desired
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> q_desired_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> qdot_desired_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> qddot_desired_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> torque_desired_;
        Eigen::VectorXd q_desired_total_;
        Eigen::VectorXd qdot_desired_total_;
        Eigen::VectorXd qddot_desired_total_;
        Eigen::VectorXd torque_desired_total_;

        // Dynamics
        std::map<std::string, Eigen::Matrix<double, FR3_DOF, FR3_DOF>> M_;
        std::map<std::string, Eigen::Matrix<double, FR3_DOF, FR3_DOF>> M_inv_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> c_;
        std::map<std::string, Eigen::Vector<double, FR3_DOF>> g_;
        Eigen::MatrixXd M_total_;
        Eigen::MatrixXd M_inv_total_;
        Eigen::VectorXd c_total_;
        Eigen::VectorXd g_total_;
        
        // ========================================================================
        // ============================= Task Space Data ==========================
        // ========================================================================
        std::map<std::string, Eigen::Affine3d> x_init_;
        std::map<std::string, Eigen::Vector6d> xdot_init_;
        std::map<std::string, Eigen::Affine3d> x_;
        std::map<std::string, Eigen::Vector6d> xdot_;
        std::map<std::string, Eigen::Matrix<double, 6, FR3_DOF>> J_;
        std::map<std::string, Eigen::Affine3d> x_desired_;
        std::map<std::string, Eigen::Vector6d> xdot_desired_;

    private:
        // Real robot, position interface, while holding: an arm whose robot stands still
        // (dq_d, ddq_d ~ 0) at a q_d other than the held pose for kHaltResyncCycles cycles
        // is not executing the hold (franka_hardware restarted position control after a
        // reflex and holds the restart pose).  arm / offset: that arm, largest |q_d - hold|.
        bool haltRobotDiverged(size_t& arm, double& offset);
        // "<robot>_fr3_joint<k>" -> robot index (robot_names_ order) and joint 0..6.
        bool haltJointIndex(const std::string& jname, size_t& robot, size_t& joint) const;
        // The robot's q_d of the command joint jname (false: no robot state / not found).
        bool haltRobotQd(const std::string& jname, double& q_d) const;
        static constexpr double kHaltSyncTolerance = 1.0e-6;      // rad
        static constexpr double kHaltStillVelocity = 1.0e-6;      // rad/s
        static constexpr double kHaltStillAcceleration = 1.0e-4;  // rad/s^2
        static constexpr int kHaltResyncCycles = 5;
        std::vector<int> halt_hold_index_;     // per command joint: robot * 7 + joint, -1 if none
        std::vector<double> halt_hold_value_;  // per command joint: held position
        std::vector<int> halt_resync_cycles_;  // per arm: consecutive still-but-diverged cycles
};

}  // namespace fr3_husky_controller
