#pragma once

/// @file torque_solver.hpp
/// @brief Abstract torque-solver interface and a pass-through (position-IK only) implementation.
///   Reserved for future non-QP solvers (inverse dynamics, velocity IK, etc.); the active
///   standing controller in GaitController bypasses this layer entirely.

#include "g1_controller/robot_state.hpp"
#include "g1_controller/gait_controller.hpp"
#include "g1_controller/desired_command.hpp"

/// @brief Interface between the IK/gait layer and final motor commands.
class TorqueSolverBase {
public:
    /// @brief Compute motor targets for the current tick.
    /// @param state Current robot sensor state.
    /// @param ik_targets Desired joint targets from the gait/IK layer.
    /// @param cmd High-level velocity and mode command.
    /// @return Final joint targets to send to the hardware.
    virtual JointTargets solve(const RobotState&     state,
                               const JointTargets&   ik_targets,
                               const DesiredCommand& cmd) = 0;
    virtual ~TorqueSolverBase() = default;
};

/// @brief Pass-through solver — forwards IK targets unmodified; PD gains on the motor handle execution.
class TorqueSolverPosIK : public TorqueSolverBase {
public:
    /// @brief Returns @p ik_targets unchanged.
    JointTargets solve(const RobotState&     /*state*/,
                       const JointTargets&   ik_targets,
                       const DesiredCommand& /*cmd*/) override
    {
        return ik_targets;
    }
};
