/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef FSM_0315_HPP
#define FSM_0315_HPP

#include "fsm.hpp"
#include "rl_sdk.hpp"

namespace fsm_0315_namespace
{

inline void PoseControl(RLFSMState& state, float& percent, const std::vector<float>& target)
{
    auto& rl = state.rl;
    auto& command = state.fsm_command->motor_command;
    const auto& initial = rl.now_state.motor_state;
    const float duration = rl.params.Get<float>("pose_duration");
    const float u = std::clamp(percent, 0.0f, 1.0f);
    const auto kp = rl.params.Get<std::vector<float>>("fixed_kp");
    const auto kd = rl.params.Get<std::vector<float>>("fixed_kd");
    // Remote CubicSplinePos/Vel: preserve entry velocity, end at rest, then hold.
    for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
    {
        const float delta = target[i] - initial.q[i];
        command.q[i] = initial.q[i] + delta * u * u * (3 - 2 * u)
            + initial.dq[i] * duration * u * (1 - u) * (1 - u);
        command.dq[i] = delta * 6 * u * (1 - u) / duration
            + initial.dq[i] * (1 - 4 * u + 3 * u * u);
        command.kp[i] = kp[i];
        command.kd[i] = kd[i];
        command.tau[i] = 0;
    }
    for (int i : rl.params.Get<std::vector<int>>("wheel_indices"))
    {
        command.q[i] = 0;
        command.kp[i] = 0;
        if (u >= 1)
            command.dq[i] = std::abs(rl.control.x) > .1f ? 18.0f * rl.control.x : 0.0f;
    }
    percent = std::min(1.0f, percent + rl.params.Get<float>("dt") / duration);
}

class RLFSMStatePassive : public RLFSMState
{
public:
    RLFSMStatePassive(RL *rl) : RLFSMState(*rl, "RLFSMStatePassive") {}
    bool capture_pose = true;

    void Enter() override
    {
        capture_pose = true;
        std::cout << LOGGER::NOTE << "Entered passive mode. Press '0' (Keyboard) or 'A' (Gamepad) to switch to RLFSMStateGetUp." << std::endl;
    }

    void Run() override
    {
        if (capture_pose)
        {
            rl.now_state = *fsm_state;
            capture_pose = false;
        }
        for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
        {
            fsm_command->motor_command.q[i] = rl.now_state.motor_state.q[i];
            fsm_command->motor_command.dq[i] = 0;
            fsm_command->motor_command.kp[i] = 0;
            fsm_command->motor_command.kd[i] = rl.params.Get<float>("passive_kd");
            fsm_command->motor_command.tau[i] = 0;
        }
    }

    void Exit() override {}

    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::Num0 || rl.control.current_gamepad == Input::Gamepad::A)
        {
            return "RLFSMStateGetUp";
        }
        if (rl.control.current_keyboard == Input::Keyboard::Num9 || rl.control.current_gamepad == Input::Gamepad::B)
            return "RLFSMStateGetDown";
        return state_name_;
    }
};

class RLFSMStateGetUp : public RLFSMState
{
public:
    RLFSMStateGetUp(RL *rl) : RLFSMState(*rl, "RLFSMStateGetUp") {}

    float percent_getup = 0.0f;
    std::string requested_state;

    void Enter() override
    {
        percent_getup = 0.0f;
        requested_state.clear();
        rl.now_state = *fsm_state;
        rl.start_state = rl.now_state;
    }

    void Run() override
    {
        PoseControl(*this, percent_getup, rl.params.Get<std::vector<float>>("stand_dof_pos",
            rl.params.Get<std::vector<float>>("default_dof_pos")));
    }

    void Exit() override {}

    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::P || rl.control.current_gamepad == Input::Gamepad::LB_X ||
            rl.control.current_gamepad == Input::Gamepad::Y)
        {
            return "RLFSMStatePassive";
        }
        // Keep the latest mode request until the stand-up interpolation finishes.
        if (rl.control.current_keyboard == Input::Keyboard::Num1 ||
            rl.control.current_gamepad == Input::Gamepad::X ||
            rl.control.current_gamepad == Input::Gamepad::RB_DPadUp)
            requested_state = "RLFSMStateRLLocomotion";
        if (rl.control.current_keyboard == Input::Keyboard::Num9 || rl.control.current_gamepad == Input::Gamepad::B)
            requested_state = "RLFSMStateGetDown";
        if (percent_getup >= 1.0f && !requested_state.empty())
            return requested_state;
        return state_name_;
    }
};

class RLFSMStateGetDown : public RLFSMState
{
public:
    RLFSMStateGetDown(RL *rl) : RLFSMState(*rl, "RLFSMStateGetDown") {}

    float percent_getdown = 0.0f;

    void Enter() override
    {
        percent_getdown = 0.0f;
        rl.now_state = *fsm_state;
    }

    void Run() override
    {
        PoseControl(*this, percent_getdown, rl.params.Get<std::vector<float>>("lie_down_pos"));
    }

    void Exit() override {}

    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::P || rl.control.current_gamepad == Input::Gamepad::LB_X ||
            rl.control.current_gamepad == Input::Gamepad::Y)
        {
            return "RLFSMStatePassive";
        }
        else if (rl.control.current_keyboard == Input::Keyboard::Num0 || rl.control.current_gamepad == Input::Gamepad::A)
        {
            return "RLFSMStateGetUp";
        }
        return state_name_;
    }
};

class RLFSMStateRLLocomotion : public RLFSMState
{
public:
    RLFSMStateRLLocomotion(RL *rl) : RLFSMState(*rl, "RLFSMStateRLLocomotion") {}

    float percent_transition = 0.0f;

    void Enter() override
    {
        percent_transition = 0.0f;
        rl.episode_length_buf = 0;

        std::string robot_config_path = rl.robot_name + "/" + rl.config_name;
        try
        {
            rl.InitRL(robot_config_path);
            rl.now_state = *fsm_state;
            rl.rl_init_done = true;
        }
        catch (const std::exception& e)
        {
            std::cout << LOGGER::ERROR << "InitRL() failed: " << e.what() << std::endl;
            rl.rl_init_done = false;
            rl.fsm.RequestStateChange("RLFSMStatePassive");
        }
    }

    void Run() override
    {
        if (!rl.rl_init_done) return;

        std::cout << "\r\033[K" << std::flush << LOGGER::INFO << "RL Controller [" << rl.config_name << "] x:" << rl.control.x << " y:" << rl.control.y << " yaw:" << rl.control.yaw << std::flush;
        RLControl();
    }

    void Exit() override
    {
        rl.rl_init_done = false;
    }

    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::P || rl.control.current_gamepad == Input::Gamepad::LB_X ||
            rl.control.current_gamepad == Input::Gamepad::Y)
        {
            return "RLFSMStatePassive";
        }
        else if (rl.control.current_keyboard == Input::Keyboard::Num9 || rl.control.current_gamepad == Input::Gamepad::B)
        {
            return "RLFSMStateGetDown";
        }
        else if (rl.control.current_keyboard == Input::Keyboard::Num0 || rl.control.current_gamepad == Input::Gamepad::A)
        {
            return "RLFSMStateGetUp";
        }
        else if (rl.control.current_keyboard == Input::Keyboard::Num1 || rl.control.current_gamepad == Input::Gamepad::RB_DPadUp)
        {
            return "RLFSMStateRLLocomotion";
        }
        return state_name_;
    }
};

} // namespace fsm_0315_namespace

class FSM0315Factory : public FSMFactory
{
public:
    FSM0315Factory(const std::string& initial) : initial_state_(initial) {}
    std::shared_ptr<FSMState> CreateState(void *context, const std::string &state_name) override
    {
        RL *rl = static_cast<RL *>(context);
        if (state_name == "RLFSMStatePassive")
            return std::make_shared<fsm_0315_namespace::RLFSMStatePassive>(rl);
        else if (state_name == "RLFSMStateGetUp")
            return std::make_shared<fsm_0315_namespace::RLFSMStateGetUp>(rl);
        else if (state_name == "RLFSMStateGetDown")
            return std::make_shared<fsm_0315_namespace::RLFSMStateGetDown>(rl);
        else if (state_name == "RLFSMStateRLLocomotion")
            return std::make_shared<fsm_0315_namespace::RLFSMStateRLLocomotion>(rl);
        return nullptr;
    }
    std::string GetType() const override { return "0315"; }
    std::vector<std::string> GetSupportedStates() const override
    {
        return {
            "RLFSMStatePassive",
            "RLFSMStateGetUp",
            "RLFSMStateGetDown",
            "RLFSMStateRLLocomotion"
        };
    }
    std::string GetInitialState() const override { return initial_state_; }
private:
    std::string initial_state_;
};

REGISTER_FSM_FACTORY(FSM0315Factory, "RLFSMStatePassive")

#endif // FSM_0315_HPP
