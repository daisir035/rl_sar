/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef TITA_FSM_HPP
#define TITA_FSM_HPP

#include "fsm.hpp"
#include "rl_sdk.hpp"
#include <cmath>

namespace tita_fsm
{

class RLFSMStatePassive : public RLFSMState
{
public:
    RLFSMStatePassive(RL* rl) : RLFSMState(*rl, "RLFSMStatePassive") {}
    void Enter() override
    {
        rl.rl_init_done = false;
        std::cout << LOGGER::NOTE << "TITA ready: 0 / 1 (Stand / RL) releases directly into RL; R resets." << std::endl;
    }
    void Run() override
    {
        for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
        {
            fsm_command->motor_command.q[i] = fsm_state->motor_state.q[i];
            fsm_command->motor_command.dq[i] = 0;
            fsm_command->motor_command.kp[i] = 0;
            fsm_command->motor_command.kd[i] = 1;
            fsm_command->motor_command.tau[i] = 0;
        }
    }
    void Exit() override {}
    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::Num0 ||
            rl.control.current_keyboard == Input::Keyboard::Num1 ||
            rl.control.current_gamepad == Input::Gamepad::A ||
            rl.control.current_gamepad == Input::Gamepad::RB_DPadUp)
            return "RLFSMStateRLLocomotion";
        return state_name_;
    }
};

class RLFSMStateRLLocomotion : public RLFSMState
{
    bool loaded_ = false;
    unsigned ticks_ = 0;
public:
    RLFSMStateRLLocomotion(RL* rl) : RLFSMState(*rl, "RLFSMStateRLLocomotion") {}
    void Enter() override
    {
        loaded_ = false;
        ticks_ = 0;
        rl.rl_init_done = false;
        rl.episode_length_buf = 0;
        rl.config_name = "mjlab";
        try
        {
            rl.InitRL(rl.robot_name + "/" + rl.config_name);
            if (rl.model->get_model_type() != "onnx")
                throw std::runtime_error("TITA MJLab requires the two-input ONNX export");
            if (rl.params.Get<int>("decimation") < 1)
                throw std::runtime_error("TITA decimation must be positive");
            loaded_ = true;
        }
        catch (const std::exception& e)
        {
            std::cout << LOGGER::ERROR << "TITA policy load failed: " << e.what() << std::endl;
            rl.fsm.RequestStateChange("RLFSMStatePassive");
        }
    }
    void Run() override
    {
        if (!loaded_ || (rl.rl_init_done && !rl.simulation_running)) return;
        try
        {
            if (ticks_++ % rl.params.Get<int>("decimation") == 0)
            {
                std::lock_guard<std::mutex> lock(rl.model_mutex);
                rl.obs.ang_vel = fsm_state->imu.gyroscope;
                rl.obs.base_quat = fsm_state->imu.quaternion;
                rl.obs.dof_pos = fsm_state->motor_state.q;
                rl.obs.dof_vel = fsm_state->motor_state.dq;
                rl.obs.commands = {rl.control.x, 0.0f, rl.control.yaw};
                const auto current = rl.ComputeObservation();
                if (current.size() != 33)
                    throw std::runtime_error("TITA observation must contain 33 values");
                if (rl.episode_length_buf == 0) rl.history_obs_buf.reset({0}, current);
                else rl.history_obs_buf.insert(current);
                rl.history_obs = rl.history_obs_buf.get_obs_vec(rl.params.Get<std::vector<int>>("observations_history"));
                if (rl.history_obs.size() != 330)
                    throw std::runtime_error("TITA history must contain 10 time-ordered frames");
                const auto actions = rl.model->forward({current, rl.history_obs});
                if (actions.size() != 8 || !std::all_of(actions.begin(), actions.end(), [](float x) { return std::isfinite(x); }))
                    throw std::runtime_error("TITA policy returned invalid actions");
                // Preserve raw actions in history; only final targets are clipped.
                rl.obs.actions = actions;
                rl.ComputeOutput(actions, rl.output_dof_pos, rl.output_dof_vel, rl.output_dof_tau);
                ++rl.episode_length_buf;
            }
            for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
            {
                fsm_command->motor_command.q[i] = rl.output_dof_pos[i];
                fsm_command->motor_command.dq[i] = rl.output_dof_vel[i];
                fsm_command->motor_command.kp[i] = rl.params.Get<std::vector<float>>("rl_kp")[i];
                fsm_command->motor_command.kd[i] = rl.params.Get<std::vector<float>>("rl_kd")[i];
                fsm_command->motor_command.tau[i] = 0;
            }
            rl.rl_init_done = true;
        }
        catch (const std::exception& e)
        {
            loaded_ = false;
            rl.rl_init_done = false;
            std::cout << LOGGER::ERROR << "TITA inference stopped: " << e.what() << std::endl;
            rl.fsm.RequestStateChange("RLFSMStatePassive");
        }
    }
    void Exit() override { rl.rl_init_done = false; }
    std::string CheckChange() override
    {
        if (!loaded_ || rl.control.current_keyboard == Input::Keyboard::P ||
            rl.control.current_keyboard == Input::Keyboard::Num9 ||
            rl.control.current_gamepad == Input::Gamepad::LB_X ||
            rl.control.current_gamepad == Input::Gamepad::B)
            return "RLFSMStatePassive";
        return state_name_;
    }
};
} // namespace tita_fsm

class TITAFSMFactory : public FSMFactory
{
    std::string initial_state_;
public:
    TITAFSMFactory(const std::string& initial) : initial_state_(initial) {}
    std::shared_ptr<FSMState> CreateState(void* context, const std::string& name) override
    {
        auto* rl = static_cast<RL*>(context);
        if (name == "RLFSMStatePassive") return std::make_shared<tita_fsm::RLFSMStatePassive>(rl);
        if (name == "RLFSMStateRLLocomotion") return std::make_shared<tita_fsm::RLFSMStateRLLocomotion>(rl);
        return nullptr;
    }
    std::string GetType() const override { return "tita"; }
    std::vector<std::string> GetSupportedStates() const override
    {
        return {"RLFSMStatePassive", "RLFSMStateRLLocomotion"};
    }
    std::string GetInitialState() const override { return initial_state_; }
};

REGISTER_FSM_FACTORY(TITAFSMFactory, "RLFSMStatePassive")
#endif
