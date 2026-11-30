#include "rl_sdk.hpp"
#include "fsm_all.hpp"
#include <limits>
#include <unistd.h>

static void require(bool value, const char* message)
{
    if (!value) throw std::runtime_error(message);
}

static void near(float actual, float expected, float tolerance = 1e-5f)
{
    if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance)
        throw std::runtime_error("Value mismatch: " + std::to_string(actual) + " != " + std::to_string(expected));
}

struct Harness : RL
{
    std::vector<float> Forward() override { return ForwardBasicWalk(episode_length_buf * .02 + .02); }
    void GetState(RobotState<float>*) override {}
    void SetCommand(const RobotCommand<float>*) override {}
};

struct FixedModel : InferenceRuntime::Model
{
    std::vector<float> output = std::vector<float>(16, 200.0f);
    bool load(const std::string&) override { return true; }
    bool is_loaded() const override { return true; }
    std::string get_model_type() const override { return "test"; }
    std::vector<float> forward(const std::vector<std::vector<float>>& inputs) override
    {
        require(inputs.size() == 1 && inputs[0].size() == 550, "history tensor size");
        return output;
    }
};

int main()
{
    try
    {
        Harness rl;
        int keyboard_pipe[2];
        require(pipe(keyboard_pipe) == 0, "keyboard pipe failed");
        const int saved_stdin = dup(STDIN_FILENO);
        require(saved_stdin >= 0 && dup2(keyboard_pipe[0], STDIN_FILENO) >= 0, "redirect stdin failed");
        // QProcess leaves an empty stdin pipe open; keyboard polling must not wait.
        alarm(2);
        rl.KeyboardInterface();
        alarm(0);
        require(dup2(saved_stdin, STDIN_FILENO) >= 0, "restore stdin failed");
        close(saved_stdin);
        close(keyboard_pipe[0]);
        close(keyboard_pipe[1]);
        rl.robot_name = "0315";
        rl.ReadYaml("0315", "base.yaml");
        rl.InitRL("0315/basic_walk");
        {
            Harness entry;
            entry.robot_name = "0315";
            entry.InitRL("0315/basic_walk");
            entry.fsm = *FSMManager::GetInstance().CreateFSM("0315", &entry);
            entry.fsm.RequestStateChange("RLFSMStateGetUp");
            entry.control.SetGamepad(Input::Gamepad::X);
            entry.StateController(&entry.robot_state, &entry.robot_command);
            entry.control = {};
            auto getting_up = std::dynamic_pointer_cast<fsm_0315_namespace::RLFSMStateGetUp>(entry.fsm.current_state_);
            require(bool(getting_up), "startup did not enter get-up");
            getting_up->percent_getup = 1;
            entry.StateController(&entry.robot_state, &entry.robot_command);
            entry.StateController(&entry.robot_state, &entry.robot_command);
            require(entry.rl_init_done, "RL press on the get-up entry tick was lost");
        }
        RobotState<float> pose_state;
        RobotCommand<float> pose_command;
        pose_state.motor_state.resize(16);
        pose_command.motor_command.resize(16);
        pose_state.motor_state.dq[1] = .2f;
        fsm_0315_namespace::RLFSMStateGetUp stand(&rl);
        stand.fsm_state = &pose_state;
        stand.fsm_command = &pose_command;
        stand.Enter();
        stand.Run();
        near(pose_command.motor_command.q[1], 0);
        near(pose_command.motor_command.dq[1], .2f);
        near(pose_command.motor_command.kp[1], 100);
        near(pose_command.motor_command.kd[1], 1.5f);
        near(pose_command.motor_command.kp[12], 0);
        near(pose_command.motor_command.kd[12], .5f);
        stand.percent_getup = .5f;
        stand.Run();
        near(pose_command.motor_command.q[1], .445f);
        near(pose_command.motor_command.dq[1], .5425f);
        stand.percent_getup = 1;
        stand.Run();
        near(pose_command.motor_command.q[1], .79f);
        near(pose_command.motor_command.dq[1], 0);
        pose_command.motor_command.q[1] = -9;
        stand.Run();
        near(pose_command.motor_command.q[1], .79f);
        rl.control.x = .2f;
        stand.Run();
        near(pose_command.motor_command.dq[12], 3.6f);
        rl.control.x = 0;
        fsm_0315_namespace::RLFSMStateGetDown lie(&rl);
        lie.fsm_state = &pose_state;
        lie.fsm_command = &pose_command;
        lie.Enter();
        lie.percent_getdown = 1;
        lie.Run();
        near(pose_command.motor_command.q[1], 1.55f);
        near(pose_command.motor_command.q[2], -2.65f);
        require(lie.CheckChange() == "RLFSMStateGetDown", "lie-down must hold instead of entering damping");
        fsm_0315_namespace::RLFSMStatePassive passive(&rl);
        passive.Enter(); // Initial FSM entry precedes attachment of state/command pointers.
        passive.fsm_state = &pose_state;
        passive.fsm_command = &pose_command;
        passive.Run();
        for (int i = 0; i < 16; ++i)
        {
            near(pose_command.motor_command.kp[i], 0);
            near(pose_command.motor_command.kd[i], 2);
        }
        // A short RL request during get-up must survive until the pose is ready.
        for (bool keyboard : {false, true})
        {
            stand.Enter();
            rl.control = {};
            if (keyboard) rl.control.SetKeyboard(Input::Keyboard::Num1);
            else rl.control.SetGamepad(Input::Gamepad::X);
            require(stand.CheckChange() == "RLFSMStateGetUp", "RL bypassed get-up");
            rl.control = {};
            stand.percent_getup = 1;
            require(stand.CheckChange() == "RLFSMStateRLLocomotion", "early RL request was lost");
        }
        stand.Enter();
        rl.control = {};
        rl.control.SetGamepad(Input::Gamepad::B);
        stand.CheckChange();
        rl.control = {};
        stand.percent_getup = 1;
        require(stand.CheckChange() == "RLFSMStateGetDown", "early lie-down request was lost");
        stand.Enter();
        rl.control.SetGamepad(Input::Gamepad::X);
        stand.CheckChange();
        rl.control.SetGamepad(Input::Gamepad::Y);
        require(stand.CheckChange() == "RLFSMStatePassive", "Y must cancel pending RL");
        stand.Enter();
        rl.control = {};
        stand.percent_getup = 1;
        require(stand.CheckChange() == "RLFSMStateGetUp", "stale RL request survived re-entry");
        rl.control.SetGamepad(Input::Gamepad::RB_DPadUp);
        require(stand.CheckChange() == "RLFSMStateRLLocomotion", "legacy RL shortcut broken");
        rl.control.SetGamepad(Input::Gamepad::Y);
        require(lie.CheckChange() == "RLFSMStatePassive", "Y must exit get-down");
        fsm_0315_namespace::RLFSMStateRLLocomotion locomotion(&rl);
        require(locomotion.CheckChange() == "RLFSMStatePassive", "Y must exit RL");
        rl.control = {};
        rl.control.SetGamepad(Input::Gamepad::X);
        rl.StateController(&pose_state, &pose_command);
        require(!rl.control.navigation_mode, "X still toggles navigation on 0315");
        rl.control = {};
        near(rl.params.Get<std::vector<float>>("rl_kp")[1], 30);
        near(rl.params.Get<std::vector<float>>("rl_kd")[1], 2.5f);
        near(rl.params.Get<std::vector<float>>("rl_kd")[12], .6f);
        require(FSMManager::GetInstance().IsTypeSupported("0315"), "0315 missing");
        require(!FSMManager::GetInstance().IsTypeSupported("tita"), "unsupported FSM enabled");
        bool rejected = false;
        try { rl.InitRL("0315/my_policy"); } catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "legacy policy accepted");
        const auto fixture = YAML::LoadFile(std::string(CMAKE_CURRENT_SOURCE_DIR) + "/test/v2_control_fixture.json");
        for (const auto& tick : fixture)
        {
            rl.UpdateBasicWalkCommands(tick["request"].as<std::vector<float>>());
            rl.UpdateBasicWalkPhase(tick["time"].as<double>());
            for (size_t i = 0; i < 3; ++i) near(rl.obs.commands[i], tick["command"][i].as<float>());
            near(rl.phase_previous, tick["phase"].as<float>());
        }
        rl.InitRL("0315/basic_walk");

        const auto initial = rl.ComputeObservation();
        require(initial.size() == 55, "55-frame shape");
        for (size_t i = 0; i < 55; ++i)
            near(initial[i], i == 5 ? -1.0f : (i == 10 ? 1.0f : 0.0f));
        const auto actual = rl.ForwardBasicWalk(.02);
        require(actual.size() == 16 && rl.history_obs.size() == 550, "real ONNX signature");
        for (size_t i = 0; i < 495; ++i) near(rl.history_obs[i], 0);
        for (size_t i = 0; i < 55; ++i) near(rl.history_obs[495 + i], initial[i]);
        const auto raw = rl.model->forward({rl.history_obs});
        for (size_t i = 0; i < 12; ++i) near(actual[i], raw[i]);
        for (size_t i = 12; i < 16; ++i) near(actual[i], 0);

        rl.obs.ang_vel = {4, -8, 12};
        rl.obs.dof_pos[0] += .2f;
        rl.obs.dof_pos[12] = 100; // Wheels must not occupy leg-position slots.
        rl.obs.dof_vel[15] = 20;
        rl.obs.actions[0] = 500;
        rl.obs.commands = {.3f, -.4f, .8f};
        rl.phase_previous = .25f;
        auto frame = rl.ComputeObservation();
        near(frame[0], 1); near(frame[1], -2); near(frame[2], 3);
        near(frame[11], .2f); near(frame[38], 1); near(frame[39], 360);
        near(frame[6], .3f); near(frame[7], -.4f); near(frame[8], .8f);
        near(frame[9], 1); near(frame[10], 0);
        rl.obs.base_quat = {std::sqrt(.5f), std::sqrt(.5f), 0, 0};
        frame = rl.ComputeObservation();
        near(frame[3], 0); near(frame[4], -1); near(frame[5], 0);

        rl.InitRL("0315/basic_walk");
        rl.UpdateBasicWalkCommands({1.3f, .8f, -.8f});
        near(rl.obs.commands[0], .06f); near(rl.obs.commands[1], .06f); near(rl.obs.commands[2], -.08f);
        rl.UpdateBasicWalkCommands({.065f, .065f, -.085f});
        near(rl.obs.commands[0], .065f); near(rl.obs.commands[2], -.085f);
        rl.processed_commands = {1.3f, .03f, .03f};
        rl.UpdateBasicWalkCommands(rl.processed_commands);
        rl.UpdateBasicWalkPhase(.02);
        near(rl.phase_previous, 0); near(rl.obs.commands[1], 0); near(rl.processed_commands[1], .03f);
        rl.obs.commands = {1.3f, .1f, 0};
        rl.UpdateBasicWalkPhase(.04);
        near(rl.phase_previous, .02f / .55f);
        rl.obs.commands = {1.3f, 0, 0};
        rl.UpdateBasicWalkPhase(.28);
        require(rl.phase_running, "stopped before half-cycle crossing");
        rl.UpdateBasicWalkPhase(.30);
        require(!rl.phase_running, "missed half-cycle stop");
        near(rl.phase_previous, 0);

        rl.InitRL("0315/basic_walk");
        rl.model = std::make_unique<FixedModel>();
        rl.obs.commands = {.019f, .8f, .8f};
        rl.obs.actions = rl.ForwardBasicWalk(.02);
        near(rl.obs.actions[0], 200); near(rl.obs.actions[12], 0);
        rl.obs.commands = {.02f, .8f, .8f};
        rl.obs.actions = rl.ForwardBasicWalk(.04);
        near(rl.history_obs[495 + 39], 200); near(rl.history_obs[495 + 51], 0);
        near(rl.obs.actions[12], 200); // Equality passes gate; history remains raw.
        rl.ComputeOutput(rl.obs.actions, rl.output_dof_pos, rl.output_dof_vel, rl.output_dof_tau);
        near(rl.output_dof_pos[0], 25); near(rl.output_dof_vel[12], 100);
        auto negative = std::vector<float>(16, -200);
        rl.ComputeOutput(negative, rl.output_dof_pos, rl.output_dof_vel, rl.output_dof_tau);
        near(rl.output_dof_pos[0], -25); near(rl.output_dof_vel[12], -100);
        auto small = std::vector<float>(16, 1);
        rl.ComputeOutput(small, rl.output_dof_pos, rl.output_dof_vel, rl.output_dof_tau);
        near(rl.output_dof_tau[0], 0); near(rl.output_dof_tau[12], 0);
        near(30.0f * (rl.output_dof_pos[0] - rl.obs.dof_pos[0]), 7.5f);
        near(.6f * (rl.output_dof_vel[12] - rl.obs.dof_vel[12]), 3.0f);
        small[0] = std::numeric_limits<float>::quiet_NaN();
        rejected = false;
        try { rl.ComputeOutput(small, rl.output_dof_pos, rl.output_dof_vel, rl.output_dof_tau); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "nonfinite action accepted");
        ObservationBuffer history(1, {1}, 10, "time");
        history.insert({3});
        require(history.get_obs_vec({9}).size() == 1, "history age incorrectly treated as term index");
        near(history.get_obs_vec({0})[0], 3);
        std::cout << "V2 observation, phase, command, history, control, and real ONNX checks passed\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
