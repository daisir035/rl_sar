#include "fsm_tita.hpp"
#include <mujoco/mujoco.h>
#include <cmath>
#include <iostream>
#include <stdexcept>

static void check(bool value, const char* message)
{
    if (!value) throw std::runtime_error(message);
}

class TestRL : public RL
{
public:
    std::vector<float> Forward() override { throw std::runtime_error("Unexpected single-input inference"); }
    void GetState(RobotState<float>*) override {}
    void SetCommand(const RobotCommand<float>*) override {}
};

int main(int argc, char** argv)
{
    check(Control::JoystickCommand(.6f, .4f, -.8f, true) == std::array<float, 3>{.6f, 0.f, .4f}, "TITA left stick must control forward and yaw");
    check(Control::JoystickCommand(-.6f, -.4f, .8f, true) == std::array<float, 3>{-.6f, 0.f, -.4f}, "TITA reverse/right signs differ");
    check(Control::JoystickCommand(0.f, 0.f, 1.f, true) == std::array<float, 3>{0.f, 0.f, 0.f}, "TITA right stick must not command motion");
    check(Control::JoystickCommand(.6f, .4f, -.8f, false) == std::array<float, 3>{.6f, .4f, -.8f}, "Other robots must retain their stick mapping");
    if (argc == 2)
    {
        auto single = InferenceRuntime::ModelFactory::load_model(argv[1]);
        check(single && single->forward({{1.f, 2.f, 3.f}}) == std::vector<float>({1.f, 2.f, 3.f}),
              "Single-input ONNX compatibility failed");
    }
    const std::string directory = std::string(POLICY_DIR) + "/tita/mjlab/";
    auto model = InferenceRuntime::ModelFactory::load_model(directory + "policy.onnx");
    check(model != nullptr, "ONNX did not load");
    const auto reference = YAML::LoadFile(directory + "reference.json");
    const auto current = reference["current"].as<std::vector<float>>();
    const auto history = reference["history"].as<std::vector<float>>();
    const auto expected = reference["actions"].as<std::vector<float>>();
    const auto actions = model->forward({current, history});
    check(actions.size() == 8, "Wrong action count");
    for (int i = 0; i < 8; ++i)
        check(std::abs(actions[i] - expected[i]) < 1e-4f, "C++ inference differs from TorchScript");
    bool rejected = false;
    try { model->forward({current}); } catch (const std::exception&) { rejected = true; }
    check(rejected, "Missing second input was accepted");
    rejected = false;
    try { model->forward({current, current}); } catch (const std::exception&) { rejected = true; }
    check(rejected, "Incorrect history shape was accepted");

    char error[1024] = {};
    mjModel* mj = mj_loadXML((directory + "scene.xml").c_str(), nullptr, error, sizeof(error));
    if (!mj) throw std::runtime_error(error);
    mjData* data = mj_makeData(mj);
    for (const auto key : {Input::Keyboard::Num0, Input::Keyboard::Num1})
    {
        TestRL rl;
        rl.robot_name = "tita";
        rl.ReadYaml("tita", "base.yaml");
        rl.InitJointNum(8);
        rl.InitOutputs();
        rl.InitControl();
        rl.simulation_running = false;
        rl.fsm = *FSMManager::GetInstance().CreateFSM("tita", &rl);
        mj_resetDataKeyframe(mj, data, 0);
        mj_forward(mj, data);
        const auto mapping = rl.params.Get<std::vector<int>>("joint_mapping");
        auto read = [&]() {
            for (int i = 0; i < 8; ++i)
            {
                rl.robot_state.motor_state.q[i] = data->sensordata[mapping[i]];
                rl.robot_state.motor_state.dq[i] = data->sensordata[8 + mapping[i]];
            }
            for (int i = 0; i < 4; ++i) rl.robot_state.imu.quaternion[i] = data->sensordata[24 + i];
            for (int i = 0; i < 3; ++i) rl.robot_state.imu.gyroscope[i] = data->sensordata[28 + i];
        };
        read();
        const auto rest = rl.params.Get<std::vector<float>>("default_dof_pos");
        const auto names = rl.params.Get<std::vector<std::string>>("joint_names");
        for (int i = 0; i < 8; ++i)
        {
            check(std::abs(rl.robot_state.motor_state.q[i] - rest[i]) < 1e-5, "Sensor order differs from policy");
            check(mj->actuator_trnid[2 * mapping[i]] == mj_name2id(mj, mjOBJ_JOINT, names[i].c_str()), "Actuator mapping differs");
            for (int block = 0; block < 3; ++block)
                check(mj->sensor_objid[block * 8 + mapping[i]] == mj_name2id(mj, mjOBJ_JOINT, names[i].c_str()), "Sensor mapping differs");
        }
        for (const char* name : {"left_wheel_collision", "right_wheel_collision"})
        {
            const int geom = mj_name2id(mj, mjOBJ_GEOM, name);
            check(geom >= 0 && data->geom_xpos[3 * geom + 2] - .0925 > .02, "Wheel is not suspended above floor");
        }
        rl.StateController(&rl.robot_state, &rl.robot_command);
        check(!rl.rl_init_done, "RL started before button press");
        rl.control.SetKeyboard(key);
        rl.StateController(&rl.robot_state, &rl.robot_command);
        rl.control.ClearInput();
        rl.StateController(&rl.robot_state, &rl.robot_command);
        check(rl.rl_init_done && rl.fsm.current_state_->GetStateName() == "RLFSMStateRLLocomotion", "Stand/RL did not enter RL directly");
        check(rl.episode_length_buf == 1, "First policy command missing before release");
        for (int t = 1; t < 10; ++t)
            for (int i = 0; i < 33; ++i)
                check(rl.history_obs[i] == rl.history_obs[t * 33 + i], "Initial history not backfilled");
        const auto first = rl.history_obs;
        rl.simulation_running = true;
        for (int step = 0; step < 800; ++step)
        {
            mj_forward(mj, data);
            read();
            if (step != 0) rl.StateController(&rl.robot_state, &rl.robot_command);
            for (int i = 0; i < 8; ++i)
            {
                const auto& command = rl.robot_command.motor_command;
                data->ctrl[mapping[i]] = command.kp[i] * (command.q[i] - rl.robot_state.motor_state.q[i])
                    + command.kd[i] * (command.dq[i] - rl.robot_state.motor_state.dq[i]) + command.tau[i];
            }
            mj_step(mj, data);
            check(std::isfinite(data->qpos[2]) && rl.rl_init_done, "Simulation/inference failed");
            if (step == 4)
            {
                for (int i = 0; i < 297; ++i)
                    check(rl.history_obs[i] == first[i], "History not oldest-to-newest");
                check(rl.history_obs[329] != first[329], "Newest frame did not include previous action");
            }
        }
        std::cout << "TITA rollout base height: " << data->qpos[2] << std::endl;
        check(data->qpos[2] > .15, "Robot fell during flat release smoke test");
        rl.obs.ang_vel[0] = 500;
        rl.obs.commands[0] = 200;
        rl.obs.dof_vel[3] = 200;
        const auto clipped = rl.ComputeObservation();
        check(clipped[0] == 25.f && clipped[6] == 200.f && clipped[20] == 5.f,
              "Observations must clip before scaling, like MJLab");
        std::vector<float> pos, vel, tau;
        rl.ComputeOutput(std::vector<float>(8, 1000.f), pos, vel, tau);
        const auto upper = rl.params.Get<std::vector<float>>("target_upper");
        for (int i = 0; i < 8; ++i)
            check(std::abs((i == 3 || i == 7 ? vel[i] : pos[i]) - upper[i]) < 1e-5, "Final target clipping differs");
        rl.control.SetKeyboard(Input::Keyboard::P);
        rl.StateController(&rl.robot_state, &rl.robot_command);
        rl.control.ClearInput();
        rl.StateController(&rl.robot_state, &rl.robot_command);
        check(!rl.rl_init_done, "Passive did not stop inference");
    }
    TestRL missing;
    missing.ReadYaml("tita", "base.yaml");
    missing.InitJointNum(8);
    missing.InitOutputs();
    missing.robot_name = "tita_missing_policy_test";
    missing.fsm = *FSMManager::GetInstance().CreateFSM("tita", &missing);
    missing.control.SetKeyboard(Input::Keyboard::Num1);
    missing.StateController(&missing.robot_state, &missing.robot_command);
    missing.control.ClearInput();
    missing.StateController(&missing.robot_state, &missing.robot_command);
    missing.StateController(&missing.robot_state, &missing.robot_command);
    check(!missing.rl_init_done && missing.fsm.current_state_->GetStateName() == "RLFSMStatePassive", "Failed load enabled RL");
    mj_deleteData(data);
    mj_deleteModel(mj);
    std::cout << "TITA MJLab dual-input, mapping, history, clipping and direct-release checks passed" << std::endl;
}
