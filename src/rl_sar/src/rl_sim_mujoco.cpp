/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rl_sim_mujoco.hpp"
#include "tita_mujoco_control.hpp"
#include "mujoco_camera.hpp"
#include "joystick_mapping.hpp"
#include "mujoco_0315.hpp"
#include <fcntl.h>

RL_Sim* RL_Sim::instance = nullptr;

RL_Sim::RL_Sim(int argc, char **argv)
{
    // Set static instance pointer early for signal handler
    instance = this;

    if (argc < 3)
    {
        std::cout << LOGGER::ERROR << "Usage: " << argv[0] << " robot_name scene_name [basic_walk|dreamwaq]" << std::endl;
        throw std::runtime_error("Invalid arguments");
    }
    else
    {
        this->robot_name = argv[1];
        this->scene_name = argv[2];
    }

    if (this->robot_name != "0315")
        throw std::invalid_argument("Only robot 0315 is supported");
    if (scene_name.find("..") != std::string::npos || std::filesystem::path(scene_name).is_absolute())
        throw std::invalid_argument("Scene must be a relative MuJoCo scene name");
    this->ang_vel_axis = "body";
    this->InitRL(std::string("0315/") + (argc > 3 ? argv[3] : "basic_walk"));
    const auto scene_path = std::filesystem::path(CMAKE_CURRENT_SOURCE_DIR) / "../rl_sar_zoo/0315_description/mjcf" / (scene_name + ".xml");
    if (!std::filesystem::is_regular_file(scene_path)) throw std::invalid_argument("Scene does not exist: " + scene_name);

    // now launch mujoco
    std::cout << LOGGER::INFO << "[MuJoCo] Launching..." << std::endl;

    // display an error if running on macOS under Rosetta 2
#if defined(__APPLE__) && defined(__AVX__)
    if (rosetta_error_msg)
    {
        DisplayErrorDialogBox("Rosetta 2 is not supported", rosetta_error_msg);
        std::exit(1);
    }
#endif

    // print version, check compatibility
    std::cout << LOGGER::INFO << "[MuJoCo] Version: " << mj_versionString() << std::endl;
    if (mjVERSION_HEADER != mj_version())
    {
        mju_error("Headers and library have different versions");
    }

    // scan for libraries in the plugin directory to load additional plugins
    scanPluginLibraries();

    mjvCamera cam;
    mjv_defaultCamera(&cam);

    mjvOption opt;
    mjv_defaultOption(&opt);

    mjvPerturb pert;
    mjv_defaultPerturb(&pert);

    // simulate object encapsulates the UI
    sim = std::make_unique<mj::Simulate>(
        std::make_unique<mj::GlfwAdapter>(),
        &cam, &opt, &pert, /* is_passive = */ false);
    sim->run = 0;
    simulation_running = false;

    // Keep the suspended keyframe still until TITA has a valid first RL command.
    tita_waiting_for_rl = this->robot_name == "tita";
    if (tita_waiting_for_rl)
    {
        sim->run = 0;
        simulation_running = false;
    }

    std::string filename = std::string(CMAKE_CURRENT_SOURCE_DIR) + "/../rl_sar_zoo/" + this->robot_name + "_description/mjcf/" + this->scene_name + ".xml";
    if (this->robot_name == "tita" && this->scene_name == "scene")
        filename = std::string(POLICY_DIR) + "/tita/mjlab/scene.xml";

    // Compile before starting workers: invalid XML must fail instead of waiting forever for d.
    m = LoadModel(filename.c_str(), *sim);
    if (!m) throw std::runtime_error(sim->load_error);
    try { Validate0315Scene(m, params); }
    catch (...) { mj_deleteModel(m); m = nullptr; throw; }
    d = mj_makeData(m);
    if (!d)
    {
        mj_deleteModel(m);
        m = nullptr;
        throw std::runtime_error("Cannot allocate MuJoCo data");
    }

    this->mj_model = m;
    this->mj_data = d;
    if (this->mj_model && this->mj_data)
    {
        this->mj_model->opt.timestep = this->params.Get<double>("dt");
        mj_resetDataKeyframe(this->mj_model, this->mj_data, 0);
        if (this->robot_name == "tita")
            this->mj_data->qpos[2] = this->params.Get<float>("suspend_height", 0.44f);
        mj_forward(this->mj_model, this->mj_data);

        // Auto-enable camera tracking on torso
        const char* torso_names[] = {"base_link", "pelvis", "trunk", "torso", "base"};
        int track_body_id = -1;
        for (const char* name : torso_names)
        {
            track_body_id = mj_name2id(this->mj_model, mjOBJ_BODY, name);
            if (track_body_id >= 0)
            {
                std::cout << LOGGER::INFO << "[MuJoCo] Camera tracking enabled on body: " << name
                          << " (id=" << track_body_id << ")" << std::endl;
                break;
            }
        }
        camera_body_id = track_body_id;
        if (camera_body_id < 0)
            std::cout << LOGGER::WARNING << "[MuJoCo] No torso body found for camera tracking" << std::endl;
    }
    this->SetupSysJoystick("/dev/input/js0", 16); // 16 bits joystick

    // auto load FSM by robot_name
    if (FSMManager::GetInstance().IsTypeSupported(this->robot_name))
    {
        auto fsm_ptr = FSMManager::GetInstance().CreateFSM(this->robot_name, this);
        if (fsm_ptr)
        {
            this->fsm = *fsm_ptr;
        }
    }
    else
    {
        std::cout << LOGGER::ERROR << "[FSM] No FSM registered for robot: " << this->robot_name << std::endl;
    }

    // init robot
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));
    this->InitOutputs();
    this->InitControl();
    // Enter on the first control tick, after StateController attaches state/command pointers.
    this->fsm.RequestStateChange("RLFSMStateGetUp");

    if (this->robot_name == "tita" && this->mj_model)
    {
        const std::lock_guard<std::recursive_mutex> lock(sim->mtx);
        tita_mujoco::Configure(this->mj_model,
            this->params.Get<std::vector<std::string>>("joint_names"),
            this->params.Get<std::vector<int>>("joint_mapping"),
            this->params.Get<std::vector<float>>("torque_limits"));
        mj_forward(this->mj_model, this->mj_data);
    }

    // loop
    mjcb_control = &RL_Sim::TitaPhysicsControl;
    this->loop_control = std::make_shared<LoopFunc>("loop_control", this->params.Get<float>("dt"), [this]() {
        const std::lock_guard<std::recursive_mutex> lock(sim->mtx);
        if (!sim->exitrequest.load() && !sim->run)
            this->RobotControl();
    });
    this->loop_control->start();
    // Inference runs on simulation time from the physics callback.

    // keyboard
    this->loop_keyboard = std::make_shared<LoopFunc>("loop_keyboard", 0.05, [this]() {
        const std::lock_guard<std::recursive_mutex> lock(sim->mtx);
        KeyboardInterface();
    });
    this->loop_keyboard->start();

    // joystick
    this->loop_joystick = std::make_shared<LoopFunc>("loop_joystick", 0.01, std::bind(&RL_Sim::GetSysJoystick, this));
    this->loop_joystick->start();

#ifdef PLOT
    this->plot_t = std::vector<int>(this->plot_size, 0);
    this->plot_real_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    this->plot_target_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    for (auto &vector : this->plot_real_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    for (auto &vector : this->plot_target_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    this->loop_plot = std::make_shared<LoopFunc>("loop_plot", 0.001, std::bind(&RL_Sim::Plot, this));
    this->loop_plot->start();
#endif
#ifdef CSV_LOGGER
    this->CSVInit(this->robot_name);
#endif

    // Start UDP remote control server
    this->StartUdpServer();
    simulation_running = true;
    sim->run = 1;

    std::cout << LOGGER::INFO << "RL_Sim start" << std::endl;

    physics_thread = std::thread([this, filename]() {
        sim->Load(m, d, filename.c_str());
        PhysicsLoop(*sim);
    });
    // start simulation UI loop (blocking call)
    sim->RenderLoop();
}

RL_Sim::~RL_Sim()
{
    // Shutdown UDP server
    udp_running.store(false);
    if (udp_socket_fd >= 0)
    {
        shutdown(udp_socket_fd, SHUT_RDWR);
        close(udp_socket_fd);
        udp_socket_fd = -1;
    }
    if (udp_thread.joinable())
    {
        udp_thread.join();
    }

    this->loop_keyboard->shutdown();
    this->loop_joystick->shutdown();
    this->loop_control->shutdown();
#ifdef PLOT
    this->loop_plot->shutdown();
#endif
    sim->exitrequest.store(1);
    if (physics_thread.joinable()) physics_thread.join();
    instance = nullptr;
    mjcb_control = nullptr;
    mj_deleteData(d);
    mj_deleteModel(m);
    d = nullptr;
    m = nullptr;
    std::cout << LOGGER::INFO << "RL_Sim exit" << std::endl;
}

void RL_Sim::GetState(RobotState<float> *state)
{
    if (mj_data)
    {
        state->imu.quaternion[0] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 0];
        state->imu.quaternion[1] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 1];
        state->imu.quaternion[2] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 2];
        state->imu.quaternion[3] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 3];

        state->imu.gyroscope[0] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 4];
        state->imu.gyroscope[1] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 5];
        state->imu.gyroscope[2] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 6];

        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            state->motor_state.q[i] = mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i]];
            state->motor_state.dq[i] = mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i] + this->params.Get<int>("num_of_dofs")];
            state->motor_state.tau_est[i] = mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i] + 2 * this->params.Get<int>("num_of_dofs")];
        }
    }
}

void RL_Sim::SetCommand(const RobotCommand<float> *command)
{
    if (mj_data)
    {
        if (this->robot_name == "tita")
        {
            const auto mapping = this->params.Get<std::vector<int>>("joint_mapping");
            const auto wheels = this->params.Get<std::vector<int>>("wheel_indices");
            const auto& c = command->motor_command;
            for (size_t i = 0; i < mapping.size(); ++i)
                tita_mujoco::SetTarget(mj_model, mj_data, mapping[i],
                    std::find(wheels.begin(), wheels.end(), static_cast<int>(i)) != wheels.end(),
                    c.q.at(i), c.dq.at(i), c.kp.at(i), c.kd.at(i), c.tau.at(i));
            return;
        }
        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            const float torque =
                command->motor_command.tau[i] +
                command->motor_command.kp[i] * (command->motor_command.q[i] - mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i]]) +
                command->motor_command.kd[i] * (command->motor_command.dq[i] - mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i] + this->params.Get<int>("num_of_dofs")]);
            const float limit = params.Get<std::vector<float>>("torque_limits")[i];
            mj_data->ctrl[params.Get<std::vector<int>>("joint_mapping")[i]] = std::clamp(torque, -limit, limit);
        }
    }
}

bool RL_Sim::CheckModelLifetime()
{
    if (mj_model == m && mj_data == d) return true;
    // shortcut: native reload needs a full controller rebind; exit until that lifecycle is supported.
    if (!sim->exitrequest.exchange(1))
        std::cerr << LOGGER::ERROR << "Scene changed; restart the simulator" << std::endl;
    return false;
}

void RL_Sim::RobotControl()
{
    // Lock the sim mutex once for the entire control cycle to prevent race conditions
    const std::lock_guard<std::recursive_mutex> lock(sim->mtx);

    if (!CheckModelLifetime()) return;

    if (!tita_waiting_for_rl)
        simulation_running = sim->run != 0;

    // Loading the model resets the view on the render thread; initialize afterward.
    if (sim->loadrequest == 0 && camera_body_id >= 0)
    {
        FollowRobotCamera(sim->cam, mj_data, camera_body_id, !camera_initialized);
        if (!camera_initialized) sim->camera = 1;
        camera_initialized = true;
    }

    this->GetState(&this->robot_state);

    // Apply UDP remote control commands BEFORE StateController
    const int ustate = remote_control.Apply(control, sys_js_active);
    switch (ustate)
    {
        case 1: this->control.SetKeyboard(Input::Keyboard::Num0); break;
        case 2: this->control.SetKeyboard(Input::Keyboard::Num1); break;
        case 3: this->control.SetKeyboard(Input::Keyboard::Num9); break;
        case 4: this->control.SetKeyboard(Input::Keyboard::P); break;
        default: break;
    }

    // Reset outside mj_step: finish this physics step, then let the paused loop reset.
    if (tita_in_physics_control && (this->control.current_keyboard == Input::Keyboard::R ||
        this->control.current_gamepad == Input::Gamepad::RB_Y))
    {
        sim->run = 0;
        simulation_running = false;
        return;
    }
    const bool was_active = rl_init_done;
    this->StateController(&this->robot_state, &this->robot_command);
    if (!was_active && rl_init_done)
    {
        policy_epoch = mj_data->time;
        next_policy_time = policy_epoch + params.Get<double>("dt") * params.Get<int>("decimation");
        FollowRobotCamera(sim->cam, mj_data, camera_body_id, true);
        if (camera_body_id >= 0) sim->camera = 1;
    }
    if (rl_init_done && simulation_running && mj_data->time + 1e-9 >= next_policy_time)
    {
        try
        {
            RunModel();
            next_policy_time += params.Get<double>("dt") * params.Get<int>("decimation");
        }
        catch (const std::exception& error)
        {
            std::cerr << LOGGER::ERROR << error.what() << std::endl;
            rl_init_done = false;
            fsm.RequestStateChange("RLFSMStatePassive");
            robot_command.motor_command.kp.assign(16, 0);
            robot_command.motor_command.kd.assign(16, 0);
            robot_command.motor_command.tau.assign(16, 0);
        }
    }

    if (this->control.current_keyboard == Input::Keyboard::R || this->control.current_gamepad == Input::Gamepad::RB_Y)
    {
        if (this->mj_model && this->mj_data)
        {
            mj_resetDataKeyframe(this->mj_model, this->mj_data, 0);
            this->rl_init_done = false;
            this->fsm.RequestStateChange("RLFSMStatePassive");
            tita_control_time = -1;
            if (this->robot_name == "tita")
                this->mj_data->qpos[2] = this->params.Get<float>("suspend_height", 0.44f);
            mj_forward(this->mj_model, this->mj_data);
            if (this->robot_name == "tita")
            {
                this->rl_init_done = false;
                this->fsm.RequestStateChange("RLFSMStatePassive");
                tita_waiting_for_rl = true;
            }
        }
    }
    if (this->control.current_keyboard == Input::Keyboard::Enter || this->control.current_gamepad == Input::Gamepad::RB_X)
    {
        if (simulation_running)
        {
            sim->run = 0;
            std::cout << std::endl << LOGGER::INFO << "Simulation Stop" << std::endl;
        }
        else
        {
            sim->run = 1;
            std::cout << std::endl << LOGGER::INFO << "Simulation Start" << std::endl;
        }
        simulation_running = !simulation_running;
    }

    this->control.ClearInput();

    this->SetCommand(&this->robot_command);
    if (tita_waiting_for_rl)
    {
        simulation_running = this->rl_init_done;
        sim->run = simulation_running ? 1 : 0;
        if (simulation_running)
        {
            tita_waiting_for_rl = false;
            tita_control_time = this->mj_data->time;
            std::cout << std::endl << LOGGER::INFO << "TITA released directly into RL" << std::endl;
        }
    }
}

void RL_Sim::TitaPhysicsControl(const mjModel* model, mjData* data)
{
    auto* self = instance;
    if (!self || !self->CheckModelLifetime() || self->mj_model != model || self->mj_data != data || !self->sim->run ||
        self->tita_waiting_for_rl || self->tita_in_physics_control ||
        (self->tita_control_time >= 0 && data->time - self->tita_control_time + 1e-9 < self->params.Get<double>("dt")))
        return;
    // mj_forward during reset/render may invoke this callback again at the same time.
    self->tita_in_physics_control = true;
    self->tita_control_time = data->time;
    self->RobotControl();
    self->tita_in_physics_control = false;
}

void RL_Sim::SetupSysJoystick(const std::string& device, int bits)
{
    this->sys_js = std::make_unique<Joystick>(device);
    if (!this->sys_js->isFound())
    {
        std::cout << LOGGER::ERROR << "Joystick [" << device << "] open failed." << std::endl;
        // exit(1);
    }

    const int mapping_fd = open(device.c_str(), O_RDONLY | O_NONBLOCK);
    const auto mapping = ReadGamepadMapping(mapping_fd);
    sys_js_axis_numbers = mapping.axes;
    sys_js_button_numbers = mapping.buttons;
    if (mapping_fd >= 0) close(mapping_fd);
    this->sys_js_max_value = (1 << (bits - 1));
}

void RL_Sim::GetSysJoystick()
{
    const std::lock_guard<std::recursive_mutex> lock(sim->mtx);
    // Clear all button event states
    for (int i = 0; i < 20; ++i)
    {
        this->sys_js_button[i].on_press = false;
        this->sys_js_button[i].on_release = false;
    }

    // Check if joystick is valid before using
    if (!this->sys_js)
    {
        return;
    }

    while (this->sys_js->sample(&this->sys_js_event))
    {
        if (this->sys_js_event.isButton())
        {
            const auto found = std::find(sys_js_button_numbers.begin(), sys_js_button_numbers.end(), sys_js_event.number);
            if (found == sys_js_button_numbers.end()) continue;
            auto& button = sys_js_button[found - sys_js_button_numbers.begin()];
            if (sys_js_event.isInitialState()) button.pressed = sys_js_event.value;
            else button.update(sys_js_event.value);
        }
        else if (this->sys_js_event.isAxis())
        {
            const auto found = std::find(sys_js_axis_numbers.begin(), sys_js_axis_numbers.end(), sys_js_event.number);
            if (found == sys_js_axis_numbers.end()) continue;
            const size_t axis = found - sys_js_axis_numbers.begin();
            double normalized = double(this->sys_js_event.value) / this->sys_js_max_value;
            if (std::abs(normalized) < this->axis_deadzone)
            {
                this->sys_js_axis[axis] = 0;
            }
            else
            {
                this->sys_js_axis[axis] = this->sys_js_event.value;
            }
        }
    }

    if (this->sys_js_button[0].on_press) this->control.SetGamepad(Input::Gamepad::A);
    if (this->sys_js_button[1].on_press) this->control.SetGamepad(Input::Gamepad::B);
    if (this->sys_js_button[2].on_press) this->control.SetGamepad(Input::Gamepad::X);
    if (this->sys_js_button[3].on_press) this->control.SetGamepad(Input::Gamepad::Y);
    if (this->sys_js_button[4].on_press) this->control.SetGamepad(Input::Gamepad::LB);
    if (this->sys_js_button[5].on_press) this->control.SetGamepad(Input::Gamepad::RB);
    if (this->sys_js_button[9].on_press) this->control.SetGamepad(Input::Gamepad::LStick);
    if (this->sys_js_button[10].on_press) this->control.SetGamepad(Input::Gamepad::RStick);
    if (this->sys_js_axis[7] < 0) this->control.SetGamepad(Input::Gamepad::DPadUp);
    if (this->sys_js_axis[7] > 0) this->control.SetGamepad(Input::Gamepad::DPadDown);
    if (this->sys_js_axis[6] < 0) this->control.SetGamepad(Input::Gamepad::DPadLeft);
    if (this->sys_js_axis[6] > 0) this->control.SetGamepad(Input::Gamepad::DPadRight);
    if (this->sys_js_button[4].pressed && this->sys_js_button[0].on_press) this->control.SetGamepad(Input::Gamepad::LB_A);
    if (this->sys_js_button[4].pressed && this->sys_js_button[1].on_press) this->control.SetGamepad(Input::Gamepad::LB_B);
    if (this->sys_js_button[4].pressed && this->sys_js_button[2].on_press) this->control.SetGamepad(Input::Gamepad::LB_X);
    if (this->sys_js_button[4].pressed && this->sys_js_button[3].on_press) this->control.SetGamepad(Input::Gamepad::LB_Y);
    if (this->sys_js_button[4].pressed && this->sys_js_button[9].on_press) this->control.SetGamepad(Input::Gamepad::LB_LStick);
    if (this->sys_js_button[4].pressed && this->sys_js_button[10].on_press) this->control.SetGamepad(Input::Gamepad::LB_RStick);
    if (this->sys_js_button[4].pressed && this->sys_js_axis[7] < 0) this->control.SetGamepad(Input::Gamepad::LB_DPadUp);
    if (this->sys_js_button[4].pressed && this->sys_js_axis[7] > 0) this->control.SetGamepad(Input::Gamepad::LB_DPadDown);
    if (this->sys_js_button[4].pressed && this->sys_js_axis[6] > 0) this->control.SetGamepad(Input::Gamepad::LB_DPadRight);
    if (this->sys_js_button[4].pressed && this->sys_js_axis[6] < 0) this->control.SetGamepad(Input::Gamepad::LB_DPadLeft);
    if (this->sys_js_button[5].pressed && this->sys_js_button[0].on_press) this->control.SetGamepad(Input::Gamepad::RB_A);
    if (this->sys_js_button[5].pressed && this->sys_js_button[1].on_press) this->control.SetGamepad(Input::Gamepad::RB_B);
    if (this->sys_js_button[5].pressed && this->sys_js_button[2].on_press) this->control.SetGamepad(Input::Gamepad::RB_X);
    if (this->sys_js_button[5].pressed && this->sys_js_button[3].on_press) this->control.SetGamepad(Input::Gamepad::RB_Y);
    if (this->sys_js_button[5].pressed && this->sys_js_button[9].on_press) this->control.SetGamepad(Input::Gamepad::RB_LStick);
    if (this->sys_js_button[5].pressed && this->sys_js_button[10].on_press) this->control.SetGamepad(Input::Gamepad::RB_RStick);
    if (this->sys_js_button[5].pressed && this->sys_js_axis[7] < 0) this->control.SetGamepad(Input::Gamepad::RB_DPadUp);
    if (this->sys_js_button[5].pressed && this->sys_js_axis[7] > 0) this->control.SetGamepad(Input::Gamepad::RB_DPadDown);
    if (this->sys_js_button[5].pressed && this->sys_js_axis[6] > 0) this->control.SetGamepad(Input::Gamepad::RB_DPadRight);
    if (this->sys_js_button[5].pressed && this->sys_js_axis[6] < 0) this->control.SetGamepad(Input::Gamepad::RB_DPadLeft);
    if (this->sys_js_button[4].pressed && this->sys_js_button[5].on_press) this->control.SetGamepad(Input::Gamepad::LB_RB);

    float ly = -float(this->sys_js_axis[1]) / float(this->sys_js_max_value);
    float lx = -float(this->sys_js_axis[0]) / float(this->sys_js_max_value);
    // Axis slots are normalized from the driver-reported ABS codes.
    float rx = -float(this->sys_js_axis[2]) / float(this->sys_js_max_value);

    const auto command = Control::JoystickCommand(ly, lx, rx, this->robot_name == "tita");
    bool has_input = (command[0] != 0.0f || command[1] != 0.0f || command[2] != 0.0f);

    if (has_input)
    {
        this->control.x = command[0];
        this->control.y = command[1];
        this->control.yaw = command[2];
        this->sys_js_active = true;
    }
    else if (this->sys_js_active)
    {
        this->control.x = 0.0f;
        this->control.y = 0.0f;
        this->control.yaw = 0.0f;
        this->sys_js_active = false;
    }
}

void RL_Sim::RunModel()
{
    if (this->rl_init_done && simulation_running)
    {
        this->obs.ang_vel = this->robot_state.imu.gyroscope;
        UpdateBasicWalkCommands({control.x, control.y, control.yaw});
        //not currently available for non-ros mujoco version
        // if (this->control.navigation_mode)
        // {
        //     this->obs.commands[0] = (float)this->cmd_vel.linear.x;
        //     this->obs.commands[1] = (float)this->cmd_vel.linear.y;
        //     this->obs.commands[2] = (float)this->cmd_vel.angular.z;
        // }
        this->obs.base_quat = this->robot_state.imu.quaternion;
        this->obs.dof_pos = this->robot_state.motor_state.q;
        this->obs.dof_vel = this->robot_state.motor_state.dq;

        this->obs.actions = this->Forward();
        this->ComputeOutput(this->obs.actions, this->output_dof_pos, this->output_dof_vel, this->output_dof_tau);

        robot_command.motor_command.q = output_dof_pos;
        robot_command.motor_command.dq = output_dof_vel;
        robot_command.motor_command.kp = params.Get<std::vector<float>>("rl_kp");
        robot_command.motor_command.kd = params.Get<std::vector<float>>("rl_kd");
        robot_command.motor_command.tau.assign(16, 0);

        // this->TorqueProtect(this->output_dof_tau);
        // this->AttitudeProtect(this->robot_state.imu.quaternion, 75.0f, 75.0f);

#ifdef CSV_LOGGER
        std::vector<float> tau_est(this->params.Get<int>("num_of_dofs"), 0.0f);
        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            tau_est[i] = this->joint_efforts[this->params.Get<std::vector<std::string>>("joint_controller_names")[i]];
        }
        this->CSVLogger(this->output_dof_tau, tau_est, this->obs.dof_pos, this->output_dof_pos, this->obs.dof_vel);
#endif
    }
}

std::vector<float> RL_Sim::Forward()
{
    if (params.Get<std::string>("deployment_profile") == "remote_v2_dreamwaq_v1") return ForwardDreamWaQ();
    return ForwardBasicWalk(mj_data->time - policy_epoch);
}

void RL_Sim::Plot()
{
#ifdef PLOT
    this->plot_t.erase(this->plot_t.begin());
    this->plot_t.push_back(this->motiontime);
    plt::cla();
    plt::clf();
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        this->plot_real_joint_pos[i].erase(this->plot_real_joint_pos[i].begin());
        this->plot_target_joint_pos[i].erase(this->plot_target_joint_pos[i].begin());
        this->plot_real_joint_pos[i].push_back(mj_data->sensordata[i]);
        // this->plot_target_joint_pos[i].push_back();  // TODO
        plt::subplot(this->params.Get<int>("num_of_dofs"), 1, i + 1);
        plt::named_plot("_real_joint_pos", this->plot_t, this->plot_real_joint_pos[i], "r");
        plt::named_plot("_target_joint_pos", this->plot_t, this->plot_target_joint_pos[i], "b");
        plt::xlim(this->plot_t.front(), this->plot_t.back());
    }
    // plt::legend();
    plt::pause(0.01);
#endif
}

void RL_Sim::StartUdpServer()
{
    udp_socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_socket_fd < 0)
    {
        std::cout << LOGGER::WARNING << "[UDP] Failed to create socket" << std::endl;
        return;
    }

    int opt = 1;
    setsockopt(udp_socket_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in server_addr;
    std::memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(9876);

    if (bind(udp_socket_fd, (struct sockaddr*)&server_addr, sizeof(server_addr)) < 0)
    {
        std::cout << LOGGER::WARNING << "[UDP] Failed to bind to port 9876" << std::endl;
        close(udp_socket_fd);
        udp_socket_fd = -1;
        return;
    }

    udp_running.store(true);
    udp_thread = std::thread(&RL_Sim::UdpReceiveLoop, this);
    std::cout << LOGGER::INFO << "[UDP] Remote control server started on port 9876" << std::endl;
}

void RL_Sim::UdpReceiveLoop()
{
    char buffer[256];
    struct sockaddr_in client_addr;
    socklen_t addr_len = sizeof(client_addr);

    while (udp_running.load())
    {
        ssize_t len = recvfrom(udp_socket_fd, buffer, sizeof(buffer) - 1, 0,
                               (struct sockaddr*)&client_addr, &addr_len);
        if (len > 0)
        {
            buffer[len] = '\0';
            bool accepted;
            {
                const std::lock_guard<std::recursive_mutex> lock(sim->mtx);
                accepted = remote_control.Receive(std::string(buffer, len));
            }
            const char* ack = accepted ? "ok" : "error";
            sendto(udp_socket_fd, ack, std::strlen(ack), 0, (struct sockaddr*)&client_addr, addr_len);
        }
        else if (len < 0 && errno != EAGAIN && errno != EINTR)
        {
            break;
        }
    }
}

// Signal handler for Ctrl+C
void signalHandler(int signum)
{
    std::cout << LOGGER::INFO << "Received signal " << signum << ", exiting..." << std::endl;
    if (RL_Sim::instance && RL_Sim::instance->sim)
    {
        RL_Sim::instance->sim->exitrequest.store(1);
    }
}

int main(int argc, char **argv)
{
    try
    {
        if (argc == 3 && std::string(argv[1]) == "--validate-scene")
        {
            char error[1024]{};
            std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(argv[2], nullptr, error, sizeof(error)), mj_deleteModel);
            if (!model) throw std::invalid_argument(error);
            YamlParams params;
            params.config_node = YAML::LoadFile(std::string(POLICY_DIR) + "/0315/base.yaml")["0315"];
            Validate0315Scene(model.get(), params);
            std::cout << "0315 scene layout passed" << std::endl;
            return 0;
        }
        if (argc == 4 && std::string(argv[1]) == "--validate-model")
        {
            RL::ValidateModel(argv[2], argv[3]);
            std::cout << "0315 policy interface and finite inference passed" << std::endl;
            return 0;
        }
        signal(SIGINT, signalHandler);
        RL_Sim rl_sar(argc, argv);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << LOGGER::ERROR << error.what() << '\n';
        return 1;
    }
}
