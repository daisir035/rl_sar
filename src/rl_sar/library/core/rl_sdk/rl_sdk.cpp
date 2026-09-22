/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rl_sdk.hpp"
#include <openssl/evp.h>
#include <iomanip>
#include <sstream>

static std::string FileSha256(const std::filesystem::path& path)
{
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error("Missing policy metadata/model: " + path.string());
    std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> context(EVP_MD_CTX_new(), EVP_MD_CTX_free);
    if (!context || EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) != 1)
        throw std::runtime_error("Cannot initialize SHA256");
    char block[65536];
    while (file.read(block, sizeof(block)) || file.gcount())
        if (EVP_DigestUpdate(context.get(), block, file.gcount()) != 1) throw std::runtime_error("SHA256 failed");
    if (!file.eof()) throw std::runtime_error("Cannot read " + path.string());
    unsigned char digest[EVP_MAX_MD_SIZE];
    unsigned int size = 0;
    if (EVP_DigestFinal_ex(context.get(), digest, &size) != 1) throw std::runtime_error("SHA256 failed");
    std::ostringstream result;
    for (unsigned int i = 0; i < size; ++i) result << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(digest[i]);
    return result.str();
}

static bool ValidateBasicWalkProvenance(const std::filesystem::path& path)
{
    const auto digest = FileSha256(path);
    const std::string remote_sha = "87bdbb1186caf5ae34772cbd4fb7331820cc45099582cd3a6d3dacfbe6ffd80c";
    const std::string annotated_sha = "a947e35cb356df85e589e7570d7b146b51eefae31926e0982f107a51ea74d47b";
    const auto directory = path.parent_path();
    if (digest == remote_sha || digest == annotated_sha)
    {
        const auto source = YAML::LoadFile((directory / "source.json").string());
        if (source["source_sha256"].as<std::string>("") != remote_sha ||
            source["local_sha256"].as<std::string>("") != digest ||
            source["deployment_profile"].as<std::string>("") != "remote_v2_basic_walk_v1")
            throw std::invalid_argument("Reference policy provenance does not match pinned hashes");
        return true;
    }
    const auto canonical = FileSha256(std::filesystem::path(POLICY_DIR) / "0315/basic_walk/v2_basic_walk.json");
    const auto deployment = YAML::LoadFile((directory / "deployment.json").string());
    const auto validation = YAML::LoadFile((directory / "validation.json").string());
    for (const auto& document : {deployment, validation})
    {
        if (document["deployment_profile"].as<std::string>("") != "remote_v2_basic_walk_v1" ||
            document["canonical_profile_sha256"].as<std::string>("") != canonical ||
            document["onnx"]["sha256"].as<std::string>("") != digest ||
            (document["error"] && !document["error"].IsNull()) ||
            (document["onnx"]["error"] && !document["onnx"]["error"].IsNull()))
            throw std::invalid_argument("Policy manifest profile, canonical configuration, hash, or error mismatch");
    }
    if (deployment["schema_version"].as<int>(0) != 2 || deployment["policy_hz"].as<double>(0) != 50.0 ||
        deployment["policy_dir"].as<std::string>("") != "0315/basic_walk" ||
        deployment["model_name"].as<std::string>("") != path.filename().string() ||
        validation["contract_io"].as<std::string>("") != "passed" ||
        validation["onnx"]["status"].as<std::string>("") != "passed")
        throw std::invalid_argument("Policy deployment contract has not passed validation");
    return false;
}

void RL::StateController(const RobotState<float>* state, RobotCommand<float>* command)
{
    auto updateState = [&](std::shared_ptr<FSMState> statePtr)
    {
        if (auto rl_fsm_state = std::dynamic_pointer_cast<RLFSMState>(statePtr))
        {
            rl_fsm_state->fsm_state = state;
            rl_fsm_state->fsm_command = command;
        }
    };
    for (auto& pair : fsm.states_)
    {
        updateState(pair.second);
    }

    fsm.Run();

    this->motiontime++;

    if (this->control.current_keyboard == Input::Keyboard::W)
    {
        this->control.x += 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::S)
    {
        this->control.x -= 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::A)
    {
        this->control.y += 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::D)
    {
        this->control.y -= 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::Q)
    {
        this->control.yaw += 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::E)
    {
        this->control.yaw -= 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::Space)
    {
        this->control.x = 0.0f;
        this->control.y = 0.0f;
        this->control.yaw = 0.0f;
    }
    if (this->control.current_keyboard == Input::Keyboard::N || this->control.current_gamepad == Input::Gamepad::X)
    {
        this->control.navigation_mode = !this->control.navigation_mode;
        std::cout << std::endl << LOGGER::INFO << "Navigation mode: " << (this->control.navigation_mode ? "ON" : "OFF") << std::endl;
    }
}

std::vector<float> RL::ComputeObservation()
{
    std::vector<std::vector<float>> obs_list;
    const bool clip_before_scale = this->params.Get<bool>("clip_before_scale", false);
    const float clip = this->params.Get<float>("clip_obs");
    auto scale_obs = [&](const std::vector<float>& value, const auto& scale) {
        return (clip_before_scale ? clamp(value, -clip, clip) : value) * scale;
    };

    for (const std::string &observation : this->params.Get<std::vector<std::string>>("observations"))
    {
        // ============= Base Observations =============
        if (observation == "lin_vel")
        {
            obs_list.push_back(scale_obs(this->obs.lin_vel, this->params.Get<float>("lin_vel_scale")));
        }
        else if (observation == "ang_vel")
        {
            // In ROS1 Gazebo, the coordinate system for angular velocity is in the world coordinate system.
            // In ROS2 Gazebo, mujoco and real robot, the coordinate system for angular velocity is in the body coordinate system.
            if (this->ang_vel_axis == "body")
            {
                obs_list.push_back(scale_obs(this->obs.ang_vel, this->params.Get<float>("ang_vel_scale")));
            }
            else if (this->ang_vel_axis == "world")
            {
                obs_list.push_back(scale_obs(QuatRotateInverse(this->obs.base_quat, this->obs.ang_vel), this->params.Get<float>("ang_vel_scale")));
            }
        }
        else if (observation == "gravity_vec")
        {
            obs_list.push_back(scale_obs(QuatRotateInverse(this->obs.base_quat, this->obs.gravity_vec), 1.0f));
        }
        else if (observation == "commands")
        {
            obs_list.push_back(scale_obs(this->obs.commands, this->params.Get<std::vector<float>>("commands_scale")));
        }
        else if (observation == "dof_pos")
        {
            std::vector<float> dof_pos_rel = this->obs.dof_pos - this->params.Get<std::vector<float>>("default_dof_pos");
            for (int i : this->params.Get<std::vector<int>>("wheel_indices"))
            {
                dof_pos_rel[i] = 0.0f;
            }
            obs_list.push_back(scale_obs(dof_pos_rel, this->params.Get<float>("dof_pos_scale")));
        }
        else if (observation == "leg_pos")
        {
            auto relative = this->obs.dof_pos - this->params.Get<std::vector<float>>("default_dof_pos");
            relative.resize(12);
            obs_list.push_back(scale_obs(relative, this->params.Get<float>("dof_pos_scale")));
        }
        else if (observation == "phase_sincos")
        {
            const double phase = 2.0 * std::acos(-1.0) * phase_previous;
            obs_list.push_back({static_cast<float>(std::sin(phase)), static_cast<float>(std::cos(phase))});
        }
        else if (observation == "dof_vel")
        {
            obs_list.push_back(scale_obs(this->obs.dof_vel, this->params.Get<float>("dof_vel_scale")));
        }
        else if (observation == "dof_pos_abs")
        {
            auto positions = this->obs.dof_pos;
            for (int i : params.Get<std::vector<int>>("wheel_indices")) positions[i] = 0;
            obs_list.push_back(scale_obs(positions, params.Get<float>("dof_pos_scale")));
        }
        else if (observation == "actions")
        {
            obs_list.push_back(scale_obs(this->obs.actions, 1.0f));
        }
        // ============= Other Observations =============
        else if (observation == "whole_body_tracking/motion_command")
        {
            std::vector<float> motion_cmd;
            if (this->motion_loader)
            {
                auto joint_pos_sdk = this->motion_loader->GetJointPos();
                auto joint_vel_sdk = this->motion_loader->GetJointVel();
                auto joint_mapping = this->params.Get<std::vector<int>>("joint_mapping");
                std::vector<float> joint_pos_training(joint_mapping.size());
                std::vector<float> joint_vel_training(joint_mapping.size());
                for (size_t i = 0; i < joint_mapping.size(); ++i)
                {
                    joint_pos_training[i] = joint_pos_sdk[joint_mapping[i]];
                    joint_vel_training[i] = joint_vel_sdk[joint_mapping[i]];
                }
                motion_cmd.insert(motion_cmd.end(), joint_pos_training.begin(), joint_pos_training.end());
                motion_cmd.insert(motion_cmd.end(), joint_vel_training.begin(), joint_vel_training.end());
            }
            else
            {
                motion_cmd.resize(this->params.Get<int>("num_of_dofs") * 2, 0.0f);
            }
            obs_list.push_back(motion_cmd);
        }
        else if (observation == "whole_body_tracking/motion_anchor_ori_b")
        {
            std::vector<float> anchor_ori(6, 0.0f);
            if (this->motion_loader)
            {
                auto waist_sdk_indices = this->params.Get<std::vector<int>>("waist_joint_indices");
                std::vector<float> waist_angles = {
                    this->obs.dof_pos[InverseJointMapping(waist_sdk_indices[0])],
                    this->obs.dof_pos[InverseJointMapping(waist_sdk_indices[1])],
                    this->obs.dof_pos[InverseJointMapping(waist_sdk_indices[2])]
                };
                std::vector<float> robot_torso_quat_w = MotionLoader::ComputeTorsoQuat(this->obs.base_quat, waist_angles);
                std::vector<float> ref_torso_quat_w = this->motion_loader->GetAnchorQuat();
                std::vector<float> init_quat = this->motion_loader->GetInitQuat();
                std::vector<float> motion_anchor_quat_w = QuaternionMultiply(init_quat, ref_torso_quat_w);
                std::vector<float> robot_quat_inv = QuaternionConjugate(robot_torso_quat_w);
                std::vector<float> relative_quat = QuaternionMultiply(robot_quat_inv, motion_anchor_quat_w);
                std::vector<float> rot_matrix = QuaternionToRotationMatrix(relative_quat);
                anchor_ori = MatrixFirstTwoColumns(rot_matrix);
            }
            obs_list.push_back(anchor_ori);
        }
        else if (observation == "RoboMimic_Deploy/phase")
        {
            float motion_time = this->episode_length_buf * this->params.Get<float>("dt") * this->params.Get<int>("decimation");
            float count = motion_time;
            float phase = count / this->motion_length;
            std::vector<float> phase_vec = {phase};
            obs_list.push_back(phase_vec);
        }
    }

    this->obs_dims.clear();
    for (const auto& obs : obs_list)
    {
       this->obs_dims.push_back(obs.size());
    }

    std::vector<float> obs;
    for (const auto& obs_vec : obs_list)
    {
        obs.insert(obs.end(), obs_vec.begin(), obs_vec.end());
    }
    if (clip_before_scale) return obs;
    if (params.Get<std::string>("deployment_profile") == "remote_v2_dreamwaq_v1")
    {
        const auto order = params.Get<std::vector<int>>("policy_joint_order");
        const auto grouped = obs;
        for (int offset : {9, 25, 41, 57})
            for (int i = 0; i < 16; ++i) obs.at(offset + i) = grouped.at(offset + order.at(i));
    }
    std::vector<float> clamped_obs = clamp(obs, -this->params.Get<float>("clip_obs"), this->params.Get<float>("clip_obs"));
    return clamped_obs;
}

void RL::InitObservations()
{
    this->obs.lin_vel = {0.0f, 0.0f, 0.0f};
    this->obs.ang_vel = {0.0f, 0.0f, 0.0f};
    this->obs.gravity_vec = {0.0f, 0.0f, -1.0f};
    this->obs.commands = this->params.Get<std::vector<float>>("default_commands");
    this->obs.base_quat = {1.0f, 0.0f, 0.0f, 0.0f};
    this->obs.dof_pos = this->params.Get<std::vector<float>>("default_dof_pos");
    this->obs.dof_vel.clear();
    this->obs.dof_vel.resize(this->params.Get<int>("num_of_dofs"), 0.0f);
    this->obs.actions.clear();
    this->obs.actions.resize(this->params.Get<int>("num_of_dofs"), 0.0f);
    this->ComputeObservation();
}

void RL::InitOutputs()
{
    int num_of_dofs = this->params.Get<int>("num_of_dofs");
    this->output_dof_tau.clear();
    this->output_dof_tau.resize(num_of_dofs, 0.0f);
    this->output_dof_pos = this->params.Get<std::vector<float>>("default_dof_pos");
    this->output_dof_vel.clear();
    this->output_dof_vel.resize(num_of_dofs, 0.0f);
}

void RL::InitControl()
{
    this->control.x = 0.0f;
    this->control.y = 0.0f;
    this->control.yaw = 0.0f;
}

void RL::InitJointNum(size_t num_joints)
{
    this->robot_state.motor_state.resize(num_joints);
    this->start_state.motor_state.resize(num_joints);
    this->now_state.motor_state.resize(num_joints);
    this->robot_command.motor_command.resize(num_joints);
}

void RL::InitRL(std::string robot_config_path)
{
    std::lock_guard<std::mutex> lock(this->model_mutex);

    const bool dreamwaq = robot_config_path == "0315/dreamwaq";
    if (!dreamwaq && robot_config_path != "0315/basic_walk")
        throw std::invalid_argument("Only 0315/basic_walk and 0315/dreamwaq are supported");
    config_name = dreamwaq ? "dreamwaq" : "basic_walk";
    this->rl_init_done = false;
    this->model.reset();

    params.config_node = YAML::Node();
    this->ReadYaml("0315", "base.yaml");
    this->ReadYaml(robot_config_path, "config.yaml");
    if (dreamwaq)
        InitDreamWaQConfig();
    else
    {
    if (params.Get<std::string>("deployment_profile") != "remote_v2_basic_walk_v1" ||
        params.Get<int>("num_of_dofs") != 16 || params.Get<int>("num_observations") != 55)
        throw std::invalid_argument("Invalid basic_walk configuration");
    for (const auto* key : {"default_dof_pos", "action_scale", "rl_kp", "rl_kd", "torque_limits", "fixed_kp", "fixed_kd", "lie_down_pos"})
    {
        const auto values = params.Get<std::vector<float>>(key);
        if (values.size() != 16 || !std::all_of(values.begin(), values.end(), [](float x) { return std::isfinite(x); }))
            throw std::invalid_argument(std::string("Invalid basic_walk vector: ") + key);
    }
    if (params.Get<std::vector<std::string>>("observations") !=
            std::vector<std::string>{"ang_vel", "gravity_vec", "commands", "phase_sincos", "leg_pos", "dof_vel", "actions"} ||
        params.Get<std::vector<int>>("observations_history") != std::vector<int>{9, 8, 7, 6, 5, 4, 3, 2, 1, 0} ||
        params.Get<std::string>("observations_history_priority") != "time" ||
        params.Get<std::vector<int>>("wheel_indices") != std::vector<int>{12, 13, 14, 15} ||
        std::abs(params.Get<double>("dt") * params.Get<int>("decimation") - .02) > 1e-9 ||
        params.Get<double>("cycle_time") <= 0)
        throw std::invalid_argument("Invalid V2 observation history, wheels, or policy timing");
    for (const auto* key : {"default_commands", "commands_scale", "command_lower", "command_upper"})
    {
        const auto values = params.Get<std::vector<float>>(key);
        if (values.size() != 3 || !std::all_of(values.begin(), values.end(), [](float x) { return std::isfinite(x); }))
            throw std::invalid_argument(std::string("Invalid command vector: ") + key);
    }
    const auto filename = params.Get<std::string>("model_name");
    if (filename.empty() || std::filesystem::path(filename).filename() != filename)
        throw std::invalid_argument("Model name must be a filename in 0315/basic_walk");
    const auto canonical = YAML::LoadFile(std::string(POLICY_DIR) + "/0315/basic_walk/v2_basic_walk.json");
    const auto selected = canonical["model"];
    for (const auto& keys : {std::pair{"default_dof_pos", "defaultDofPos"}, {"action_scale", "actionScale"},
                            {"rl_kp", "rlKp"}, {"rl_kd", "rlKd"}})
        if (params.Get<std::vector<float>>(keys.first) != selected[keys.second].as<std::vector<float>>())
            throw std::invalid_argument(std::string("Configuration differs from V2 canonical profile: ") + keys.first);
    if (!std::isfinite(params.Get<float>("pose_duration")) || params.Get<float>("pose_duration") <= 0 ||
        !std::isfinite(params.Get<float>("passive_kd")) || params.Get<float>("passive_kd") < 0)
        throw std::invalid_argument("Invalid V2 pose timing or damping");
    for (const auto* key : {"fixed_kp", "fixed_kd"})
        for (float gain : params.Get<std::vector<float>>(key))
            if (gain < 0) throw std::invalid_argument("Negative pose gain");
    for (const auto& keys : {std::pair{"ang_vel_scale", "angularVelScale"}, {"dof_pos_scale", "dofPos"},
                            {"dof_vel_scale", "dofVel"}, {"cycle_time", "cycleTime"},
                            {"command_dead_threshold", "commandDeadThreshold"}, {"clip_obs", "observationMax"}})
        if (params.Get<double>(keys.first) != selected[keys.second].as<double>())
            throw std::invalid_argument(std::string("Configuration differs from V2 canonical profile: ") + keys.first);
    if (params.Get<std::vector<float>>("commands_scale") != std::vector<float>{1, 1, 1} ||
        params.Get<std::vector<float>>("default_commands") != std::vector<float>{0, 0, 0} ||
        params.Get<std::vector<float>>("command_lower") != std::vector<float>{-1.3f, -.8f, -.8f} ||
        params.Get<std::vector<float>>("command_upper") != std::vector<float>{1.3f, .8f, .8f} ||
        params.Get<std::vector<int>>("joint_mapping") != std::vector<int>{0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14, 3, 7, 11, 15} ||
        params.Get<bool>("clip_before_scale", false) || params.Has("target_lower") || params.Has("target_upper") ||
        params.Get<double>("dt") != .005 || params.Get<int>("decimation") != 4)
        throw std::invalid_argument("Unsupported V2 command, mapping, clipping, or timing override");
    }
    episode_length_buf = 0;
    phase_running = false;
    phase_stop_time = 0;
    phase_previous = 0;
    processed_commands.assign(3, 0);
    std::vector<float> stale;
    while (output_dof_pos_queue.try_pop(stale)) {}
    while (output_dof_vel_queue.try_pop(stale)) {}
    while (output_dof_tau_queue.try_pop(stale)) {}

    // init joint num first
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));

    // init rl
    this->InitObservations();
    this->InitOutputs();
    this->InitControl();

    // init obs history
    const auto& observations_history = this->params.Get<std::vector<int>>("observations_history");  // avoid dangling reference
    if (!observations_history.empty())
    {
        int history_length = *std::max_element(observations_history.begin(), observations_history.end()) + 1;
        this->history_obs_buf = ObservationBuffer(1, this->obs_dims, history_length, this->params.Get<std::string>("observations_history_priority"));
    }

    // init model
    std::string model_path = std::string(POLICY_DIR) + "/" + robot_config_path + "/" + this->params.Get<std::string>("model_name");
    if (dreamwaq) ValidateDreamWaQModel(model_path);
    else ValidateBasicWalkModel(model_path);
    this->model = InferenceRuntime::ModelFactory::load_model(model_path);
    if (!this->model)
    {
        throw std::runtime_error("Failed to load model from: " + model_path);
    }
}

void RL::InitDreamWaQConfig()
{
    const auto path = std::filesystem::path(POLICY_DIR) / "0315/dreamwaq/remote_robot_cfg.yaml";
    if (FileSha256(path) != "4e53173a9c6892216949fb1f5aaadaf371da078b268ff01b884f9d424db0bf8d")
        throw std::invalid_argument("DreamWaQ remote V2 configuration checksum mismatch");
    if (params.Get<std::string>("deployment_profile") != "remote_v2_dreamwaq_v1")
        throw std::invalid_argument("Invalid DreamWaQ profile");
    const auto filename = params.Get<std::string>("model_name");
    if (filename.empty() || std::filesystem::path(filename).filename() != filename)
        throw std::invalid_argument("DreamWaQ model name must be a filename");
    const auto remote = YAML::LoadFile(path.string());
    YAML::Node selected;
    for (const YAML::Node& entry : remote["softwareCfg"]["locomotionCfg"]["models"])
        if (entry["subModeId"].as<int>() == 82) selected = entry;
    if (!selected || selected["name"].as<std::string>() != "policy_0913-dwq-795.onnx")
        throw std::invalid_argument("Remote DreamWaQ model configuration missing");
    auto p = params.config_node;
    const auto order = selected["dofIndexMap"].as<std::vector<int>>();
    p["policy_joint_order"] = order;
    // Keep simulator/FSM joints grouped; permute only at the policy boundary.
    p["stand_dof_pos"] = p["default_dof_pos"].as<std::vector<float>>();
    for (const auto& keys : {std::pair{"default_dof_pos", "defaultDofPos"}, {"rl_kp", "rlKp"},
                            {"rl_kd", "rlKd"}, {"action_scale", "actionScale"}})
    {
        const auto values = selected[keys.second].as<std::vector<float>>();
        std::vector<float> grouped(16);
        for (int i = 0; i < 16; ++i) grouped.at(order.at(i)) = values.at(i);
        p[keys.first] = grouped;
    }
    p["num_observations"] = 73;
    p["observations"] = std::vector<std::string>{"ang_vel", "gravity_vec", "commands", "dof_pos", "dof_vel", "dof_pos_abs", "actions"};
    p["observations_history"] = std::vector<int>{4, 3, 2, 1, 0};
    p["observations_history_priority"] = "time";
    p["default_commands"] = std::vector<float>{0, 0, 0};
    p["commands_scale"] = std::vector<float>{2, 2, .25f};
    p["command_lower"] = std::vector<float>{-1.5f, -.6f, -1.5f};
    p["command_upper"] = std::vector<float>{1.5f, .6f, 1.5f};
    p["ang_vel_scale"] = selected["angularVelScale"].as<float>();
    p["dof_pos_scale"] = selected["dofPos"].as<float>();
    p["dof_vel_scale"] = selected["dofVel"].as<float>();
    p["clip_obs"] = selected["observationMax"].as<float>();
    p["command_dead_threshold"] = selected["commandDeadThreshold"].as<float>(0);
}

std::vector<float> RL::ForwardDreamWaQ()
{
    std::lock_guard<std::mutex> lock(model_mutex);
    if (!model) throw std::runtime_error("DreamWaQ model is not loaded");
    const auto current = ComputeObservation();
    if (current.size() != 73 || !std::all_of(current.begin(), current.end(), [](float x) { return std::isfinite(x); }))
        throw std::runtime_error("Invalid DreamWaQ observation");
    auto history_frame = current;
    std::fill(history_frame.begin() + 6, history_frame.begin() + 9, 0.0f);
    history_obs_buf.insert(history_frame);
    history_obs = history_obs_buf.get_obs_vec(params.Get<std::vector<int>>("observations_history"));
    const auto actions = model->forward({current, history_obs});
    if (actions.size() != 16 || !std::all_of(actions.begin(), actions.end(), [](float x) { return std::isfinite(x); }))
        throw std::runtime_error("Invalid DreamWaQ inference output");
    const auto order = params.Get<std::vector<int>>("policy_joint_order");
    std::vector<float> grouped(16);
    for (int i = 0; i < 16; ++i) grouped.at(order.at(i)) = actions[i];
    ++episode_length_buf;
    return grouped;
}

void RL::ValidateDreamWaQModel(const std::string& model_path)
{
    if (std::filesystem::path(model_path).extension() != ".onnx" ||
        FileSha256(model_path) != "32cddd79d607eba353b9e0b44f8417787aea011551a2d585a0f5643d9e78902e")
        throw std::invalid_argument("Expected the verified remote policy_0913-dwq-795.onnx");
#ifdef USE_ONNX
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "dreamwaq_validation");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, model_path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 2 || session.GetOutputCount() != 1)
        throw std::invalid_argument("DreamWaQ requires two inputs and one output");
    for (size_t i = 0; i < 2; ++i)
    {
        const auto type = session.GetInputTypeInfo(i);
        const auto info = type.GetTensorTypeAndShapeInfo();
        if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
            info.GetShape() != std::vector<int64_t>{-1, i == 0 ? 73 : 365} ||
            std::string(session.GetInputNameAllocated(i, allocator).get()) != (i == 0 ? "obs" : "obs_history"))
            throw std::invalid_argument("Invalid DreamWaQ observation inputs");
    }
    const auto output = session.GetOutputTypeInfo(0);
    if (output.GetTensorTypeAndShapeInfo().GetShape() != std::vector<int64_t>{-1, 16} ||
        output.GetTensorTypeAndShapeInfo().GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        std::string(session.GetOutputNameAllocated(0, allocator).get()) != "actions")
        throw std::invalid_argument("Invalid DreamWaQ actions output");
#endif
}

void RL::UpdateBasicWalkCommands(const std::vector<float>& velocity_commands)
{
    const auto lower = params.Get<std::vector<float>>("command_lower");
    const auto upper = params.Get<std::vector<float>>("command_upper");
    const float rate_step[] = {0.06f, 0.06f, 0.08f};
    for (size_t i = 0; i < 3; ++i)
    {
        if (!std::isfinite(velocity_commands.at(i))) throw std::invalid_argument("Nonfinite command");
        const float target = std::clamp(velocity_commands[i], lower.at(i), upper.at(i));
        processed_commands[i] = std::abs(target - processed_commands[i]) < 0.01
            ? target : std::clamp(target, processed_commands[i] - rate_step[i], processed_commands[i] + rate_step[i]);
    }
    obs.commands = processed_commands;
}

void RL::UpdateBasicWalkPhase(double t)
{
    if (!std::isfinite(t) || t < 0) throw std::invalid_argument("Invalid phase elapsed time");
    const bool stop = std::abs(obs.commands.at(0)) < 1.5f &&
        std::abs(obs.commands.at(1)) < 0.04f && std::abs(obs.commands.at(2)) < 0.04f;
    const double p = std::fmod((t - phase_stop_time) / params.Get<double>("cycle_time"), 1.0);
    if ((!phase_running && stop) || (phase_running && stop && phase_previous < 0.5f && p > 0.5))
    {
        phase_running = false;
        phase_previous = 0;
        phase_stop_time = t;
        obs.commands[1] = obs.commands[2] = 0;
    }
    else
    {
        phase_running = true;
        phase_previous = static_cast<float>(p);
    }
}

std::vector<float> RL::ForwardBasicWalk(double elapsed_seconds)
{
    std::lock_guard<std::mutex> lock(model_mutex);
    if (!model) throw std::runtime_error("basic_walk model is not loaded");
    UpdateBasicWalkPhase(elapsed_seconds);
    const auto current = ComputeObservation();
    if (current.size() != 55 || !std::all_of(current.begin(), current.end(), [](float x) { return std::isfinite(x); }))
        throw std::runtime_error("Invalid basic_walk observation");
    history_obs_buf.insert(current);
    history_obs = history_obs_buf.get_obs_vec(params.Get<std::vector<int>>("observations_history"));
    auto actions = model->forward({history_obs});
    if (actions.size() != 16 || !std::all_of(actions.begin(), actions.end(), [](float x) { return std::isfinite(x); }))
        throw std::runtime_error("Invalid basic_walk inference output");
    if (std::abs(obs.commands[0]) < params.Get<float>("command_dead_threshold"))
        std::fill(actions.begin() + 12, actions.end(), 0.0f);
    ++episode_length_buf;
    return actions;
}

void RL::ValidateBasicWalkModel(const std::string& model_path)
{
    if (std::filesystem::path(model_path).extension() != ".onnx")
        throw std::invalid_argument("basic_walk requires an ONNX model");
    const bool reference = ValidateBasicWalkProvenance(model_path);
#ifdef USE_ONNX
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "basic_walk_validation");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, model_path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::invalid_argument("basic_walk requires exactly one input and one output");
    auto input = session.GetInputTypeInfo(0);
    auto output = session.GetOutputTypeInfo(0);
    if (input.GetTensorTypeAndShapeInfo().GetShape() != std::vector<int64_t>{1, 10, 55} ||
        output.GetTensorTypeAndShapeInfo().GetShape() != std::vector<int64_t>{1, 16} ||
        input.GetTensorTypeAndShapeInfo().GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        output.GetTensorTypeAndShapeInfo().GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        std::string(session.GetInputNameAllocated(0, allocator).get()) != "input" ||
        std::string(session.GetOutputNameAllocated(0, allocator).get()) != "output")
        throw std::invalid_argument("Expected float32 input[1,10,55] -> output[1,16]");
    auto profile = session.GetModelMetadata().LookupCustomMetadataMapAllocated("deployment_profile", allocator);
    if (!reference && (!profile || std::string(profile.get()) != "remote_v2_basic_walk_v1"))
        throw std::invalid_argument("Missing or incompatible deployment_profile metadata");
    std::vector<float> zeros(550, 0);
    const int64_t shape[] = {1, 10, 55};
    auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    auto tensor = Ort::Value::CreateTensor<float>(memory, zeros.data(), zeros.size(), shape, 3);
    const char* input_names[] = {"input"};
    const char* output_names[] = {"output"};
    auto result = session.Run(Ort::RunOptions{nullptr}, input_names, &tensor, 1, output_names, 1);
    const auto* values = result[0].GetTensorData<float>();
    if (!std::all_of(values, values + 16, [](float x) { return std::isfinite(x); }))
        throw std::invalid_argument("Nonfinite basic_walk inference output");
#else
    throw std::runtime_error("basic_walk requires local ONNX Runtime support");
#endif
}

void RL::ComputeOutput(const std::vector<float> &actions, std::vector<float> &output_dof_pos, std::vector<float> &output_dof_vel, std::vector<float> &output_dof_tau)
{
    if (actions.size() != static_cast<size_t>(this->params.Get<int>("num_of_dofs")) ||
        !std::all_of(actions.begin(), actions.end(), [](float x) { return std::isfinite(x); }))
        throw std::invalid_argument("Invalid policy actions");
    const bool remote_v2 = params.Get<std::string>("deployment_profile") == "remote_v2_basic_walk_v1" ||
        params.Get<std::string>("deployment_profile") == "remote_v2_dreamwaq_v1";
    const auto clipped_actions = remote_v2
        ? clamp(actions, -100.0f, 100.0f) : actions;
    std::vector<float> actions_scaled = clipped_actions * this->params.Get<std::vector<float>>("action_scale");
    std::vector<float> pos_actions_scaled = actions_scaled;
    std::vector<float> vel_actions_scaled(actions.size(), 0.0f);
    for (int i : this->params.Get<std::vector<int>>("wheel_indices"))
    {
        pos_actions_scaled[i] = 0.0f;
        vel_actions_scaled[i] = actions_scaled[i];
        if (remote_v2)
            vel_actions_scaled[i] = std::clamp(vel_actions_scaled[i], -100.0f, 100.0f);
    }
    output_dof_pos = pos_actions_scaled + this->params.Get<std::vector<float>>("default_dof_pos");
    output_dof_vel = vel_actions_scaled;
    // V2 sends targets and gains, with zero feedforward; the simulator applies PD once.
    if (remote_v2)
    {
        output_dof_tau.assign(actions.size(), 0.0f);
        return;
    }
    output_dof_tau = this->params.Get<std::vector<float>>("rl_kp") * (output_dof_pos - this->obs.dof_pos)
        + this->params.Get<std::vector<float>>("rl_kd") * (output_dof_vel - this->obs.dof_vel);
    if (this->params.Has("target_lower") || this->params.Has("target_upper"))
    {
        const auto lower = this->params.Get<std::vector<float>>("target_lower");
        const auto upper = this->params.Get<std::vector<float>>("target_upper");
        const auto wheels = this->params.Get<std::vector<int>>("wheel_indices");
        if (lower.size() != actions.size() || upper.size() != actions.size())
            throw std::invalid_argument("Final target bounds must match action count");
        for (size_t i = 0; i < actions.size(); ++i)
        {
            if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i] > upper[i])
                throw std::invalid_argument("Invalid final target bounds");
            auto& target = std::find(wheels.begin(), wheels.end(), i) != wheels.end()
                ? output_dof_vel[i] : output_dof_pos[i];
            target = std::clamp(target, lower[i], upper[i]);
        }
        output_dof_tau = this->params.Get<std::vector<float>>("rl_kp") * (output_dof_pos - this->obs.dof_pos)
            + this->params.Get<std::vector<float>>("rl_kd") * (output_dof_vel - this->obs.dof_vel);
    }
    output_dof_tau = clamp(output_dof_tau, -this->params.Get<std::vector<float>>("torque_limits"), this->params.Get<std::vector<float>>("torque_limits"));
}

int RL::InverseJointMapping(int idx) const
{
    auto joint_mapping = this->params.Get<std::vector<int>>("joint_mapping");
    for (size_t i = 0; i < joint_mapping.size(); ++i) {
        if (joint_mapping[i] == idx) return (int)i;
    }
    return -1;
}

void RL::TorqueProtect(const std::vector<float>& origin_output_dof_tau)
{
    std::vector<int> out_of_range_indices;
    std::vector<float> out_of_range_values;
    for (size_t i = 0; i < origin_output_dof_tau.size(); ++i)
    {
        float torque_value = origin_output_dof_tau[i];
        float limit_lower = -this->params.Get<std::vector<float>>("torque_limits")[i];
        float limit_upper = this->params.Get<std::vector<float>>("torque_limits")[i];

        if (torque_value < limit_lower || torque_value > limit_upper)
        {
            out_of_range_indices.push_back(i);
            out_of_range_values.push_back(torque_value);
        }
    }
    if (!out_of_range_indices.empty())
    {
        for (size_t i = 0; i < out_of_range_indices.size(); ++i)
        {
            int index = out_of_range_indices[i];
            float value = out_of_range_values[i];
            float limit_lower = -this->params.Get<std::vector<float>>("torque_limits")[index];
            float limit_upper = this->params.Get<std::vector<float>>("torque_limits")[index];

            std::cout << LOGGER::WARNING << "Torque(" << index + 1 << ")=" << value << " out of range(" << limit_lower << ", " << limit_upper << ")" << std::endl;
        }
        // Just a reminder, no protection
        // this->control.SetKeyboard(Input::Keyboard::P);
        std::cout << LOGGER::INFO << "Switching to STATE_POS_GETDOWN"<< std::endl;
    }
}

void RL::AttitudeProtect(const std::vector<float> &quaternion, float pitch_threshold, float roll_threshold)
{
    // Use QuaternionToEuler from vector_math.hpp
    std::vector<float> euler = QuaternionToEuler(quaternion);
    float roll = euler[0] * 57.2958f;   // Convert to degrees
    float pitch = euler[1] * 57.2958f;

    if (std::fabs(roll) > roll_threshold)
    {
        this->control.SetKeyboard(Input::Keyboard::P);
        std::cout << LOGGER::WARNING << "Roll exceeds " << roll_threshold << " degrees. Current: " << roll << " degrees." << std::endl;
    }
    if (std::fabs(pitch) > pitch_threshold)
    {
        this->control.SetKeyboard(Input::Keyboard::P);
        std::cout << LOGGER::WARNING << "Pitch exceeds " << pitch_threshold << " degrees. Current: " << pitch << " degrees." << std::endl;
    }
}

#include <termios.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>

static int kbhit()
{
    static bool initialized = false;
    static termios original_term;

    // Initialize terminal to non-canonical mode on first call
    if (!initialized)
    {
        // GUI launchers supply a pipe, where terminal VMIN cannot prevent blocking.
        if (tcgetattr(STDIN_FILENO, &original_term) != 0) return -1;

        termios new_term = original_term;
        new_term.c_lflag &= ~(ICANON | ECHO);  // Disable canonical mode and echo
        new_term.c_cc[VMIN] = 0;   // Non-blocking read
        new_term.c_cc[VTIME] = 0;  // No timeout

        if (tcsetattr(STDIN_FILENO, TCSANOW, &new_term) != 0) return -1;

        // Register cleanup function to restore terminal on exit
        static bool cleanup_registered = false;
        if (!cleanup_registered)
        {
            std::atexit([]() {
                tcsetattr(STDIN_FILENO, TCSANOW, &original_term);
            });
            cleanup_registered = true;
        }

        initialized = true;
    }

    // Non-blocking read of a single character
    char c;
    int result = read(STDIN_FILENO, &c, 1);

    return (result == 1) ? (unsigned char)c : -1;
}

void RL::KeyboardInterface()
{
    int c = kbhit();
    if (c > 0)
    {
        switch (c)
        {
        case '0': this->control.SetKeyboard(Input::Keyboard::Num0); break;
        case '1': this->control.SetKeyboard(Input::Keyboard::Num1); break;
        case '2': this->control.SetKeyboard(Input::Keyboard::Num2); break;
        case '3': this->control.SetKeyboard(Input::Keyboard::Num3); break;
        case '4': this->control.SetKeyboard(Input::Keyboard::Num4); break;
        case '5': this->control.SetKeyboard(Input::Keyboard::Num5); break;
        case '6': this->control.SetKeyboard(Input::Keyboard::Num6); break;
        case '7': this->control.SetKeyboard(Input::Keyboard::Num7); break;
        case '8': this->control.SetKeyboard(Input::Keyboard::Num8); break;
        case '9': this->control.SetKeyboard(Input::Keyboard::Num9); break;
        case 'a': case 'A': this->control.SetKeyboard(Input::Keyboard::A); break;
        case 'b': case 'B': this->control.SetKeyboard(Input::Keyboard::B); break;
        case 'c': case 'C': this->control.SetKeyboard(Input::Keyboard::C); break;
        case 'd': case 'D': this->control.SetKeyboard(Input::Keyboard::D); break;
        case 'e': case 'E': this->control.SetKeyboard(Input::Keyboard::E); break;
        case 'f': case 'F': this->control.SetKeyboard(Input::Keyboard::F); break;
        case 'g': case 'G': this->control.SetKeyboard(Input::Keyboard::G); break;
        case 'h': case 'H': this->control.SetKeyboard(Input::Keyboard::H); break;
        case 'i': case 'I': this->control.SetKeyboard(Input::Keyboard::I); break;
        case 'j': case 'J': this->control.SetKeyboard(Input::Keyboard::J); break;
        case 'k': case 'K': this->control.SetKeyboard(Input::Keyboard::K); break;
        case 'l': case 'L': this->control.SetKeyboard(Input::Keyboard::L); break;
        case 'm': case 'M': this->control.SetKeyboard(Input::Keyboard::M); break;
        case 'n': case 'N': this->control.SetKeyboard(Input::Keyboard::N); break;
        case 'o': case 'O': this->control.SetKeyboard(Input::Keyboard::O); break;
        case 'p': case 'P': this->control.SetKeyboard(Input::Keyboard::P); break;
        case 'q': case 'Q': this->control.SetKeyboard(Input::Keyboard::Q); break;
        case 'r': case 'R': this->control.SetKeyboard(Input::Keyboard::R); break;
        case 's': case 'S': this->control.SetKeyboard(Input::Keyboard::S); break;
        case 't': case 'T': this->control.SetKeyboard(Input::Keyboard::T); break;
        case 'u': case 'U': this->control.SetKeyboard(Input::Keyboard::U); break;
        case 'v': case 'V': this->control.SetKeyboard(Input::Keyboard::V); break;
        case 'w': case 'W': this->control.SetKeyboard(Input::Keyboard::W); break;
        case 'x': case 'X': this->control.SetKeyboard(Input::Keyboard::X); break;
        case 'y': case 'Y': this->control.SetKeyboard(Input::Keyboard::Y); break;
        case 'z': case 'Z': this->control.SetKeyboard(Input::Keyboard::Z); break;
        case ' ': this->control.SetKeyboard(Input::Keyboard::Space); break;
        case '\n': case '\r': this->control.SetKeyboard(Input::Keyboard::Enter); break;
        case 27:  // Escape sequence (for arrow keys on Unix/Linux/macOS)
        {
            char seq[2];
            // Try to read escape sequence non-blockingly
            if (read(STDIN_FILENO, &seq[0], 1) == 1)
            {
                if (seq[0] == '[')
                {
                    if (read(STDIN_FILENO, &seq[1], 1) == 1)
                    {
                        switch (seq[1])
                        {
                        case 'A': this->control.SetKeyboard(Input::Keyboard::Up); break;
                        case 'B': this->control.SetKeyboard(Input::Keyboard::Down); break;
                        case 'C': this->control.SetKeyboard(Input::Keyboard::Right); break;
                        case 'D': this->control.SetKeyboard(Input::Keyboard::Left); break;
                        default: break;
                        }
                    }
                }
                else
                {
                    // Plain escape key
                    this->control.SetKeyboard(Input::Keyboard::Escape);
                }
            }
            else
            {
                // Plain escape key
                this->control.SetKeyboard(Input::Keyboard::Escape);
            }
        } break;
        default:  break;
        }
    }
}

template <typename T>
std::vector<T> ReadVectorFromYaml(const YAML::Node &node)
{
    std::vector<T> values;
    for (const auto &val : node)
    {
        values.push_back(val.as<T>());
    }
    return values;
}

void RL::ReadYaml(const std::string& file_path, const std::string& file_name)
{
    std::string config_path = std::string(POLICY_DIR) + "/" + file_path + "/" + file_name;
    YAML::Node config;
    try
    {
        config = YAML::LoadFile(config_path)[file_path];
    }
    catch (YAML::BadFile &e)
    {
        throw std::runtime_error("Missing configuration: " + config_path);
    }
    if (!config.IsMap()) throw std::runtime_error("Missing configuration key: " + file_path);

    for (auto it = config.begin(); it != config.end(); ++it)
    {
        std::string key = it->first.as<std::string>();
        this->params.config_node[key] = it->second;
    }
}

void RL::CSVInit(std::string robot_path)
{
    csv_filename = std::string(POLICY_DIR) + "/" + robot_path + "/motor";

    // Uncomment these lines if need timestamp for file name
    // auto now = std::chrono::system_clock::now();
    // std::time_t now_c = std::chrono::system_clock::to_time_t(now);
    // std::stringstream ss;
    // ss << std::put_time(std::localtime(&now_c), "%Y%m%d%H%M%S");
    // std::string timestamp = ss.str();
    // csv_filename += "_" + timestamp;

    csv_filename += ".csv";
    std::ofstream file(csv_filename.c_str());

    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "tau_cal_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "tau_est_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "joint_pos_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "joint_pos_target_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "joint_vel_" << i << ","; }

    file << std::endl;

    file.close();
}

void RL::CSVLogger(const std::vector<float>& torque, const std::vector<float>& tau_est, const std::vector<float>& joint_pos, const std::vector<float>& joint_pos_target, const std::vector<float>& joint_vel)
{
    std::ofstream file(csv_filename.c_str(), std::ios_base::app);

    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << torque[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << tau_est[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << joint_pos[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << joint_pos_target[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << joint_vel[i] << ","; }

    file << std::endl;

    file.close();
}

bool RLFSMState::Interpolate(
    float& percent,
    const std::vector<float>& start_pos,
    const std::vector<float>& target_pos,
    float duration_seconds,
    const std::string& description,
    bool use_fixed_gains)
{
    if (percent >= 1.0f)
    {
        return false;
    }

    if (percent == 0.0f)
    {
        float max_diff = 0.0f;
        for (size_t i = 0; i < start_pos.size() && i < target_pos.size(); ++i)
        {
            max_diff = std::max(max_diff, std::abs(start_pos[i] - target_pos[i]));
        }

        if (max_diff < 0.1f)
        {
            percent = 1.0f;
        }
    }

    int required_frames = std::max(1, static_cast<int>(std::ceil(duration_seconds / rl.params.Get<float>("dt"))));
    float step = 1.0f / required_frames;

    percent += step;
    percent = std::min(percent, 1.0f);

    auto kp = use_fixed_gains ? rl.params.Get<std::vector<float>>("fixed_kp") : rl.params.Get<std::vector<float>>("rl_kp");
    auto kd = use_fixed_gains ? rl.params.Get<std::vector<float>>("fixed_kd") : rl.params.Get<std::vector<float>>("rl_kd");

    for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
    {
        fsm_command->motor_command.q[i] = (1 - percent) * start_pos[i] + percent * target_pos[i];
        fsm_command->motor_command.dq[i] = 0;
        fsm_command->motor_command.kp[i] = kp[i];
        fsm_command->motor_command.kd[i] = kd[i];
        fsm_command->motor_command.tau[i] = 0;
    }

    if (!description.empty())
    {
        LOGGER::PrintProgress(percent, description);
    }

    if (percent >= 1.0f)
    {
        return false;
    }

    return true;
}

void RLFSMState::RLControl()
{
    std::vector<float> _output_dof_pos, _output_dof_vel;
    if (rl.output_dof_pos_queue.try_pop(_output_dof_pos) && rl.output_dof_vel_queue.try_pop(_output_dof_vel))
    {
        for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
        {
            if (!_output_dof_pos.empty())
            {
                fsm_command->motor_command.q[i] = _output_dof_pos[i];
            }
            if (!_output_dof_vel.empty())
            {
                fsm_command->motor_command.dq[i] = _output_dof_vel[i];
            }
            fsm_command->motor_command.kp[i] = rl.params.Get<std::vector<float>>("rl_kp")[i];
            fsm_command->motor_command.kd[i] = rl.params.Get<std::vector<float>>("rl_kd")[i];
            fsm_command->motor_command.tau[i] = 0;
        }
    }
}
