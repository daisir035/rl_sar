#include "rl_sdk.hpp"
#include <mujoco/mujoco.h>
#include "mujoco_camera.hpp"

struct Headless : RL
{
    std::vector<float> Forward() override { return ForwardBasicWalk(episode_length_buf * .02 + .02); }
    void GetState(RobotState<float>*) override {}
    void SetCommand(const RobotCommand<float>*) override {}
};

int main(int argc, char** argv)
{
    try
    {
        if (argc > 2) throw std::invalid_argument("Usage: test_v2_mujoco [candidate.onnx|--dreamwaq]");
        const bool dreamwaq = argc == 2 && std::string(argv[1]) == "--dreamwaq";
        Headless rl;
        rl.ReadYaml("0315", "base.yaml");
        rl.InitRL(dreamwaq ? "0315/dreamwaq" : "0315/basic_walk");
        if (argc == 2 && !dreamwaq)
        {
            rl.model = InferenceRuntime::ModelFactory::load_model(argv[1]);
            if (!rl.model) throw std::runtime_error("Cannot load candidate ONNX");
        }
        char error[1024] = {};
        const auto scene = std::string(CMAKE_CURRENT_SOURCE_DIR) + "/../rl_sar_zoo/0315_description/mjcf/scene.xml";
        std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(scene.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
        if (!model) throw std::runtime_error(error);
        std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
        if (model->nu != 16 || model->nsensordata < 55) throw std::runtime_error("Unexpected robot sensor/actuator layout");
        mj_resetDataKeyframe(model.get(), data.get(), 0);
        const auto mapping = rl.params.Get<std::vector<int>>("joint_mapping");
        const auto names = rl.params.Get<std::vector<std::string>>("joint_names");
        for (size_t i = 0; i < 16; ++i)
        {
            const int joint = mj_name2id(model.get(), mjOBJ_JOINT, names[i].c_str());
            if (joint < 0 || model->actuator_trnid[mapping[i] * 2] != joint ||
                model->sensor_objid[mapping[i]] != joint || model->sensor_objid[16 + mapping[i]] != joint)
                throw std::runtime_error("Policy/actuator/sensor joint mapping mismatch: " + names[i]);
            data->qpos[model->jnt_qposadr[joint]] = rl.obs.dof_pos[i];
        }
        model->opt.timestep = .005;
        mj_forward(model.get(), data.get());
        const int body = mj_name2id(model.get(), mjOBJ_BODY, "base_link");
        if (body < 0) throw std::runtime_error("Missing camera target");
        mjvCamera camera;
        mjv_defaultCamera(&camera);
        mjvScene scene_view;
        mjv_defaultScene(&scene_view);
        mjv_makeScene(model.get(), &scene_view, 1000);
        mjvOption option;
        mjv_defaultOption(&option);
        const std::vector<mjtNum> saved_qpos(data->qpos, data->qpos + model->nq);
        FollowRobotCamera(camera, data.get(), body, true);
        for (double yaw : {0.0, 1.5707963267948966, -1.5707963267948966, 3.141592653589793})
        {
            data->qpos[3] = std::cos(yaw / 2);
            data->qpos[4] = data->qpos[5] = 0;
            data->qpos[6] = std::sin(yaw / 2);
            mj_forward(model.get(), data.get());
            FollowRobotCamera(camera, data.get(), body, false);
            mjv_updateScene(model.get(), data.get(), &option, nullptr, &camera, mjCAT_ALL, &scene_view);
            const auto& eye = scene_view.camera[0];
            const double along_forward = (eye.pos[0] - data->xpos[3 * body]) * std::cos(yaw)
                + (eye.pos[1] - data->xpos[3 * body + 1]) * std::sin(yaw);
            if (along_forward >= -1 || eye.forward[0] * std::cos(yaw) + eye.forward[1] * std::sin(yaw) < .8)
                throw std::runtime_error("Follow camera is not behind the robot");
        }
        mjv_freeScene(&scene_view);
        std::copy(saved_qpos.begin(), saved_qpos.end(), data->qpos);
        mj_forward(model.get(), data.get());
        const auto kp = rl.params.Get<std::vector<float>>("rl_kp");
        const auto kd = rl.params.Get<std::vector<float>>("rl_kd");
        const auto limits = rl.params.Get<std::vector<float>>("torque_limits");
        for (int tick = 0; tick < 400; ++tick)
        {
            for (size_t i = 0; i < 16; ++i)
            {
                rl.obs.dof_pos[i] = data->sensordata[mapping[i]];
                rl.obs.dof_vel[i] = data->sensordata[16 + mapping[i]];
            }
            for (size_t i = 0; i < 4; ++i) rl.obs.base_quat[i] = data->sensordata[48 + i];
            for (size_t i = 0; i < 3; ++i) rl.obs.ang_vel[i] = data->sensordata[52 + i];
            if (tick % 4 == 0)
            {
                rl.UpdateBasicWalkCommands({tick > 200 ? .3f : 0.0f, 0, 0});
                rl.obs.actions = dreamwaq ? rl.ForwardDreamWaQ() : rl.ForwardBasicWalk(data->time + .02);
                rl.ComputeOutput(rl.obs.actions, rl.output_dof_pos, rl.output_dof_vel, rl.output_dof_tau);
            }
            for (size_t i = 0; i < 16; ++i)
                data->ctrl[mapping[i]] = std::clamp(kp[i] * (rl.output_dof_pos[i] - rl.obs.dof_pos[i]) +
                    kd[i] * (rl.output_dof_vel[i] - rl.obs.dof_vel[i]), -limits[i], limits[i]);
            mj_step(model.get(), data.get());
            for (int i = 0; i < model->nq; ++i)
                if (!std::isfinite(data->qpos[i])) throw std::runtime_error("Nonfinite simulation state");
            for (int i = 0; i < mjNWARNING; ++i)
                if (data->warning[i].number) throw std::runtime_error("MuJoCo warning during policy smoke test");
        }
        if (rl.episode_length_buf != 100) throw std::runtime_error("Incorrect inference cadence");
        std::cout << "Headless 2 s / 100 inferences, sensor/actuator mapping and finite dynamics passed; final base z="
                  << data->qpos[2] << " (not a hardware or walking-quality certification)\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
