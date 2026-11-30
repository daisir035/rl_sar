#include "mujoco_0315.hpp"
#include <mujoco/mujoco.h>
#include <iostream>

int main()
{
    const auto root = std::filesystem::path(CMAKE_CURRENT_SOURCE_DIR) / "../rl_sar_zoo/0315_description/mjcf";
    bool ok = true;
    YamlParams params;
    params.config_node = YAML::LoadFile(std::string(POLICY_DIR) + "/0315/base.yaml")["0315"];
    for (const auto* scene : {"scene", "scene_mixed_s42", "scene_stairs_up_flat_down", "scene_steps_20_to_60cm",
                              "scene_terrain", "scene_terrain_large", "arenax_playground/terrain", "unitree_terrain/scene"})
    {
        char error[1024]{};
        const auto path = root / (std::string(scene) + ".xml");
        std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
        if (!model) { std::cerr << scene << ": " << error << '\n'; ok = false; continue; }
        if (model->nu != 16 || model->nq != 23 || model->nsensordata < 55)
        { std::cerr << scene << ": not a 0315 scene\n"; ok = false; }
        try { Validate0315Scene(model.get(), params); }
        catch (const std::exception& e) { std::cerr << scene << ": " << e.what() << '\n'; ok = false; }
        const int wheel = mj_name2id(model.get(), mjOBJ_ACTUATOR, "FL_wheel");
        if (wheel < 0 || model->actuator_ctrlrange[2 * wheel + 1] != 24)
        { std::cerr << scene << ": stale wheel actuator limits\n"; ok = false; }
        std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
        mj_resetDataKeyframe(model.get(), data.get(), 0);
        model->opt.timestep = .005;
        const auto mapping = params.Get<std::vector<int>>("joint_mapping");
        const auto pose = params.Get<std::vector<float>>("default_dof_pos");
        const auto kp = params.Get<std::vector<float>>("fixed_kp");
        const auto kd = params.Get<std::vector<float>>("fixed_kd");
        const auto limits = params.Get<std::vector<float>>("torque_limits");
        for (int tick = 0; tick < 400; ++tick)
        {
            mj_forward(model.get(), data.get());
            for (int i = 0; i < 16; ++i)
            {
                const int joint = mapping[i];
                const double torque = kp[i] * (pose[i] - data->sensordata[joint]) - kd[i] * data->sensordata[16 + joint];
                data->ctrl[joint] = std::clamp(torque, -double(limits[i]), double(limits[i]));
            }
            mj_step(model.get(), data.get());
        }
        const int body = mj_name2id(model.get(), mjOBJ_BODY, "base_link");
        const double upright = data->xmat[body * 9 + 8];
        if (!std::all_of(data->qpos, data->qpos + model->nq, [](double value) { return std::isfinite(value); }) ||
            data->warning[mjWARN_BADQACC].number || data->warning[mjWARN_BADQPOS].number)
        { std::cerr << scene << ": unstable physics during stand smoke test\n"; ok = false; }
        if (data->qpos[2] < .2 || upright < .7)
        { std::cerr << scene << ": spawn terrain tips the standing robot\n"; ok = false; }
        std::cout << scene << ": 2s stand smoke, height=" << data->qpos[2] << ", upright=" << upright << '\n';
    }
    char error[1024]{};
    const auto humanoid_path = root / "external_scenes/humanoid.xml";
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> humanoid(mj_loadXML(humanoid_path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
    if (!humanoid) throw std::runtime_error(error);
    bool rejected = false;
    try { Validate0315Scene(humanoid.get(), params); }
    catch (const std::invalid_argument&) { rejected = true; }
    if (!rejected) { std::cerr << "Accepted a humanoid as 0315\n"; ok = false; }
    return ok ? 0 : 1;
}
