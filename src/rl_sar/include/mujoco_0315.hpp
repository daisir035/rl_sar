#ifndef RL_SAR_MUJOCO_0315_HPP
#define RL_SAR_MUJOCO_0315_HPP

#include "rl_sdk.hpp"
#include <mujoco/mujoco.h>

inline void Validate0315Scene(const mjModel* model, const YamlParams& params)
{
    if (!model || model->nq != 23 || model->nv != 22 || model->nu != 16 ||
        model->nsensor < 50 || model->nsensordata < 55 || model->nkey < 1)
        throw std::invalid_argument("Scene must contain the 16-joint 0315 robot, IMU and startup keyframe");
    const auto names = params.Get<std::vector<std::string>>("joint_names");
    const auto mapping = params.Get<std::vector<int>>("joint_mapping");
    for (int i = 0; i < 16; ++i)
    {
        const int joint = mj_name2id(model, mjOBJ_JOINT, names.at(i).c_str());
        const int actuator = mapping.at(i);
        if (joint < 0 || actuator < 0 || actuator >= 16 ||
            model->actuator_trnid[2 * actuator] != joint)
            throw std::invalid_argument("Scene actuator mapping differs from 0315: " + names[i]);
        const int types[] = {mjSENS_JOINTPOS, mjSENS_JOINTVEL, mjSENS_JOINTACTFRC};
        for (int group = 0; group < 3; ++group)
        {
            const int sensor = actuator + 16 * group;
            if (model->sensor_objid[sensor] != joint || model->sensor_type[sensor] != types[group] ||
                model->sensor_adr[sensor] != sensor || model->sensor_dim[sensor] != 1)
                throw std::invalid_argument("Scene sensor mapping differs from 0315: " + names[i]);
        }
    }
    if (model->sensor_type[48] != mjSENS_FRAMEQUAT || model->sensor_adr[48] != 48 ||
        model->sensor_dim[48] != 4 || model->sensor_type[49] != mjSENS_GYRO ||
        model->sensor_adr[49] != 52 || model->sensor_dim[49] != 3)
        throw std::invalid_argument("Scene IMU layout differs from 0315");
}
#endif
