#pragma once

#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace tita_mujoco
{
inline void Configure(mjModel* model, const std::vector<std::string>& names,
                      const std::vector<int>& mapping, const std::vector<float>& limits)
{
    if (names.empty() || names.size() != mapping.size() || names.size() != limits.size())
        throw std::invalid_argument("TITA actuator names, mapping and limits must agree");
    // Validate everything before changing the loaded model.
    for (size_t i = 0; i < names.size(); ++i)
    {
        const int a = mapping[i];
        const int j = mj_name2id(model, mjOBJ_JOINT, names[i].c_str());
        if (a < 0 || a >= model->nu || j < 0 ||
            std::find(mapping.begin(), mapping.begin() + i, a) != mapping.begin() + i ||
            model->actuator_trntype[a] != mjTRN_JOINT || model->actuator_trnid[2*a] != j ||
            model->jnt_type[j] != mjJNT_HINGE || model->actuator_dyntype[a] != mjDYN_NONE)
            throw std::invalid_argument("TITA requires uniquely mapped direct hinge actuators");
        for (int k = 0; k < 6; ++k)
            if (model->actuator_gear[6*a+k] != (k == 0 ? 1.0 : 0.0))
                throw std::invalid_argument("TITA native PD requires unit joint transmission");
        if (!std::isfinite(limits[i]) || limits[i] <= 0 ||
            (model->jnt_actfrclimited[j] &&
             (model->jnt_actfrcrange[2*j] > -limits[i] || model->jnt_actfrcrange[2*j+1] < limits[i])))
            throw std::invalid_argument("TITA torque limit is invalid or exceeds the joint effort range");
    }
    for (size_t i = 0; i < mapping.size(); ++i)
    {
        const int a = mapping[i];
        model->actuator_gaintype[a] = mjGAIN_FIXED;
        model->actuator_biastype[a] = mjBIAS_AFFINE;
        std::fill_n(model->actuator_gainprm + mjNGAIN*a, mjNGAIN, 0.0);
        std::fill_n(model->actuator_biasprm + mjNBIAS*a, mjNBIAS, 0.0);
        model->actuator_biasprm[mjNBIAS*a+2] = -1.0; // Passive damping until the first command.
        model->actuator_ctrllimited[a] = false; // Target clipping belongs to the policy decoder.
        model->actuator_forcelimited[a] = true;
        model->actuator_forcerange[2*a] = -limits[i];
        model->actuator_forcerange[2*a+1] = limits[i];
    }
    model->opt.integrator = mjINT_IMPLICITFAST;
    model->opt.solver = mjSOL_NEWTON;
    model->opt.cone = mjCONE_ELLIPTIC;
    model->opt.iterations = 10;
    model->opt.ls_iterations = 20;
    model->opt.impratio = 1.0;
}

inline void SetTarget(mjModel* model, mjData* data, int actuator, bool wheel,
                      double q, double dq, double kp, double kd, double feedforward)
{
    if (actuator < 0 || actuator >= model->nu ||
        !std::isfinite(q) || !std::isfinite(dq) || !std::isfinite(kp) ||
        !std::isfinite(kd) || !std::isfinite(feedforward) || kp < 0 || kd < 0)
        throw std::invalid_argument("Invalid TITA native PD command");
    // These are the compiled coefficients of MuJoCo <position kp=... kv=...>
    // and <velocity kv=...>. MuJoCo evaluates feedback and its velocity derivative.
    model->actuator_gainprm[mjNGAIN*actuator] = wheel ? kd : kp;
    model->actuator_biasprm[mjNBIAS*actuator] = feedforward + (wheel ? kp*q : kd*dq);
    model->actuator_biasprm[mjNBIAS*actuator+1] = -kp;
    model->actuator_biasprm[mjNBIAS*actuator+2] = -kd;
    data->ctrl[actuator] = wheel ? dq : q;
}
} // namespace tita_mujoco
