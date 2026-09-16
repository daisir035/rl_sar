#include "tita_mujoco_control.hpp"
#include <iostream>
#include <limits>
#include <memory>

static void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

static mjModel* load(bool native)
{
    std::string xml = R"(<mujoco><option timestep="0.005" integrator="implicitfast"
        solver="Newton" cone="elliptic" iterations="10" ls_iterations="20" gravity="0 0 0"/>
        <worldbody><body><joint name="leg" axis="0 1 0" actuatorfrcrange="-80 80"/>
        <geom type="sphere" size="0.1" mass="1" contype="0" conaffinity="0"/></body>
        <body pos="1 0 0"><joint name="wheel" axis="0 1 0" actuatorfrcrange="-20 20"/>
        <geom type="sphere" size="0.1" mass="1" contype="0" conaffinity="0"/></body>
        </worldbody><actuator>)";
    // Non-identity policy mapping: wheel is actuator 0, leg is actuator 1.
    xml += native
        ? R"(<velocity joint="wheel" kv="0.5" forcerange="-12 12"/>
              <position joint="leg" kp="60" kv="1.5" forcerange="-60 60"/>)"
        : R"(<motor joint="wheel"/><motor joint="leg"/>)";
    xml += "</actuator></mujoco>";
    mjVFS vfs;
    mj_defaultVFS(&vfs);
    check(mj_addBufferVFS(&vfs, "test.xml", xml.data(), static_cast<int>(xml.size())) == 0, "VFS failed");
    char error[1024] = {};
    mjModel* result = mj_loadXML("test.xml", &vfs, error, sizeof(error));
    mj_deleteVFS(&vfs);
    if (!result) throw std::runtime_error(error);
    return result;
}

int main()
{
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(load(false), mj_deleteModel);
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> reference(load(true), mj_deleteModel);
    auto* m = model.get();
    tita_mujoco::Configure(m, {"leg", "wheel"}, {1, 0}, {60, 12});
    std::unique_ptr<mjData, decltype(&mj_deleteData)> actual(mj_makeData(m), mj_deleteData);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> expected(mj_makeData(reference.get()), mj_deleteData);
    auto* d = actual.get();
    auto* r = expected.get();
    d->qpos[0] = r->qpos[0] = .2;
    d->qvel[0] = r->qvel[0] = .3;
    d->qvel[1] = r->qvel[1] = 2;
    tita_mujoco::SetTarget(m, d, 1, false, .3, 0, 60, 1.5, 0);
    tita_mujoco::SetTarget(m, d, 0, true, 0, 4, 0, .5, 0);
    r->ctrl[0] = 4;
    r->ctrl[1] = .3;
    mj_forward(m, d);
    mj_forward(reference.get(), r);
    for (int i = 0; i < 2; ++i)
        check(std::abs(d->actuator_force[i] - r->actuator_force[i]) < 1e-10, "Native torque mismatch");
    for (int step = 0; step < 20; ++step)
    {
        mj_step(m, d);
        mj_step(reference.get(), r);
        for (int i = 0; i < 2; ++i)
        {
            check(std::abs(d->qvel[i] - r->qvel[i]) < 1e-10, "Implicit PD velocity mismatch");
            check(std::abs(d->qpos[i] - r->qpos[i]) < 1e-10, "Implicit PD position mismatch");
        }
    }
    for (int sign : {-1, 1})
    {
        tita_mujoco::SetTarget(m, d, 1, false, sign*1000, 0, 60, 1.5, 0);
        tita_mujoco::SetTarget(m, d, 0, true, 0, sign*1000, 0, .5, 0);
        mj_forward(m, d);
        check(std::abs(d->actuator_force[1] - sign*60) < 1e-10, "Leg force cap failed");
        check(std::abs(d->actuator_force[0] - sign*12) < 1e-10, "Wheel force cap failed");
    }
    d->qvel[0] = .4;
    d->qvel[1] = -.6;
    tita_mujoco::SetTarget(m, d, 1, false, 0, 0, 0, 1, 0);
    tita_mujoco::SetTarget(m, d, 0, true, 0, 0, 0, 1, 0);
    mj_forward(m, d);
    check(std::abs(d->actuator_force[1] + .4) < 1e-10, "Passive leg damping failed");
    check(std::abs(d->actuator_force[0] - .6) < 1e-10, "Passive wheel damping failed");
    tita_mujoco::SetTarget(m, d, 1, false, d->qpos[0], 0, 60, 1.5, 2);
    mj_forward(m, d);
    check(std::abs(d->actuator_force[1] - (2-1.5*.4)) < 1e-10, "Feedforward counted incorrectly");
    bool rejected = false;
    try { tita_mujoco::Configure(m, {"leg", "wheel"}, {1, 1}, {60, 12}); }
    catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "Duplicate mapping accepted");
    rejected = false;
    try { tita_mujoco::Configure(m, {"leg", "wheel"}, {1, 0}, {60, 21}); }
    catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "Limit above joint effort accepted");
    rejected = false;
    try { tita_mujoco::SetTarget(m, d, 1, false, std::numeric_limits<double>::quiet_NaN(), 0, 60, 1.5, 0); }
    catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "NaN target accepted");
    std::cout << "Native PD, mapping, 60/12 Nm caps, passive damping and validation passed\n";
}
