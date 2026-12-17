// Read named joint samples and return forward kinematics from the compiled model.
#include <mujoco/mujoco.h>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>
#include <stdexcept>

int main(int argc, char ** argv)
{
  const bool terrain = argc == 3 && std::string(argv[2]) == "--heights";
  if (argc != 2 && !terrain) {return 2;}
  char error[2048] = {};
  mjModel * m = mj_loadXML(argv[1], nullptr, error, sizeof(error));
  if (!m) {std::cerr << error << '\n'; return 1;}
  mjData * d = mj_makeData(m);
  if (terrain) {
    mj_forward(m, d);
    constexpr mjtByte environment[mjNGROUP] = {1};
    constexpr mjtNum down[] = {0, 0, -1};
    mjtNum origin[] = {0, 0, 3};
    while (std::cin >> origin[0] >> origin[1]) {
      int id;
      const auto distance = mj_ray(m, d, origin, down, environment, 1, -1, &id, nullptr);
      if (distance < 0) {return 7;}
      std::cout << std::setprecision(17) << origin[2] - distance << '\n';
    }
    mj_deleteData(d);
    mj_deleteModel(m);
    return 0;
  }
  auto id = [&](mjtObj type, const std::string & name) {
      int idx = mj_name2id(m, type, name.c_str());
      if (idx < 0) {throw std::runtime_error("Unknown: " + name);}
      return idx;
    };
  std::cout << std::setprecision(17) << "MODEL " << mj_versionString() << " "
            << m->nu << " " << mj_getTotalmass(m) << '\n';
  for (int i = 0; i < m->nu; ++i) {
    int j = m->actuator_trnid[2 * i];
    if (m->actuator_trntype[i] != mjTRN_JOINT || j < 0) {return 3;}
    std::cout << "LIMIT " << mj_id2name(m, mjOBJ_JOINT, j) << " "
              << mj_id2name(m, mjOBJ_ACTUATOR, i) << " "
              << int(m->jnt_limited[j]) << " " << int(m->jnt_actfrclimited[j]) << " "
              << int(m->actuator_ctrllimited[i]) << " " << m->jnt_range[2 * j] << " "
              << m->jnt_range[2 * j + 1] << " " << m->jnt_actfrcrange[2 * j] << " "
              << m->jnt_actfrcrange[2 * j + 1] << " " << m->actuator_ctrlrange[2 * i] << " "
              << m->actuator_ctrlrange[2 * i + 1] << '\n';
  }
  std::string name;
  std::vector<int> addresses;
  for (int i = 0; i < m->nu; ++i) {
    if (!(std::cin >> name)) {return 4;}
    addresses.push_back(m->jnt_qposadr[id(mjOBJ_JOINT, name)]);
  }
  auto values = [](const mjtNum * p, int n) {
      for (int i = 0; i < n; ++i) {
        std::cout << " " << p[i];
      }
    };
  int sample;
  while (std::cin >> sample) {
    mj_resetData(m, d);
    for (int i = 0; i < 7; ++i) {
      if (!(std::cin >> d->qpos[i])) {
        return 5;
      }
    }
    for (int adr : addresses) {
      if (!(std::cin >> d->qpos[adr])) {
        return 6;
      }
    }
    mj_forward(m, d);
    std::cout << "POSE " << sample;
    values(d->subtree_com + 3, 3);
    std::cout << '\n';
    for (int i = 1; i < m->nbody; ++i) {
      std::cout << "BODY " << mj_id2name(m, mjOBJ_BODY, i);
      values(d->xpos + 3 * i, 3); values(d->xmat + 9 * i, 9);
      std::cout << '\n';
    }
    for (int i = 0; i < m->nsite; ++i) {
      std::cout << "SITE " << mj_id2name(m, mjOBJ_SITE, i);
      values(d->site_xpos + 3 * i, 3); values(d->site_xmat + 9 * i, 9);
      std::cout << '\n';
    }
    for (int i = 0; i < m->ngeom; ++i) {
      if (m->geom_type[i] != mjGEOM_SPHERE || !m->geom_contype[i]) {continue;}
      auto label = mj_id2name(m, mjOBJ_GEOM, i);
      if (!label) {continue;}
      std::cout << "SPHERE " << label;
      values(d->geom_xpos + 3 * i, 3); values(m->geom_size + 3 * i, 1);
      std::cout << '\n';
    }
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}
