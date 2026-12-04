// ── mujoco_simulator.cpp
// ─────────────────────────────────────────────────────── Lifecycle (ctor/dtor,
// Initialize, Start, Stop) and command/state I/O. Multi-group support:
// robot_response (MuJoCo physics) + fake_response (LPF).
// ──────────────────────────────────────────────────────────────────────────────
#include "rtc_mujoco_sim/mujoco_simulator.hpp"

#include "rtc_mujoco_sim/ros2_resource_provider.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <set>

namespace rtc {

namespace {
// Above any priority a scene is expected to use, so the ball's contact
// parameters decide every pair it is in (checked in ResolveProjectileBall).
constexpr int kProjectileBallGeomPriority = 100;
}  // namespace

// ── Pure parse helpers
// ─────────────────────────────────────────────────────────

int MuJoCoSimulator::SolverNameToEnum(std::string_view name) noexcept {
  if (name == "PGS")
    return mjSOL_PGS;
  if (name == "CG")
    return mjSOL_CG;
  if (name == "Newton")
    return mjSOL_NEWTON;
  return mjSOL_NEWTON;
}

int MuJoCoSimulator::ConeNameToEnum(std::string_view name) noexcept {
  if (name == "elliptic")
    return mjCONE_ELLIPTIC;
  if (name == "pyramidal")
    return mjCONE_PYRAMIDAL;
  return mjCONE_PYRAMIDAL;
}

int MuJoCoSimulator::JacobianNameToEnum(std::string_view name) noexcept {
  if (name == "dense")
    return mjJAC_DENSE;
  if (name == "sparse")
    return mjJAC_SPARSE;
  if (name == "auto")
    return mjJAC_AUTO;
  return mjJAC_AUTO;
}

int MuJoCoSimulator::IntegratorNameToEnum(std::string_view name) noexcept {
  if (name == "Euler")
    return mjINT_EULER;
  if (name == "RK4")
    return mjINT_RK4;
  if (name == "implicit")
    return mjINT_IMPLICIT;
  if (name == "implicitfast")
    return mjINT_IMPLICITFAST;
  return mjINT_EULER;
}

void MuJoCoSimulator::ApplyFakeLpfStep(std::vector<double>& state,
                                       const std::vector<double>& target, double alpha) noexcept {
  const auto n = std::min(state.size(), target.size());
  for (std::size_t i = 0; i < n; ++i) {
    const double t = target[i];
    if (std::isnan(t))
      continue;
    state[i] += alpha * (t - state[i]);
  }
}

bool MuJoCoSimulator::AttachProjectileBall(mjSpec* spec, std::string& error) noexcept {
  if (!cfg_.projectile_ball.enabled) {
    return true;
  }
  if (!ValidateProjectileBallConfig(cfg_.projectile_ball, error)) {
    return false;
  }

  mjsBody* world = mjs_findBody(spec, "world");
  if (world == nullptr) {
    error = "failed to find MuJoCo world body";
    return false;
  }
  mjsBody* body = mjs_addBody(world, nullptr);
  if (body == nullptr) {
    error = "failed to add projectile_ball body";
    return false;
  }
  mjs_setName(body->element, cfg_.projectile_ball.body_name.c_str());
  const ProjectileBallConfig& ball = cfg_.projectile_ball;
  const ProjectileBallPhysics& physics = GetProjectileBallPhysics(ball.type);
  // Explicit inertial: the preset's inertia ratio (hollow vs filled) cannot be
  // expressed through a sphere geom's density. ipos must be written — mjSpec
  // leaves it NaN, and the compiler then offsets the centre of mass by the
  // body position (measured on MuJoCo 3.7.0).
  body->explicitinertial = 1;
  body->mass = ball.mass_kg;
  const double inertia = physics.inertia_ratio * ball.mass_kg * ball.radius_m * ball.radius_m;
  for (int i = 0; i < 3; ++i) {
    body->pos[i] = ball.park_position_m[static_cast<std::size_t>(i)];
    body->ipos[i] = 0.0;
    body->inertia[i] = inertia;
  }
  body->iquat[0] = 1.0;
  body->iquat[1] = 0.0;
  body->iquat[2] = 0.0;
  body->iquat[3] = 0.0;

  mjsJoint* joint = mjs_addJoint(body, nullptr);
  if (joint == nullptr) {
    error = "failed to add projectile_ball freejoint";
    return false;
  }
  joint->type = mjJNT_FREE;

  mjsGeom* geom = mjs_addGeom(body, nullptr);
  if (geom == nullptr) {
    error = "failed to add projectile_ball sphere geom";
    return false;
  }
  geom->type = mjGEOM_SPHERE;
  geom->size[0] = ball.radius_m;
  // Drawn by default. Added with the spec's main default, the geom inherits
  // whatever group that default gives — and a scene whose default puts
  // undeclared geoms in the viewer's hidden collision bucket (group 3) would
  // simulate the ball but never draw it. Group only affects rendering. The
  // colour is a tennis-ball yellow: the spec default is mid grey, which a
  // 3 cm sphere against a blue floor makes easy to miss in flight.
  geom->group = 0;
  geom->rgba[0] = 0.85F;
  geom->rgba[1] = 0.95F;
  geom->rgba[2] = 0.2F;
  geom->rgba[3] = 1.0F;
  geom->contype = ball.collision_contype;
  geom->conaffinity = ball.collision_conaffinity;
  // condim 6 so the preset's torsional and rolling friction act (condim 3
  // silently ignores them). The priority makes the ball's condim, friction,
  // solref and solimp win outright against any scene geom — floor, table and
  // fingertips alike — instead of being mixed with theirs. solref/friction
  // depend on the physics substep and are written in
  // ApplyProjectileBallContact once it is known.
  geom->condim = 6;
  geom->priority = kProjectileBallGeomPriority;
  return true;
}

bool MuJoCoSimulator::ResolveProjectileBall() noexcept {
  projectile_ball_body_id_ = -1;
  projectile_ball_joint_id_ = -1;
  projectile_ball_qpos_adr_ = -1;
  projectile_ball_qvel_adr_ = -1;
  projectile_ball_geom_id_ = -1;
  if (!cfg_.projectile_ball.enabled) {
    return true;
  }
  projectile_ball_body_id_ = mj_name2id(model_, mjOBJ_BODY, cfg_.projectile_ball.body_name.c_str());
  if (projectile_ball_body_id_ < 0) {
    fprintf(stderr, "[MuJoCoSimulator] projectile ball body '%s' not found\n",
            cfg_.projectile_ball.body_name.c_str());
    return false;
  }
  for (int joint_id = 0; joint_id < model_->njnt; ++joint_id) {
    if (model_->jnt_bodyid[joint_id] == projectile_ball_body_id_ &&
        model_->jnt_type[joint_id] == mjJNT_FREE) {
      projectile_ball_joint_id_ = joint_id;
      break;
    }
  }
  if (projectile_ball_joint_id_ < 0) {
    fprintf(stderr, "[MuJoCoSimulator] projectile ball body must have a freejoint\n");
    return false;
  }
  projectile_ball_qpos_adr_ = model_->jnt_qposadr[projectile_ball_joint_id_];
  projectile_ball_qvel_adr_ = model_->jnt_dofadr[projectile_ball_joint_id_];
  for (int geom_id = 0; geom_id < model_->ngeom; ++geom_id) {
    if (model_->geom_bodyid[geom_id] == projectile_ball_body_id_ &&
        model_->geom_type[geom_id] == mjGEOM_SPHERE) {
      projectile_ball_geom_id_ = geom_id;
      break;
    }
  }
  if (projectile_ball_geom_id_ < 0) {
    fprintf(stderr, "[MuJoCoSimulator] projectile ball body must have a sphere geom\n");
    return false;
  }
  // A scene <compiler inertiafromgeom="true"> would silently replace the
  // preset inertia with the geom's default density.
  const ProjectileBallConfig& ball = cfg_.projectile_ball;
  const double expected_inertia = GetProjectileBallPhysics(ball.type).inertia_ratio * ball.mass_kg *
                                  ball.radius_m * ball.radius_m;
  const auto relative_error = [](double actual, double expected) {
    return std::abs(actual - expected) / expected;
  };
  if (relative_error(static_cast<double>(model_->body_mass[projectile_ball_body_id_]),
                     ball.mass_kg) > 1e-9 ||
      relative_error(static_cast<double>(model_->body_inertia[3 * projectile_ball_body_id_]),
                     expected_inertia) > 1e-9) {
    fprintf(stderr,
            "[MuJoCoSimulator] projectile ball mass/inertia were not taken from the preset "
            "(scene <compiler inertiafromgeom>?)\n");
    return false;
  }
  for (int geom_id = 0; geom_id < model_->ngeom; ++geom_id) {
    if (geom_id != projectile_ball_geom_id_ &&
        model_->geom_priority[geom_id] >= kProjectileBallGeomPriority) {
      fprintf(stderr,
              "[MuJoCoSimulator] geom %d has priority %d >= projectile ball priority %d; "
              "the ball's restitution would not apply to it\n",
              geom_id, model_->geom_priority[geom_id], kProjectileBallGeomPriority);
      return false;
    }
  }
  return true;
}

void MuJoCoSimulator::ApplyProjectileBallContact() noexcept {
  if (projectile_ball_geom_id_ < 0) {
    return;
  }
  const ProjectileBallContact contact =
      ComputeProjectileBallContact(cfg_.projectile_ball, static_cast<double>(model_->opt.timestep));
  const int g = projectile_ball_geom_id_;
  // Negative solref = direct stiffness/damping, which (unlike timeconst/
  // dampratio) sets the rebound independently of the colliding masses.
  model_->geom_solref[mjNREF * g + 0] = static_cast<mjtNum>(-contact.stiffness);
  model_->geom_solref[mjNREF * g + 1] = static_cast<mjtNum>(-contact.damping);
  for (int i = 0; i < mjNIMP; ++i) {
    model_->geom_solimp[mjNIMP * g + i] =
        static_cast<mjtNum>(contact.solimp[static_cast<std::size_t>(i)]);
  }
  for (int i = 0; i < 3; ++i) {
    model_->geom_friction[3 * g + i] =
        static_cast<mjtNum>(contact.friction[static_cast<std::size_t>(i)]);
  }
}

// ── Constructor / Destructor
// ───────────────────────────────────────────────────

MuJoCoSimulator::MuJoCoSimulator(Config cfg) noexcept : cfg_(std::move(cfg)) {
  current_max_rtf_.store(cfg_.max_rtf, std::memory_order_relaxed);
  const auto seed =
      cfg_.projectile_ball.seed == 0 ? std::random_device{}() : cfg_.projectile_ball.seed;
  projectile_ball_rng_.seed(seed);
  mjv_defaultPerturb(&shared_pert_);
}

MuJoCoSimulator::~MuJoCoSimulator() {
  Stop();
  if (data_) {
    mj_deleteData(data_);
    data_ = nullptr;
  }
  if (model_) {
    mj_deleteModel(model_);
    model_ = nullptr;
  }
}

// ── XML joint discovery
// ────────────────────────────────────────────────────────

bool MuJoCoSimulator::DiscoverAllXmlJoints() noexcept {
  all_xml_joint_names_.clear();

  for (int j = 0; j < model_->njnt; ++j) {
    if (model_->jnt_type[j] != mjJNT_HINGE) {
      continue;
    }

    bool has_actuator = false;
    for (int a = 0; a < model_->nu; ++a) {
      if (model_->actuator_trntype[a] == mjTRN_JOINT && model_->actuator_trnid[2 * a] == j) {
        has_actuator = true;
        break;
      }
    }
    if (!has_actuator) {
      continue;
    }

    const char* name = mj_id2name(model_, mjOBJ_JOINT, j);
    all_xml_joint_names_.emplace_back(name ? name : "(unnamed)");
  }

  if (all_xml_joint_names_.empty()) {
    fprintf(stderr,
            "[MuJoCoSimulator] ERROR: No hinge joints with actuators "
            "found in XML\n");
    for (int j = 0; j < model_->njnt; ++j) {
      const char* name = mj_id2name(model_, mjOBJ_JOINT, j);
      fprintf(stderr, "  [%d] type=%d  %s\n", j, model_->jnt_type[j], name ? name : "(unnamed)");
    }
    return false;
  }

  std::string names_str;
  for (std::size_t i = 0; i < all_xml_joint_names_.size(); ++i) {
    if (i > 0)
      names_str += ", ";
    names_str += all_xml_joint_names_[i];
  }
  fprintf(stdout, "[MuJoCoSimulator] XML joints (%zu): [%s]\n", all_xml_joint_names_.size(),
          names_str.c_str());

  return true;
}

// ── Name-based index mapping for a single group
// ────────────────────────────────

bool MuJoCoSimulator::MapGroupIndices(JointGroup& group) noexcept {
  group.qpos_indices.clear();
  group.qvel_indices.clear();
  group.actuator_indices.clear();
  group.body_indices.clear();

  std::set<int> body_set;  // dedupe; 같은 body 에 여러 joint 가 매달릴 수 있음

  for (std::size_t i = 0; i < group.command_joint_names.size(); ++i) {
    const auto& jname = group.command_joint_names[i];
    const int jnt_id = mj_name2id(model_, mjOBJ_JOINT, jname.c_str());
    if (jnt_id < 0) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: group '%s' — command joint '%s' not "
              "found in XML\n",
              group.name.c_str(), jname.c_str());
      return false;
    }

    // Command/feedforward path assumes 1-dof joints: a single scalar value and
    // a single qfrc_applied[dofadr] slot per joint. Ball(3)/free(6) joints span
    // multiple dofs and would be silently under-driven — reject at mapping.
    const int jtype = model_->jnt_type[jnt_id];
    if (jtype != mjJNT_HINGE && jtype != mjJNT_SLIDE) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: group '%s' — command joint '%s' must be "
              "hinge or slide (1-dof); ball/free joints are unsupported\n",
              group.name.c_str(), jname.c_str());
      return false;
    }

    group.qpos_indices.push_back(model_->jnt_qposadr[jnt_id]);
    group.qvel_indices.push_back(model_->jnt_dofadr[jnt_id]);
    body_set.insert(model_->jnt_bodyid[jnt_id]);

    bool found_actuator = false;
    for (int a = 0; a < model_->nu; ++a) {
      if (model_->actuator_trntype[a] == mjTRN_JOINT && model_->actuator_trnid[2 * a] == jnt_id) {
        group.actuator_indices.push_back(a);
        found_actuator = true;

        const char* act_name = mj_id2name(model_, mjOBJ_ACTUATOR, a);
        fprintf(stdout,
                "[MuJoCoSimulator] [%s] cmd '%s' → qpos[%d]  qvel[%d]  "
                "actuator[%d] '%s'\n",
                group.name.c_str(), jname.c_str(), group.qpos_indices.back(),
                group.qvel_indices.back(), a, act_name ? act_name : "(unnamed)");
        break;
      }
    }
    if (!found_actuator) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: group '%s' — command joint '%s' has no "
              "actuator\n",
              group.name.c_str(), jname.c_str());
      return false;
    }
  }

  // Joint-bearing body들만으로는 그 children인 fixed link (joint 없는 강체)가
  // 누락되어 gravcomp이 일부 mass에만 적용된다. arm-leaf 아래에 joint-free
  // mount/wrist/tool 체인이 매달려 있으면 그 체인 mass의 중력이 leaf joint에
  // 외부 토크로 작용해 PD 정상상태 처짐을 만든다. seed body에서 child 방향으로
  // 탐색해, body_jntnum==0 (= fixed link) 인 descendant를 모두 그룹에 포함.
  // joint를 가진 body에서 stop — 다른 group joint면 그 group이 소유하고,
  // 같은 group joint면 이미 seed에 들어있다.
  std::set<int> extended_set = body_set;
  bool changed = true;
  while (changed) {
    changed = false;
    for (int b = 1; b < model_->nbody; ++b) {
      if (extended_set.count(b))
        continue;
      if (model_->body_jntnum[b] != 0)
        continue;
      const int parent = model_->body_parentid[b];
      if (extended_set.count(parent)) {
        extended_set.insert(b);
        changed = true;
      }
    }
  }
  group.body_indices.assign(extended_set.begin(), extended_set.end());
  fprintf(stdout,
          "[MuJoCoSimulator] [%s] gravcomp body chain: %zu body(ies) "
          "(seed %zu + fixed-link descendants %zu)\n",
          group.name.c_str(), group.body_indices.size(), body_set.size(),
          extended_set.size() - body_set.size());
  return true;
}

// ── State joint index mapping
// ─────────────────────────────────────────────────

bool MuJoCoSimulator::MapStateIndices(JointGroup& group) noexcept {
  group.state_qpos_indices.clear();
  group.state_qvel_indices.clear();

  for (std::size_t i = 0; i < group.state_joint_names.size(); ++i) {
    const auto& jname = group.state_joint_names[i];
    const int jnt_id = mj_name2id(model_, mjOBJ_JOINT, jname.c_str());
    if (jnt_id < 0) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: group '%s' — state joint '%s' not "
              "found in XML\n",
              group.name.c_str(), jname.c_str());
      return false;
    }

    group.state_qpos_indices.push_back(model_->jnt_qposadr[jnt_id]);
    group.state_qvel_indices.push_back(model_->jnt_dofadr[jnt_id]);

    fprintf(stdout, "[MuJoCoSimulator] [%s] state '%s' → qpos[%d]  qvel[%d]\n", group.name.c_str(),
            jname.c_str(), group.state_qpos_indices.back(), group.state_qvel_indices.back());
  }
  return true;
}

// ── Validate robot groups against XML (양방향 완전 일치)
// ────────────────────────

bool MuJoCoSimulator::ValidateAndMapRobotGroups() noexcept {
  // Collect all command joint names from robot groups
  std::set<std::string> cmd_joints;
  for (const auto& g : groups_) {
    if (!g->is_robot)
      continue;
    for (const auto& jn : g->command_joint_names) {
      if (!cmd_joints.insert(jn).second) {
        fprintf(stderr,
                "[MuJoCoSimulator] ERROR: duplicate command joint '%s' across "
                "robot groups\n",
                jn.c_str());
        return false;
      }
    }
  }

  // Build XML joint set
  std::set<std::string> xml_joints(all_xml_joint_names_.begin(), all_xml_joint_names_.end());

  // Check YAML → XML (command에 있는데 XML에 없음)
  bool ok = true;
  for (const auto& jn : cmd_joints) {
    if (xml_joints.find(jn) == xml_joints.end()) {
      fprintf(stderr, "[MuJoCoSimulator] ERROR: command joint '%s' not found in XML\n", jn.c_str());
      ok = false;
    }
  }

  // Check XML → YAML (XML에 있는데 command에 없음)
  for (const auto& jn : xml_joints) {
    if (cmd_joints.find(jn) == cmd_joints.end()) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: XML joint '%s' not covered by any "
              "robot_response command_joint_names\n",
              jn.c_str());
      ok = false;
    }
  }

  if (!ok) {
    fprintf(stderr, "[MuJoCoSimulator] command joints (%zu):", cmd_joints.size());
    for (const auto& jn : cmd_joints)
      fprintf(stderr, " %s", jn.c_str());
    fprintf(stderr, "\n[MuJoCoSimulator] XML joints (%zu):", xml_joints.size());
    for (const auto& jn : xml_joints)
      fprintf(stderr, " %s", jn.c_str());
    fprintf(stderr, "\n");
    return false;
  }

  fprintf(stdout,
          "[MuJoCoSimulator] Command joints validated: %zu command == %zu XML "
          "joints\n",
          cmd_joints.size(), xml_joints.size());

  // Map command indices for each robot group
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;
    if (!MapGroupIndices(*g))
      return false;
  }

  return true;
}

// ── Validate and map state joints ────────────────────────────────────────────

bool MuJoCoSimulator::ValidateAndMapStateJoints() noexcept {
  std::set<std::string> xml_joints(all_xml_joint_names_.begin(), all_xml_joint_names_.end());

  // Build the union of state_joint_names across all robot groups so we can
  // warn about XML joints that no group publishes.  Per-group warnings would
  // misfire when joints are partitioned between groups (e.g. arm vs hand).
  std::set<std::string> all_state_set;
  for (const auto& g : groups_) {
    if (!g->is_robot)
      continue;
    all_state_set.insert(g->state_joint_names.begin(), g->state_joint_names.end());
  }

  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;

    // Check all state_joint_names exist in XML
    bool ok = true;
    for (const auto& jn : g->state_joint_names) {
      if (xml_joints.find(jn) == xml_joints.end()) {
        fprintf(stderr,
                "[MuJoCoSimulator] ERROR: group '%s' — state joint '%s' not "
                "found in XML\n",
                g->name.c_str(), jn.c_str());
        ok = false;
      }
    }
    if (!ok)
      return false;

    // Map state indices
    if (!MapStateIndices(*g))
      return false;

    fprintf(stdout, "[MuJoCoSimulator] [%s] state joints: %d (command: %d)\n", g->name.c_str(),
            g->num_state_joints, g->num_command_joints);
  }

  // Warn about XML joints that no group publishes (global coverage check).
  for (const auto& jn : all_xml_joint_names_) {
    if (all_state_set.find(jn) == all_state_set.end()) {
      fprintf(stdout,
              "[MuJoCoSimulator] WARNING: XML joint '%s' not published by any "
              "group's state_joint_names\n",
              jn.c_str());
    }
  }

  return true;
}

// ── XML sensor discovery (always logged)
// ──────────────────────────────────────

void MuJoCoSimulator::LogAllXmlSensors() const noexcept {
  if (!model_ || model_->nsensor <= 0) {
    fprintf(stdout, "[MuJoCoSimulator] XML sensors: none\n");
    return;
  }

  fprintf(stdout, "[MuJoCoSimulator] XML sensors found (%d):\n", static_cast<int>(model_->nsensor));
  for (int i = 0; i < model_->nsensor; ++i) {
    const char* name = mj_id2name(model_, mjOBJ_SENSOR, i);
    const int type = model_->sensor_type[i];
    const int dim = model_->sensor_dim[i];
    const int adr = model_->sensor_adr[i];
    const int objtype = model_->sensor_objtype[i];
    const int objid = model_->sensor_objid[i];

    // Resolve attached object name (site, body, joint, etc.)
    const char* obj_name = nullptr;
    if (objid >= 0 && objtype > 0) {
      obj_name = mj_id2name(model_, objtype, objid);
    }

    fprintf(stdout, "  [%d] \"%s\"  type=%d  dim=%d  adr=%d  obj=%s\n", i,
            name ? name : "(unnamed)", type, dim, adr, obj_name ? obj_name : "(none)");
  }
}

std::vector<std::string> MuJoCoSimulator::CollectAllXmlSensorNames() const noexcept {
  std::vector<std::string> names;
  if (!model_)
    return names;
  names.reserve(static_cast<std::size_t>(model_->nsensor));
  for (int i = 0; i < model_->nsensor; ++i) {
    const char* name = mj_id2name(model_, mjOBJ_SENSOR, i);
    if (name) {
      names.emplace_back(name);
    }
  }
  return names;
}

// ── Sensor name → MuJoCo index mapping
// ────────────────────────────────────────

void MuJoCoSimulator::MapSensorInfos(JointGroup& group,
                                     const std::vector<std::string>& sensor_names) noexcept {
  group.sensor_infos.clear();
  int total_dim = 0;

  for (const auto& sname : sensor_names) {
    const int sid = mj_name2id(model_, mjOBJ_SENSOR, sname.c_str());
    if (sid < 0) {
      fprintf(stderr,
              "[MuJoCoSimulator] WARNING: group '%s' — sensor '%s' not found "
              "in XML, skipped\n",
              group.name.c_str(), sname.c_str());
      continue;
    }

    JointGroup::SensorInfo info;
    info.name = sname;
    info.type = model_->sensor_type[sid];
    info.adr = model_->sensor_adr[sid];
    info.dim = model_->sensor_dim[sid];
    total_dim += info.dim;

    fprintf(stdout, "[MuJoCoSimulator] [%s] sensor '%s' → type=%d  adr=%d  dim=%d\n",
            group.name.c_str(), sname.c_str(), info.type, info.adr, info.dim);

    group.sensor_infos.push_back(std::move(info));
  }

  group.sensor_buffer.resize(static_cast<std::size_t>(total_dim), 0.0);
}

// ── IMU export noise ─────────────────────────────────────────────────────

namespace {

[[nodiscard]] bool ValidImuNoiseParams(const ImuNoiseParams& p) noexcept {
  for (const double v : {p.white_sigma, p.bias_sigma, p.bias_walk_sigma}) {
    if (!std::isfinite(v) || v < 0.0)
      return false;
  }
  return true;
}

}  // namespace

bool MuJoCoSimulator::ConfigureImuNoise(JointGroup& group, const ImuNoiseConfig& cfg) noexcept {
  group.imu_noise_enabled = false;
  group.imu_noise_offsets.clear();

  // The MJCF's noise= reads like a noisy sensor and is not one: MuJoCo keeps
  // it as metadata only. Every exported sensor that declares it and that this
  // group does not noise itself (all of them when imu_noise is off; the
  // non-IMU ones when it is on) is said once per group, and counted, so a run
  // judged on "the sim sensors are noisy" can be checked to have been.
  int exact_despite_noise = 0;
  for (const auto& si : group.sensor_infos) {
    const int sid = mj_name2id(model_, mjOBJ_SENSOR, si.name.c_str());
    const bool imu = si.type == mjSENS_GYRO || si.type == mjSENS_ACCELEROMETER;
    if (sid >= 0 && model_->sensor_noise[sid] > 0.0 && !(cfg.enabled && imu))
      ++exact_despite_noise;
  }
  if (group.is_robot && exact_despite_noise > 0) {
    ++imu_noise_warnings_;
    fprintf(stderr,
            "[MuJoCoSimulator] WARN: group '%s' exports %d sensor(s) whose MJCF noise= > 0 "
            "that stay exact — MuJoCo does not apply noise=, and imu_noise (%s) noises only "
            "gyros and accelerometers\n",
            group.name.c_str(), exact_despite_noise, cfg.enabled ? "on" : "off");
  }

  if (!cfg.enabled) {
    return true;
  }
  if (!group.is_robot) {
    fprintf(stderr,
            "[MuJoCoSimulator] ERROR: group '%s' — imu_noise applies to robot_response "
            "groups only\n",
            group.name.c_str());
    return false;
  }
  if (!ValidImuNoiseParams(cfg.gyro) || !ValidImuNoiseParams(cfg.accel)) {
    fprintf(stderr,
            "[MuJoCoSimulator] ERROR: group '%s' — imu_noise sigmas must be finite and >= 0\n",
            group.name.c_str());
    return false;
  }

  // The channel list and Configure allocate, and Configure opens
  // std::random_device for seed 0 — any of them can throw, and this runs
  // inside a noexcept Initialize.
  try {
    std::vector<ImuNoiseKind> kinds;
    std::size_t offset = 0;
    for (const auto& si : group.sensor_infos) {
      const bool gyro = si.type == mjSENS_GYRO;
      if ((gyro || si.type == mjSENS_ACCELEROMETER) &&
          si.dim == static_cast<int>(ImuNoiseModel::kAxes)) {
        kinds.push_back(gyro ? ImuNoiseKind::kGyro : ImuNoiseKind::kAccel);
        group.imu_noise_offsets.push_back(offset);
      }
      offset += static_cast<std::size_t>(si.dim);
    }
    if (kinds.empty()) {
      fprintf(stderr,
              "[MuJoCoSimulator] WARN: group '%s' — imu_noise.enabled but the group exports no "
              "gyro or accelerometer; nothing to apply\n",
              group.name.c_str());
    }
    group.imu_noise.Configure(cfg, xml_timestep_, std::move(kinds));
  } catch (const std::exception& e) {
    fprintf(stderr, "[MuJoCoSimulator] ERROR: group '%s' — imu_noise setup failed: %s\n",
            group.name.c_str(), e.what());
    group.imu_noise_offsets.clear();
    return false;
  }
  group.imu_noise_enabled = true;
  fprintf(stdout,
          "[MuJoCoSimulator] [%s] imu_noise: %zu channel(s), seed %llu, dt %.6f s — "
          "gyro (%.3g, %.3g, %.3g) accel (%.3g, %.3g, %.3g) [white, bias, walk]\n",
          group.name.c_str(), group.imu_noise.NumChannels(),
          static_cast<unsigned long long>(group.imu_noise.Seed()), xml_timestep_,
          cfg.gyro.white_sigma, cfg.gyro.bias_sigma, cfg.gyro.bias_walk_sigma,
          cfg.accel.white_sigma, cfg.accel.bias_sigma, cfg.accel.bias_walk_sigma);
  return true;
}

bool MuJoCoSimulator::ConfigureImuRateExport(JointGroup& group, ImuRateExport mode) noexcept {
  group.imu_rate_channels.clear();
  group.imu_rate_snapshots = 0;
  group.imu_rate_fresh = false;
  if (mode == ImuRateExport::kSample || !group.is_robot) {
    group.imu_rate_prev.clear();
    group.imu_rate_cur.clear();
    return true;
  }
  try {
    std::size_t offset = 0;
    for (const auto& si : group.sensor_infos) {
      const bool gyro = si.type == mjSENS_GYRO;
      if ((gyro || si.type == mjSENS_ACCELEROMETER) && si.dim == 3) {
        const int sid = mj_name2id(model_, mjOBJ_SENSOR, si.name.c_str());
        if (sid < 0 || model_->sensor_objtype[sid] != mjOBJ_SITE) {
          fprintf(stderr,
                  "[MuJoCoSimulator] ERROR: group '%s' — imu_rate_export tick_mean needs sensor "
                  "'%s' on a site\n",
                  group.name.c_str(), si.name.c_str());
          group.imu_rate_channels.clear();
          return false;
        }
        JointGroup::ImuRateChannel ch;
        ch.offset = offset;
        ch.gyro = gyro;
        ch.site = model_->sensor_objid[sid];
        ch.cutoff = model_->sensor_cutoff[sid];
        group.imu_rate_channels.push_back(ch);
      }
      offset += static_cast<std::size_t>(si.dim);
    }
    group.imu_rate_prev.assign(group.imu_rate_channels.size(), ImuSiteSnapshot{});
    group.imu_rate_cur.assign(group.imu_rate_channels.size(), ImuSiteSnapshot{});
  } catch (const std::exception& e) {
    fprintf(stderr, "[MuJoCoSimulator] ERROR: group '%s' — imu_rate_export setup failed: %s\n",
            group.name.c_str(), e.what());
    group.imu_rate_channels.clear();
    return false;
  }
  if (group.imu_rate_channels.empty()) {
    fprintf(stderr,
            "[MuJoCoSimulator] WARN: group '%s' — imu_rate_export tick_mean but the group "
            "exports no gyro or accelerometer; nothing to apply\n",
            group.name.c_str());
    return true;
  }
  if (model_->opt.integrator == mjINT_RK4) {
    fprintf(stderr,
            "[MuJoCoSimulator] WARN: group '%s' — imu_rate_export tick_mean exports sensordata "
            "while the integrator is RK4 (its stages leave no step-start kinematics)\n",
            group.name.c_str());
  }
  if (group.state_publish_divisor > 1) {
    fprintf(stderr,
            "[MuJoCoSimulator] WARN: group '%s' — imu_rate_export tick_mean averages one physics "
            "step, not the %d-step publish period\n",
            group.name.c_str(), group.state_publish_divisor);
  }
  fprintf(stdout, "[MuJoCoSimulator] [%s] imu_rate_export: tick_mean over %zu channel(s)\n",
          group.name.c_str(), group.imu_rate_channels.size());
  return true;
}

// ── Contact wrench auto-discovery ────────────────────────────────────────
// Scans group.sensor_infos for mjSENS_CONTACT entries (dim==17 expected for
// data="found force torque dist pos normal tangent" with num=1). For each
// match, strips the configured sensor-name suffix to derive a target token,
// concatenates each configured site-name suffix to find the FT reference site,
// and resolves the site's owning body as the frame_id.
//
// allow_partial_discovery=false (default): if any contact sensor in the group
// fails to resolve, the function returns false (caller decides whether to
// abort initialization).
//
// Suffix lists are tried in declaration order — keep longest-first.
namespace {

[[nodiscard]] std::optional<std::string> StripFirstMatchingSuffix(
    std::string_view name, const std::vector<std::string>& suffixes) noexcept {
  for (const auto& suf : suffixes) {
    if (name.size() > suf.size() && name.compare(name.size() - suf.size(), suf.size(), suf) == 0) {
      return std::string(name.substr(0, name.size() - suf.size()));
    }
  }
  return std::nullopt;
}

[[nodiscard]] int ResolveSiteByTarget(const mjModel* model, const std::string& target,
                                      const std::vector<std::string>& suffixes,
                                      std::string& matched_name) noexcept {
  for (const auto& suf : suffixes) {
    matched_name = target + suf;
    const int sid = mj_name2id(model, mjOBJ_SITE, matched_name.c_str());
    if (sid >= 0)
      return sid;
  }
  matched_name.clear();
  return -1;
}

}  // namespace

bool MuJoCoSimulator::DiscoverContactWrenches(JointGroup& group) noexcept {
  group.contact_wrench_infos.clear();
  group.contact_wrench_buffer.clear();

  if (!model_)
    return false;

  const JointGroupConfig::ContactWrenchConfig* gcfg = nullptr;
  for (const auto& group_cfg : cfg_.groups) {
    if (group_cfg.name == group.name) {
      gcfg = &group_cfg.contact_wrench;
      break;
    }
  }
  if (!gcfg || !gcfg->enabled)
    return true;  // disabled = success (nothing to discover)

  // Reject an unknown spelling instead of falling back to "body". A typo'd
  // reference frame that silently means "body" publishes a wrench rotated by
  // the site quat with no error anywhere — and a rotated wrench is still a
  // plausible wrench, so nothing downstream can notice. Same reasoning as
  // ParseObjectSelection in object_pool.hpp.
  if (gcfg->reference_frame != "body" && gcfg->reference_frame != "site") {
    fprintf(stderr,
            "[MuJoCoSimulator] [%s] contact_wrench.reference_frame='%s' is not "
            "'body' or 'site'\n",
            group.name.c_str(), gcfg->reference_frame.c_str());
    return false;
  }

  constexpr int kExpectedDim = 17;
  bool any_unresolved = false;

  for (const auto& sinfo : group.sensor_infos) {
    if (sinfo.type != mjSENS_CONTACT)
      continue;
    if (sinfo.dim != kExpectedDim) {
      fprintf(stderr,
              "[MuJoCoSimulator] [%s] contact sensor '%s' has dim=%d "
              "(expected %d) — skipped\n",
              group.name.c_str(), sinfo.name.c_str(), sinfo.dim, kExpectedDim);
      any_unresolved = true;
      continue;
    }

    // Two-stage naming:
    //   target_name (= ROS topic segment) is the sensor name verbatim, so the
    //   topic path mirrors the MJCF declaration and round-trips losslessly.
    //   site_stem (internal) strips the configured sensor-name suffix and is
    //   only used to locate the matching reference site by concatenating each
    //   reference_site_suffixes entry. Empty suffix list = site lookup uses
    //   the sensor name verbatim (rare; useful when the MJCF re-uses the same
    //   token for both objects).
    const auto site_stem = StripFirstMatchingSuffix(sinfo.name, gcfg->sensor_name_suffixes);
    if (!site_stem) {
      fprintf(stderr,
              "[MuJoCoSimulator] [%s] contact sensor '%s' did not match any "
              "configured sensor_name_suffixes — skipped\n",
              group.name.c_str(), sinfo.name.c_str());
      any_unresolved = true;
      continue;
    }

    std::string site_name;
    const int site_id =
        ResolveSiteByTarget(model_, *site_stem, gcfg->reference_site_suffixes, site_name);
    if (site_id < 0) {
      fprintf(stderr,
              "[MuJoCoSimulator] [%s] contact sensor '%s' → site_stem '%s' but no "
              "matching reference site found — skipped\n",
              group.name.c_str(), sinfo.name.c_str(), site_stem->c_str());
      any_unresolved = true;
      continue;
    }

    const int body_id = model_->site_bodyid[site_id];
    const char* body_name = mj_id2name(model_, mjOBJ_BODY, body_id);

    JointGroup::ContactWrenchInfo info;
    info.target_name = sinfo.name;  // ROS topic segment = MJCF sensor name verbatim.
    // frame_id must name the frame the numbers are actually in, so it follows
    // reference_frame rather than being the body name unconditionally.
    info.use_site_frame = (gcfg->reference_frame == "site");
    info.frame_id = info.use_site_frame
                        ? site_name
                        : (body_name ? body_name : ("body_" + std::to_string(body_id)));
    info.sensor_id = mj_name2id(model_, mjOBJ_SENSOR, sinfo.name.c_str());
    info.sensor_adr = sinfo.adr;
    info.ft_site_id = site_id;
    info.body_id = body_id;

    fprintf(stdout,
            "[MuJoCoSimulator] [%s] contact_wrench target='%s' site=%s frame=%s (reference=%s)\n",
            group.name.c_str(), info.target_name.c_str(), site_name.c_str(), info.frame_id.c_str(),
            info.use_site_frame ? "site" : "body");

    group.contact_wrench_infos.push_back(std::move(info));
  }

  group.contact_wrench_buffer.resize(group.contact_wrench_infos.size());

  if (any_unresolved && !gcfg->allow_partial_discovery) {
    fprintf(stderr,
            "[MuJoCoSimulator] [%s] contact wrench discovery failed "
            "(allow_partial_discovery=false)\n",
            group.name.c_str());
    return false;
  }
  return true;
}

// ── Object state discovery ───────────────────────────────────────────────────
// Collects every freejoint body in the compiled model and resolves the
// reference frame. See ObjectStateConfig for why "has a freejoint" is the whole
// selection rule.
bool MuJoCoSimulator::DiscoverObjectStates() noexcept {
  object_state_infos_.clear();
  object_state_buffer_.clear();
  object_state_ref_body_ = 0;
  object_state_frame_id_.clear();

  if (!model_ || !cfg_.object_state.enabled) {
    return true;  // disabled = success (nothing to discover)
  }

  // ── Reference frame ──────────────────────────────────────────────────────
  // Empty reference_body means the world body, which is id 0 — the same id
  // mj_name2id returns for "world", and the identity transform either way.
  if (!cfg_.object_state.reference_body.empty()) {
    const int ref_id = mj_name2id(model_, mjOBJ_BODY, cfg_.object_state.reference_body.c_str());
    if (ref_id < 0) {
      // Hard failure rather than a fallback to world: a scene whose robot base
      // carries a yaw would publish every object mirrored through that base,
      // which looks like a plausible pose and not like a missing body.
      fprintf(stderr,
              "[MuJoCoSimulator] object_state.reference_body='%s' not found in "
              "the model\n",
              cfg_.object_state.reference_body.c_str());
      return false;
    }
    object_state_ref_body_ = ref_id;
  }

  object_state_frame_id_ = cfg_.object_state.frame_id;
  if (object_state_frame_id_.empty()) {
    const char* ref_name = mj_id2name(model_, mjOBJ_BODY, object_state_ref_body_);
    // mj_id2name returns nullptr for the (unnamed) world body in most scenes,
    // so "world" is the spelled-out fallback rather than an empty frame_id —
    // an empty header.frame_id is rejected by tf2 consumers outright.
    object_state_frame_id_ = ref_name ? ref_name : "world";
  }

  // ── Free bodies ──────────────────────────────────────────────────────────
  // Body 0 is the world body and is skipped: it has no joint, so the loop
  // would drop it anyway, but starting at 1 says so.
  for (int b = 1; b < static_cast<int>(model_->nbody); ++b) {
    if (model_->body_jntnum[b] != 1) {
      continue;
    }
    if (model_->jnt_type[model_->body_jntadr[b]] != mjJNT_FREE) {
      continue;
    }
    const char* body_name = mj_id2name(model_, mjOBJ_BODY, b);
    ObjectStateInfo info;
    info.body_id = b;
    info.name = body_name ? body_name : ("body_" + std::to_string(b));
    object_state_infos_.push_back(std::move(info));
  }

  object_state_buffer_.resize(object_state_infos_.size());

  fprintf(stdout, "[MuJoCoSimulator] object_state: %zu free body(ies), frame_id='%s', topic='%s'\n",
          object_state_infos_.size(), object_state_frame_id_.c_str(),
          cfg_.object_state.topic.c_str());
  for (const auto& info : object_state_infos_) {
    fprintf(stdout, "[MuJoCoSimulator]   object '%s' (body %d)\n", info.name.c_str(), info.body_id);
  }
  return true;
}

// ── Initialization
// ─────────────────────────────────────────────────────────────

bool MuJoCoSimulator::Initialize() noexcept {
  char error[1000] = {};

  if (cfg_.object_state.publish_divisor < 1) {
    fprintf(stderr, "[MuJoCoSimulator] ERROR: object_state.publish_divisor must be >= 1 (got %d)\n",
            cfg_.object_state.publish_divisor);
    return false;
  }

  // mj_loadXML is parse-then-compile in one call. It is split here because the
  // object pool has to attach its candidate bodies into the spec BETWEEN the
  // two halves — that is the whole reason the pool needs no runtime recompile.
  // A disabled pool takes this identical path (AttachInto is then a no-op), so
  // there is one loading path rather than two that can drift apart.
  mjSpec* spec = mj_parseXML(cfg_.model_path.c_str(), nullptr, error, sizeof(error));
  if (!spec) {
    fprintf(stderr, "[MuJoCoSimulator] Failed to parse '%s': %s\n", cfg_.model_path.c_str(), error);
    return false;
  }

  {
    std::string ball_error;
    if (!AttachProjectileBall(spec, ball_error)) {
      fprintf(stderr, "[MuJoCoSimulator] ERROR: %s\n", ball_error.c_str());
      mj_deleteSpec(spec);
      return false;
    }
    ObjectPoolConfig pool_cfg = cfg_.object_pool;
    if (pool_cfg.enabled) {
      // mj_parseXML resolves "package://" through the registered MuJoCo
      // resource provider, but the pool's directory SCAN is plain
      // std::filesystem and needs the absolute path itself.
      pool_cfg.directory = ResolveModelPath(pool_cfg.directory);
    }
    std::string pool_error;
    if (!object_pool_.Configure(pool_cfg, pool_error) ||
        !object_pool_.AttachInto(spec, pool_error)) {
      fprintf(stderr, "[MuJoCoSimulator] ERROR: %s\n", pool_error.c_str());
      mj_deleteSpec(spec);
      return false;
    }
  }

  model_ = mj_compile(spec, nullptr);
  if (!model_) {
    const char* why = mjs_getError(spec);
    fprintf(stderr, "[MuJoCoSimulator] Failed to compile '%s': %s\n", cfg_.model_path.c_str(),
            why ? why : "(no detail)");
    mj_deleteSpec(spec);
    return false;
  }
  // Verified on MuJoCo 3.7.0: the compiled model owns its data, so the spec is
  // dead weight from here on. Nothing in this class keeps a spec alive, which
  // is what makes "model_ is immutable after Initialize" still true.
  mj_deleteSpec(spec);

  data_ = mj_makeData(model_);
  if (!data_) {
    fprintf(stderr, "[MuJoCoSimulator] mj_makeData failed\n");
    mj_deleteModel(model_);
    model_ = nullptr;
    return false;
  }

  original_gravity_z_ = static_cast<double>(model_->opt.gravity[2]);

  if (!ResolveProjectileBall()) {
    return false;
  }

  // Store XML solver defaults into atomics (may be overwritten by
  // ApplySolverConfig)
  solver_integrator_.store(model_->opt.integrator, std::memory_order_relaxed);
  solver_type_.store(model_->opt.solver, std::memory_order_relaxed);
  solver_iterations_.store(model_->opt.iterations, std::memory_order_relaxed);
  solver_tolerance_.store(static_cast<double>(model_->opt.tolerance), std::memory_order_relaxed);
  solver_cone_.store(model_->opt.cone, std::memory_order_relaxed);
  solver_jacobian_.store(model_->opt.jacobian, std::memory_order_relaxed);
  solver_ls_iterations_.store(model_->opt.ls_iterations, std::memory_order_relaxed);
  solver_ls_tolerance_.store(static_cast<double>(model_->opt.ls_tolerance),
                             std::memory_order_relaxed);
  solver_noslip_iterations_.store(model_->opt.noslip_iterations, std::memory_order_relaxed);
  solver_noslip_tolerance_.store(static_cast<double>(model_->opt.noslip_tolerance),
                                 std::memory_order_relaxed);
  solver_impratio_.store(static_cast<double>(model_->opt.impratio), std::memory_order_relaxed);

  // Apply YAML solver config with XML priority
  ApplySolverConfig();

  viz_qpos_.assign(static_cast<std::size_t>(model_->nq), 0.0);
  ext_xfrc_.assign(static_cast<std::size_t>(model_->nbody) * 6, 0.0);
  ext_point_.assign(static_cast<std::size_t>(model_->nbody) * 3, 0.0);

  // Save original actuator params
  orig_actuator_params_.resize(static_cast<std::size_t>(model_->nu));
  for (int i = 0; i < model_->nu; ++i) {
    auto& p = orig_actuator_params_[static_cast<std::size_t>(i)];
    p.gainprm0 = static_cast<double>(model_->actuator_gainprm[i * mjNGAIN + 0]);
    p.biasprm0 = static_cast<double>(model_->actuator_biasprm[i * mjNBIAS + 0]);
    p.biasprm1 = static_cast<double>(model_->actuator_biasprm[i * mjNBIAS + 1]);
    p.biasprm2 = static_cast<double>(model_->actuator_biasprm[i * mjNBIAS + 2]);
    p.biastype = model_->actuator_biastype[i];
    p.ctrllimited = model_->actuator_ctrllimited[i] != 0;
  }

  // ── Discover all XML joints ─────────────────────────────────────────────
  if (!DiscoverAllXmlJoints()) {
    return false;
  }

  // ── Create JointGroup objects from config ────────────────────────────────
  if (cfg_.groups.empty()) {
    fprintf(stderr, "[MuJoCoSimulator] ERROR: no groups configured\n");
    return false;
  }

  // Validate no duplicate group names between robot and fake
  {
    std::set<std::string> robot_names, fake_names;
    for (const auto& gc : cfg_.groups) {
      if (gc.is_robot) {
        robot_names.insert(gc.name);
      } else {
        fake_names.insert(gc.name);
      }
    }
    for (const auto& rn : robot_names) {
      if (fake_names.count(rn)) {
        fprintf(stderr,
                "[MuJoCoSimulator] ERROR: group '%s' exists in both "
                "robot_response and fake_response\n",
                rn.c_str());
        return false;
      }
    }
  }

  bool first_robot = true;
  for (const auto& gc : cfg_.groups) {
    // Resolve command_joint_names: prefer explicit, fallback to joint_names
    auto cmd_names = gc.command_joint_names.empty() ? gc.joint_names : gc.command_joint_names;
    if (cmd_names.empty()) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: group '%s' has no command_joint_names "
              "(nor joint_names)\n",
              gc.name.c_str());
      return false;
    }
    if (gc.command_topic.empty() || gc.state_topic.empty()) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: group '%s' has empty command_topic or "
              "state_topic\n",
              gc.name.c_str());
      return false;
    }

    auto g = std::make_unique<JointGroup>();
    g->name = gc.name;
    g->command_joint_names = cmd_names;
    g->num_command_joints = static_cast<int>(cmd_names.size());
    g->is_robot = gc.is_robot;
    if (gc.state_publish_divisor < 1 || (!gc.is_robot && gc.state_publish_divisor != 1)) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: group '%s' state_publish_divisor %d — must be >= 1, "
              "and 1 for a fake_response group (it publishes on its own wall timer, not per "
              "step, so a step divisor cannot apply)\n",
              gc.name.c_str(), gc.state_publish_divisor);
      return false;
    }
    g->state_publish_divisor = gc.state_publish_divisor;
    g->wait_for_command = gc.wait_for_command;
    g->command_topic = gc.command_topic;
    g->state_topic = gc.state_topic;
    g->sensor_topic = gc.sensor_topic;
    g->filter_alpha = gc.filter_alpha;

    // Resolve state_joint_names: prefer explicit, fallback to XML all joints
    if (!gc.state_joint_names.empty()) {
      g->state_joint_names = gc.state_joint_names;
    } else if (gc.is_robot) {
      g->state_joint_names = all_xml_joint_names_;
    } else {
      // fake group: state same as command
      g->state_joint_names = cmd_names;
    }
    g->num_state_joints = static_cast<int>(g->state_joint_names.size());

    if (gc.is_robot && first_robot) {
      g->is_primary = true;
      first_robot = false;
    }

    const auto ncj = static_cast<std::size_t>(g->num_command_joints);
    const auto nsj = static_cast<std::size_t>(g->num_state_joints);

    if (gc.is_robot) {
      // Command buffers
      g->pending_cmd.resize(ncj, 0.0);
      g->initial_qpos.resize(ncj, 0.0);
      g->gainprm_yaml.resize(ncj, 0.0);
      g->biasprm2_yaml.resize(ncj, 0.0);
      g->servo_velocities.assign(ncj, 0.0);
      g->pending_velocities.assign(ncj, 0.0);
      // YAML home pose, when given, outranks the MJCF keyframe read further
      // below. Validated here rather than there so the message can name the
      // group and both counts while the config is still in scope.
      if (!gc.initial_qpos.empty()) {
        if (gc.initial_qpos.size() != ncj) {
          fprintf(stderr,
                  "[MuJoCoSimulator] ERROR: group '%s' initial_qpos has %zu "
                  "entries but the group has %zu command joints\n",
                  gc.name.c_str(), gc.initial_qpos.size(), ncj);
          return false;
        }
        g->initial_qpos = gc.initial_qpos;
        g->has_yaml_initial_qpos = true;
      }
      // State buffers
      g->positions.resize(nsj, 0.0);
      g->velocities.resize(nsj, 0.0);
      g->efforts.resize(nsj, 0.0);
    } else {
      // A fake group echoes commands through an LPF and never touches qpos, so
      // an initial_qpos there would be accepted and then do nothing. Reject it
      // instead: this package's convention is that a key which cannot take
      // effect is a startup error, not a silent no-op.
      if (!gc.initial_qpos.empty()) {
        fprintf(stderr,
                "[MuJoCoSimulator] ERROR: group '%s' is a fake_response group; "
                "initial_qpos applies to robot_response groups only\n",
                gc.name.c_str());
        return false;
      }
      // Fake group: LPF buffers (command size for target, state size for
      // output)
      g->fake_target.resize(ncj, 0.0);
      g->fake_state.resize(nsj, 0.0);
    }

    groups_.push_back(std::move(g));
  }

  // ── Validate command joints against XML (양방향 완전 일치) ────────────────
  if (!ValidateAndMapRobotGroups()) {
    return false;
  }

  // ── Validate state joints against XML ──────────────────────────────────
  if (!ValidateAndMapStateJoints()) {
    return false;
  }

  // ── Log all XML sensors (always, regardless of YAML config) ─────────
  LogAllXmlSensors();

  // ── Map sensor infos per group ─────────────────────────────────────────
  for (std::size_t gi = 0; gi < groups_.size(); ++gi) {
    const auto& gc = cfg_.groups[gi];
    if (gc.sensor_names.empty())
      continue;

    // "auto" keyword: map ALL XML sensors to this group
    if (gc.sensor_names.size() == 1 && gc.sensor_names[0] == "auto") {
      auto all_names = CollectAllXmlSensorNames();
      if (all_names.empty()) {
        fprintf(stdout,
                "[MuJoCoSimulator] [%s] sensor_names='auto' but no sensors in "
                "XML\n",
                gc.name.c_str());
      } else {
        fprintf(stdout,
                "[MuJoCoSimulator] [%s] sensor_names='auto' → mapping all %zu "
                "XML sensors\n",
                gc.name.c_str(), all_names.size());
        MapSensorInfos(*groups_[gi], all_names);
      }
    } else {
      MapSensorInfos(*groups_[gi], gc.sensor_names);
    }
  }

  // ── Contact wrench discovery (mjSENS_CONTACT auto-mapping) ─────────────
  for (const auto& grp : groups_) {
    if (!DiscoverContactWrenches(*grp)) {
      fprintf(stderr,
              "[MuJoCoSimulator] Initialize aborted: contact wrench discovery "
              "failed for group '%s'\n",
              grp->name.c_str());
      return false;
    }
  }

  // ── Viewer force-arrow index ───────────────────────────────────────────
  // Flattened here, once, so the per-snapshot walk under viz_mutex_ is a
  // straight loop over PODs instead of a nested scan of group configs — the
  // sim thread holds that lock while the viewer is waiting on it. Groups that
  // opted out contribute nothing, so an all-opted-out build allocates nothing
  // and UpdateVizBuffer's added cost is one empty-vector loop.
  // groups_ is built from cfg_.groups in order, which is the same pairing
  // MapSensorInfos above relies on; the min() keeps that assumption from
  // becoming an out-of-range read if it ever stops holding.
  viz_contact_wrench_src_.clear();
  const std::size_t n_paired = std::min(groups_.size(), cfg_.groups.size());
  for (std::size_t gi = 0; gi < n_paired; ++gi) {
    const auto& cw = cfg_.groups[gi].contact_wrench;
    if (!cw.visualize) {
      continue;
    }
    for (const auto& info : groups_[gi]->contact_wrench_infos) {
      viz_contact_wrench_src_.push_back(ContactWrenchVizSource{
          info.sensor_adr, info.ft_site_id, static_cast<float>(cw.visualize_scale)});
    }
  }
  viz_contact_wrench_.assign(viz_contact_wrench_src_.size(), ContactWrenchVizSample{});

  // ── Object state discovery (freejoint bodies + reference frame) ────────
  if (!DiscoverObjectStates()) {
    fprintf(stderr, "[MuJoCoSimulator] Initialize aborted: object state discovery failed\n");
    return false;
  }

  // ── Physics timestep ────────────────────────────────────────────────────
  xml_timestep_ = static_cast<double>(model_->opt.timestep);

  if (cfg_.physics_timestep > 0.0) {
    constexpr double kEps = 1e-9;
    if (std::abs(cfg_.physics_timestep - xml_timestep_) > kEps) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: physics_timestep mismatch — "
              "yaml=%.6f s (%.1f Hz)  XML=%.6f s (%.1f Hz) → XML value used\n",
              cfg_.physics_timestep, 1.0 / cfg_.physics_timestep, xml_timestep_,
              1.0 / xml_timestep_);
    } else {
      fprintf(stdout, "[MuJoCoSimulator] physics_timestep OK: %.6f s (%.1f Hz)\n", xml_timestep_,
              1.0 / xml_timestep_);
    }
  }

  // ── Substep validation & timestep override ──────────────────────────────
  if (cfg_.n_substeps < 1) {
    fprintf(stderr,
            "[MuJoCoSimulator] ERROR: n_substeps=%d must be >= 1, "
            "falling back to 1\n",
            cfg_.n_substeps);
    cfg_.n_substeps = 1;
  }

  if (cfg_.n_substeps > 1) {
    const double substep_dt = xml_timestep_ / static_cast<double>(cfg_.n_substeps);
    model_->opt.timestep = static_cast<mjtNum>(substep_dt);
    fprintf(stdout,
            "[MuJoCoSimulator] Substepping: n_substeps=%d  "
            "control_period=%.4f s (%.1f Hz)  substep_dt=%.6f s (%.1f Hz)\n",
            cfg_.n_substeps, xml_timestep_, 1.0 / xml_timestep_, substep_dt, 1.0 / substep_dt);
  } else {
    fprintf(stdout,
            "[MuJoCoSimulator] Substepping: n_substeps=1  "
            "physics_dt=%.4f s (%.1f Hz)\n",
            xml_timestep_, 1.0 / xml_timestep_);
  }

  // Restitution calibration depends on the final substep.
  ApplyProjectileBallContact();

  // ── IMU export noise ────────────────────────────────────────────────────
  // After the timestep block: the walk's dt is the control period (one
  // ReadSensors per step), not the substep.
  imu_noise_warnings_ = 0;
  for (std::size_t gi = 0; gi < n_paired; ++gi) {
    if (!ConfigureImuNoise(*groups_[gi], cfg_.groups[gi].imu_noise)) {
      fprintf(stderr, "[MuJoCoSimulator] Initialize aborted: invalid imu_noise for group '%s'\n",
              groups_[gi]->name.c_str());
      return false;
    }
    if (!ConfigureImuRateExport(*groups_[gi], cfg_.groups[gi].imu_rate_export)) {
      fprintf(stderr,
              "[MuJoCoSimulator] Initialize aborted: invalid imu_rate_export for group '%s'\n",
              groups_[gi]->name.c_str());
      return false;
    }
  }

  // ── Viewer refresh rate ─────────────────────────────────────────────────
  if (cfg_.viewer_refresh_rate <= 0.0) {
    fprintf(stderr,
            "[MuJoCoSimulator] ERROR: viewer_refresh_rate=%.1f must be > 0, "
            "falling back to 60.0\n",
            cfg_.viewer_refresh_rate);
    cfg_.viewer_refresh_rate = 60.0;
  }
  {
    const double interval = 1.0 / (xml_timestep_ * cfg_.viewer_refresh_rate);
    viz_update_interval_ =
        std::max(static_cast<uint64_t>(1), static_cast<uint64_t>(std::round(interval)));
    viewer_sleep_ms_ = std::max(1, static_cast<int>(std::round(1000.0 / cfg_.viewer_refresh_rate)));
    fprintf(stdout,
            "[MuJoCoSimulator] Viewer: target=%.0f Hz  "
            "viz_update_interval=%lu steps  render_sleep=%d ms\n",
            cfg_.viewer_refresh_rate, static_cast<unsigned long>(viz_update_interval_),
            viewer_sleep_ms_);
  }

  // settle_steps (#991): refused before anything is placed.
  if (cfg_.settle_steps < 0) {
    fprintf(stderr, "[MuJoCoSimulator] ERROR: settle_steps=%d must be >= 0\n", cfg_.settle_steps);
    return false;
  }

  // ── Start keyframe (reset_keyframe) ─────────────────────────────────────
  // Resolved by NAME, not index: a scene may carry several keys and the one
  // the bringup wants need not be the first. An unknown name is a hard
  // failure — silently falling back to qpos0 is precisely the behaviour the
  // key was added to make impossible.
  reset_key_id_ = -1;
  if (!cfg_.reset_keyframe.empty()) {
    reset_key_id_ = mj_name2id(model_, mjOBJ_KEY, cfg_.reset_keyframe.c_str());
    if (reset_key_id_ < 0) {
      fprintf(stderr,
              "[MuJoCoSimulator] ERROR: reset_keyframe '%s' is not a keyframe of the model "
              "(%d keyframe%s)\n",
              cfg_.reset_keyframe.c_str(), static_cast<int>(model_->nkey),
              model_->nkey == 1 ? "" : "s");
      return false;
    }
  }
  // Take the scene to its start now, the same way every later reset will.
  // Without a keyframe this is mj_resetData on data fresh from mj_makeData —
  // a no-op that keeps the historical behaviour bit-for-bit.
  ResetDataToStart();
  // The keyframe the command-joint fallback reads when YAML gives no
  // initial_qpos: the configured one, else the first (historical).
  const int fallback_key_id = reset_key_id_ >= 0 ? reset_key_id_ : (model_->nkey > 0 ? 0 : -1);

  // ── Per-group servo gains & initial positions ───────────────────────────
  for (auto& g : groups_) {
    if (!g->is_robot)
      continue;

    const auto ncj = static_cast<std::size_t>(g->num_command_joints);

    // Servo gains: use per-group if provided, otherwise inherit global
    const auto& kp = (!cfg_.groups.empty()) ? [&]() -> const std::vector<double>& {
      for (const auto& gc : cfg_.groups) {
        if (gc.name == g->name && !gc.servo_kp.empty())
          return gc.servo_kp;
      }
      return cfg_.servo_kp;
    }()
        : cfg_.servo_kp;

    const auto& kd = (!cfg_.groups.empty()) ? [&]() -> const std::vector<double>& {
      for (const auto& gc : cfg_.groups) {
        if (gc.name == g->name && !gc.servo_kd.empty())
          return gc.servo_kd;
      }
      return cfg_.servo_kd;
    }()
        : cfg_.servo_kd;

    if (cfg_.use_yaml_servo_gains) {
      if (kp.size() != ncj || kd.size() != ncj) {
        fprintf(stderr,
                "[MuJoCoSimulator] ERROR: group '%s' servo_kp/kd size "
                "(%zu/%zu) != command joints (%zu)\n",
                g->name.c_str(), kp.size(), kd.size(), ncj);
        return false;
      }
    }

    for (std::size_t i = 0; i < ncj; ++i) {
      if (i < kp.size())
        g->gainprm_yaml[i] = kp[i];
      if (i < kd.size())
        g->biasprm2_yaml[i] = -kd[i];
    }

    // Initial positions from keyframe — skipped when YAML already supplied
    // them, which is the whole point of the key: a scene may carry a keyframe
    // that a given bringup does not want (or, as with a scene that has none,
    // no usable pose at all) and cannot edit.
    if (fallback_key_id >= 0 && !g->has_yaml_initial_qpos) {
      const mjtNum* key_qpos =
          model_->key_qpos + static_cast<std::ptrdiff_t>(fallback_key_id) * model_->nq;
      for (std::size_t i = 0; i < ncj; ++i) {
        g->initial_qpos[i] = static_cast<double>(key_qpos[g->qpos_indices[i]]);
      }
    }

    // Apply initial positions
    for (std::size_t i = 0; i < ncj; ++i) {
      data_->qpos[g->qpos_indices[i]] = g->initial_qpos[i];
      data_->ctrl[g->actuator_indices[i]] = g->initial_qpos[i];
    }
  }

  mj_forward(model_, data_);
  ReadState();

  // Reported per group, not once for the scene: with a YAML initial_qpos the
  // source can now differ between groups (an arm posed from YAML beside a hand
  // left on the keyframe), and a single scene-wide line would name the losing
  // source for one of them. Which pose the robot started in is the first thing
  // checked when a sim comes up somewhere unexpected, so it must be truthful.
  {
    const char* key_name =
        fallback_key_id >= 0 ? mj_id2name(model_, mjOBJ_KEY, fallback_key_id) : nullptr;
    if (reset_key_id_ >= 0) {
      fprintf(stdout, "[MuJoCoSimulator] start / reset keyframe '%s' (whole qpos, id %d)\n",
              key_name ? key_name : "(unnamed)", reset_key_id_);
    }
    for (const auto& g : groups_) {
      if (!g->is_robot)
        continue;
      const char* source = g->has_yaml_initial_qpos ? "YAML initial_qpos"
                           : fallback_key_id >= 0   ? "MJCF keyframe"
                                                    : "zeros (no keyframe, no YAML)";
      if (!g->has_yaml_initial_qpos && fallback_key_id >= 0) {
        fprintf(stdout, "[MuJoCoSimulator] [%s] initial positions from %s '%s'\n", g->name.c_str(),
                source, key_name ? key_name : "(unnamed)");
      } else {
        fprintf(stdout, "[MuJoCoSimulator] [%s] initial positions from %s\n", g->name.c_str(),
                source);
      }
    }
  }

  // ── Initial gravity state ───────────────────────────────────────────────
  // World gravity stays ON; robot groups default to position-servo, which
  // enables per-body gravity compensation on their body chain. Free objects
  // (objects to lift) are unaffected and still fall under -9.81.
  world_gravity_enabled_.store(true, std::memory_order_relaxed);
  for (const auto& g : groups_) {
    if (!g->is_robot)
      continue;
    const double gravcomp =
        (g->control_mode.load(std::memory_order_relaxed) == JointControlMode::kPosition) ? 1.0
                                                                                         : 0.0;
    for (int body_id : g->body_indices) {
      if (body_id > 0 && body_id < model_->nbody)
        model_->body_gravcomp[body_id] = gravcomp;
    }
  }
  // mj_passive() early-outs when ngravcomp==0 (MuJoCo engine_passive.c).
  // The MJCF doesn't declare per-body gravcomp, so the compiled value is 0
  // — writing body_gravcomp[] alone would silently do nothing. Recount.
  RefreshNgravcomp();

  // ── Object pool bring-up ────────────────────────────────────────────────
  // Order matters: Resolve caches ids from the compiled model, ParkAll then
  // writes each slot's contact filters and gravcomp, and only after that can
  // ngravcomp be recounted. Parking every slot at startup also means a scene
  // whose pool never gets refreshed behaves exactly like one with no objects.
  {
    std::string pool_error;
    if (!object_pool_.Resolve(model_, pool_error)) {
      fprintf(stderr, "[MuJoCoSimulator] ERROR: %s\n", pool_error.c_str());
      return false;
    }
    object_pool_.BakeParkIntoKeyframes(model_);
    object_pool_.ParkAll(model_, data_);
    if (cfg_.object_pool.spawn_on_start) {
      object_pool_.Refresh(model_, data_);
    }
    if (object_pool_.Enabled()) {
      RefreshNgravcomp();
      mj_forward(model_, data_);
    }
  }

  // ── Projectile ball bring-up ────────────────────────────────────────────
  // The ball is compiled at its park position with its configured contact
  // filters, so it must be parked explicitly before the first step — otherwise
  // it sits inside the floor halfspace with contacts enabled and is ejected.
  if (projectile_ball_body_id_ >= 0) {
    HandleProjectileBallReset();
    mj_forward(model_, data_);
  }

  // ── Settle (settle_steps, #991) ─────────────────────────────────────────
  // Last, with everything placed: a parked object or ball (gravcomp on,
  // contacts off) does not move, and the active object settles with the
  // robot. The state read above predates the settle, so it is read again.
  if (SettleAfterReset()) {
    ReadState();
    fprintf(stdout,
            "[MuJoCoSimulator] settled %d physics steps at initial_qpos before the first "
            "state (start and every reset; clock back at 0)\n",
            cfg_.settle_steps);
  }

  // ── Summary ─────────────────────────────────────────────────────────────
  int total_cmd_joints = 0;
  for (const auto& g : groups_) {
    if (g->is_robot)
      total_cmd_joints += g->num_command_joints;
    fprintf(stdout,
            "[MuJoCoSimulator] Group '%s': %s  cmd_joints=%d  state_joints=%d  "
            "sensors=%zu  cmd=%s  state=%s  sensor=%s%s\n",
            g->name.c_str(), g->is_robot ? "ROBOT" : "FAKE", g->num_command_joints,
            g->num_state_joints, g->sensor_infos.size(), g->command_topic.c_str(),
            g->state_topic.c_str(), g->sensor_topic.empty() ? "(none)" : g->sensor_topic.c_str(),
            g->is_primary ? "  [PRIMARY]" : "");
  }

  fprintf(stdout,
          "[MuJoCoSimulator] Loaded '%s'  nq=%d nv=%d nu=%d  groups=%zu"
          "  command_joints=%d  dt=%.4f s\n",
          cfg_.model_path.c_str(), static_cast<int>(model_->nq), static_cast<int>(model_->nv),
          static_cast<int>(model_->nu), groups_.size(), total_cmd_joints, xml_timestep_);

  return true;
}

// ── ApplySolverConfig
// ───────────────────────────────────────────────────────── Parse the MJCF XML
// to detect which <option> attributes are explicitly set. For attributes NOT
// present in XML, apply YAML (SolverConfig) values. For attributes present in
// XML, keep the XML values (already in model_->opt).

void MuJoCoSimulator::ApplySolverConfig() noexcept {
  const auto& sc = cfg_.solver_config;

  // ── Parse XML to find explicit <option> attributes ────────────────────────
  // tinyxml2 doesn't go through MuJoCo's resource provider, so resolve any
  // "package://" URI to an absolute filesystem path first.
  const std::string resolved_path = ResolveModelPath(cfg_.model_path);
  std::set<std::string> xml_attrs;
  {
    tinyxml2::XMLDocument doc;
    if (!resolved_path.empty() && doc.LoadFile(resolved_path.c_str()) == tinyxml2::XML_SUCCESS) {
      const auto* root = doc.RootElement();
      if (root) {
        const auto* option = root->FirstChildElement("option");
        if (option) {
          for (const auto* attr = option->FirstAttribute(); attr != nullptr; attr = attr->Next()) {
            xml_attrs.insert(attr->Name());
          }
        }
      }
    } else {
      fprintf(stderr,
              "[MuJoCoSimulator] WARNING: Could not re-parse XML for <option> "
              "detection (path='%s'), "
              "using YAML solver config as fallback for all parameters\n",
              resolved_path.empty() ? cfg_.model_path.c_str() : resolved_path.c_str());
    }
  }

  // ── Apply YAML values where XML did not set them ──────────────────────────
  // For each parameter: if the attribute name is NOT in xml_attrs, apply YAML.

  if (!xml_attrs.count("solver")) {
    const int v = SolverNameToEnum(sc.solver);
    model_->opt.solver = v;
    solver_type_.store(v, std::memory_order_relaxed);
  }
  if (!xml_attrs.count("cone")) {
    const int v = ConeNameToEnum(sc.cone);
    model_->opt.cone = v;
    solver_cone_.store(v, std::memory_order_relaxed);
  }
  if (!xml_attrs.count("jacobian")) {
    const int v = JacobianNameToEnum(sc.jacobian);
    model_->opt.jacobian = v;
    solver_jacobian_.store(v, std::memory_order_relaxed);
  }
  if (!xml_attrs.count("integrator")) {
    const int v = IntegratorNameToEnum(sc.integrator);
    model_->opt.integrator = static_cast<mjtIntegrator>(v);
    solver_integrator_.store(v, std::memory_order_relaxed);
  }
  if (!xml_attrs.count("iterations")) {
    model_->opt.iterations = sc.iterations;
    solver_iterations_.store(sc.iterations, std::memory_order_relaxed);
  }
  if (!xml_attrs.count("tolerance")) {
    model_->opt.tolerance = static_cast<mjtNum>(sc.tolerance);
    solver_tolerance_.store(sc.tolerance, std::memory_order_relaxed);
  }
  if (!xml_attrs.count("ls_iterations")) {
    model_->opt.ls_iterations = sc.ls_iterations;
    solver_ls_iterations_.store(sc.ls_iterations, std::memory_order_relaxed);
  }
  if (!xml_attrs.count("ls_tolerance")) {
    model_->opt.ls_tolerance = static_cast<mjtNum>(sc.ls_tolerance);
    solver_ls_tolerance_.store(sc.ls_tolerance, std::memory_order_relaxed);
  }
  if (!xml_attrs.count("noslip_iterations")) {
    model_->opt.noslip_iterations = sc.noslip_iterations;
    solver_noslip_iterations_.store(sc.noslip_iterations, std::memory_order_relaxed);
  }
  if (!xml_attrs.count("noslip_tolerance")) {
    model_->opt.noslip_tolerance = static_cast<mjtNum>(sc.noslip_tolerance);
    solver_noslip_tolerance_.store(sc.noslip_tolerance, std::memory_order_relaxed);
  }
  // MuJoCo 3.2 부터 ccd_* (convex collision) 가 mpr_* 를 대체.
  // mjVERSION_HEADER 자릿수 체계가 3.5+ 부터 변경됨:
  //   3.1.x = 31x, 3.2.4 = 324, 3.5+ = MAJOR*1000000 + MINOR*1000 + PATCH (예: 3.7.0 = 3007000)
  // 두 자릿수 스케일 모두 cover 하도록 helper macro 로 추출.
#if defined(mjVERSION_HEADER) && \
    ((mjVERSION_HEADER >= 320 && mjVERSION_HEADER < 1000) || mjVERSION_HEADER >= 3002000)
#define RTC_MUJOCO_HAS_CCD 1
#else
#define RTC_MUJOCO_HAS_CCD 0
#endif

#if RTC_MUJOCO_HAS_CCD
  if (!xml_attrs.count("ccd_iterations")) {
    model_->opt.ccd_iterations = sc.ccd_iterations;
  }
  if (!xml_attrs.count("ccd_tolerance")) {
    model_->opt.ccd_tolerance = static_cast<mjtNum>(sc.ccd_tolerance);
  }
#else
  if (!xml_attrs.count("mpr_iterations")) {
    model_->opt.mpr_iterations = sc.ccd_iterations;
  }
  if (!xml_attrs.count("mpr_tolerance")) {
    model_->opt.mpr_tolerance = static_cast<mjtNum>(sc.ccd_tolerance);
  }
#endif
  if (!xml_attrs.count("sdf_iterations")) {
    model_->opt.sdf_iterations = sc.sdf_iterations;
  }
  if (!xml_attrs.count("sdf_initpoints")) {
    model_->opt.sdf_initpoints = sc.sdf_initpoints;
  }
  if (!xml_attrs.count("impratio")) {
    model_->opt.impratio = static_cast<mjtNum>(sc.impratio);
    solver_impratio_.store(sc.impratio, std::memory_order_relaxed);
  }

  // ── Flags (via enableflags/disableflags bitfields) ────────────────────────
  // These flags are set in <flag> element, not <option>, so parse separately.
  // Reuse resolved_path from <option> block above.
  {
    tinyxml2::XMLDocument doc;
    std::set<std::string> flag_attrs;
    if (!resolved_path.empty() && doc.LoadFile(resolved_path.c_str()) == tinyxml2::XML_SUCCESS) {
      const auto* root = doc.RootElement();
      if (root) {
        const auto* flag_elem = root->FirstChildElement("flag");
        if (flag_elem) {
          for (const auto* attr = flag_elem->FirstAttribute(); attr != nullptr;
               attr = attr->Next()) {
            flag_attrs.insert(attr->Name());
          }
        }
      }
    }

    // warmstart, refsafe, eulerdamp, filterparent are all mjDSBL_ bits
    // (disabled = flag set, enabled = flag cleared)
    if (!flag_attrs.count("warmstart")) {
      if (sc.warmstart) {
        model_->opt.disableflags &= ~mjDSBL_WARMSTART;
      } else {
        model_->opt.disableflags |= mjDSBL_WARMSTART;
      }
    }
    if (!flag_attrs.count("refsafe")) {
      if (sc.refsafe) {
        model_->opt.disableflags &= ~mjDSBL_REFSAFE;
      } else {
        model_->opt.disableflags |= mjDSBL_REFSAFE;
      }
    }
    if (!flag_attrs.count("island")) {
      // MuJoCo 3.3.6 부터 island discovery 가 default-on 으로 승격되면서
      // mjENBL_ISLAND 가 제거되고 mjDSBL_ISLAND disable flag 로 의미가 반전됨.
      // YAML 의 island=true 는 "활성화" 의미를 유지 — polarity 만 반전 처리.
      if (sc.island) {
        model_->opt.disableflags &= ~mjDSBL_ISLAND;
      } else {
        model_->opt.disableflags |= mjDSBL_ISLAND;
      }
    }
    if (!flag_attrs.count("eulerdamp")) {
      if (sc.eulerdamp) {
        model_->opt.disableflags &= ~mjDSBL_EULERDAMP;
      } else {
        model_->opt.disableflags |= mjDSBL_EULERDAMP;
      }
    }
    if (!flag_attrs.count("filterparent")) {
      if (sc.filterparent) {
        model_->opt.disableflags &= ~mjDSBL_FILTERPARENT;
      } else {
        model_->opt.disableflags |= mjDSBL_FILTERPARENT;
      }
    }
    if (!flag_attrs.count("override")) {
      if (sc.contact_override.enable) {
        model_->opt.enableflags |= mjENBL_OVERRIDE;
      } else {
        model_->opt.enableflags &= ~mjENBL_OVERRIDE;
      }
    }
    // multiccd: enableflags bit. Multi-point convex collision — gives several
    // contact points per convex pair, which materially improves grasp/pinch
    // stability over MuJoCo's default single-point contact.
    if (!flag_attrs.count("multiccd")) {
      if (sc.multiccd) {
        model_->opt.enableflags |= mjENBL_MULTICCD;
      } else {
        model_->opt.enableflags &= ~mjENBL_MULTICCD;
      }
    }
    // autoreset: disableflags bit (set = disabled). When disabled, NaN/blow-up
    // surfaces as a hard simulator error instead of silent mj_resetData — useful
    // during grasp-controller development.
    if (!flag_attrs.count("autoreset")) {
      if (sc.autoreset) {
        model_->opt.disableflags &= ~mjDSBL_AUTORESET;
      } else {
        model_->opt.disableflags |= mjDSBL_AUTORESET;
      }
    }
    // nativeccd: disableflags bit (set = disabled). Available in MuJoCo 3.3+;
    // earlier versions ignore the YAML key silently. Same version-scale handling
    // as RTC_MUJOCO_HAS_CCD above.
#if defined(mjVERSION_HEADER) && \
    ((mjVERSION_HEADER >= 330 && mjVERSION_HEADER < 1000) || mjVERSION_HEADER >= 3003000)
    if (!flag_attrs.count("nativeccd")) {
      if (sc.nativeccd) {
        model_->opt.disableflags &= ~mjDSBL_NATIVECCD;
      } else {
        model_->opt.disableflags |= mjDSBL_NATIVECCD;
      }
    }
#endif
  }

  // ── Contact override parameters ───────────────────────────────────────────
  if (sc.contact_override.enable || (model_->opt.enableflags & mjENBL_OVERRIDE)) {
    model_->opt.o_margin = static_cast<mjtNum>(sc.contact_override.o_margin);
    for (int i = 0; i < 2; ++i) {
      model_->opt.o_solref[i] =
          static_cast<mjtNum>(sc.contact_override.o_solref[static_cast<std::size_t>(i)]);
    }
    for (int i = 0; i < 5; ++i) {
      model_->opt.o_solimp[i] =
          static_cast<mjtNum>(sc.contact_override.o_solimp[static_cast<std::size_t>(i)]);
      model_->opt.o_friction[i] =
          static_cast<mjtNum>(sc.contact_override.o_friction[static_cast<std::size_t>(i)]);
    }
  }

  // ── Log summary ───────────────────────────────────────────────────────────
  static constexpr const char* kSolverNames[] = {"PGS", "CG", "Newton"};
  static constexpr const char* kConeNames[] = {"Pyramidal", "Elliptic"};
  static constexpr const char* kIntNames[] = {"Euler", "RK4", "Implicit", "ImplicitFast"};

  const int sol = model_->opt.solver;
  const int cone = model_->opt.cone;
  const int integ = model_->opt.integrator;

  fprintf(stdout,
          "[MuJoCoSimulator] Solver config: solver=%s  cone=%s  integrator=%s  "
          "iterations=%d  tolerance=%.1e  impratio=%.1f  noslip_iter=%d\n",
          (sol >= 0 && sol <= 2) ? kSolverNames[sol] : "?",
          (cone >= 0 && cone <= 1) ? kConeNames[cone] : "?",
          (integ >= 0 && integ <= 3) ? kIntNames[integ] : "?", model_->opt.iterations,
          static_cast<double>(model_->opt.tolerance), static_cast<double>(model_->opt.impratio),
          model_->opt.noslip_iterations);

  if (!xml_attrs.empty()) {
    fprintf(stdout, "[MuJoCoSimulator] XML <option> explicit attrs:");
    for (const auto& a : xml_attrs) {
      fprintf(stdout, " %s", a.c_str());
    }
    fprintf(stdout, "\n");
  } else {
    fprintf(stdout,
            "[MuJoCoSimulator] XML <option> not found — all solver "
            "params from YAML\n");
  }

  // Shrink contact-point viz disks to 1/10 of MuJoCo defaults
  // (0.3 / 0.1). Purely visual — does not affect physics.
  constexpr float kContactVizWidth = 0.03F;
  constexpr float kContactVizHeight = 0.01F;
  model_->vis.scale.contactwidth = kContactVizWidth;
  model_->vis.scale.contactheight = kContactVizHeight;
}

// ── Thread lifecycle
// ───────────────────────────────────────────────────────────

void MuJoCoSimulator::Start() noexcept {
  if (running_.exchange(true)) {
    return;
  }

  // Start() is noexcept: a thread that cannot be created (std::system_error
  // from pthread_create, or std::bad_alloc) is reported, not thrown.
  try {
    sim_thread_ = std::jthread([this](std::stop_token st) { SimLoop(st); });
  } catch (const std::exception& e) {
    running_.store(false);
    fprintf(stderr, "[MuJoCoSimulator] sim thread could not be created: %s\n", e.what());
    return;
  }
  if (cfg_.enable_viewer) {
    // SimLoop does not depend on the viewer: carry on headless, as ViewerLoop
    // does when it cannot open a window.
    try {
      viewer_thread_ = std::jthread([this](std::stop_token st) { ViewerLoop(st); });
    } catch (const std::exception& e) {
      fprintf(stderr,
              "[MuJoCoSimulator] viewer thread could not be created (%s); running headless\n",
              e.what());
    }
  }
}

void MuJoCoSimulator::Stop() noexcept {
  running_.store(false);
  sync_cv_.notify_all();
  if (sim_thread_.joinable()) {
    sim_thread_.request_stop();
    sim_thread_.join();
  }
  if (viewer_thread_.joinable()) {
    viewer_thread_.request_stop();
    viewer_thread_.join();
  }
}

// ── Group-indexed Command / State I/O
// ───────────────────────────────────────────

void MuJoCoSimulator::SetCommand(std::size_t group_idx, const std::vector<double>& cmd) noexcept {
  if (group_idx >= groups_.size())
    return;
  auto& g = *groups_[group_idx];
  if (!g.is_robot)
    return;
  {
    std::lock_guard lock(g.cmd_mutex);
    g.pending_cmd = cmd;
    g.pending_velocities.assign(static_cast<std::size_t>(g.num_command_joints), 0.0);
  }
  g.cmd_pending.store(true, std::memory_order_release);
  NotifyCommandArrived();
}

void MuJoCoSimulator::StageCommand(std::size_t group_idx, JointControlMode mode,
                                   const std::vector<double>& cmd,
                                   const std::vector<double>& feedforward,
                                   const std::vector<double>& kp, const std::vector<double>& kd,
                                   const std::vector<double>& velocities) noexcept {
  if (group_idx >= groups_.size())
    return;
  auto& g = *groups_[group_idx];
  if (!g.is_robot)
    return;

  const auto ncj = static_cast<std::size_t>(g.num_command_joints);
  const bool has_gains = (kp.size() == ncj && kd.size() == ncj);
  const bool mode_changed = (g.control_mode.load(std::memory_order_relaxed) != mode);

  {
    std::lock_guard lock(g.cmd_mutex);
    g.pending_cmd = cmd;
    // Feedforward is consumed only in kPdFeedforward; size to ncj (zero-fill) so
    // ApplyCommand can index without bounds surprises even on an empty/short msg.
    g.pending_feedforward.assign(ncj, 0.0);
    if (mode == JointControlMode::kPdFeedforward) {
      const auto n = std::min(feedforward.size(), ncj);
      std::copy_n(feedforward.begin(), n, g.pending_feedforward.begin());
    }
    if (has_gains) {
      g.staged_kp = kp;
      g.staged_kd = kd;
      g.staged_has_gains = true;
    }
    g.pending_velocities.assign(ncj, 0.0);
    if (mode == JointControlMode::kPdFeedforward && has_gains && velocities.size() == ncj) {
      std::copy_n(velocities.begin(), ncj, g.pending_velocities.begin());
    }
    g.staged_mode = mode;
  }

  g.control_mode.store(mode, std::memory_order_relaxed);
  // Re-apply actuator params (mode flip or gain change) on the next SimLoop tick.
  if (mode_changed || has_gains) {
    g.control_mode_pending.store(true, std::memory_order_release);
  }
  // cmd_pending is the publish gate — release-store LAST so the SimLoop's
  // acquire-load sees the mode store and the cmd_mutex-protected staging above.
  g.cmd_pending.store(true, std::memory_order_release);
  NotifyCommandArrived();
}

void MuJoCoSimulator::SetStateCallback(std::size_t group_idx, StateCallback cb) noexcept {
  if (group_idx >= groups_.size())
    return;
  groups_[group_idx]->state_cb = std::move(cb);
}

void MuJoCoSimulator::SetSensorCallback(std::size_t group_idx,
                                        JointGroup::SensorCallback cb) noexcept {
  if (group_idx >= groups_.size())
    return;
  groups_[group_idx]->sensor_cb = std::move(cb);
}

const std::vector<JointGroup::SensorInfo>& MuJoCoSimulator::GetSensorInfos(
    std::size_t group_idx) const noexcept {
  static const std::vector<JointGroup::SensorInfo> empty;
  if (group_idx >= groups_.size())
    return empty;
  return groups_[group_idx]->sensor_infos;
}

bool MuJoCoSimulator::HasSensors(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return false;
  return !groups_[group_idx]->sensor_infos.empty();
}

std::vector<double> MuJoCoSimulator::GetSensorExportForTest(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return {};
  return groups_[group_idx]->sensor_buffer;
}

std::vector<double> MuJoCoSimulator::GetSensorDataForTest(std::size_t group_idx) const noexcept {
  if (!data_ || group_idx >= groups_.size())
    return {};
  std::vector<double> out;
  for (const auto& si : groups_[group_idx]->sensor_infos) {
    out.insert(out.end(), data_->sensordata + si.adr, data_->sensordata + si.adr + si.dim);
  }
  return out;
}

void MuJoCoSimulator::SetContactWrenchCallback(
    std::size_t group_idx, JointGroup::ContactWrenchCallback callback) noexcept {
  if (group_idx >= groups_.size())
    return;
  groups_[group_idx]->contact_wrench_cb = std::move(callback);
}

void MuJoCoSimulator::SetObjectStateCallback(ObjectStateCallback callback) noexcept {
  object_state_cb_ = std::move(callback);
}

void MuJoCoSimulator::SetProjectileBallCallback(ProjectileBallCallback callback) noexcept {
  projectile_ball_cb_ = std::move(callback);
}

const std::vector<JointGroup::ContactWrenchInfo>& MuJoCoSimulator::GetContactWrenchInfos(
    std::size_t group_idx) const noexcept {
  static const std::vector<JointGroup::ContactWrenchInfo> empty;
  if (group_idx >= groups_.size())
    return empty;
  return groups_[group_idx]->contact_wrench_infos;
}

const std::vector<JointGroup::ContactWrenchSample>& MuJoCoSimulator::GetContactWrenchSamplesForTest(
    std::size_t group_idx) const noexcept {
  static const std::vector<JointGroup::ContactWrenchSample> empty;
  if (group_idx >= groups_.size())
    return empty;
  return groups_[group_idx]->contact_wrench_buffer;
}

bool MuJoCoSimulator::HasContactWrenches(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return false;
  return !groups_[group_idx]->contact_wrench_infos.empty();
}

std::vector<double> MuJoCoSimulator::GetPositions(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return {};
  auto& g = *groups_[group_idx];
  std::lock_guard lock(g.state_mutex);
  return g.positions;
}

std::vector<double> MuJoCoSimulator::GetVelocities(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return {};
  auto& g = *groups_[group_idx];
  std::lock_guard lock(g.state_mutex);
  return g.velocities;
}

std::vector<double> MuJoCoSimulator::GetEfforts(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return {};
  auto& g = *groups_[group_idx];
  std::lock_guard lock(g.state_mutex);
  return g.efforts;
}

const std::vector<std::string>& MuJoCoSimulator::GetJointNames(
    std::size_t group_idx) const noexcept {
  static const std::vector<std::string> empty;
  if (group_idx >= groups_.size())
    return empty;
  return groups_[group_idx]->command_joint_names;
}

const std::vector<std::string>& MuJoCoSimulator::GetStateJointNames(
    std::size_t group_idx) const noexcept {
  static const std::vector<std::string> empty;
  if (group_idx >= groups_.size())
    return empty;
  return groups_[group_idx]->state_joint_names;
}

int MuJoCoSimulator::NumGroupJoints(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return 0;
  return groups_[group_idx]->num_command_joints;
}

int MuJoCoSimulator::NumStateJoints(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return 0;
  return groups_[group_idx]->num_state_joints;
}

bool MuJoCoSimulator::IsGroupRobot(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return false;
  return groups_[group_idx]->is_robot;
}

// ── Gravcomp counter refresh ──────────────────────────────────────────────────
//
// MuJoCo's mj_passive() guards the gravcomp loop with `if (!m->ngravcomp) return`
// (engine_passive.c). The MJCF doesn't declare per-body gravcomp, so the
// compiled value is 0 — and a runtime body_gravcomp[] write would otherwise be
// silently ignored. Recount whenever we mutate body_gravcomp[].
void MuJoCoSimulator::RefreshNgravcomp() noexcept {
  if (!model_)
    return;
  int count = 0;
  for (int b = 0; b < model_->nbody; ++b) {
    if (model_->body_gravcomp[b] != 0.0)
      ++count;
  }
  model_->ngravcomp = count;
}

// ── Per-group control mode
// ──────────────────────────────────────────────────────

void MuJoCoSimulator::SetControlMode(std::size_t group_idx, JointControlMode mode) noexcept {
  if (group_idx >= groups_.size())
    return;
  auto& g = *groups_[group_idx];
  if (!g.is_robot)
    return;

  g.control_mode.store(mode, std::memory_order_relaxed);
  // Both actuator-param and per-body gravcomp updates are picked up by the
  // SimLoop in PreparePhysicsStep() the next tick — keeps all mjModel mutation
  // on a single thread.
  g.control_mode_pending.store(true, std::memory_order_release);
}

JointControlMode MuJoCoSimulator::GetControlMode(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return JointControlMode::kPosition;
  return groups_[group_idx]->control_mode.load(std::memory_order_relaxed);
}

bool MuJoCoSimulator::IsGroupGravcompEnabled(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return false;
  const auto& group = *groups_[group_idx];
  if (!group.is_robot)
    return false;
  // Reflect the *intended* control mode rather than the live mjModel slot:
  // SetControlMode() defers the body_gravcomp write to the next SimLoop tick
  // (single-thread ownership), so a caller that polls right after the setter
  // would otherwise see stale state. Only kPosition enables gravcomp; kTorque
  // and kPdFeedforward both leave it to the controller.
  return group.control_mode.load(std::memory_order_relaxed) == JointControlMode::kPosition;
}

// ── Test-only synchronous step + observers ──────────────────────────────────

void MuJoCoSimulator::StepForTest() noexcept {
  if (!model_ || !data_)
    return;
  if (projectile_ball_reset_requested_.exchange(false, std::memory_order_acq_rel)) {
    HandleProjectileBallReset();
    mj_forward(model_, data_);
  }
  if (projectile_ball_explicit_launch_requested_.exchange(false, std::memory_order_acq_rel)) {
    HandleProjectileBallExplicitLaunch();
  }
  if (projectile_ball_launch_requested_.exchange(false, std::memory_order_acq_rel)) {
    HandleProjectileBallLaunch();
  }
  // Same drain the SimLoop performs, so a test that calls
  // RequestObjectRefresh() exercises the flag->handler edge the 'o' key uses
  // instead of a parallel test-only entry point. SimLoop skips its step after
  // a refresh; here the step proceeds, which is what lets a test observe the
  // spawned object under physics in the same call.
  (void)DrainPendingObjectRefresh();
  ApplyCommand();
  PreparePhysicsStep();
  mj_step(model_, data_);
  // One StepForTest is one substep, and is that step's last.
  SnapshotImuSites();
  // Same order the SimLoop uses: contacts integrated while mjData::contact is
  // still the one mj_step just produced.
  AccumulateBallContacts(step_for_test_count_ + 1, model_->opt.timestep);
  RecordClockSample(++step_for_test_count_);
  ReadState();
  ReadSensors();
  ReadContactWrenches();
  ReadObjectStates();
  ReadProjectileBallState();
}

void MuJoCoSimulator::RefreshObjectForTest() noexcept {
  if (!model_ || !data_)
    return;
  // Clear any flag a test also raised, so a later StepForTest does not spawn a
  // second time and consume another RNG draw behind the test's back.
  object_refresh_requested_.store(false, std::memory_order_relaxed);
  HandleObjectRefresh();
  // HandleObjectRefresh ends in mj_forward, so xpos/xmat already reflect the
  // freshly spawned pose — reading here is what lets a test assert the exact
  // spawn rather than one integration step past it.
  ReadObjectStates();
}

void MuJoCoSimulator::RepublishSensorsForTest() noexcept {
  if (!model_ || !data_)
    return;
  ReadSensors();
}

void MuJoCoSimulator::ResetForTest() noexcept {
  if (!model_ || !data_)
    return;
  reset_requested_.store(false, std::memory_order_relaxed);
  HandleReset();
}

bool MuJoCoSimulator::SetMocapPoseForTest(int mocap_index, const std::array<double, 3>& pos,
                                          const std::array<double, 4>& quat) noexcept {
  if (!model_ || !data_ || mocap_index < 0 || mocap_index >= model_->nmocap)
    return false;
  double norm2 = 0.0;
  for (const double x : quat)
    norm2 += x * x;
  for (const double x : pos) {
    if (!std::isfinite(x))
      return false;
  }
  if (!std::isfinite(norm2) || !(norm2 > 0.0))
    return false;
  const double inv = 1.0 / std::sqrt(norm2);
  const auto i = static_cast<std::size_t>(mocap_index);
  for (std::size_t k = 0; k < 3; ++k)
    data_->mocap_pos[3 * i + k] = pos[k];
  for (std::size_t k = 0; k < 4; ++k)
    data_->mocap_quat[4 * i + k] = quat[k] * inv;
  return true;
}

bool MuJoCoSimulator::SetGeomFrictionForTest(int geom_id, double sliding) noexcept {
  if (!model_ || geom_id < 0 || geom_id >= model_->ngeom || !std::isfinite(sliding) ||
      !(sliding > 0.0))
    return false;
  model_->geom_friction[3 * static_cast<std::size_t>(geom_id)] = sliding;
  return true;
}

std::vector<double> MuJoCoSimulator::GetQposForTest() const noexcept {
  if (!model_ || !data_)
    return {};
  return std::vector<double>(data_->qpos, data_->qpos + model_->nq);
}

std::vector<double> MuJoCoSimulator::GetQvelForTest() const noexcept {
  if (!model_ || !data_)
    return {};
  return std::vector<double>(data_->qvel, data_->qvel + model_->nv);
}

double MuJoCoSimulator::GetDataTimeForTest() const noexcept {
  return data_ ? static_cast<double>(data_->time) : 0.0;
}

std::vector<double> MuJoCoSimulator::GetQpos0ForTest() const noexcept {
  if (!model_)
    return {};
  return std::vector<double>(model_->qpos0, model_->qpos0 + model_->nq);
}

std::vector<double> MuJoCoSimulator::GetKeyQposForTest(const std::string& key_name) const noexcept {
  if (!model_)
    return {};
  const int key_id = mj_name2id(model_, mjOBJ_KEY, key_name.c_str());
  if (key_id < 0)
    return {};
  const mjtNum* key_qpos = model_->key_qpos + static_cast<std::ptrdiff_t>(key_id) * model_->nq;
  return std::vector<double>(key_qpos, key_qpos + model_->nq);
}

double MuJoCoSimulator::GetActuatorForceForTest(std::size_t group_idx,
                                                std::size_t joint_idx) const noexcept {
  if (!data_ || group_idx >= groups_.size())
    return 0.0;
  const auto& g = *groups_[group_idx];
  if (joint_idx >= g.qvel_indices.size())
    return 0.0;
  return data_->qfrc_actuator[g.qvel_indices[joint_idx]];
}

double MuJoCoSimulator::GetAppliedForceForTest(std::size_t group_idx,
                                               std::size_t joint_idx) const noexcept {
  if (!data_ || group_idx >= groups_.size())
    return 0.0;
  const auto& g = *groups_[group_idx];
  if (joint_idx >= g.qvel_indices.size())
    return 0.0;
  return data_->qfrc_applied[g.qvel_indices[joint_idx]];
}

double MuJoCoSimulator::GetActuatorGainForTest(std::size_t group_idx,
                                               std::size_t joint_idx) const noexcept {
  if (!model_ || group_idx >= groups_.size())
    return 0.0;
  const auto& g = *groups_[group_idx];
  if (joint_idx >= g.actuator_indices.size())
    return 0.0;
  return model_->actuator_gainprm[g.actuator_indices[joint_idx] * mjNGAIN + 0];
}

// ── Fake response API
// ──────────────────────────────────────────────────────────

void MuJoCoSimulator::SetFakeTarget(std::size_t group_idx,
                                    const std::vector<double>& target) noexcept {
  if (group_idx >= groups_.size())
    return;
  auto& g = *groups_[group_idx];
  if (g.is_robot)
    return;
  std::lock_guard lock(g.fake_mutex);
  const auto n = std::min(target.size(), g.fake_target.size());
  std::copy_n(target.begin(), n, g.fake_target.begin());
}

void MuJoCoSimulator::AdvanceFakeLPF(std::size_t group_idx) noexcept {
  if (group_idx >= groups_.size())
    return;
  auto& g = *groups_[group_idx];
  if (g.is_robot)
    return;
  std::lock_guard lock(g.fake_mutex);
  ApplyFakeLpfStep(g.fake_state, g.fake_target, g.filter_alpha);
}

std::vector<double> MuJoCoSimulator::GetFakeState(std::size_t group_idx) const noexcept {
  if (group_idx >= groups_.size())
    return {};
  auto& g = *groups_[group_idx];
  std::lock_guard lock(g.fake_mutex);
  return g.fake_state;
}

// ── Solver statistics
// ──────────────────────────────────────────────────────────

MuJoCoSimulator::SolverStats MuJoCoSimulator::GetSolverStats() const noexcept {
  std::lock_guard lock(solver_stats_mutex_);
  return latest_solver_stats_;
}

// ── External forces / perturbation
// ────────────────────────────────────────────

int MuJoCoSimulator::FindBodyId(const char* body_name) const noexcept {
  if (!model_ || !body_name || body_name[0] == '\0') {
    return -1;
  }
  const int id = mj_name2id(model_, mjOBJ_BODY, body_name);
  // Fold the world body into the "no such target" answer deliberately: a
  // wrench on body 0 is swallowed by the fixed base, so reporting it as
  // accepted would be the silent no-op this API exists to rule out.
  return id > 0 ? id : -1;
}

bool MuJoCoSimulator::RequestProjectileBallLaunchAt(const ProjectileBallLaunchCommand& command,
                                                    std::string& error) noexcept {
  // Refused rather than queued. A ball that does not exist cannot be launched
  // later either — projectile_ball_body_id_ is resolved once at Initialize and
  // never changes — so "accepted, pending" would be a lie with no expiry.
  if (projectile_ball_body_id_ < 0) {
    error = "projectile ball is disabled (projectile_ball.enabled: false)";
    return false;
  }
  if (!ValidateProjectileBallLaunchCommand(command, error)) {
    return false;
  }
  {
    // Holds the SeqLock's single-writer invariant. The physics thread never
    // takes this — it only Loads — so contention here cannot reach it.
    std::lock_guard lock(projectile_ball_launch_writer_mutex_);
    projectile_ball_launch_command_.Store(command);
  }
  // After the Store, so the physics thread cannot observe the flag ahead of the
  // state it announces.
  projectile_ball_explicit_launch_requested_.store(true, std::memory_order_release);
  sync_cv_.notify_all();
  return true;
}

const char* MuJoCoSimulator::BodyName(int body_id) const noexcept {
  if (!model_ || body_id < 0 || body_id >= model_->nbody) {
    return nullptr;
  }
  return mj_id2name(model_, mjOBJ_BODY, body_id);
}

bool MuJoCoSimulator::SetExternalWrenchAtPoint(int body_id, const std::array<double, 3>& point_body,
                                               const std::array<double, 6>& wrench_world) noexcept {
  if (!model_ || body_id <= 0 || body_id >= model_->nbody) {
    return false;
  }
  std::lock_guard lock(pert_mutex_);
  const std::size_t w_off = static_cast<std::size_t>(body_id) * 6;
  const std::size_t p_off = static_cast<std::size_t>(body_id) * 3;
  for (std::size_t i = 0; i < 6; ++i) {
    ext_xfrc_[w_off + i] = wrench_world[i];
  }
  for (std::size_t i = 0; i < 3; ++i) {
    ext_point_[p_off + i] = point_body[i];
  }
  ext_xfrc_dirty_ = true;
  return true;
}

bool MuJoCoSimulator::SetExternalForce(int body_id,
                                       const std::array<double, 6>& wrench_world) noexcept {
  return SetExternalWrenchAtPoint(body_id, {0.0, 0.0, 0.0}, wrench_world);
}

void MuJoCoSimulator::ClearExternalForce() noexcept {
  std::lock_guard lock(pert_mutex_);
  std::fill(ext_xfrc_.begin(), ext_xfrc_.end(), 0.0);
  std::fill(ext_point_.begin(), ext_point_.end(), 0.0);
  ext_xfrc_dirty_ = false;
}

bool MuJoCoSimulator::GetExternalWrench(int body_id, std::array<double, 6>& wrench_world,
                                        std::array<double, 3>& point_body) const noexcept {
  if (!model_ || body_id <= 0 || body_id >= model_->nbody) {
    return false;
  }
  std::lock_guard lock(pert_mutex_);
  const std::size_t w_off = static_cast<std::size_t>(body_id) * 6;
  const std::size_t p_off = static_cast<std::size_t>(body_id) * 3;
  for (std::size_t i = 0; i < 6; ++i) {
    wrench_world[i] = ext_xfrc_[w_off + i];
  }
  for (std::size_t i = 0; i < 3; ++i) {
    point_body[i] = ext_point_[p_off + i];
  }
  return true;
}

void MuJoCoSimulator::UpdatePerturb(const mjvPerturb& pert) noexcept {
  std::lock_guard lock(pert_mutex_);
  shared_pert_ = pert;
  pert_active_ = (pert.active != 0);
}

void MuJoCoSimulator::ClearPerturb() noexcept {
  std::lock_guard lock(pert_mutex_);
  mjv_defaultPerturb(&shared_pert_);
  pert_active_ = false;
}

}  // namespace rtc
