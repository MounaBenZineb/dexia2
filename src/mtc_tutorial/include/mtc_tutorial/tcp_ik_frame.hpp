#pragma once

#include <cmath>
#include <limits>
#include <map>
#include <sstream>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/robot_model/joint_model.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>

namespace mtc_tutorial {

/** Résultat de lecture du TCP depuis le modèle MoveIt (URDF chargé). */
struct TcpTransformResult {
  bool ok{ false };
  std::string tcp_link;
  std::string parent_link;
  Eigen::Isometry3d parent_T_tcp{ Eigen::Isometry3d::Identity() };
  std::string error;
};

/**
 * Nom du lien outil : `tool_name` non vide = lien TCP dans l’URDF ; sinon `eef_fallback`.
 * (Multi-outils : changer `tcp_tool_frame` ou utiliser @ref resolveTcpToolFrameFromRegistry.)
 */
inline std::string resolveTcpToolFrame(const std::string& tool_name, const std::string& eef_fallback) {
  return tool_name.empty() ? eef_fallback : tool_name;
}

/**
 * Registre optionnel id_outil → nom_de_lien_URDF (rempli côté nœud depuis des params structurés).
 * Si @p tool_key est absent du map, @p tool_key est renvoyé tel quel (nom de lien direct).
 */
inline std::string resolveTcpToolFrameFromRegistry(const std::string& tool_key,
                                                   const std::map<std::string, std::string>& link_by_tool_id,
                                                   const std::string& eef_fallback) {
  if (tool_key.empty()) {
    return eef_fallback;
  }
  const auto it = link_by_tool_id.find(tool_key);
  if (it != link_by_tool_id.end()) {
    return it->second;
  }
  return tool_key;
}

/**
 * T_parent→tcp depuis la cinématique MoveIt (FK), cohérent pour joint parent FIXED ou mobilis.
 * @param state état articulaire pour lequel calculer la FK (ex. setToDefaultValues() au chargement).
 * @param tool_frame nom du lien TCP (ex. grasp_frame, tool0).
 */
inline TcpTransformResult getTcpTransform(const moveit::core::RobotModelConstPtr& model,
                                          const std::string& tool_frame, const moveit::core::RobotState& state) {
  TcpTransformResult r;
  r.tcp_link = tool_frame;
  if (!model) {
    r.error = "robot_model null";
    return r;
  }
  const moveit::core::LinkModel* lm = model->getLinkModel(tool_frame);
  if (!lm) {
    r.error = "lien TCP inconnu: '" + tool_frame + "'";
    return r;
  }
  const moveit::core::LinkModel* parent = lm->getParentLinkModel();
  if (!parent) {
    r.error = "lien '" + tool_frame + "' sans parent dans le modèle";
    return r;
  }
  r.parent_link = parent->getName();
  const Eigen::Isometry3d wTp = state.getGlobalLinkTransform(parent);
  const Eigen::Isometry3d wTt = state.getGlobalLinkTransform(lm);
  r.parent_T_tcp = wTp.inverse() * wTt;
  r.ok = true;
  return r;
}

/** FK à partir de la pose nominale SRDF (default state) — usage standard au build de tâche MTC. */
inline TcpTransformResult getTcpTransformFromDefaultState(const moveit::core::RobotModelConstPtr& model,
                                                          const std::string& tool_frame) {
  TcpTransformResult r;
  if (!model) {
    r.error = "robot_model null";
    return r;
  }
  moveit::core::RobotState rs(model);
  rs.setToDefaultValues();
  rs.update();
  return getTcpTransform(model, tool_frame, rs);
}

/**
 * T_base→tcp avec @p base_link ancêtre de @p tool_frame (FK).
 * Utile si le TCP est sous un joint prismatique / revolute (ex. joint_7) : le parent URDF direct du TCP
 * ne suffit pas pour aligner ComputeIK avec la chaîne du groupe « arm » — exprimer depuis link_6, etc.
 */
inline TcpTransformResult getTcpTransformRelativeToLink(const moveit::core::RobotModelConstPtr& model,
                                                        const std::string& tool_frame, const std::string& base_link,
                                                        const moveit::core::RobotState& state) {
  TcpTransformResult r;
  r.tcp_link = tool_frame;
  if (!model) {
    r.error = "robot_model null";
    return r;
  }
  const moveit::core::LinkModel* tool_lm = model->getLinkModel(tool_frame);
  const moveit::core::LinkModel* base_lm = model->getLinkModel(base_link);
  if (!tool_lm) {
    r.error = "lien TCP inconnu: '" + tool_frame + "'";
    return r;
  }
  if (!base_lm) {
    r.error = "lien base IK inconnu: '" + base_link + "'";
    return r;
  }
  const moveit::core::LinkModel* walk = tool_lm;
  bool found = false;
  while (walk != nullptr) {
    if (walk == base_lm) {
      found = true;
      break;
    }
    walk = walk->getParentLinkModel();
  }
  if (!found) {
    r.error = "'" + base_link + "' n'est pas un ancêtre de '" + tool_frame + "' dans le modèle";
    return r;
  }
  r.parent_link = base_link;
  const Eigen::Isometry3d wTb = state.getGlobalLinkTransform(base_lm);
  const Eigen::Isometry3d wTt = state.getGlobalLinkTransform(tool_lm);
  r.parent_T_tcp = wTb.inverse() * wTt;
  r.ok = true;
  return r;
}

inline TcpTransformResult getTcpTransformRelativeToLinkFromDefaultState(const moveit::core::RobotModelConstPtr& model,
                                                                        const std::string& tool_frame,
                                                                        const std::string& base_link) {
  TcpTransformResult r;
  if (!model) {
    r.error = "robot_model null";
    return r;
  }
  moveit::core::RobotState rs(model);
  rs.setToDefaultValues();
  rs.update();
  return getTcpTransformRelativeToLink(model, tool_frame, base_link, rs);
}

/**
 * Transform pour MTC / MoveIt IK : repère @p ik_tip_link (doit être un « tip frame » du solveur, ex. grasp_frame)
 * vers le lien outil @p tool_frame (souvent identique). FK à l’état donné — inclut joint_7 prismatique, etc.
 */
inline TcpTransformResult getTcpTransformForIkTipFrame(const moveit::core::RobotModelConstPtr& model,
                                                       const std::string& tool_frame, const std::string& ik_tip_link,
                                                       const moveit::core::RobotState& state) {
  TcpTransformResult r;
  r.tcp_link = tool_frame;
  if (!model) {
    r.error = "robot_model null";
    return r;
  }
  const moveit::core::LinkModel* tip_lm = model->getLinkModel(ik_tip_link);
  const moveit::core::LinkModel* tool_lm = model->getLinkModel(tool_frame);
  if (!tip_lm) {
    r.error = "ik_tip_link inconnu: '" + ik_tip_link + "'";
    return r;
  }
  if (!tool_lm) {
    r.error = "lien outil inconnu: '" + tool_frame + "'";
    return r;
  }
  const moveit::core::LinkModel* walk = tool_lm;
  bool found = false;
  while (walk != nullptr) {
    if (walk == tip_lm) {
      found = true;
      break;
    }
    walk = walk->getParentLinkModel();
  }
  if (!found) {
    r.error = "'" + ik_tip_link + "' n'est pas un ancêtre de '" + tool_frame + "' (chaîne vers la base)";
    return r;
  }
  r.parent_link = ik_tip_link;
  const Eigen::Isometry3d wTtip = state.getGlobalLinkTransform(tip_lm);
  const Eigen::Isometry3d wTtool = state.getGlobalLinkTransform(tool_lm);
  r.parent_T_tcp = wTtip.inverse() * wTtool;
  r.ok = true;
  return r;
}

inline TcpTransformResult getTcpTransformForIkTipFrameFromDefaultState(const moveit::core::RobotModelConstPtr& model,
                                                                       const std::string& tool_frame,
                                                                       const std::string& ik_tip_link) {
  TcpTransformResult r;
  if (!model) {
    r.error = "robot_model null";
    return r;
  }
  moveit::core::RobotState rs(model);
  rs.setToDefaultValues();
  rs.update();
  return getTcpTransformForIkTipFrame(model, tool_frame, ik_tip_link, rs);
}

/** Vrai si le joint parent du lien TCP est FIXED (recommandé pour un repère outil rigide). */
inline bool tcpParentJointIsFixed(const moveit::core::RobotModelConstPtr& model, const std::string& tool_frame,
                                  std::string* err_out) {
  if (!model) {
    if (err_out) {
      *err_out = "robot_model null";
    }
    return false;
  }
  const moveit::core::LinkModel* lm = model->getLinkModel(tool_frame);
  if (!lm) {
    if (err_out) {
      *err_out = "lien inconnu: " + tool_frame;
    }
    return false;
  }
  const moveit::core::JointModel* jm = lm->getParentJointModel();
  if (!jm) {
    if (err_out) {
      *err_out = "pas de joint parent pour " + tool_frame;
    }
    return false;
  }
  if (jm->getType() != moveit::core::JointModel::FIXED) {
    if (err_out) {
      *err_out = "joint parent '" + std::string(jm->getName()) + "' de '" + tool_frame + "' n'est pas FIXED";
    }
    return false;
  }
  return true;
}

/** Écart angulaire minimal entre deux rotations (rad). */
inline double rotationDifferenceRad(const Eigen::Matrix3d& Ra, const Eigen::Matrix3d& Rb) {
  const Eigen::Matrix3d R = Ra.transpose() * Rb;
  return std::abs(Eigen::AngleAxisd(R).angle());
}

/**
 * Compare deux poses rigides (ex. URDF modèle vs pose paramétrée de secours).
 * @return false si translation ou rotation hors tolérance.
 */
inline bool tcpTransformMatches(const Eigen::Isometry3d& from_urdf, const Eigen::Isometry3d& other,
                                double tol_trans_m, double tol_rot_rad, std::string* err_out) {
  const double dt = (from_urdf.translation() - other.translation()).norm();
  const double dr = rotationDifferenceRad(from_urdf.linear(), other.linear());
  if (dt > tol_trans_m || dr > tol_rot_rad) {
    if (err_out) {
      std::ostringstream oss;
      oss << "SE(3) mismatch: dtrans=" << dt << " m (tol " << tol_trans_m << ") drot=" << dr << " rad (tol "
          << tol_rot_rad << ")";
      *err_out = oss.str();
    }
    return false;
  }
  return true;
}

inline void isometryToPoseMsg(const Eigen::Isometry3d& T, geometry_msgs::msg::Pose& p) {
  const Eigen::Quaterniond q(T.linear());
  p.position.x = T.translation().x();
  p.position.y = T.translation().y();
  p.position.z = T.translation().z();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
}

}  // namespace mtc_tutorial
