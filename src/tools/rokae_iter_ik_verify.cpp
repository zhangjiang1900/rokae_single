// 验证迭代法 IK：用几何法【已验证正确】的 FK / IK 作为基准。
//   - FK 往返：T = FK_geom(q_true)；IK_iter(T, seed) -> q_iter；检查 FK_geom(q_iter) ≈ T。
//   - 与几何法对比：同一目标 T、同一 seed，比较 IK_iter 与 IK_geom 的关节解。
#include "rokae_kinematic_solver.hpp"
#include "rokae_kinematic_solver_iterative.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <cstdio>
#include <random>

namespace
{
double pose_pos_err(const Eigen::Matrix4d & a, const Eigen::Matrix4d & b)
{
  return (a.block<3, 1>(0, 3) - b.block<3, 1>(0, 3)).norm();  // mm
}
double pose_rot_err(const Eigen::Matrix4d & a, const Eigen::Matrix4d & b)
{
  return vfa7_rotation_error(a.block<3, 3>(0, 0), b.block<3, 3>(0, 0));  // rad
}
double max_joint_diff(const Vector7d & a, const Vector7d & b)
{
  double m = 0.0;
  for (int i = 0; i < 7; ++i) {
    double d = std::abs(vfa7_wrap_to_pi(a(i) - b(i)));
    m = std::max(m, d);
  }
  return m;
}
}  // namespace

int main()
{
  const VFA7Geom geom = get_vfa7_geom();
  std::mt19937 rng(12345);

  struct Case { const char * name; bool right_arm; VFA7IterFrame frame; };
  const Case cases[] = {
    {"LEFT  virtual", false, VFA7IterFrame::kVirtual},
    {"LEFT  tool   ", false, VFA7IterFrame::kTool},
    {"RIGHT virtual", true,  VFA7IterFrame::kVirtual},
    {"RIGHT tool   ", true,  VFA7IterFrame::kTool},
  };

  const int N = 2000;
  VFA7IterConfig cfg;  // 默认 mink 参数

  for (const auto & c : cases) {
    int ok = 0, geom_ok = 0;
    double max_pos = 0.0, max_rot = 0.0;
    long iters_sum = 0;
    double max_match = 0.0;        // IK_iter vs IK_geom（两者都成功且都贴合目标时）
    int compared = 0;
    double iter_track = 0.0, geom_track = 0.0;  // 各自解相对真值 q_true 的最大偏差

    for (int n = 0; n < N; ++n) {
      // 1) 随机抽取一个在关节限位内的真值 q_true。
      Vector7d q_true;
      for (int i = 0; i < 7; ++i) {
        std::uniform_real_distribution<double> d(
          geom.joint_min(i) + 0.05, geom.joint_max(i) - 0.05);
        q_true(i) = d(rng);
      }

      // 2) 目标位姿由几何法 FK 生成。
      const Eigen::Matrix4d target = (c.frame == VFA7IterFrame::kTool)
        ? vfa7_fk_tool(q_true, c.right_arm)
        : vfa7_fk_virtual(q_true, c.right_arm);

      // 3) seed = 真值上加小扰动，模拟上一帧 q_prev。
      Vector7d seed = q_true;
      for (int i = 0; i < 7; ++i) {
        std::uniform_real_distribution<double> d(-0.05, 0.05);
        seed(i) = std::max(geom.joint_min(i),
            std::min(geom.joint_max(i), seed(i) + d(rng)));
      }

      // 4) 迭代法逆解。
      const VFA7IterIKSolution s =
        vfa7_iter_ik(target, seed, c.right_arm, c.frame, cfg);

      const Eigen::Matrix4d fk_iter = (c.frame == VFA7IterFrame::kTool)
        ? vfa7_fk_tool(s.q_end, c.right_arm)
        : vfa7_fk_virtual(s.q_end, c.right_arm);
      const double pe = pose_pos_err(fk_iter, target);
      const double re = pose_rot_err(fk_iter, target);

      if (s.ik_success && pe < 1e-3 && re < 1e-5) {
        ok++;
        max_pos = std::max(max_pos, pe);
        max_rot = std::max(max_rot, re);
        iters_sum += s.iterations;
        iter_track = std::max(iter_track, max_joint_diff(s.q_end, q_true));
      }

      // 5) 与几何法对比（仅虚拟末端 / 工具末端各自对应的几何法接口）。
      const VFA7IKSolution g = (c.frame == VFA7IterFrame::kTool)
        ? vfa7_ik_tool(target, seed, c.right_arm)
        : vfa7_ik_virtual(target, seed, c.right_arm);
      const Eigen::Matrix4d fk_geom = (c.frame == VFA7IterFrame::kTool)
        ? vfa7_fk_tool(g.q_end, c.right_arm)
        : vfa7_fk_virtual(g.q_end, c.right_arm);
      const bool geom_pose_ok =
        g.ik_success && pose_pos_err(fk_geom, target) < 1e-2 &&
        pose_rot_err(fk_geom, target) < 1e-4;
      if (geom_pose_ok) {
        geom_ok++;
        geom_track = std::max(geom_track, max_joint_diff(g.q_end, q_true));
      }

      if (s.ik_success && pe < 1e-3 && re < 1e-5 && geom_pose_ok) {
        const double md = max_joint_diff(s.q_end, g.q_end);
        max_match = std::max(max_match, md);
        compared++;
      }
    }

    std::printf(
      "%s | iter OK %4d/%d  maxPos=%.2e mm  maxRot=%.2e rad  avgIters=%.1f"
      "  iter->true=%.2e | geom OK %4d/%d  geom->true=%.2e"
      " | vs-geom maxJointDiff=%.2e (n=%d)\n",
      c.name, ok, N, max_pos, max_rot,
      ok ? double(iters_sum) / ok : 0.0, iter_track,
      geom_ok, N, geom_track, max_match, compared);
  }
  return 0;
}
