#pragma once
// EXPERIMENTAL: pairwise-consistency (PCM, as in DiSCo-SLAM) filter for inter-robot loop closures.
// Closures between the same robot pair are compared pairwise; the kept set is the maximum clique of the
// consistency graph. A robot pair with a single closure keeps it. Poses used are the robots' own
// (pre-merge) odometry poses, which is what Swarm-SLAM puts in the initial values of the global graph.
//   residual(c1, c2) = || Log( (x_a2^-1 x_a1) z1 (x_b1^-1 x_b2) z2^-1 ) ||_2   consistent if < eps
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/LabeledSymbol.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <map>
#include <utility>
#include <vector>

#include "cslam/back_end/gtsam_utils.h"
#include "cslam/back_end/max_clique.h"

namespace cslam
{
namespace closure_filter
{
/// keep[i] is true if inter[i] survives. Factors whose keys are missing from `est` are kept untouched.
inline std::vector<bool> pcm_keep(
    const std::vector<gtsam::BetweenFactor<gtsam::Pose3>> &inter,
    const gtsam::Values &est, double eps)
{
  std::vector<bool> keep(inter.size(), true);
  struct Item { size_t idx; gtsam::Key a, b; gtsam::Pose3 z; };
  std::map<std::pair<unsigned int, unsigned int>, std::vector<Item>> groups;
  for (size_t i = 0; i < inter.size(); i++)
  {
    gtsam::Key k1 = inter[i].key1(), k2 = inter[i].key2();
    if (!est.exists(k1) || !est.exists(k2))
      continue;
    unsigned int r1 = ROBOT_ID(gtsam::LabeledSymbol(k1).label());
    unsigned int r2 = ROBOT_ID(gtsam::LabeledSymbol(k2).label());
    gtsam::Pose3 z = inter[i].measured();
    if (r1 > r2)
    {
      std::swap(k1, k2);
      std::swap(r1, r2);
      z = z.inverse();
    }
    groups[{r1, r2}].push_back({i, k1, k2, z});
  }
  for (auto &kv : groups)
  {
    auto &g = kv.second;
    if (g.size() < 2)
      continue;
    std::vector<std::vector<char>> adj(g.size(), std::vector<char>(g.size(), 0));
    for (size_t i = 0; i < g.size(); i++)
      for (size_t j = i + 1; j < g.size(); j++)
      {
        gtsam::Pose3 inner_a = est.at<gtsam::Pose3>(g[j].a).between(est.at<gtsam::Pose3>(g[i].a));
        gtsam::Pose3 inner_b = est.at<gtsam::Pose3>(g[i].b).between(est.at<gtsam::Pose3>(g[j].b));
        double r = gtsam::Pose3::Logmap(
                       inner_a.compose(g[i].z).compose(inner_b).compose(g[j].z.inverse()))
                       .norm();
        // symmetric rule: the residual changes when the two closures are swapped, so evaluate both orders
        // and call the pair consistent if the smaller residual is under eps (removes the arrival-order dependence)
        gtsam::Pose3 inner_a2 = est.at<gtsam::Pose3>(g[i].a).between(est.at<gtsam::Pose3>(g[j].a));
        gtsam::Pose3 inner_b2 = est.at<gtsam::Pose3>(g[j].b).between(est.at<gtsam::Pose3>(g[i].b));
        double r2 = gtsam::Pose3::Logmap(
                        inner_a2.compose(g[j].z).compose(inner_b2).compose(g[i].z.inverse()))
                        .norm();
        if (std::min(r, r2) < eps)
          adj[i][j] = adj[j][i] = 1;
      }
    std::vector<int> best = max_clique(adj);
    std::vector<char> in_best(g.size(), 0);
    for (int i : best)
      in_best[i] = 1;
    for (size_t i = 0; i < g.size(); i++)
      if (!in_best[i])
        keep[g[i].idx] = false;
  }
  return keep;
}
} // namespace closure_filter
} // namespace cslam
