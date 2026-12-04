#pragma once
// Exact maximum clique (Bron-Kerbosch with pivoting) for small dense graphs (tens of nodes).
// Pure C++ (no ROS / GTSAM); used by the optional closure filter (closure_filter.h).
#include <algorithm>
#include <vector>

namespace cslam
{
namespace closure_filter
{
inline void bron_kerbosch(std::vector<int> &R, std::vector<int> P, std::vector<int> X,
                          const std::vector<std::vector<char>> &adj,
                          std::vector<int> &best)
{
  if (P.empty() && X.empty())
  {
    if (R.size() > best.size())
      best = R;
    return;
  }
  if (R.size() + P.size() <= best.size())
    return; // cannot beat the best clique found so far
  // pivot: node of P u X with most neighbours in P
  int pivot = -1;
  size_t best_deg = 0;
  bool first = true;
  std::vector<int> PX = P;
  PX.insert(PX.end(), X.begin(), X.end());
  for (int u : PX)
  {
    size_t deg = 0;
    for (int v : P)
      if (adj[u][v])
        deg++;
    if (first || deg > best_deg)
    {
      pivot = u;
      best_deg = deg;
      first = false;
    }
  }
  std::vector<int> candidates;
  for (int v : P)
    if (!adj[pivot][v])
      candidates.push_back(v);
  for (int v : candidates)
  {
    std::vector<int> newP, newX;
    for (int w : P)
      if (adj[v][w])
        newP.push_back(w);
    for (int w : X)
      if (adj[v][w])
        newX.push_back(w);
    R.push_back(v);
    bron_kerbosch(R, newP, newX, adj, best);
    R.pop_back();
    P.erase(std::remove(P.begin(), P.end(), v), P.end());
    X.push_back(v);
  }
}

/// Returns the node indices of one maximum clique of the graph given by the symmetric adjacency matrix.
inline std::vector<int> max_clique(const std::vector<std::vector<char>> &adj)
{
  std::vector<int> R, best, P;
  for (size_t i = 0; i < adj.size(); i++)
    P.push_back((int)i);
  bron_kerbosch(R, P, std::vector<int>(), adj, best);
  return best;
}
} // namespace closure_filter
} // namespace cslam
