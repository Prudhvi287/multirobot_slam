#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/dataset.h>
#include <gtsam/slam/PriorFactor.h>
#include <memory>
#include <string>
#include "KimeraRPGO/RobustSolver.h"
#include "KimeraRPGO/SolverParams.h"
#include "KimeraRPGO/utils/TypeUtils.h"
using namespace KimeraRPGO;
int main(int argc, char* argv[]) {
  if (argc < 8) { std::cerr << "usage: g2o mode pcm_t pcm_R gnc_barcsq outdir align\n"; return 1; }
  std::string mode = argv[2], align = argv[7], outdir = argv[6];
  double pt = std::stod(argv[3]), pr = std::stod(argv[4]), bc = std::stod(argv[5]);
  gtsam::GraphAndValues gv = gtsam::load3D(argv[1]);
  gtsam::NonlinearFactorGraph nfg = *gv.first; gtsam::Values values = *gv.second;
  RobustSolverParams params; params.logOutput(outdir);
  bool pcm = (mode == "pcm" || mode == "pcmgnc"), gnc = (mode == "gnc" || mode == "pcmgnc");
  if (pcm) params.setPcmSimple3DParams(pt, pr, Verbosity::QUIET); else params.setNoRejection(Verbosity::QUIET);
  if (gnc) params.setGncInlierCostThresholds(bc);
  if (align == "L2") params.setMultiRobotAlignMethod(MultiRobotAlignMethod::L2);
  else if (align == "GNC") params.setMultiRobotAlignMethod(MultiRobotAlignMethod::GNC);
  std::unique_ptr<RobustSolver> pgo = KimeraRPGO::make_unique<RobustSolver>(params);
  gtsam::Key k0 = nfg[0]->front();
  gtsam::Values iv; iv.insert(k0, values.at<gtsam::Pose3>(k0));
  nfg.add(gtsam::PriorFactor<gtsam::Pose3>(k0, values.at<gtsam::Pose3>(k0),
          gtsam::noiseModel::Diagonal::Sigmas(Eigen::VectorXd::Zero(6))));
  pgo->update(nfg, values);
  pgo->saveData(outdir);
  return 0;
}
