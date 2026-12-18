#include "backend/pose_graph.hpp"
#include <iostream>
#include <stdexcept>
#include <cmath>

using namespace backend;

void check(bool test, const char * detail)
{
  if (!test) {throw std::runtime_error(detail);}
}

Pose at(double x)
{
  Pose p = Pose::Identity();
  p.translation().x() = x;
  return p;
}

int main()
{
  GraphOptions opts;
  opts.lag = 2.0;
  PoseGraph graph(opts);
  constexpr int64_t start = 1700000000000000000LL;
  constexpr int64_t dt = 250000000LL;
  graph.anchor(start, at(0), at(10));
  check(!graph.due(start + dt, at(.01)), "static frame");
  check(graph.due(start + dt * 2, at(.01)), "timed key");
  Pose turn = at(0);
  turn.linear() = Eigen::AngleAxisd(.12, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  check(graph.due(start + dt, turn), "rotation key");

  Matrix6 h = Matrix6::Identity();
  h(3,3) = .0001;
  const auto cov = scanCovariance(h, .1, .9, true);
  check(cov(3,3) > 10 * cov(4,4), "weak geometry downweighted");
  h.setIdentity();
  const double before = graph.estimate(start)->translation().x();
  check(!graph.scan(start + dt, at(.3), at(20), h, .05, .95), "innovation outlier");
  check(graph.size() == 1, "rejection mutated graph");
  check(graph.scan(start + dt, at(.3), at(10.2), h, .05, .95), "scan");
  const double after = graph.estimate(start)->translation().x();
  check(after < before - .001, "history not jointly optimized");
  const Pose projected = graph.transform();
  check(!graph.antenna(start-1, {0,0,0}, {10,0,0}, .12, .3, false), "old epoch");
  check(graph.antenna(start + dt/4, {.2,0,0}, {10.4,0,50}, .12, .3, false), "delayed fix");
  check(!graph.antenna(start + dt/4, {.2,0,0}, {10.4,0,50}, .12, .3, false), "duplicate");
  check(graph.transform().translation().x() > projected.translation().x(), "delayed fix propagation");
  check(std::abs(graph.transform().translation().z()) < 1e-7, "ignored height");
  for (int i=2; i<=180; ++i) {
    check(graph.scan(start + i*dt, at(.3*i), at(10+.298*i), h, .06, .9), "long trajectory");
    check(graph.size() <= 10, "window unbounded");
  }
  check(!graph.estimate(start), "old key survived");
  check(std::abs(graph.transform().translation().x() - 9.64) < .05, "drift persisted");
  std::cout << "180 steps: window=" << graph.size() << ", anchor shift=" << after-before
            << ", end correction=" << graph.transform().translation().x() << std::endl;
  graph.anchor(start, at(1), at(101));
  check(graph.size()==1 && std::abs(graph.transform().translation().x()-100)<1e-8,"reanchor");
  graph.clear();
  opts.interval = .15;
  PoseGraph rapid(opts);
  rapid.anchor(start, at(0), at(1));
  check(rapid.antenna(start+400000000, {.2,0,0}, {1.4,0,0}, .15,.3,false),
        "valid fix during irregular scan interval");
  check(!rapid.antenna(start+1500000000, {.2,0,0}, {1.4,0,0}, .15,.3,false),
        "too far from graph history");
  check(!graph.size(), "fault clear");
}
