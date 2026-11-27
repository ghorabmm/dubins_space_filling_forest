#include <cmath>
#include <iostream>

#include "src/graph-types.h"
#include "RAPID.H"

namespace {
bool samePose(const Point2DDubins &a, const Point2DDubins &b) {
  return std::hypot(a[0] - b[0], a[1] - b[1]) < 1e-12 &&
      std::abs(std::remainder(a.GetHeading() - b.GetHeading(), 2 * M_PI)) < 1e-12;
}
}

int main() {
  // A direct border can end at a tree root. The reversed opposite root
  // candidate must have the same physical inlet heading as the selected one.
  for (double yaw : {0.0, 0.4, -2.8}) {
    Point2DDubins pose(1.0, 2.0);
    pose.SetHeading(yaw);
    Node<Point2DDubins> root(pose, nullptr, nullptr, 0.0, 0u);
    Node<Point2DDubins> child(pose, nullptr, &root, 1.0, 1u);
    for (int resolution : {2, 4, 10}) {
      for (int inlet = 0; inlet < resolution; ++inlet) {
        const auto selected = root.DubinsPosition(inlet, resolution, false);
        const auto reversedOpposite = root.DubinsPosition(
            (inlet + resolution / 2) % resolution, resolution, true);
        if (!samePose(selected, reversedOpposite)) {
          std::cerr << "Root reversal lost the selected inlet heading\n";
          return 1;
        }
        if (!samePose(child.DubinsPosition(inlet, resolution, false), pose) ||
            !samePose(child.DubinsPosition(inlet, resolution, true), pose.GetInvertedPoint())) {
          std::cerr << "Nonroot reversal changed unexpectedly\n";
          return 1;
        }
      }
    }
  }

  Point2DDubins::DubinsRadius = 0.5;
  Point2DDubins start(0.0, 0.0), finish(3.0, 2.0);
  start.SetHeading(0.4);
  finish.SetHeading(-0.6);
  const auto samples = start.SampleDubinsPathTo(finish, 0.05);
  if (samples.size() < 2 || !samePose(samples.front(), start) || !samePose(samples.back(), finish)) {
    std::cerr << "Sampled Dubins path omitted an endpoint\n";
    return 1;
  }
  for (size_t i = 1; i < samples.size(); ++i) {
    if (std::hypot(samples[i][0] - samples[i - 1][0], samples[i][1] - samples[i - 1][1]) > 0.050000001) {
      std::cerr << "Sampled Dubins path contains a gap\n";
      return 1;
    }
  }
  // A degenerate point triangle is not a valid RAPID point collider. The
  // generated tiny triangle contains the center and must detect containment
  // and boundary contact against the prebuffered planar obstacle triangles.
  RAPID_model obstacle, proxy;
  double a[3]{0, 0, 0}, b[3]{2, 0, 0}, c[3]{0, 2, 0};
  double p[3]{-1e-6, -1e-6, 0}, q[3]{1e-6, -1e-6, 0}, r[3]{0, 1e-6, 0};
  obstacle.BeginModel();
  obstacle.AddTri(a, b, c, 0);
  proxy.BeginModel();
  proxy.AddTri(p, q, r, 0);
  if (obstacle.EndModel() != RAPID_OK || proxy.EndModel() != RAPID_OK) {
    std::cerr << "RAPID geometry setup failed\n";
    return 1;
  }
  const auto collides = [&](double x, double y) {
    double identity[3][3]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    double zero[3]{0, 0, 0}, translation[3]{x, y, 0};
    RAPID_Collide(identity, zero, &obstacle, identity, translation, &proxy);
    return RAPID_num_contacts > 0;
  };
  if (!collides(0.25, 0.25) || collides(3, 3) || !collides(1, 0)) {
    std::cerr << "RAPID center proxy missed containment/boundary contact or hit free space\n";
    return 1;
  }
  std::cout << "Heading reversal, sampled endpoints and RAPID center-proxy contacts pass\n";
}
