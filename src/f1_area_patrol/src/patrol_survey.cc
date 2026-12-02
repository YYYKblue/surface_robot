// Extract the optimized map-frame survey nodes from a saved Cartographer map.
#include <iomanip>
#include <iostream>

#include "cartographer/io/proto_stream_deserializer.h"

int main(int argc, char** argv) {
  if (argc != 2) return 1;
  const auto graph = cartographer::io::DeserializePoseGraphFromFile(argv[1]);
  std::cout << std::setprecision(17);
  for (const auto& trajectory : graph.trajectory()) {
    for (const auto& node : trajectory.node()) {
      const auto& p = node.pose().translation();
      std::cout << p.x() << ' ' << p.y() << '\n';
    }
  }
  return std::cout ? 0 : 1;
}
