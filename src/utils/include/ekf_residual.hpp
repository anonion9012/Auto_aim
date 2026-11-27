#pragma once

#include <Eigen/Core>
#include <initializer_list>
#include <utility>
#include <vector>

namespace utils
{

struct EkfResidualComponent
{
  const char * name;
  const char * unit;
  double value = 0.0;
};

struct EkfResidualUpdate
{
  const char * source;
  std::vector<EkfResidualComponent> components;
};

using EkfResidualFrame = std::vector<EkfResidualUpdate>;

struct EkfResidualRecorder
{
  EkfResidualFrame * frame = nullptr;
  const char * source = nullptr;
  std::initializer_list<EkfResidualComponent> components{};

  void record(const Eigen::VectorXd & innovation) const
  {
    if (!frame || components.size() != static_cast<std::size_t>(innovation.size())) {
      return;
    }

    EkfResidualUpdate update{source, components};
    for (std::size_t i = 0; i < update.components.size(); ++i) {
      update.components[i].value = innovation[static_cast<Eigen::Index>(i)];
    }
    frame->push_back(std::move(update));
  }
};

}  // namespace utils
