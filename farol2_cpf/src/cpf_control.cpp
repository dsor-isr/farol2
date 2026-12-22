// Based on Farol CPF by Marcelo Jacinto, Joao Quintas, Joao Cruz and Hung Tuan (2021).
#include "farol2_cpf/cpf_control.hpp"

#include <cmath>
#include <stdexcept>

namespace farol2_cpf
{

std::size_t CPFControl::validateTopology(const std::vector<int64_t> & matrix)
{
  const auto size = static_cast<std::size_t>(std::sqrt(matrix.size()));
  if (size < 2 || size * size != matrix.size()) {
    throw std::invalid_argument("adjacency_matrix must be square and at least 2x2");
  }
  for (std::size_t i = 0; i < matrix.size(); ++i) {
    if ((matrix[i] != 0 && matrix[i] != 1) || (i / size == i % size && matrix[i] != 0)) {
      throw std::invalid_argument("adjacency_matrix must be binary with a zero diagonal");
    }
  }
  return size;
}

CPFControl::CPFControl(const std::vector<int64_t> & matrix, uint32_t vehicle_id)
: adjacency_matrix_(matrix), network_size_(validateTopology(matrix)), vehicle_id_(vehicle_id)
{
  if (vehicle_id >= network_size_) {
    throw std::invalid_argument("vehicle_id must identify a row of adjacency_matrix");
  }
}

void CPFControl::validateTopologyChange(const std::vector<int64_t> & matrix) const
{
  if (validateTopology(matrix) != network_size_) {
    throw std::invalid_argument("Topology changes must preserve network size");
  }
}

void CPFControl::changeTopology(const std::vector<int64_t> & matrix)
{
  validateTopologyChange(matrix);
  adjacency_matrix_ = matrix;
}

bool CPFControl::neighbor(std::size_t id) const
{
  return id != vehicle_id_ && adjacency_matrix_[vehicle_id_ * network_size_ + id] == 1;
}

EventTriggered::EventTriggered(const std::vector<int64_t> & matrix, uint32_t vehicle_id,
  const EventTriggeredConfig & config)
: CPFControl(matrix, vehicle_id), config_(config), vehicles_(networkSize())
{
  validateConfig(config);
}

void EventTriggered::validateConfig(const EventTriggeredConfig & config)
{
  validateGains(config);
  for (const double value : {
      config.local_timeout, config.peer_timeout, config.max_broadcast_interval})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("CPF timeouts and broadcast interval must be finite and positive");
    }
  }
  if (config.max_broadcast_interval >= config.peer_timeout) {
    throw std::invalid_argument("max_broadcast_interval must be less than peer_timeout");
  }
}

void EventTriggered::validateGains(const EventTriggeredGains & gains)
{
  for (const double value : {gains.k_epsilon, gains.c0, gains.c1, gains.alpha}) {
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument("Event-triggered gains must be finite and nonnegative");
    }
  }
}

void EventTriggered::updateGains(const EventTriggeredGains & gains)
{
  validateGains(gains);
  static_cast<EventTriggeredGains &>(config_) = gains;
}

bool EventTriggered::update(double time, uint32_t id, double gamma, double vd)
{
  if (id >= networkSize() || !std::isfinite(time) || !std::isfinite(gamma) ||
    !std::isfinite(vd) || (vehicles_[id].active && time < vehicles_[id].time))
  {
    return false;
  }
  vehicles_[id] = {time, gamma, vd, true};
  return true;
}

bool EventTriggered::fresh(const Vehicle & vehicle, double time, double timeout)
{
  return vehicle.active && std::isfinite(time) && time >= vehicle.time &&
         time - vehicle.time <= timeout;
}

bool EventTriggered::localFresh(double time) const
{
  return fresh(vehicles_[vehicleId()], time, config_.local_timeout);
}

double EventTriggered::correction(double time) const
{
  if (!localFresh(time)) {return 0.0;}
  double mean = 0.0;
  std::size_t count = 0;
  for (std::size_t id = 0; id < networkSize(); ++id) {
    const auto & vehicle = vehicles_[id];
    if (neighbor(id) && fresh(vehicle, time, config_.peer_timeout)) {
      const auto predicted = vehicle.gamma + vehicle.vd * (time - vehicle.time);
      if (!std::isfinite(predicted)) {continue;}
      mean += (predicted - mean) / static_cast<double>(++count);
    }
  }
  return count == 0 ? 0.0 : -config_.k_epsilon * std::tanh(gamma() - mean);
}

bool EventTriggered::shouldBroadcast(double time)
{
  if (!localFresh(time)) {return false;}
  // Use the last advertised speed: that is the predictor peers actually possess.
  const double predicted = broadcast_gamma_ + broadcast_vd_ * (time - broadcast_time_);
  const double threshold = config_.c0 + config_.c1 *
    std::exp(-config_.alpha * (time - first_broadcast_time_));
  if (first_broadcast_ || time < broadcast_time_ || speed() != broadcast_vd_ ||
    time - broadcast_time_ >= config_.max_broadcast_interval ||
    std::abs(predicted - gamma()) > threshold)
  {
    if (first_broadcast_) {first_broadcast_time_ = time;}
    first_broadcast_ = false;
    broadcast_time_ = time;
    broadcast_gamma_ = gamma();
    broadcast_vd_ = speed();
    return true;
  }
  return false;
}

void EventTriggered::deactivate(uint32_t id)
{
  if (id < networkSize()) {vehicles_[id] = Vehicle{};}
}

void EventTriggered::reset()
{
  vehicles_.assign(networkSize(), Vehicle{});
  first_broadcast_ = true;
  first_broadcast_time_ = broadcast_time_ = broadcast_gamma_ = broadcast_vd_ = 0.0;
}

}  // namespace farol2_cpf
