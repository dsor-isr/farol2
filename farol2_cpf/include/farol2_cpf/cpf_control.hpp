// Based on Farol CPF by Marcelo Jacinto, Joao Quintas, Joao Cruz and Hung Tuan (2021).
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace farol2_cpf
{

// IDs are zero-based adjacency-matrix row/column indices, as in the ROS1 controller:
// a vehicle's place in its fleet's member list, not its FAROL vehicle ID.
class CPFControl
{
public:
  CPFControl(const std::vector<int64_t> & adjacency_matrix, uint32_t vehicle_id);
  virtual ~CPFControl() = default;
  void validateTopologyChange(const std::vector<int64_t> & adjacency_matrix) const;
  void changeTopology(const std::vector<int64_t> & adjacency_matrix);
  std::size_t networkSize() const {return network_size_;}
  uint32_t vehicleId() const {return vehicle_id_;}
  virtual bool update(double time, uint32_t id, double gamma, double vd) = 0;
  virtual double correction(double time) const = 0;
  virtual bool shouldBroadcast(double time) = 0;
  virtual void deactivate(uint32_t id) = 0;
  virtual void reset() = 0;

protected:
  bool neighbor(std::size_t id) const;

private:
  static std::size_t validateTopology(const std::vector<int64_t> & matrix);
  std::vector<int64_t> adjacency_matrix_;
  std::size_t network_size_;
  uint32_t vehicle_id_;
};

struct EventTriggeredGains
{
  double k_epsilon{0.01};  // gamma/s, not vehicle speed in m/s
  double c0{0.001};
  double c1{0.01};
  double alpha{1.0};
};

struct EventTriggeredConfig : EventTriggeredGains
{
  double local_timeout{1.0};
  double peer_timeout{3.0};
  double max_broadcast_interval{1.0};
};

class EventTriggered : public CPFControl
{
public:
  EventTriggered(const std::vector<int64_t> & adjacency_matrix, uint32_t vehicle_id,
    const EventTriggeredConfig & config);
  static void validateGains(const EventTriggeredGains & gains);
  // Gains, timeouts and broadcast interval; the constructor checks them too.
  static void validateConfig(const EventTriggeredConfig & config);
  // Gain updates preserve samples, topology, and all event-trigger history.
  void updateGains(const EventTriggeredGains & gains);
  EventTriggeredGains gains() const {return config_;}
  bool update(double time, uint32_t id, double gamma, double vd) override;
  double correction(double time) const override;
  bool shouldBroadcast(double time) override;
  void deactivate(uint32_t id) override;
  void reset() override;
  bool localFresh(double time) const;
  double gamma() const {return vehicles_[vehicleId()].gamma;}
  double speed() const {return vehicles_[vehicleId()].vd;}

private:
  struct Vehicle
  {
    double time{0.0};
    double gamma{0.0};
    double vd{0.0};
    bool active{false};
  };
  static bool fresh(const Vehicle & vehicle, double time, double timeout);
  EventTriggeredConfig config_;
  std::vector<Vehicle> vehicles_;
  bool first_broadcast_{true};
  double first_broadcast_time_{0.0};
  double broadcast_time_{0.0};
  double broadcast_gamma_{0.0};
  double broadcast_vd_{0.0};
};

}  // namespace farol2_cpf
