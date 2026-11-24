#include "planning_control/artificial_reference_nmpc.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using namespace planning_control;

namespace {

struct BenchmarkCase {
  Pose2d start, goal;
  std::vector<ConvexObstacle> obstacles;
};

struct TrackingSample {
  double time = 0.0;
  Pose2d actual, reference, artificial;
  NmpcControl control;
  double position_error = 0.0, heading_error = 0.0;
  double clearance = kInfinity, predicted_clearance = kInfinity;
  double solve_ms = 0.0, objective = kInfinity;
  int iterations = 0, status = -1;
  bool solver_success = false;
};

std::vector<double> SplitNumbers(std::string line) {
  std::replace(line.begin(), line.end(), ',', ' ');
  std::istringstream input(line);
  std::vector<double> values;
  for (double value = 0.0; input >> value;) values.push_back(value);
  return values;
}

BenchmarkCase ReadCase(const fs::path& file) {
  std::ifstream input(file);
  if (!input) throw std::runtime_error("cannot open " + file.string());
  std::string line;
  std::getline(input, line);
  const auto values = SplitNumbers(line);
  if (values.size() < 8) throw std::runtime_error("invalid case " + file.string());
  BenchmarkCase result;
  result.start = {values[0], values[1], values[2]};
  result.goal = {values[3], values[4], values[5]};
  const int count = static_cast<int>(values[6]);
  std::size_t offset = 7 + static_cast<std::size_t>(count);
  for (int obstacle = 0; obstacle < count; ++obstacle) {
    const int vertices = static_cast<int>(values[7 + obstacle]);
    ConvexObstacle polygon;
    for (int vertex = 0; vertex < vertices; ++vertex) {
      polygon.vertices.push_back({values[offset], values[offset + 1], 0.0});
      offset += 2;
    }
    result.obstacles.push_back(std::move(polygon));
  }
  return result;
}

Trajectory ReadOptimizedTrajectory(const fs::path& file) {
  std::ifstream input(file);
  if (!input) throw std::runtime_error("cannot open " + file.string());
  Trajectory trajectory;
  std::string line;
  std::getline(input, line);
  while (std::getline(input, line)) {
    if (line.rfind("optimized,", 0) != 0) continue;
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    std::string kind;
    std::size_t index = 0;
    TrajectoryPoint point;
    row >> kind >> index >> point.x >> point.y >> point.theta >> point.v
        >> point.phi >> point.a >> point.omega >> point.t;
    if (row) trajectory.push_back(point);
  }
  if (trajectory.size() < 2) throw std::runtime_error("no optimized trajectory in " + file.string());
  for (std::size_t i = 1; i < trajectory.size(); ++i)
    trajectory[i].theta = trajectory[i - 1].theta
        + NormalizeAngle(trajectory[i].theta - trajectory[i - 1].theta);
  return trajectory;
}

Trajectory RetimedTrajectory(Trajectory trajectory, double target_peak_speed) {
  double peak = 0.0;
  for (const auto& point : trajectory) peak = std::max(peak, std::abs(point.v));
  const double scale = std::max(1.0, peak / target_peak_speed);
  for (auto& point : trajectory) {
    point.t *= scale;
    point.v /= scale;
    point.a /= (scale * scale);
    point.omega /= scale;
  }
  return trajectory;
}

TrajectoryPoint Interpolate(const Trajectory& trajectory, double time) {
  if (time <= trajectory.front().t) return trajectory.front();
  if (time >= trajectory.back().t) {
    auto result = trajectory.back();
    result.v = result.a = result.omega = 0.0;
    return result;
  }
  const auto upper = std::upper_bound(trajectory.begin(), trajectory.end(), time,
      [](double value, const TrajectoryPoint& point) { return value < point.t; });
  const auto lower = upper - 1;
  const double ratio = (time - lower->t) / (upper->t - lower->t);
  auto lerp = [ratio](double a, double b) { return a + ratio * (b - a); };
  TrajectoryPoint result;
  result.x = lerp(lower->x, upper->x);
  result.y = lerp(lower->y, upper->y);
  result.theta = lerp(lower->theta, upper->theta);
  result.v = lerp(lower->v, upper->v);
  result.phi = lerp(lower->phi, upper->phi);
  result.a = lerp(lower->a, upper->a);
  result.omega = lerp(lower->omega, upper->omega);
  result.t = time;
  return result;
}

std::vector<NmpcReference> ReferenceHorizon(const Trajectory& trajectory, double time,
                                             const VehicleParameters& vehicle,
                                             const ArtificialReferenceNmpcConfig& config) {
  std::vector<NmpcReference> horizon;
  for (int i = 0; i <= config.prediction_horizon; ++i) {
    const auto point = Interpolate(trajectory, time + i * config.sampling_period);
    const double yaw_rate = point.v * std::tan(point.phi) / vehicle.wheelbase;
    horizon.push_back({point.pose(), point.v, yaw_rate});
  }
  return horizon;
}

std::vector<TrackingSample> Simulate(const BenchmarkCase& benchmark,
                                     const Trajectory& reference,
                                     const VehicleParameters& vehicle,
                                     const ArtificialReferenceNmpcConfig& config) {
  ArtificialReferenceNmpc controller(benchmark.obstacles, vehicle, config);
  Pose2d state = reference.front().pose();
  std::vector<TrackingSample> samples;
  // Terminal-free does not mean "stop immediately at the last sample". Keep
  // applying the final reference for 15 s so the receding-horizon stage cost
  // can settle the complete terminal pose without adding a terminal cost.
  const int steps = static_cast<int>(std::ceil(reference.back().t / config.sampling_period)) + 150;
  for (int step = 0; step <= steps; ++step) {
    const double time = step * config.sampling_period;
    const auto horizon = ReferenceHorizon(reference, time, vehicle, config);
    const auto solution = controller.solve(state, horizon);
    TrackingSample sample;
    sample.time = time;
    sample.actual = state;
    sample.reference = horizon.front().pose;
    sample.artificial = solution.artificial_references.empty()
        ? horizon.front().pose : solution.artificial_references.front();
    sample.control = solution.control;
    sample.position_error = std::hypot(state.x - sample.reference.x, state.y - sample.reference.y);
    sample.heading_error = NormalizeAngle(state.theta - sample.reference.theta);
    sample.clearance = controller.vehicleClearance(state);
    sample.predicted_clearance = solution.minimum_predicted_clearance;
    sample.solve_ms = solution.solve_time_ms;
    sample.objective = solution.objective;
    sample.iterations = solution.iterations;
    sample.status = solution.solver_status;
    sample.solver_success = solution.success;
    samples.push_back(sample);
    if (!solution.success) {
      std::cerr << "NMPC failure at t=" << time << ": " << solution.message << '\n';
      break;
    }
    state = ArtificialReferenceNmpc::propagate(state, solution.control,
                                                config.sampling_period);
  }
  return samples;
}

void WriteTrackingCsv(const fs::path& file, const std::vector<TrackingSample>& samples) {
  std::ofstream output(file);
  output << "time,actual_x,actual_y,actual_theta,reference_x,reference_y,reference_theta,"
            "artificial_x,artificial_y,artificial_theta,linear_velocity,angular_velocity,"
            "steering_angle,position_error,heading_error,clearance,predicted_clearance,"
            "solve_ms,iterations,solver_success,solver_status,objective\n";
  output << std::setprecision(12);
  for (const auto& s : samples) {
    output << s.time << ',' << s.actual.x << ',' << s.actual.y << ',' << s.actual.theta << ','
        << s.reference.x << ',' << s.reference.y << ',' << s.reference.theta << ','
        << s.artificial.x << ',' << s.artificial.y << ',' << s.artificial.theta << ','
        << s.control.linear_velocity << ',' << s.control.angular_velocity << ','
        << s.control.steering_angle << ',' << s.position_error << ',' << s.heading_error << ','
        << s.clearance << ',' << s.predicted_clearance << ',' << s.solve_ms << ','
        << s.iterations << ',' << s.solver_success << ',' << s.status << ',' << s.objective << '\n';
  }
}

void WriteObstacleCsv(const fs::path& file, const BenchmarkCase& benchmark) {
  std::ofstream output(file);
  output << "obstacle,vertex,x,y\n";
  for (std::size_t i = 0; i < benchmark.obstacles.size(); ++i)
    for (std::size_t j = 0; j < benchmark.obstacles[i].vertices.size(); ++j)
      output << i << ',' << j << ',' << benchmark.obstacles[i].vertices[j].x << ','
             << benchmark.obstacles[i].vertices[j].y << '\n';
}

void WriteSummaryHeader(std::ofstream& output) {
  output << "case,solver_completed,safety_satisfied,samples,rms_position_error,max_position_error,rms_heading_error,"
            "final_position_error,final_heading_error,min_clearance,mean_solve_ms,max_solve_ms,"
            "mean_iterations\n";
}

void WriteSummaryRow(std::ofstream& output, int id, const std::vector<TrackingSample>& samples,
                     double safety_distance) {
  double sum_position2 = 0.0, max_position = 0.0, sum_heading2 = 0.0;
  double min_clearance = kInfinity, sum_solve = 0.0, max_solve = 0.0, sum_iterations = 0.0;
  for (const auto& sample : samples) {
    sum_position2 += sample.position_error * sample.position_error;
    max_position = std::max(max_position, sample.position_error);
    sum_heading2 += sample.heading_error * sample.heading_error;
    min_clearance = std::min(min_clearance, sample.clearance);
    sum_solve += sample.solve_ms;
    max_solve = std::max(max_solve, sample.solve_ms);
    sum_iterations += sample.iterations;
  }
  const double count = static_cast<double>(samples.size());
  const bool solver_completed = !samples.empty() && std::all_of(
      samples.begin(), samples.end(), [](const TrackingSample& sample) { return sample.solver_success; });
  const bool safety_satisfied = min_clearance + 1e-4 >= safety_distance;
  const auto& final = samples.back();
  output << id << ',' << solver_completed << ',' << safety_satisfied << ',' << samples.size() << ','
      << std::sqrt(sum_position2 / count) << ',' << max_position << ','
      << std::sqrt(sum_heading2 / count) << ',' << final.position_error << ','
      << std::abs(final.heading_error) << ',' << min_clearance << ','
      << sum_solve / count << ',' << max_solve << ',' << sum_iterations / count << '\n';
}

std::vector<int> ParseCaseIds(int argc, char** argv, int first) {
  std::vector<int> result;
  for (int i = first; i < argc; ++i) result.push_back(std::stoi(argv[i]));
  if (result.empty()) result = {1, 20, 50};
  return result;
}

}  // namespace

int main(int argc, char** argv) try {
  const fs::path cases = argc > 1 ? argv[1] : "ParkingBenchmarkCases";
  const fs::path plans = argc > 2 ? argv[2] : "output/parking_benchmark_hybrid_a_star";
  const fs::path output_directory = argc > 3 ? argv[3] : "output/artificial_reference_nmpc";
  const auto case_ids = ParseCaseIds(argc, argv, 4);
  fs::create_directories(output_directory);

  VehicleParameters vehicle;
  ArtificialReferenceNmpcConfig config;
  const fs::path summary_name = case_ids.size() == 1
      ? ("Case" + std::to_string(case_ids.front()) + "_summary.csv")
      : "summary.csv";
  std::ofstream summary(output_directory / summary_name);
  WriteSummaryHeader(summary);
  for (int id : case_ids) {
    std::cout << "Case " << id << std::flush;
    const auto benchmark = ReadCase(cases / ("Case" + std::to_string(id) + ".csv"));
    auto reference = ReadOptimizedTrajectory(plans / ("Case" + std::to_string(id) + ".csv"));
    reference = RetimedTrajectory(std::move(reference), 0.25);
    const auto samples = Simulate(benchmark, reference, vehicle, config);
    WriteTrackingCsv(output_directory / ("Case" + std::to_string(id) + "_tracking.csv"), samples);
    WriteObstacleCsv(output_directory / ("Case" + std::to_string(id) + "_obstacles.csv"), benchmark);
    WriteSummaryRow(summary, id, samples, config.safety_distance);
    std::cout << " -> " << samples.size() << " samples\n";
  }
  return 0;
} catch (const std::exception& error) {
  std::cerr << "control benchmark failed: " << error.what() << '\n';
  return 1;
}
