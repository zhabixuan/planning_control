#include "planning_control/parking_planner.hpp"
#include "planning_control/tpckc/parking_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using planning_control::AxisAlignedBox;
using planning_control::CorridorPair;
using planning_control::HybridAStar;
using planning_control::HybridAStarConfig;
using planning_control::OccupancyGrid;
using planning_control::OptimizationResult;
using planning_control::PlanResult;
using planning_control::Pose2d;
using planning_control::TrajectoryOptimizer;
using planning_control::TrajectoryOptimizerConfig;
using planning_control::TrajectoryPoint;
using planning_control::VehicleParameters;
namespace tpckc = planning_control::tpckc;

namespace {

struct Polygon { std::vector<Pose2d> vertices; };
struct BenchmarkCase {
  Pose2d start, goal;
  double xmin = 0.0, xmax = 0.0, ymin = 0.0, ymax = 0.0;
  std::vector<Polygon> obstacles;
};

struct CaseMetrics {
  int id = 0;
  bool coarse_success = false, optimization_success = false, converged = false;
  std::size_t expanded = 0;
  std::size_t coarse_points = 0, optimized_points = 0;
  std::size_t disc_false_positive_checks = 0;
  std::size_t exact_geometry_knots = 0, exact_geometry_constraints = 0;
  std::size_t rectangle_collision_knots = 0;
  bool continuous_collision_free = false, swept_curvature_feasible = false;
  std::size_t swept_checked_samples = 0, swept_collision_intervals = 0;
  std::size_t initial_knots = 0, final_knots = 0;
  int mesh_refinements = 0;
  double minimum_swept_clearance = planning_control::kInfinity;
  double maximum_swept_curvature = 0.0, maximum_dynamic_defect = 0.0;
  int outer_iterations = 0;
  double coarse_ms = 0.0, optimization_ms = 0.0;
  double final_time = 0.0, infeasibility = planning_control::kInfinity;
  double quality_objective = planning_control::kInfinity;
  planning_control::OptimizationResiduals residuals;
  planning_control::OptimizationPenaltyWeights penalty_weights;
  int feasible_archive_updates = 0, first_feasible_iteration = 0;
  int solver_recoveries = 0;
  bool returned_feasible_archive = false;
  std::string message;
  std::string infeasibility_history;
  std::string residual_history;
  std::string penalty_weight_history;
};

std::vector<double> ReadNumbers(const fs::path& file) {
  std::ifstream in(file);
  if (!in) throw std::runtime_error("cannot open " + file.string());
  std::string text;
  std::getline(in, text);
  std::replace(text.begin(), text.end(), ',', ' ');
  std::istringstream stream(text);
  std::vector<double> values;
  for (double value; stream >> value;) values.push_back(value);
  return values;
}

BenchmarkCase ReadCase(const fs::path& file) {
  const auto v = ReadNumbers(file);
  if (v.size() < 8) throw std::runtime_error("invalid benchmark case " + file.string());
  BenchmarkCase c;
  c.start = {v[0], v[1], v[2]}; c.goal = {v[3], v[4], v[5]};
  c.xmin = std::floor(std::min(c.start.x, c.goal.x) - 12.0);
  c.xmax = std::floor(std::max(c.start.x, c.goal.x) + 12.0);
  c.ymin = std::floor(std::min(c.start.y, c.goal.y) - 12.0);
  c.ymax = std::floor(std::max(c.start.y, c.goal.y) + 12.0);
  const int obstacle_count = static_cast<int>(v[6]);
  std::size_t offset = 7 + static_cast<std::size_t>(obstacle_count);
  if (v.size() < offset) throw std::runtime_error("invalid obstacle header");
  for (int obstacle = 0; obstacle < obstacle_count; ++obstacle) {
    const int vertex_count = static_cast<int>(v[7 + obstacle]);
    if (offset + static_cast<std::size_t>(2 * vertex_count) > v.size())
      throw std::runtime_error("invalid obstacle vertices");
    Polygon polygon;
    for (int i = 0; i < vertex_count; ++i)
      polygon.vertices.push_back({v[offset + 2 * i], v[offset + 2 * i + 1], 0.0});
    // TPCAP stores polygon vertices in boundary order.  Reordering them by
    // polar angle corrupts non-convex obstacles (notably Case 20).
    offset += static_cast<std::size_t>(2 * vertex_count);
    c.obstacles.push_back(std::move(polygon));
  }
  return c;
}

double PointSegmentDistance(double px, double py, const Pose2d& a, const Pose2d& b) {
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double length2 = dx * dx + dy * dy;
  const double t = length2 > 0.0
      ? std::clamp(((px - a.x) * dx + (py - a.y) * dy) / length2, 0.0, 1.0) : 0.0;
  return std::hypot(px - (a.x + t * dx), py - (a.y + t * dy));
}

bool PointInPolygon(double x, double y, const Polygon& polygon, double edge_margin) {
  bool inside = false;
  for (std::size_t i = 0, j = polygon.vertices.size() - 1;
       i < polygon.vertices.size(); j = i++) {
    const auto& a = polygon.vertices[j]; const auto& b = polygon.vertices[i];
    if (PointSegmentDistance(x, y, a, b) <= edge_margin) return true;
    if (((a.y > y) != (b.y > y)) &&
        x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) inside = !inside;
  }
  return inside;
}

OccupancyGrid Rasterize(const BenchmarkCase& c, double resolution) {
  const std::size_t width = static_cast<std::size_t>(std::ceil((c.xmax - c.xmin) / resolution));
  const std::size_t height = static_cast<std::size_t>(std::ceil((c.ymax - c.ymin) / resolution));
  OccupancyGrid map(width, height, resolution, c.xmin, c.ymin);
  const double margin = 0.1 * resolution;
  for (const auto& polygon : c.obstacles) {
    double xmin = std::numeric_limits<double>::max(), xmax = -xmin;
    double ymin = std::numeric_limits<double>::max(), ymax = -ymin;
    for (const auto& p : polygon.vertices) {
      xmin = std::min(xmin, p.x); xmax = std::max(xmax, p.x);
      ymin = std::min(ymin, p.y); ymax = std::max(ymax, p.y);
    }
    int ix0, iy0, ix1, iy1;
    map.worldToGrid(xmin - margin, ymin - margin, &ix0, &iy0);
    map.worldToGrid(xmax + margin, ymax + margin, &ix1, &iy1);
    ix0 = std::max(0, ix0); iy0 = std::max(0, iy0);
    ix1 = std::min(static_cast<int>(map.width()) - 1, ix1);
    iy1 = std::min(static_cast<int>(map.height()) - 1, iy1);
    for (int iy = iy0; iy <= iy1; ++iy) for (int ix = ix0; ix <= ix1; ++ix) {
      const auto p = map.gridCenter(ix, iy);
      if (PointInPolygon(p.x, p.y, polygon, margin)) map.setOccupied(ix, iy);
    }
  }
  return map;
}

std::string EscapeXml(const std::string& text) {
  std::string out;
  for (char ch : text) {
    if (ch == '&') out += "&amp;";
    else if (ch == '<') out += "&lt;";
    else if (ch == '>') out += "&gt;";
    else out += ch;
  }
  return out;
}

void WriteTrajectoryCsv(const fs::path& file, const PlanResult& coarse,
                        const planning_control::Trajectory& trajectory,
                        const std::vector<CorridorPair>& corridors, int precision = 12) {
  std::ofstream out(file);
  out << "kind,index,x,y,theta,v,phi,a,omega,t,xmin,xmax,ymin,ymax\n";
  out << std::setprecision(precision);
  for (std::size_t i = 0; i < coarse.path.size(); ++i) {
    const auto& p = coarse.path[i];
    out << "coarse," << i << ',' << p.x << ',' << p.y << ',' << p.theta
        << ",,,,,,,,,\n";
  }
  for (std::size_t i = 0; i < trajectory.size(); ++i) {
    const auto& q = trajectory[i];
    out << "optimized," << i << ',' << q.x << ',' << q.y << ',' << q.theta << ','
        << q.v << ',' << q.phi << ',' << q.a << ',' << q.omega << ',' << q.t
        << ",,,,\n";
  }
  for (std::size_t i = 0; i < corridors.size(); ++i) {
    const auto write_box = [&](const char* kind, const AxisAlignedBox& b) {
      out << kind << ',' << i << ",,,,,,,,," << b.xmin << ',' << b.xmax << ','
          << b.ymin << ',' << b.ymax << '\n';
    };
    write_box("rear_corridor", corridors[i].rear);
    write_box("front_corridor", corridors[i].front);
  }
}

void WriteSvg(const fs::path& file, int case_id, const BenchmarkCase& c,
              const PlanResult& coarse, const OptimizationResult& optimized,
              const std::vector<CorridorPair>& corridors,
              const VehicleParameters& vehicle, bool tpckc_mode = false) {
  constexpr double canvas_w = 1000.0, canvas_h = 760.0, margin = 55.0;
  const double world_w = c.xmax - c.xmin, world_h = c.ymax - c.ymin;
  const double scale = std::min((canvas_w - 2 * margin) / world_w,
                                (canvas_h - 2 * margin) / world_h);
  const double ox = margin + ((canvas_w - 2 * margin) - scale * world_w) * 0.5;
  const double oy = margin + ((canvas_h - 2 * margin) - scale * world_h) * 0.5;
  auto sx = [&](double x) { return ox + (x - c.xmin) * scale; };
  auto sy = [&](double y) { return canvas_h - oy - (y - c.ymin) * scale; };
  std::ofstream out(file);
  out << std::fixed << std::setprecision(3);
  out << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1000\" height=\"760\" viewBox=\"0 0 1000 760\">\n";
  out << "<rect width=\"1000\" height=\"760\" fill=\"#fafafa\"/>\n";
  out << "<text x=\"28\" y=\"30\" font-family=\"sans-serif\" font-size=\"20\" fill=\"#17202a\">Case " << case_id
      << (tpckc_mode ? " · Hybrid A* + TPCKC" : " · Hybrid A* + lightweight trajectory optimization")
      << "</text>\n";
  const std::string status = tpckc_mode ? optimized.message : optimized.converged
      ? "Optimization converged · psi=" + std::to_string(optimized.infeasibility)
      : (optimized.success ? "Intermediate trajectory only · not converged"
                           : "Optimization unavailable · Hybrid A* result only");
  out << "<text x=\"28\" y=\"50\" font-family=\"sans-serif\" font-size=\"12\" fill=\""
      << (optimized.converged ? "#047857" : "#b45309") << "\">" << EscapeXml(status) << "</text>\n";
  out << "<rect x=\"" << ox << "\" y=\"" << oy << "\" width=\"" << world_w * scale
      << "\" height=\"" << world_h * scale << "\" fill=\"white\" stroke=\"#b8c2cc\"/>\n";
  for (const auto& polygon : c.obstacles) {
    out << "<polygon points=\"";
    for (const auto& p : polygon.vertices) out << sx(p.x) << ',' << sy(p.y) << ' ';
    out << "\" fill=\"#4b5563\" stroke=\"#1f2937\" stroke-width=\"1.2\"/>\n";
  }
  auto box = [&](const AxisAlignedBox& b, const char* fill, const char* stroke) {
    out << "<rect x=\"" << sx(b.xmin) << "\" y=\"" << sy(b.ymax)
        << "\" width=\"" << (b.xmax - b.xmin) * scale << "\" height=\""
        << (b.ymax - b.ymin) * scale << "\" fill=\"" << fill
        << "\" fill-opacity=\"0.10\" stroke=\"" << stroke
        << "\" stroke-opacity=\"0.28\" stroke-width=\"0.7\"/>\n";
  };
  for (const auto& pair : corridors) { box(pair.rear, "#2563eb", "#2563eb"); box(pair.front, "#f97316", "#f97316"); }
  auto polyline = [&](const auto& points, const char* color, double width, const char* dash) {
    if (points.empty()) return;
    out << "<polyline points=\"";
    for (const auto& p : points) out << sx(p.x) << ',' << sy(p.y) << ' ';
    out << "\" fill=\"none\" stroke=\"" << color << "\" stroke-width=\"" << width
        << "\" stroke-linejoin=\"round\" stroke-linecap=\"round\"";
    if (*dash) out << " stroke-dasharray=\"" << dash << "\"";
    out << "/>\n";
  };
  polyline(coarse.path, "#7c3aed", 2.0, "6 4");
  polyline(optimized.trajectory, "#059669", 3.0, "");
  if (!optimized.trajectory.empty()) {
    for (std::size_t i = 0; i < optimized.trajectory.size(); i += 2) {
      const auto& q = optimized.trajectory[i];
      const double cs = std::cos(q.theta), sn = std::sin(q.theta);
      for (auto [offset, color] : std::vector<std::pair<double, const char*>>{
               {vehicle.rear_disc_offset(), "#2563eb"}, {vehicle.front_disc_offset(), "#f97316"}}) {
        out << "<circle cx=\"" << sx(q.x + offset * cs) << "\" cy=\""
            << sy(q.y + offset * sn) << "\" r=\"2.0\" fill=\"" << color << "\"/>\n";
      }
    }
  }
  auto vehicle_box = [&](const Pose2d& p, const char* color) {
    const double rear = -vehicle.rear_overhang, front = vehicle.wheelbase + vehicle.front_overhang;
    const double half = vehicle.width * 0.5, cs = std::cos(p.theta), sn = std::sin(p.theta);
    out << "<polygon points=\"";
    for (auto local : std::vector<std::pair<double,double>>{{rear,-half},{front,-half},{front,half},{rear,half}}) {
      const double x = p.x + local.first * cs - local.second * sn;
      const double y = p.y + local.first * sn + local.second * cs;
      out << sx(x) << ',' << sy(y) << ' ';
    }
    out << "\" fill=\"none\" stroke=\"" << color << "\" stroke-width=\"2\"/>\n";
  };
  vehicle_box(c.start, "#0f766e"); vehicle_box(c.goal, "#b91c1c");
  out << "<g font-family=\"sans-serif\" font-size=\"13\" fill=\"#263238\">"
      << "<line x1=\"610\" y1=\"28\" x2=\"646\" y2=\"28\" stroke=\"#7c3aed\" stroke-width=\"2\" stroke-dasharray=\"6 4\"/>"
      << "<text x=\"652\" y=\"33\">Hybrid A*</text>"
      << "<line x1=\"750\" y1=\"28\" x2=\"786\" y2=\"28\" stroke=\"#059669\" stroke-width=\"3\"/>"
      << "<text x=\"792\" y=\"33\">Optimized</text>";
  if (!tpckc_mode) out << "<rect x=\"610\" y=\"43\" width=\"20\" height=\"10\" fill=\"#2563eb\" fill-opacity=\".16\"/>"
      << "<text x=\"636\" y=\"53\">Rear corridor</text>"
      << "<rect x=\"750\" y=\"43\" width=\"20\" height=\"10\" fill=\"#f97316\" fill-opacity=\".16\"/>"
      << "<text x=\"776\" y=\"53\">Front corridor</text>";
  out << "</g>\n</svg>\n";
}

std::string JoinHistory(const std::vector<double>& values) {
  std::ostringstream out;
  out << std::setprecision(6);
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i) out << ';';
    out << values[i];
  }
  return out.str();
}

std::string JoinResidualHistory(
    const std::vector<planning_control::OptimizationResiduals>& values) {
  std::ostringstream out;
  out << std::setprecision(6);
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i) out << ';';
    const auto& r = values[i];
    out << r.dynamic << '|' << r.disc_geometry << '|' << r.terminal << '|'
        << r.exact_geometry << '|' << r.swept;
  }
  return out.str();
}

std::string JoinPenaltyHistory(
    const std::vector<planning_control::OptimizationPenaltyWeights>& values) {
  std::ostringstream out;
  out << std::setprecision(6);
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i) out << ';';
    const auto& w = values[i];
    out << w.dynamic << '|' << w.disc_geometry << '|' << w.terminal;
  }
  return out.str();
}

void WriteSummaryCsv(const fs::path& file, const std::vector<CaseMetrics>& metrics) {
  std::ofstream out(file);
  out << "case,coarse_success,optimization_success,converged,expanded_nodes,coarse_points,optimized_points,disc_false_positive_checks,exact_geometry_knots,exact_geometry_constraints,rectangle_collision_knots,continuous_collision_free,swept_curvature_feasible,swept_checked_samples,swept_collision_intervals,minimum_swept_clearance,maximum_swept_curvature,maximum_dynamic_defect,initial_knots,final_knots,mesh_refinements,outer_iterations,coarse_ms,optimization_ms,total_ms,coarse_s,optimization_s,total_s,final_time,infeasibility,quality_objective,residual_dynamic,residual_disc_geometry,residual_terminal,residual_exact_geometry,residual_swept,penalty_dynamic,penalty_disc_geometry,penalty_terminal,solver_recoveries,feasible_archive_updates,first_feasible_iteration,returned_feasible_archive,message,infeasibility_history,residual_history,penalty_weight_history\n";
  for (const auto& m : metrics) {
    const double total_ms = m.coarse_ms + m.optimization_ms;
    out << m.id << ',' << m.coarse_success << ',' << m.optimization_success << ',' << m.converged
        << ',' << m.expanded << ',' << m.coarse_points << ',' << m.optimized_points << ','
        << m.disc_false_positive_checks << ',' << m.exact_geometry_knots << ','
        << m.exact_geometry_constraints << ',' << m.rectangle_collision_knots << ','
        << m.continuous_collision_free << ',' << m.swept_curvature_feasible << ','
        << m.swept_checked_samples << ',' << m.swept_collision_intervals << ','
        << m.minimum_swept_clearance << ',' << m.maximum_swept_curvature << ','
        << m.maximum_dynamic_defect << ',' << m.initial_knots << ','
        << m.final_knots << ',' << m.mesh_refinements << ','
        << m.outer_iterations << ',' << m.coarse_ms << ','
        << m.optimization_ms << ',' << total_ms << ','
        << m.coarse_ms / 1000.0 << ',' << m.optimization_ms / 1000.0 << ','
        << total_ms / 1000.0 << ',' << m.final_time << ',' << m.infeasibility << ','
        << m.quality_objective << ',' << m.residuals.dynamic << ','
        << m.residuals.disc_geometry << ',' << m.residuals.terminal << ','
        << m.residuals.exact_geometry << ',' << m.residuals.swept << ','
        << m.penalty_weights.dynamic << ',' << m.penalty_weights.disc_geometry << ','
        << m.penalty_weights.terminal << ',' << m.solver_recoveries << ','
        << m.feasible_archive_updates << ','
        << m.first_feasible_iteration << ',' << m.returned_feasible_archive << ",\""
        << m.message << "\",\"" << m.infeasibility_history << "\",\""
        << m.residual_history << "\",\"" << m.penalty_weight_history << "\"\n";
  }
}

void WriteIndex(const fs::path& file, const std::vector<CaseMetrics>& metrics) {
  const int case_count = static_cast<int>(metrics.size());
  const int coarse_count = static_cast<int>(std::count_if(metrics.begin(), metrics.end(),
      [](const CaseMetrics& m) { return m.coarse_success; }));
  const int optimized_count = static_cast<int>(std::count_if(metrics.begin(), metrics.end(),
      [](const CaseMetrics& m) { return m.optimization_success; }));
  const int converged_count = static_cast<int>(std::count_if(metrics.begin(), metrics.end(),
      [](const CaseMetrics& m) { return m.converged; }));
  const double coarse_total_ms = std::accumulate(
      metrics.begin(), metrics.end(), 0.0,
      [](double sum, const CaseMetrics& m) { return sum + m.coarse_ms; });
  const double optimization_total_ms = std::accumulate(
      metrics.begin(), metrics.end(), 0.0,
      [](double sum, const CaseMetrics& m) { return sum + m.optimization_ms; });
  const double total_ms = coarse_total_ms + optimization_total_ms;
  std::ofstream out(file);
  out << "<!doctype html><meta charset=\"utf-8\"><title>Parking benchmark</title>"
      << "<style>body{font-family:system-ui;margin:24px;background:#f5f7fa;color:#18212b}h1{font-size:24px}"
      << ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(460px,1fr));gap:18px}.card{background:white;padding:12px;border-radius:10px;box-shadow:0 1px 5px #0002}"
      << "img{width:100%;height:auto}.meta{font-size:13px;color:#506070;margin:4px 0 8px}</style>"
      << "<h1>Hybrid A* + lightweight trajectory optimization · " << case_count << " cases</h1>"
      << "<p>Hybrid A*: " << coarse_count << '/' << case_count << " · optimizer output: " << optimized_count
      << '/' << case_count << " · converged: " << converged_count << '/' << case_count
      << ". Purple: Hybrid A* initial path; green: optimized trajectory.</p>"
      << "<p>Timing: Hybrid A* total " << std::fixed << std::setprecision(3)
      << coarse_total_ms / 1000.0 << " s (mean "
      << coarse_total_ms / (1000.0 * std::max(1, case_count))
      << " s/case); trajectory optimization total "
      << optimization_total_ms / 1000.0 << " s (mean "
      << optimization_total_ms / (1000.0 * std::max(1, optimized_count))
      << " s/successful coarse plan); end-to-end total " << total_ms / 1000.0
      << " s (mean " << total_ms / (1000.0 * std::max(1, case_count))
      << " s/case).</p>"
      << "<div class=\"grid\">";
  for (const auto& m : metrics) {
    out << "<section class=\"card\"><div class=\"meta\">Case " << m.id
        << " · coarse " << (m.coarse_success ? "OK" : "FAIL") << " · optimization "
        << (m.optimization_success ? "OK" : "FAIL") << " · ψ=" << m.infeasibility
        << " · Hybrid A* " << std::fixed << std::setprecision(3) << m.coarse_ms / 1000.0
        << " s · trajectory optimization " << m.optimization_ms / 1000.0
        << " s · total " << (m.coarse_ms + m.optimization_ms) / 1000.0 << " s</div>"
        << "<img loading=\"lazy\" src=\"Case" << m.id << ".svg\" alt=\"Case " << m.id
        << " planning visualization\"></section>";
  }
  out << "</div>";
}

struct StageTimer {
  std::optional<double>& milliseconds;
  const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();

  ~StageTimer() {
    milliseconds = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - begin).count();
  }
};

int RunTpckc(const fs::path& input, const fs::path& output, int selected_case) {
  fs::create_directories(output);
  std::ofstream summary(output / "summary.csv"), stages(output / "stages.csv");
  if (!summary || !stages) throw std::runtime_error("cannot open TPCKC benchmark output");
  summary << "case,success,coarse_success,v2p_converged,overlapping_knots,expanded_nodes,knots,"
             "final_time,objective,max_dynamic_defect,hybrid_a_star_ms,optimization_ms,message\n";
  summary << std::setprecision(12);
  stages << "case,solve,stage,type_a_constraints,type_b_constraints,ipopt_status\n";
  const auto vehicle = tpckc::PaperVehicle();
  const tpckc::HybridAStar search(vehicle);
  const tpckc::TrajectoryOptimizer optimizer(vehicle);
  int total = 0, solved = 0;
  for (int id = selected_case > 0 ? selected_case : 1;
       selected_case == 0 || id == selected_case; ++id) {
    const auto name = "Case" + std::to_string(id);
    if (!fs::exists(input / (name + ".csv"))) break;
    ++total;
    std::optional<BenchmarkCase> case_data;
    PlanResult coarse;
    tpckc::OptimizationResult result;
    std::optional<double> search_ms, optimization_ms;
    try {
      const auto& c = case_data.emplace(ReadCase(input / (name + ".csv")));
      std::vector<tpckc::Polygon> obstacles;
      for (const auto& obstacle : c.obstacles) {
        auto& polygon = obstacles.emplace_back();
        for (const auto& p : obstacle.vertices) polygon.push_back({p.x, p.y});
      }
      const tpckc::Scene scene({c.xmin, c.xmax, c.ymin, c.ymax}, obstacles);
      const auto deadline = planning_control::CapPlanningDeadline();
      {
        const StageTimer timer{search_ms};
        coarse = search.plan(scene, c.start, c.goal, deadline);
      }
      if (coarse.success) {
        const StageTimer timer{optimization_ms};
        result = optimizer.optimize(scene, coarse, {c.start.x, c.start.y, c.start.theta},
                                    {c.goal.x, c.goal.y, c.goal.theta}, deadline);
      } else {
        result.message = coarse.message;
      }
    } catch (const std::exception& error) {
      result.message = error.what();
    }
    const bool success = result.success && result.overlapping_knots == 0;
    solved += success;
    summary << id << ',' << success << ',' << coarse.success << ',' << result.success << ','
            << result.overlapping_knots << ',' << coarse.expanded_nodes << ','
            << result.trajectory.size() << ','
            << (result.trajectory.empty() ? 0.0 : result.trajectory.back().t) << ','
            << result.objective << ',' << result.max_dynamic_defect << ',';
    if (search_ms) summary << *search_ms;
    summary << ',';
    if (optimization_ms) summary << *optimization_ms;
    summary << ",\"";
    for (const char c : result.message) {
      if (c == '"') summary << '"';
      summary << c;
    }
    summary << "\"" << std::endl;

    for (std::size_t i = 0; i < result.stages.size(); ++i) {
      const auto& stage = result.stages[i];
      const char* label = stage.stage == tpckc::SolveStage::First ? "first" :
          stage.stage == tpckc::SolveStage::Intermediate ? "intermediate" : "final_trial";
      stages << id << ',' << i + 1 << ',' << label << ',' << stage.type_a_constraints << ','
             << stage.type_b_constraints << ',' << stage.ipopt_status << std::endl;
    }
    std::cout << std::fixed << std::setprecision(3) << name
              << (success ? " PASS" : " FAIL") << " | Hybrid A*: ";
    if (search_ms) std::cout << *search_ms << " ms";
    else std::cout << "not run";
    std::cout << " | Trajectory optimization: ";
    if (optimization_ms) std::cout << *optimization_ms << " ms";
    else std::cout << "not run";
    if (!success) std::cout << " | " << result.message;
    std::cout << std::endl;

    if (case_data) {
      OptimizationResult plot;
      plot.trajectory = std::move(result.trajectory);
      plot.message = result.message;
      plot.converged = success;
      WriteTrajectoryCsv(output / (name + ".csv"), coarse, plot.trajectory, {},
                         std::numeric_limits<double>::max_digits10);
      WriteSvg(output / (name + ".svg"), id, *case_data, coarse, plot, {}, vehicle, true);
    }
  }
  if (total == 0) {
    std::cerr << "No selected CaseN.csv files found in " << input << '\n';
    return 1;
  }
  std::cout << "TPCKC solved " << solved << '/' << total << " cases. Output: " << output << '\n';
  return solved == total ? 0 : 2;
}

}  // namespace

int main(int argc, char** argv) {
  const fs::path input = argc > 1 ? argv[1] : "ParkingBenchmarkCases";
  const fs::path output = argc > 2 ? argv[2] : "output/parking_benchmark_hybrid_a_star";
  const std::string mode = argc > 3 ? argv[3] : "improvement4";
  if (mode == "tpckc") {
    int selected_case = 0;
    if (argc > 4) {
      const std::string value = argv[4];
      try {
        std::size_t parsed = 0;
        selected_case = std::stoi(value, &parsed);
        if (argc != 5 || parsed != value.size() || selected_case <= 0)
          throw std::invalid_argument("expected a positive case number");
      } catch (const std::exception&) {
        std::cerr << "Usage: parking_benchmark input output tpckc [case_number]\n";
        return 1;
      }
    }
    return RunTpckc(input, output, selected_case);
  }
  if (mode != "baseline" && mode != "improvement1" &&
      mode != "improvement3" && mode != "improvement4") {
    std::cerr << "Mode must be 'baseline', 'improvement1', 'improvement3', 'improvement4', or 'tpckc'\n";
    return 1;
  }
  const auto vehicle = planning_control::WithTpcapCompetitionLimits();
  HybridAStarConfig search;
  search.xy_resolution = 0.2;
  search.max_expansions = 350000;
  TrajectoryOptimizerConfig optimization;  // Paper Table I defaults.
  optimization.ipopt_print_level = 0;
  const bool use_hybrid_geometry = mode != "baseline";
  search.use_hybrid_geometry = use_hybrid_geometry;
  optimization.use_hybrid_geometry = use_hybrid_geometry;
  optimization.use_adaptive_mesh =
      mode == "improvement3" || mode == "improvement4";
  optimization.use_residual_balancing = mode == "improvement4";
  if (argc > 5 || (argc == 5 && !optimization.use_residual_balancing)) {
    std::cerr << "Usage: parking_benchmark [input [output [mode "
                 "[improvement4_residual_tolerance]]]]\n";
    return 1;
  }
  if (argc == 5) {
    try {
      const std::string value = argv[4];
      std::size_t parsed = 0;
      const double tolerance = std::stod(value, &parsed);
      if (parsed != value.size() || !std::isfinite(tolerance) || tolerance <= 0.0)
        throw std::invalid_argument("invalid residual tolerance");
      optimization.balanced_residual_tolerance = tolerance;
    } catch (const std::exception&) {
      std::cerr << "Improvement 4 residual tolerance must be a positive finite number\n";
      return 1;
    }
  }
  fs::create_directories(output);
  std::vector<CaseMetrics> all_metrics;
  int case_count = 0;
  while (fs::exists(input / ("Case" + std::to_string(case_count + 1) + ".csv"))) ++case_count;
  if (case_count == 0) {
    std::cerr << "No contiguous CaseN.csv files found in " << input << '\n';
    return 1;
  }
  for (int id = 1; id <= case_count; ++id) {
    CaseMetrics metrics; metrics.id = id;
    PlanResult coarse; OptimizationResult optimized;
    std::vector<CorridorPair> corridors;
    try {
      const BenchmarkCase c = ReadCase(input / ("Case" + std::to_string(id) + ".csv"));
      OccupancyGrid map = Rasterize(c, search.xy_resolution);
      HybridAStar planner(map, vehicle, search);
      const auto coarse_begin = std::chrono::steady_clock::now();
      const auto deadline = planning_control::CapPlanningDeadline();
      coarse = planner.plan(c.start, c.goal, deadline);
      metrics.coarse_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - coarse_begin).count();
      metrics.coarse_success = coarse.success; metrics.expanded = coarse.expanded_nodes;
      metrics.coarse_points = coarse.path.size();
      metrics.disc_false_positive_checks = coarse.two_disc_false_positive_checks;
      if (coarse.success) {
        TrajectoryPoint start, goal;
        start.x = c.start.x; start.y = c.start.y; start.theta = c.start.theta;
        goal.x = c.goal.x; goal.y = c.goal.y; goal.theta = c.goal.theta;
        TrajectoryOptimizer optimizer(map, vehicle, optimization);
        const auto optimization_begin = std::chrono::steady_clock::now();
        optimized = optimizer.optimize(coarse, start, goal, deadline);
        metrics.optimization_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - optimization_begin).count();
        metrics.optimization_success = optimized.success; metrics.converged = optimized.converged;
        metrics.optimized_points = optimized.trajectory.size();
        metrics.outer_iterations = optimized.outer_iterations; metrics.final_time = optimized.final_time;
        metrics.exact_geometry_knots = optimized.exact_geometry_knots;
        metrics.exact_geometry_constraints = optimized.exact_geometry_constraints;
        metrics.continuous_collision_free = optimized.continuous_collision_free;
        metrics.swept_curvature_feasible = optimized.swept_curvature_feasible;
        metrics.swept_checked_samples = optimized.swept_checked_samples;
        metrics.swept_collision_intervals = optimized.swept_collision_intervals;
        metrics.minimum_swept_clearance = optimized.minimum_swept_clearance;
        metrics.maximum_swept_curvature = optimized.maximum_swept_curvature;
        metrics.maximum_dynamic_defect = optimized.maximum_dynamic_defect;
        metrics.initial_knots = optimized.initial_knots;
        metrics.final_knots = optimized.final_knots;
        metrics.mesh_refinements = optimized.mesh_refinements;
        metrics.quality_objective = optimized.quality_objective;
        metrics.residuals = optimized.residuals;
        metrics.penalty_weights = optimized.penalty_weights;
        metrics.solver_recoveries = optimized.solver_recoveries;
        metrics.feasible_archive_updates = optimized.feasible_archive_updates;
        metrics.first_feasible_iteration = optimized.first_feasible_iteration;
        metrics.returned_feasible_archive = optimized.returned_feasible_archive;
        metrics.infeasibility = optimized.infeasibility; metrics.message = optimized.message;
        metrics.rectangle_collision_knots = static_cast<std::size_t>(std::count_if(
            optimized.trajectory.begin(), optimized.trajectory.end(),
            [&](const TrajectoryPoint& q) {
              return map.vehicleRectangleCollision(q.pose(), vehicle);
            }));
        if (metrics.rectangle_collision_knots > 0) {
          if (!metrics.message.empty()) metrics.message += "; ";
          metrics.message += "exact rectangle collision at " +
              std::to_string(metrics.rectangle_collision_knots) + " knot(s)";
        }
        metrics.infeasibility_history = JoinHistory(optimized.infeasibility_history);
        metrics.residual_history = JoinResidualHistory(optimized.residual_history);
        metrics.penalty_weight_history =
            JoinPenaltyHistory(optimized.penalty_weight_history);
        if (!optimized.trajectory.empty()) {
          try { corridors = optimizer.buildCorridors(optimized.trajectory); }
          catch (const std::exception& e) {
            if (!metrics.message.empty()) metrics.message += "; ";
            metrics.message += std::string("final corridor unavailable: ") + e.what();
          }
        }
      } else metrics.message = coarse.message;
      WriteTrajectoryCsv(output / ("Case" + std::to_string(id) + ".csv"), coarse,
                         optimized.trajectory, corridors);
      WriteSvg(output / ("Case" + std::to_string(id) + ".svg"), id, c, coarse, optimized, corridors, vehicle);
    } catch (const std::exception& e) {
      metrics.message = e.what();
    }
    all_metrics.push_back(metrics);
    std::cout << "Case " << id << ": coarse=" << metrics.coarse_success
              << " optimized=" << metrics.optimization_success
              << " converged=" << metrics.converged << " psi=" << metrics.infeasibility
              << " time=" << (metrics.coarse_ms + metrics.optimization_ms) / 1000.0 << "s\n";
    WriteSummaryCsv(output / "summary.csv", all_metrics);
  }
  WriteIndex(output / "index.html", all_metrics);
  const int solved = static_cast<int>(std::count_if(all_metrics.begin(), all_metrics.end(),
      [](const CaseMetrics& m) { return m.optimization_success; }));
  std::cout << "Solved " << solved << '/' << case_count << " cases. Output: " << output << '\n';
  return solved == case_count ? 0 : 2;
}
