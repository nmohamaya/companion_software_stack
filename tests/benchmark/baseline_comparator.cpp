// tests/benchmark/baseline_comparator.cpp

#include "benchmark/baseline_comparator.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <optional>
#include <sstream>

#include <nlohmann/json.hpp>

namespace drone::benchmark {

namespace {

constexpr std::size_t kMaxLatencyJsonBytes = 1024 * 1024;

MetricDelta make_delta(const std::string& name, double baseline_val, double current_val,
                       double threshold_pct, const char* direction) {
    MetricDelta d;
    d.name          = name;
    d.baseline      = baseline_val;
    d.current       = current_val;
    d.threshold_pct = threshold_pct * 100.0;
    d.direction     = direction;

    if (baseline_val == 0.0) {
        d.skipped   = true;
        d.passed    = true;
        d.delta_pct = 0.0;
        return d;
    }

    d.delta_pct = (current_val - baseline_val) / baseline_val * 100.0;
    return d;
}

MetricDelta check_higher_is_better(const std::string& name, double baseline_val, double current_val,
                                   double threshold_pct) {
    auto d = make_delta(name, baseline_val, current_val, threshold_pct, "higher_is_better");
    if (!d.skipped) {
        d.passed = current_val >= baseline_val * (1.0 - threshold_pct);
    }
    return d;
}

MetricDelta check_lower_is_better(const std::string& name, double baseline_val, double current_val,
                                  double threshold_pct) {
    auto d = make_delta(name, baseline_val, current_val, threshold_pct, "lower_is_better");
    if (!d.skipped) {
        d.passed = current_val <= baseline_val * (1.0 + threshold_pct);
    }
    return d;
}

bool is_valid_stage_name(const std::string& name) {
    return std::all_of(name.begin(), name.end(),
                       [](char c) { return std::isalnum(c) != 0 || c == '_'; });
}

std::optional<double> sampled_p95(const nlohmann::json& stage) {
    const auto positive_number = [](const nlohmann::json& value) {
        return value.is_number() && std::isfinite(value.get<double>()) && value.get<double>() > 0.0;
    };
    const auto p95 = stage.find("p95_ns");
    if (p95 == stage.end() || !positive_number(*p95)) return std::nullopt;

    // Legacy profiles omit count. An explicit count must represent a sampled stage.
    const auto count = stage.find("count");
    if (count != stage.end() && !positive_number(*count)) return std::nullopt;
    return p95->get<double>();
}

void compare_latency(const std::string& baseline_json, const std::string& current_json,
                     double threshold_pct, ScenarioComparison& sc) {
    if (baseline_json.empty() || current_json.empty()) {
        return;
    }
    if (baseline_json.size() > kMaxLatencyJsonBytes || current_json.size() > kMaxLatencyJsonBytes) {
        return;
    }

    auto bl  = nlohmann::json::parse(baseline_json, nullptr, false);
    auto cur = nlohmann::json::parse(current_json, nullptr, false);
    if (bl.is_discarded() || cur.is_discarded()) {
        return;
    }

    const auto bl_stages  = bl.find("stages");
    const auto cur_stages = cur.find("stages");
    if (bl_stages == bl.end() || !bl_stages->is_object() || cur_stages == cur.end() ||
        !cur_stages->is_object()) {
        return;
    }

    for (auto it = bl_stages->begin(); it != bl_stages->end(); ++it) {
        const auto& stage_name = it.key();
        const auto  cur_stage  = cur_stages->find(stage_name);
        if (!is_valid_stage_name(stage_name) || cur_stage == cur_stages->end()) continue;

        const auto bl_p95  = sampled_p95(it.value());
        const auto cur_p95 = sampled_p95(*cur_stage);
        if (bl_p95 && cur_p95) {
            sc.metrics.push_back(check_lower_is_better("latency." + stage_name + ".p95_ns", *bl_p95,
                                                       *cur_p95, threshold_pct));
        }
    }
}

}  // namespace

ComparisonResult compare_baselines(const BaselineCapture& baseline, const BaselineCapture& current,
                                   const ComparisonThresholds& thresholds) {
    ComparisonResult result;

    for (const auto& name : baseline.scenario_names()) {
        ScenarioComparison sc;
        sc.scenario_name = name;

        const auto* bl  = baseline.scenario(name);
        const auto* cur = current.scenario(name);

        if (cur == nullptr) {
            sc.found_in_current = false;
            sc.passed           = false;
            ++result.scenarios_missing;
            result.scenarios.push_back(std::move(sc));
            ++result.scenarios_checked;
            continue;
        }

        sc.found_in_current = true;

        // Detection metrics (higher is better).
        sc.metrics.push_back(check_higher_is_better("micro_recall", bl->micro_recall,
                                                    cur->micro_recall, thresholds.recall_drop_pct));
        sc.metrics.push_back(check_higher_is_better("micro_precision", bl->micro_precision,
                                                    cur->micro_precision,
                                                    thresholds.precision_drop_pct));
        sc.metrics.push_back(
            check_higher_is_better("mean_ap", bl->mean_ap, cur->mean_ap, thresholds.ap_drop_pct));

        // Tracking metrics (higher is better).
        sc.metrics.push_back(
            check_higher_is_better("mota", bl->mota, cur->mota, thresholds.mota_drop_pct));
        sc.metrics.push_back(
            check_higher_is_better("motp", bl->motp, cur->motp, thresholds.motp_drop_pct));

        // Latency (lower is better).
        compare_latency(bl->latency_json, cur->latency_json, thresholds.latency_rise_pct, sc);

        // Roll up scenario pass/fail.
        for (const auto& m : sc.metrics) {
            if (!m.skipped) {
                ++result.metrics_checked;
            }
            if (!m.passed) {
                sc.passed = false;
                ++result.metrics_failed;
            }
        }

        result.scenarios.push_back(std::move(sc));
        ++result.scenarios_checked;
    }

    result.passed = !result.not_checked() && result.scenarios_missing == 0 &&
                    result.metrics_failed == 0;
    return result;
}

std::string format_comparison(const ComparisonResult& result) {
    std::ostringstream os;
    os.str().reserve(512 * result.scenarios.size() + 256);

    os << "## Baseline Comparison\n\n";
    os << "| Scenario | Metric | Baseline | Current | Delta% | Threshold | Status |\n";
    os << "|----------|--------|----------|---------|--------|-----------|--------|\n";

    for (const auto& sc : result.scenarios) {
        if (!sc.found_in_current) {
            os << "| " << sc.scenario_name << " | — | — | — | — | — | **MISSING** |\n";
            continue;
        }
        for (const auto& m : sc.metrics) {
            os << "| " << sc.scenario_name << " | " << m.name << " | " << std::fixed
               << std::setprecision(4) << m.baseline << " | " << m.current << " | ";
            if (m.skipped) {
                os << "— | — | skipped |\n";
                continue;
            }
            os << std::showpos << std::setprecision(1) << m.delta_pct << "%" << std::noshowpos
               << " | " << std::setprecision(1) << m.threshold_pct << "% | "
               << (m.passed ? "PASS" : "**FAIL**") << " |\n";
        }
    }

    const char* verdict = result.not_checked() ? "**NOT CHECKED**"
                          : result.passed      ? "**PASS**"
                                               : "**FAIL**";
    os << "\n**Result:** " << result.scenarios_checked << " scenario(s), " << result.metrics_checked
       << " metric(s) checked, " << result.metrics_failed << " failed — " << verdict << "\n";

    return os.str();
}

}  // namespace drone::benchmark
